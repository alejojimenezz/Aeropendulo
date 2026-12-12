#include "plantController.h"
#include <math.h> // sin(), fabs(), PI

// El angulo del AS5600 (0..360) se pasa a un rango continuo [ANGULO_CONTINUO_MIN, +360): asi
// 180° (pendulo invertido) queda en el interior del rango y no en el salto de -180/+180.
const float ANGULO_CONTINUO_MIN = -90.0f;   // rango continuo: -90° .. 270°

// Zona de seguridad (en el rango continuo): fuera de [CORTE_NEG, CORTE_POS] el control apaga el
// motor y se DETIENE (hay que mandar otro P/F).
const float ANGULO_CORTE_POS = 195.0f;      // 15° de margen sobre REF_MAX
const float ANGULO_CORTE_NEG = -60.0f;

// Rango de referencias admitidas [°]
const float REF_MIN = -55.0f;
const float REF_MAX = 180.0f;

// Por debajo de este torque la compensacion de zona muerta entra de forma gradual
// (rampa lineal de 0 a V_DZ) para no conmutar +-V_DZ cuando el torque pide cruzar por 0.
const float TAU_TRANSICION_DZ = 0.0002f;   // 0.2 mN m (~1 % del rango)

// Filtro EMA del giroscopio para el termino derivativo, definido por su constante de
// tiempo para que no cambie si se cambia Ts. 1.35 ms reproduce el alpha = 0.71 que usaba
// v4 con su periodo real de ~3.3 ms  (alpha = Ts / (tau + Ts)).
const float TAU_GYRO_S = 1.35e-3f;

// Prefiltro automatico del LQR [s]: suaviza los escalones grandes para que el error no sature el motor
const float LQR_TAU_PREFILTRO = 0.5f;

// Relacion nominal b/J de la planta [1/s] (usada para poblar _ssModel)
const float PLANTA_B_OVER_J = 1.5f;

// MRAC: valores por defecto (mrac_params.m / mrac_barrido_gamma.m) y cotas de seguridad
const float MRAC_WM_DEFAULT       = 2.5f;    // [rad/s]
const float MRAC_ZM_DEFAULT       = 0.9f;    // [-]
const float MRAC_GAMMA_X_DEFAULT  = 10.0f;
const float MRAC_GAMMA_R_DEFAULT  = 10.0f;
const float MRAC_GAMMA_TH_DEFAULT = 50.0f;
const float MRAC_SIGMA_DEFAULT    = 1e-3f;   // mrac_deriva_sigma.m: frena la deriva, casi no cambia el seguimiento
const float MRAC_Q1 = 10.0f;                 // Q = diag(Q1, Q2) de la ecuacion de Lyapunov
const float MRAC_Q2 = 1.0f;
// Proyeccion simple: |kx1|, |kr| <= F*wm^2,  |kx2| <= F*(2*zm*wm + b/J),  |J*th| <= mgl.
// En simulacion (k = 0.8..1.2) los parametros quedan muy por dentro; esto solo evita que se
// disparen si algo raro pasa en la planta real (sensor que falla, brazo trabado...).
const float MRAC_FACTOR_COTA = 4.0f;

static float clampf(float x, float lo, float hi) {
    return (x < lo) ? lo : (x > hi) ? hi : x;
}

static float mediana3(float a, float b, float c) {
    return fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
}

plantController::plantController(plantStatus* plantaPtr) {
    _planta = plantaPtr;
    _currentMode = CTRL_NONE;
    _Kp = 1.0f; _Ki = 0.0f; _Kd = 0.0f;   // Se sobrescriben en setup() con setPID()
    _setpointAngle = 0.0f;
    _refFiltered = 0.0f;
    _refFiltered1 = 0.0f;
    _tauPrefilter = 0.0f;
    _prefilterOrden = 1;
    _prefilterAuto = true;
    _maxSpeedPWM = 0.0f;
    _integral = 0.0f;
    _signoSaturacion = 0;
    _tauCmd = NAN;
    _filteredGz = 0.0f;
    _gzHist[0] = _gzHist[1] = 0.0f;
    _permitirReversa = false;             // Se sobrescribe en setup() con setReversa()
    _tipoControl = CTRL_TIPO_PID;
    _hinf = nullptr;
    _tauLin = 0.0f;
    _lqrK1 = 0.0f; _lqrK2 = 0.0f;         // Se sobrescriben en setup() con setLQR()
    _state = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    resetHinfState();
    setSamplingTime(0.004f);              // Se sobrescribe en setup() con el Ts del LoopTimer
    _seqCount = 0; _seqIndex = 0; _seqTimeMs = 0; _lastSeqTimeMs = 0;

    // Parametros fisicos
    _plantVoltage = 5.3f;
    _J = 4.4823e-04f;
    // mgl de la compensacion de gravedad, recalibrado en lazo cerrado (actualizar_torque2voltage.py lee _mgl)
    _mgl = 0.0099f;
    initStateSpace(_J, PLANTA_B_OVER_J * _J, _mgl);

    // Modelo del motor (tension -> torque), identificado con el punto medio subida/bajada (Tc aparte) de T5,10000,60
    // (telemetria/experimentos/rampa_ascdesc_01_2026-12-12_17-33-44.csv). RMSE = 0.15 mN m.
    // Generado por python/analisis/contrastar_modelo_rampa.py
    _kTorque = 0.003663f;
    _vDeadZone = 0.4562f;                                      // 8.6 % PWM
    _torqueSat = _kTorque * (_plantVoltage - _vDeadZone);      // 0.01774 N m (extrapolado)

    // MRAC: se inicializa despues de _ssModel (los parametros nominales usan J, b y mgl)
    _mracXm = 0.0f;
    _mracXmDot = 0.0f;
    setMRACGains(MRAC_GAMMA_X_DEFAULT, MRAC_GAMMA_R_DEFAULT, MRAC_GAMMA_TH_DEFAULT);
    setMRACSigma(MRAC_SIGMA_DEFAULT);
    setMRACModel(MRAC_WM_DEFAULT, MRAC_ZM_DEFAULT);
}

void plantController::initStateSpace(float J, float b, float mgl) {
    _ssModel.J = J;
    _ssModel.b = b;
    _ssModel.bOverJ = (J > 0.0f) ? (b / J) : 0.0f;
    _ssModel.mgl = mgl;

    _ssModel.A[0][0] = 0.0f;  _ssModel.A[0][1] = 1.0f;
    _ssModel.A[1][0] = 0.0f;  _ssModel.A[1][1] = -_ssModel.bOverJ;

    _ssModel.B[0] = 0.0f;
    _ssModel.B[1] = (J > 0.0f) ? (1.0f / J) : 0.0f;

    _ssModel.C[0][0] = 1.0f;  _ssModel.C[0][1] = 0.0f;
    _ssModel.C[1][0] = 0.0f;  _ssModel.C[1][1] = 1.0f;

    _ssModel.D[0] = 0.0f;
    _ssModel.D[1] = 0.0f;
}

void plantController::setSamplingTime(float Ts_seconds) {
    if (Ts_seconds <= 0.0f) return;
    _Ts = Ts_seconds;
    _alphaGyro = _Ts / (TAU_GYRO_S + _Ts);
}

void plantController::setPID(float Kp, float Ki, float Kd) {
    _Kp = Kp; _Ki = Ki; _Kd = Kd;
    updatePrefilterAuto();
}

void plantController::setLQR(float K1, float K2) {
    _lqrK1 = K1; _lqrK2 = K2;
}

void plantController::setMRACModel(float wm, float zm) {
    if (wm <= 0.0f || zm <= 0.0f) return;
    _mracWm = wm;
    _mracZm = zm;

    // P = lyap(Am', Q), Q = diag(Q1, Q2), solucion cerrada para Am = [0 1; -a -c]:
    //   p12 = Q1/(2a),  p22 = (Q2 + 2*p12)/(2c)     ->  PB = P*[0; 1] = [p12; p22]
    const float a = wm * wm;
    const float c = 2.0f * zm * wm;
    _mracPB1 = MRAC_Q1 / (2.0f * a);
    _mracPB2 = (MRAC_Q2 + 2.0f * _mracPB1) / (2.0f * c);

    resetMRACGains();
}

void plantController::setMRACGains(float gammaX, float gammaR, float gammaTh) {
    _mracGammaX  = fmaxf(0.0f, gammaX);
    _mracGammaR  = fmaxf(0.0f, gammaR);
    _mracGammaTh = fmaxf(0.0f, gammaTh);
}

void plantController::setMRACSigma(float sigma) {
    _mracSigma = fmaxf(0.0f, sigma);
}

// Valores nominales: los del modelo de referencia sin friccion y sin error de gravedad
// (tambien son el punto al que tira la fuga de la modificacion sigma)
// (mismo punto de partida que la simulacion: Kx0 = [-wm^2; -2*zm*wm], Kr0 = wm^2, Th0 = 0)
void plantController::resetMRACGains() {
    _mracKx1 = -_mracWm * _mracWm;
    _mracKx2 = -2.0f * _mracZm * _mracWm;
    _mracKr  =  _mracWm * _mracWm;
    _mracTh  =  0.0f;
}

void plantController::clampMRACParams() {
    const float limPos = MRAC_FACTOR_COTA * _mracWm * _mracWm;
    const float limVel = MRAC_FACTOR_COTA * (2.0f * _mracZm * _mracWm + _ssModel.bOverJ);
    const float limTh  = _ssModel.mgl / _ssModel.J;
    _mracKx1 = clampf(_mracKx1, -limPos, limPos);
    _mracKx2 = clampf(_mracKx2, -limVel, limVel);
    _mracKr  = clampf(_mracKr,  -limPos, limPos);
    _mracTh  = clampf(_mracTh,  -limTh,  limTh);
}

void plantController::setPrefilter(float tau) {
    if (tau < 0.0f) {
        _prefilterAuto = true;
        updatePrefilterAuto();
    } else {
        _prefilterAuto = false;
        _tauPrefilter = tau;
    }
}

void plantController::updatePrefilterAuto() {
    if (!_prefilterAuto) return;
    if (esTipoMRAC(_tipoControl)) {
        // El modelo de referencia de 2o orden ya suaviza los escalones de referencia
        _tauPrefilter = 0.0f;
    } else if (_tipoControl == CTRL_TIPO_LQR) {
        _tauPrefilter = LQR_TAU_PREFILTRO;
    } else if (_hinf != nullptr) {
        // H-inf de 1 grado de libertad: el prefiltro quita el sobrepico que da el pico de T
        _tauPrefilter = _hinf->tauPrefiltro;
    } else {
        _tauPrefilter = (_Ki > 0.0001f) ? (_Kp / _Ki) : 0.0f;
    }
}

float plantController::anguloContinuo(float angulo360) {
    return (angulo360 >= ANGULO_CONTINUO_MIN + 360.0f) ? angulo360 - 360.0f : angulo360;
}

void plantController::resetHinfState() {
    _hinfXs = 0.0f;
    for (int i = 0; i < HINF_MAX_FAST; i++) _hinfXf[i] = 0.0f;
}

void plantController::resetMRACState() {
    _mracXm    = _state.theta;
    _mracXmDot = _state.thetaDot;
    resetMRACGains();
}

void plantController::resetState() {
    _integral = 0.0f;
    resetHinfState();
    _tauLin = 0.0f;
    _signoSaturacion = 0;
    _tauCmd = NAN;

    _filteredGz = -_planta->gz;   // Arranca el filtro en la medida actual (sin transitorio)
    _gzHist[0] = _gzHist[1] = _filteredGz;

    const float angulo = anguloContinuo(_planta->angulo_as5600);
    _refFiltered = angulo;        // El prefiltro parte del angulo actual
    _refFiltered1 = _refFiltered;

    _state.thetaDeg = angulo;
    _state.theta    = angulo * (PI / 180.0f);
    _state.thetaDot = _filteredGz;
    _state.ref      = _refFiltered * (PI / 180.0f);
    _state.error    = 0.0f;

    resetMRACState();
}

void plantController::setTarget(float targetAngle, float maxSpeedPWM, ControlMode mode) {
    _setpointAngle = clampf(targetAngle, REF_MIN, REF_MAX);
    _maxSpeedPWM = clampf(maxSpeedPWM, 0.0f, 100.0f);
    // Solo se reinicia el estado al arrancar desde reposo. Si ya estaba controlando, el
    // prefiltro y los estados internos continuan: cambio de referencia sin saltos.
    if (_currentMode == CTRL_NONE) resetState();
    _currentMode = mode;
}

void plantController::setSequence(float* angles, int count, uint32_t timePerRefMs, float maxSpeedPWM) {
    if (count <= 0 || timePerRefMs == 0) return; // Secuencia invalida: se ignora
    _seqCount = (count > MAX_SEQ_REFS) ? MAX_SEQ_REFS : count;
    for (int i = 0; i < _seqCount; i++) {
        _seqAngles[i] = angles[i];
    }
    _seqTimeMs = timePerRefMs;
    _seqIndex = 0;
    _lastSeqTimeMs = millis();

    setTarget(_seqAngles[0], maxSpeedPWM, CTRL_SEQUENCE);
}

void plantController::stop() {
    _currentMode = CTRL_NONE;
}

float plantController::maxTorque() {
    return Voltage2Torque(PWM2Voltage(_maxSpeedPWM));
}

bool plantController::setControllerType(int tipo) {
    if (tipo < CTRL_TIPO_PID || tipo > CTRL_TIPO_MRAC_SIGMA) return false;

    const bool esLQR  = (tipo == CTRL_TIPO_LQR);
    const bool esMRAC = esTipoMRAC(tipo);
    const HinfCoeffs* h = (tipo == CTRL_TIPO_PID || esLQR || esMRAC) ? nullptr : &HINF_JUEGOS[tipo - 1];
    if (h != nullptr) {
        // Los coeficientes estan discretizados para un Ts concreto
        if (fabsf(h->tsDiseno - _Ts) > 1e-6f || h->nF < 0 || h->nF > HINF_MAX_FAST) {
            Serial.printf("H-inf '%s' discretizado con Ts=%.4f s, el lazo usa Ts=%.4f s. "
                          "Regenera los coeficientes (python/analisis/hinf_coeficientes.py).\n",
                          h->nombre, h->tsDiseno, _Ts);
            return false;
        }
    }

    if (_currentMode != CTRL_NONE) {
        // Cambio sin salto apoyado en el vector de estado compartido (_state)
        const float e = _state.error;
        const float limTorque = 2.5f * maxTorque();
        if (esMRAC && esTipoMRAC(_tipoControl)) {
            // C6 <-> C7: solo cambia la ley de adaptacion; se conserva lo aprendido y el modelo de
            // referencia (asi se ve en la telemetria como la modificacion sigma frena la deriva)
        } else if (esMRAC) {
            // El modelo de referencia parte de (_state.theta, _state.thetaDot) y ganancias nominales
            resetMRACState();
        } else if (esLQR) {
            // El LQR no tiene estado: el torque salta a K1*e - K2*theta_dot
        } else if (h == nullptr) {
            if (_Ki > 0.0001f) {
                float max_integral = limTorque / (_ssModel.J * _Ki);
                _integral = clampf((_tauLin / _ssModel.J - _Kp * e + _Kd * _state.thetaDot) / _Ki,
                                   -max_integral, max_integral);
            } else {
                _integral = 0.0f;
            }
        } else {
            resetHinfState();
            float lim = limTorque / fabsf(h->cS);
            _hinfXs = clampf((_tauLin - (h->k0 + h->D) * e) / h->cS, -lim, lim);
        }
    } else {
        resetState();
    }

    _tipoControl = tipo;
    _hinf = h;
    // Orden del prefiltro del nuevo controlador. Al pasar de 1er a 2o orden la 1a etapa arranca en la
    // salida actual (_refFiltered): la referencia filtrada sigue sin salto.
    const int ordenNuevo = (h != nullptr && h->ordenPrefiltro == 2) ? 2 : 1;
    if (ordenNuevo != _prefilterOrden) _refFiltered1 = _refFiltered;
    _prefilterOrden = ordenNuevo;
    updatePrefilterAuto();
    return true;
}

void plantController::update() {
    if (_currentMode == CTRL_NONE) return;

    if (_currentMode == CTRL_SEQUENCE) {
        // Se suma _seqTimeMs (en vez de millis()) para no acumular deriva entre pasos.
        if (millis() - _lastSeqTimeMs >= _seqTimeMs) {
            _lastSeqTimeMs += _seqTimeMs;
            if (_seqIndex < _seqCount - 1) {
                _seqIndex++;
                _setpointAngle = clampf(_seqAngles[_seqIndex], REF_MIN, REF_MAX);
            } else {
                // Fin de la secuencia (telemetria vuelve a estado 0). El controlador sigue
                // sosteniendo el ultimo angulo; se detiene con S / E.
                _currentMode = CTRL_PID_POSITION;
            }
        }
    }

    const float angulo = anguloContinuo(_planta->angulo_as5600);

    if (angulo > ANGULO_CORTE_POS || angulo < ANGULO_CORTE_NEG) {
        _planta->applyMotor(0.0, 0, false);
        _currentMode = CTRL_NONE;
        Serial.printf("CORTE DE SEGURIDAD a %.1f deg: control detenido. Manda P para reanudar.\n", angulo);
        return;
    }

    // Prefiltro de referencia (comun a todos los controladores): 1 o 2 etapas de 1er orden iguales
    const float dt = _Ts;
    if (_tauPrefilter > 0.0f) {
        const float a = dt / (_tauPrefilter + dt);
        if (_prefilterOrden == 2) {
            _refFiltered1 += (_setpointAngle - _refFiltered1) * a;
            _refFiltered += (_refFiltered1 - _refFiltered) * a;
        } else {
            _refFiltered += (_setpointAngle - _refFiltered) * a;
            _refFiltered1 = _refFiltered;
        }
    } else {
        _refFiltered = _setpointAngle;
        _refFiltered1 = _setpointAngle;
    }

    // Filtro del gyro (mediana de 3 + EMA): corre siempre para que _state.thetaDot este listo
    const float gz = -_planta->gz;
    const float gzMed = mediana3(gz, _gzHist[0], _gzHist[1]);
    _gzHist[1] = _gzHist[0];
    _gzHist[0] = gz;
    _filteredGz = _alphaGyro * gzMed + (1.0f - _alphaGyro) * _filteredGz;

    // Actualizacion unica del vector de estado compartido por todos los controladores
    _state.thetaDeg = angulo;
    _state.theta    = angulo * (PI / 180.0f);
    _state.thetaDot = _filteredGz;
    _state.ref      = _refFiltered * (PI / 180.0f);
    _state.error    = _state.ref - _state.theta;

    if (esTipoMRAC(_tipoControl)) {
        MRACController();
    } else if (_tipoControl == CTRL_TIPO_LQR) {
        LQRcontroller();
    } else if (_hinf != nullptr) {
        HinfController();
    } else {
        PIDcontroller();
    }
}

// =========================================================
// FUNCIONES PREVIAS AL PWM PARA RELACIONAR MAGNITUDES
// =========================================================
float plantController::PWM2Voltage(float duty_PWM) {
    return (duty_PWM / 100.0f) * _plantVoltage;
}

float plantController::Voltage2PWM(float voltage) {
    return (voltage / _plantVoltage) * 100.0f;
}

// Modelo directo: tau = k (|V| - V_DZ), saturado en _torqueSat (V = _plantVoltage)
float plantController::Voltage2Torque(float voltage) {
    float v_abs = fabs(voltage);
    if (v_abs > _plantVoltage) v_abs = _plantVoltage;
    float torque = (v_abs > _vDeadZone) ? _kTorque * (v_abs - _vDeadZone) : 0.0f;
    return (voltage < 0.0f) ? -torque : torque;
}

// Torque que entrega el motor con el PWM aplicado (ya saturado), segun el modelo.
// Signo: direccion -1 empuja hacia angulos positivos (igual que en applyTorque).
float plantController::getTorqueAplicado() {
    int dir = _planta->currentDirection;
    if (dir == 0) return 0.0f;
    float tau = Voltage2Torque(PWM2Voltage(_planta->currentDuty));
    return (dir == -1) ? tau : -tau;
}

// Inversa: V = V_DZ + tau / k (compensa la zona muerta). Para |tau| < TAU_TRANSICION_DZ la
// tension crece linealmente desde 0 para que no haya un salto de +-V_DZ al cruzar por cero.
float plantController::Torque2Voltage(float torque) {
    float t_abs = fabs(torque);
    float voltage;
    if (t_abs >= TAU_TRANSICION_DZ) {
        voltage = _vDeadZone + t_abs / _kTorque;
    } else {
        voltage = t_abs * (_vDeadZone + TAU_TRANSICION_DZ / _kTorque) / TAU_TRANSICION_DZ;
    }
    return (torque < 0.0f) ? -voltage : voltage;
}

// =========================================================
// PID + COMPENSACION DE GRAVEDAD
// =========================================================
void plantController::PIDcontroller() {
    const float dt = _Ts;
    const float e  = _state.error;

    if (_Ki > 0.0001f) {
        if (_signoSaturacion * e <= 0.0f) _integral += e * dt;

        float max_integral = (maxTorque() * 2.5f) / (_ssModel.J * _Ki);
        _integral = clampf(_integral, -max_integral, max_integral);
    } else {
        _integral = 0.0f;
    }

    float term_PID = _ssModel.J * ((_Kp * e) + (_Ki * _integral) - (_Kd * _state.thetaDot));
    float comp_gravedad = _ssModel.mgl * sinf(_state.theta);
    _tauLin = term_PID;
    applyTorque(term_PID + comp_gravedad);
}

// =========================================================
// H-INFINITO + COMPENSACION DE GRAVEDAD + RESORTE VIRTUAL
// =========================================================
void plantController::HinfController() {
    const HinfCoeffs& h = *_hinf;
    const float e = _state.error;

    // Salida (usa los estados del ciclo anterior: forma ZOH y[k] = C x[k] + D e[k])
    float uK = h.D * e + h.cS * _hinfXs;
    for (int i = 0; i < h.nF; i++) uK += h.CF[i] * _hinfXf[i];

    _tauLin = h.k0 * e + uK;
    applyTorque(_tauLin + _ssModel.mgl * sinf(_state.theta));

    // Modo lento con anti-windup condicional
    const float signoModo = (h.cS >= 0.0f) ? 1.0f : -1.0f;
    if (_signoSaturacion * e * signoModo <= 0.0f) _hinfXs = h.aS * _hinfXs + h.bS * e;
    const float limXs = (maxTorque() * 2.5f) / fabsf(h.cS);
    _hinfXs = clampf(_hinfXs, -limXs, limXs);

    // Parte rapida
    float xn[HINF_MAX_FAST];
    for (int i = 0; i < h.nF; i++) {
        float acc = h.BF[i] * e;
        for (int k = 0; k < h.nF; k++) acc += h.AF[i][k] * _hinfXf[k];
        xn[i] = acc;
    }
    for (int i = 0; i < h.nF; i++) _hinfXf[i] = xn[i];
}

// =========================================================
// LQR + COMPENSACION DE GRAVEDAD
// =========================================================
void plantController::LQRcontroller() {
    _tauLin = _lqrK1 * _state.error - _lqrK2 * _state.thetaDot;
    applyTorque(_tauLin + _ssModel.mgl * sinf(_state.theta));
}

// =========================================================
// MRAC + COMPENSACION DE GRAVEDAD
// =========================================================
// Igual que mrac_sim.m (MATLAB Drive, Aeropendulum/MRAC), con x = [theta; theta_dot]:
//   v   = kx1*theta + kx2*theta_dot + kr*r + th*sin(theta)
//   tau = J*v + mgl*sin(theta)
//   s   = PB1*(theta - xm) + PB2*(theta_dot - xm_dot)
//   si el torque no satura:  kx -= dt*gammaX*x*s,  kr -= dt*gammaR*r*s,  th -= dt*gammaTh*sin(theta)*s
//   C7 (modificacion sigma) suma a cada senal*s la fuga sigma*(p - p0), p0 = valores nominales
//   xm  <- xm + dt*(Am*xm + Bm*r)
void plantController::MRACController() {
    const float dt  = _Ts;
    const float th  = _state.theta;
    const float w   = _state.thetaDot;
    const float r   = _state.ref;
    const float phi = sinf(th);

    // 1. Ley de control con los parametros actuales (applyTorque actualiza _signoSaturacion)
    const float v = _mracKx1 * th + _mracKx2 * w + _mracKr * r + _mracTh * phi;
    _tauLin = _ssModel.J * v;
    applyTorque(_tauLin + _ssModel.mgl * phi);

    // 2. Error respecto al modelo de referencia, pesado con P: s = (x - xm)' * P * [0; 1]
    const float s = _mracPB1 * (th - _mracXm) + _mracPB2 * (w - _mracXmDot);

    // 3. Adaptacion, congelada mientras el torque satura (anti-windup).
    //    C7: fuga sigma hacia los valores nominales (los de resetMRACGains)
    if (_signoSaturacion == 0) {
        const float sg  = (_tipoControl == CTRL_TIPO_MRAC_SIGMA) ? _mracSigma : 0.0f;
        const float wm2 = _mracWm * _mracWm;
        _mracKx1 -= dt * _mracGammaX  * (th  * s + sg * (_mracKx1 + wm2));
        _mracKx2 -= dt * _mracGammaX  * (w   * s + sg * (_mracKx2 + 2.0f * _mracZm * _mracWm));
        _mracKr  -= dt * _mracGammaR  * (r   * s + sg * (_mracKr  - wm2));
        _mracTh  -= dt * _mracGammaTh * (phi * s + sg * _mracTh);
        clampMRACParams();
    }

    // 4. Modelo de referencia (Euler explicito, como en la simulacion)
    const float xmDDot = _mracWm * _mracWm * (r - _mracXm) - 2.0f * _mracZm * _mracWm * _mracXmDot;
    _mracXm    += dt * _mracXmDot;
    _mracXmDot += dt * xmDDot;
}

// Torque pedido -> PWM (modelo del motor), saturacion y direccion. Comun a todos los controladores.
void plantController::applyTorque(float tauTotal) {
    _tauCmd = tauTotal;

    const bool satInferior = !_permitirReversa && tauTotal < 0.0f;
    if (satInferior) tauTotal = 0.0f;

    float duty_calc = Voltage2PWM(Torque2Voltage(tauTotal));
    _signoSaturacion = (duty_calc > _maxSpeedPWM) ? 1
                     : (duty_calc < -_maxSpeedPWM || satInferior) ? -1 : 0;
    duty_calc = clampf(duty_calc, -_maxSpeedPWM, _maxSpeedPWM);

    float duty = fabs(duty_calc);
    int direction = (duty_calc >= 0.0f) ? -1 : 1;

    _planta->applyMotor(duty, direction, false);
}