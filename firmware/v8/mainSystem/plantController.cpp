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

// Parametros por defecto y cotas de proyeccion del MRAC directo
const float MRAC_WN_DEFAULT   = 4.0f;      // [rad/s]
const float MRAC_ZETA_DEFAULT = 1.0f;      // Criticamente amortiguado
const float MRAC_KX1_MAX      = 0.15f;     // [N m / rad]
const float MRAC_KX2_MAX      = 0.03f;     // [N m s / rad]
const float MRAC_KR_MAX       = 0.15f;     // [N m / rad]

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

    // Modelo del motor (tension -> torque), generado por python/analisis/actualizar_torque2voltage.py
    _kTorque = 0.004789f;
    _vDeadZone = 0.7107f;                                      // 13.4 % PWM
    _torqueSat = _kTorque * (_plantVoltage - _vDeadZone);      // 0.02198 N m (extrapolado)

    // MRAC directo: se inicializa despues de _ssModel para calcular las ganancias nominales
    _mracXm = 0.0f;
    _mracXmDot = 0.0f;
    _mracGammaX1 = 0.03f;
    _mracGammaX2 = 0.01f;
    _mracGammaR  = 0.03f;
    _mracSigma   = 0.05f;
    setMRACModel(MRAC_WN_DEFAULT, MRAC_ZETA_DEFAULT);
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

void plantController::setMRACModel(float wn, float zeta) {
    if (wn <= 0.0f || zeta <= 0.0f) return;
    _mracWn = wn;
    _mracZeta = zeta;
    _mracWn2 = _mracWn * _mracWn;
    _mracTwoZetaWn = 2.0f * _mracZeta * _mracWn;

    // Solucion analitica cerrada de A_m^T P + P A_m = -diag(wn^2, 1)
    _mracP12 = 0.5f;
    _mracP22 = 1.0f / _mracTwoZetaWn;

    // Ganancias nominales a partir del modelo en espacio de estados (_ssModel)
    const float kPos = _ssModel.J * _mracWn2;
    const float kVel = fmaxf(0.0f, _ssModel.J * (_mracTwoZetaWn - _ssModel.bOverJ));
    setMRACNominal(kPos, kVel, kPos);
}

void plantController::setMRACGains(float gammaX1, float gammaX2, float gammaR, float sigma) {
    _mracGammaX1 = fmaxf(0.0f, gammaX1);
    _mracGammaX2 = fmaxf(0.0f, gammaX2);
    _mracGammaR  = fmaxf(0.0f, gammaR);
    _mracSigma   = fmaxf(0.0f, sigma);
}

void plantController::setMRACNominal(float kx1_0, float kx2_0, float kr_0) {
    _mracKx10 = clampf(kx1_0, 0.0f, MRAC_KX1_MAX);
    _mracKx20 = clampf(kx2_0, 0.0f, MRAC_KX2_MAX);
    _mracKr0  = clampf(kr_0,  0.0f, MRAC_KR_MAX);
    resetMRACGains();
}

void plantController::resetMRACGains() {
    _mracKx1 = _mracKx10;
    _mracKx2 = _mracKx20;
    _mracKr  = _mracKr0;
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
    if (_tipoControl == CTRL_TIPO_MRAC) {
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
    if (tipo < CTRL_TIPO_PID || tipo > CTRL_TIPO_MRAC) return false;

    const bool esLQR  = (tipo == CTRL_TIPO_LQR);
    const bool esMRAC = (tipo == CTRL_TIPO_MRAC);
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
        if (esMRAC) {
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

    if (_tipoControl == CTRL_TIPO_MRAC) {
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
// MRAC DIRECTO + COMPENSACION DE GRAVEDAD
// =========================================================
// Modelo de referencia: xm'' + 2*zeta*wn*xm' + wn^2*xm = wn^2*ref
// Ley de control:       tau = mgl*sin(theta) + kr*ref - kx1*theta - kx2*theta_dot
// Adaptacion directa (Lyapunov + sigma-modificacion + anti-windup condicional):
//   s_e  = p12*(theta - xm) + p22*(theta_dot - xm_dot)
//   kr'  = -gammaR  * s_e * ref       - sigma*(kr  - kr0)
//   kx1' = +gammaX1 * s_e * theta     - sigma*(kx1 - kx10)
//   kx2' = +gammaX2 * s_e * theta_dot - sigma*(kx2 - kx20)
void plantController::MRACController() {
    const float dt = _Ts;

    // 1. Ley de control con las ganancias actuales y el estado compartido _state
    _tauLin = _mracKr * _state.ref - _mracKx1 * _state.theta - _mracKx2 * _state.thetaDot;
    applyTorque(_tauLin + _ssModel.mgl * sinf(_state.theta));   // actualiza _signoSaturacion

    // 2. Error respecto al modelo de referencia y proyeccion s_e = e^T P [0; 1]
    const float se = _mracP12 * (_state.theta - _mracXm) + _mracP22 * (_state.thetaDot - _mracXmDot);

    // 3. Actualizacion directa de ganancias (anti-windup condicional + proyeccion)
    if (_signoSaturacion * se >= 0.0f) {
        const float dKx1 = (_mracGammaX1 * se * _state.theta    - _mracSigma * (_mracKx1 - _mracKx10)) * dt;
        const float dKx2 = (_mracGammaX2 * se * _state.thetaDot - _mracSigma * (_mracKx2 - _mracKx20)) * dt;
        const float dKr  = (-_mracGammaR * se * _state.ref      - _mracSigma * (_mracKr  - _mracKr0))  * dt;

        _mracKx1 = clampf(_mracKx1 + dKx1, 0.0f, MRAC_KX1_MAX);
        _mracKx2 = clampf(_mracKx2 + dKx2, 0.0f, MRAC_KX2_MAX);
        _mracKr  = clampf(_mracKr  + dKr,  0.0f, MRAC_KR_MAX);
    }

    // 4. Avance del modelo de referencia (Euler semi-implicito)
    const float xm_ddot = _mracWn2 * (_state.ref - _mracXm) - _mracTwoZetaWn * _mracXmDot;
    _mracXmDot += xm_ddot * dt;
    _mracXm    += _mracXmDot * dt;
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