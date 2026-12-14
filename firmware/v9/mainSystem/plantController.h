#ifndef PLANTCONTROLLER_H
#define PLANTCONTROLLER_H

#include <Arduino.h>
#include "plantStatus.h"

// >>> HINF GENERADO por python/analisis/hinf_coeficientes.py: no editar a mano entre estos marcadores
// ===========================================================================
// COEFICIENTES H-INFINITO (antes en hinfCoeffs.h)
// ===========================================================================
// Controladores H-infinito discretizados por ZOH. Juego i -> comando C<i+1>:
//   skst (Hinf_SKST.m, k0 = 0), skst2 (skst re-sintonizado, k0 = 0), retardo (Hinf_dido.m + motor de 50 ms),
//   rapido (Hinf_SKST_rapido.m, k0 = 0, prefiltro de 2o orden).
//
//   e  = ref - theta                [rad]
//   uK = D*e + cS*xs + CF . xf      [N m]
//   xs <- aS*xs + bS*e              (modo lento, casi integrador: lleva anti-windup)
//   xf <- AF*xf + BF*e              (resto de K, forma modal real)
//   tau = mgl*sin(theta) + k0*e + uK
//   prefiltro de referencia: ordenPrefiltro polos iguales en -1/tauPrefiltro
//
// Los coeficientes solo valen para el Ts con el que se discretizaron (tsDiseno).
// ===========================================================================
#define HINF_MAX_FAST 4

struct HinfCoeffs {
    const char* nombre;
    float tsDiseno;                          // [s]
    float k0;                                // resorte virtual mgl*cos(th0) [N m/rad]
    float D;                                 // ganancia directa [N m/rad]
    float aS, bS, cS;                        // modo lento
    int nF;                                  // orden de la parte rapida (<= HINF_MAX_FAST)
    float AF[HINF_MAX_FAST][HINF_MAX_FAST];
    float BF[HINF_MAX_FAST];
    float CF[HINF_MAX_FAST];
    float tauPrefiltro;                      // prefiltro de referencia en modo auto [s]
    int ordenPrefiltro;                      // 1: 1/(tau s+1)   2: 1/(tau s+1)^2
};

static const HinfCoeffs HINF_JUEGOS[] = {
    {   // Hinf_SKST.m: S/KS/T + perturbacion de entrada, sin resorte virtual
        "skst",
        4.000000000e-03f,   // tsDiseno [s]
        0.000000000e+00f,   // k0 resorte virtual [N m/rad]
        1.456565620e-02f,   // D [N m/rad]
        9.999520012e-01f, 3.999904002e-03f, 2.741076091e-03f,   // aS, bS, cS (modo lento)
        2,   // nF
        {
            {8.008991059e-01f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 9.613764056e-01f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f}
        },
        {-4.430931351e-03f, 1.205646123e-03f, 0.000000000e+00f, 0.000000000e+00f},
        {-7.653063456e-04f, -3.553453776e-01f, 0.000000000e+00f, 0.000000000e+00f},
        0.000000000e+00f,   // tauPrefiltro auto [s]
        1   // ordenPrefiltro (1 o 2 polos iguales)
    },
    {   // skst re-sintonizado (barrido_hinf_skst.py): wb1=3.5, Wd x2, W3 tauU=0.3 r_inf=1.2
        "skst2",
        4.000000000e-03f,   // tsDiseno [s]
        0.000000000e+00f,   // k0 resorte virtual [N m/rad]
        3.370525600e-02f,   // D [N m/rad]
        9.998600098e-01f, 3.999720013e-03f, 7.447247414e-03f,   // aS, bS, cS (modo lento)
        2,   // nF
        {
            {9.507413965e-01f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 9.803037698e-01f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f}
        },
        {-8.207924557e-03f, 5.778123506e-03f, 0.000000000e+00f, 0.000000000e+00f},
        {1.748435636e-01f, 6.588771652e-03f, 0.000000000e+00f, 0.000000000e+00f},
        5.000000000e-01f,   // tauPrefiltro auto [s]
        1   // ordenPrefiltro (1 o 2 polos iguales)
    },
    {   // como dido + retardo de 50 ms del motor en la planta, w_b=2, w_bT=15
        "retardo",
        4.000000000e-03f,   // tsDiseno [s]
        6.885875125e-03f,   // k0 resorte virtual [N m/rad]
        5.940056161e-02f,   // D [N m/rad]
        9.999920000e-01f, 3.999984000e-03f, 2.029302244e-02f,   // aS, bS, cS (modo lento)
        2,   // nF
        {
            {9.272147325e-01f, 4.540406240e-02f, 0.000000000e+00f, 0.000000000e+00f},
            {-4.540406240e-02f, 9.272147325e-01f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f}
        },
        {6.523296699e-03f, 4.069287381e-03f, 0.000000000e+00f, 0.000000000e+00f},
        {-6.052833960e-01f, 9.904781785e-02f, 0.000000000e+00f, 0.000000000e+00f},
        5.000000000e-01f,   // tauPrefiltro auto [s]
        1   // ordenPrefiltro (1 o 2 polos iguales)
    },
    {   // Hinf_SKST_rapido.m: skst con wb1=2.5, W2 x0.6, A1=1e-4 + prefiltro 2o orden
        "rapido",
        4.000000000e-03f,   // tsDiseno [s]
        0.000000000e+00f,   // k0 resorte virtual [N m/rad]
        4.050275108e-03f,   // D [N m/rad]
        9.999990000e-01f, 3.999998000e-03f, 4.767280077e-03f,   // aS, bS, cS (modo lento)
        3,   // nF
        {
            {2.231301767e-01f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 9.218159040e-01f, 3.275556743e-02f, 0.000000000e+00f},
            {0.000000000e+00f, -3.275556743e-02f, 9.218159040e-01f, 0.000000000e+00f},
            {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f}
        },
        {2.399205471e-03f, -1.249932727e-02f, -9.376445571e-05f, 0.000000000e+00f},
        {4.555655073e-08f, -2.486124791e-01f, -5.799440251e-01f, 0.000000000e+00f},
        5.000000000e-01f,   // tauPrefiltro auto [s]
        2   // ordenPrefiltro (1 o 2 polos iguales)
    }
};

static const int HINF_NUM_JUEGOS = sizeof(HINF_JUEGOS) / sizeof(HINF_JUEGOS[0]);
// <<< HINF GENERADO

// ===========================================================================
// VARIABLES DE ESTADO COMPARTIDAS POR TODOS LOS CONTROLADORES
// ===========================================================================
// Vector de estado de la planta actualizado una vez por tick en update():
//   x = [theta; thetaDot] = [x1; x2]
struct PlantState {
    float thetaDeg;   // Angulo continuo [deg] (-90..270)
    float theta;      // Estado x1: posicion angular [rad]
    float thetaDot;   // Estado x2: velocidad angular filtrada [rad/s]
    float ref;        // Referencia filtrada [rad]
    float error;      // Error de seguimiento: ref - theta [rad]
};

// Modelo nominal linealizado en espacio de estados (con gravedad compensada):
//   x' = A*x + B*u,   y = C*x + D*u,   u = tau_lin = tau - mgl*sin(theta)
struct PlantStateSpace {
    float J;          // Inercia [kg m^2]
    float b;          // Friccion viscosa [N m s/rad]
    float bOverJ;     // b/J [1/s]
    float mgl;        // Par gravitacional maximo [N m]
    float A[2][2];    // [[0, 1], [0, -b/J]]
    float B[2];       // [0, 1/J]
    float C[2][2];    // [[1, 0], [0, 1]]
    float D[2];       // [0, 0]
};

// Lista de modos para el metodo setTarget
enum ControlMode { CTRL_NONE, CTRL_PID_POSITION, CTRL_SEQUENCE };

// Codigo de 'estado' que se transmite por telemetria mientras corre una secuencia (comando F)
// (0 = ninguno, 1 = escalon, 2 = rampa, 3 = rampa descendente, 4 = rampa triangular
//  -> definidos por MotorProfile en plantStatus.h; la secuencia usa el siguiente codigo libre)
const uint8_t ESTADO_SECUENCIA = 5;

const int MAX_SEQ_REFS = 20;

// Tipo de controlador (comando C):
//   0                  = PID
//   1..HINF_NUM_JUEGOS = H-inf con HINF_JUEGOS[tipo-1]
//   CTRL_TIPO_LQR      = LQR (C5 con los 4 juegos H-inf actuales)
//   CTRL_TIPO_MRAC     = MRAC con compensacion de gravedad (C6 con los 4 juegos H-inf actuales)
//   CTRL_TIPO_MRAC_SIGMA = el mismo MRAC con modificacion sigma (C7): frena la deriva de los parametros
const int CTRL_TIPO_PID  = 0;
const int CTRL_TIPO_LQR  = HINF_NUM_JUEGOS + 1;
const int CTRL_TIPO_MRAC = HINF_NUM_JUEGOS + 2;
const int CTRL_TIPO_MRAC_SIGMA = HINF_NUM_JUEGOS + 3;

inline bool esTipoMRAC(int tipo) { return tipo == CTRL_TIPO_MRAC || tipo == CTRL_TIPO_MRAC_SIGMA; }

class plantController {
protected:
    // Estado en tiempo real y modelo nominal en variables de estado (compartidos por todos los controladores)
    PlantState _state;
    PlantStateSpace _ssModel;

private:
    plantStatus* _planta;

    // Ganancias del PID (unico set). Se multiplican por _J -> salida en torque.
    float _Kp, _Ki, _Kd;

    float _Ts;                   // Periodo fijo del lazo [s]
    float _alphaGyro;            // Coeficiente del filtro del gyro (derivado de _Ts)

    float _setpointAngle;        // Referencia objetivo [°] (la que se pide con P / F)
    float _refFiltered;          // Referencia tras el prefiltro [°] (la que ve el controlador)
    float _refFiltered1;         // Salida de la 1a etapa del prefiltro de 2o orden [°]
    float _tauPrefilter;         // Constante de tiempo del prefiltro [s] (0 = sin prefiltro)
    int _prefilterOrden;         // 1: 1/(tau s+1)  2: 1/(tau s+1)^2 (lo fija el controlador activo)
    bool _prefilterAuto;         // true: automatico segun el controlador activo
    float _maxSpeedPWM, _integral;
    float _tauCmd;               // Torque pedido por la ley de control antes de saturar [N m]
    int _signoSaturacion;        // +1 / -1 si la salida quedo saturada en el ciclo anterior, 0 si no
    float _filteredGz;           // Filtro pasa-bajos del gyro para x2 (thetaDot)
    float _gzHist[2];            // 2 muestras anteriores del gyro (mediana de 3: quita picos sueltos)
    bool _permitirReversa;       // false: torque minimo 0 (helice en un solo sentido, como el modelo)
    ControlMode _currentMode;

    // Seleccion de controlador (comando C)
    int _tipoControl;            // CTRL_TIPO_PID, 1..HINF_NUM_JUEGOS, CTRL_TIPO_LQR, CTRL_TIPO_MRAC o CTRL_TIPO_MRAC_SIGMA
    const HinfCoeffs* _hinf;     // juego H-inf activo (nullptr si no es H-inf)
    float _hinfXs;               // estado del modo lento (casi integrador) del H-inf
    float _hinfXf[HINF_MAX_FAST];// estados de la parte rapida del H-inf
    float _tauLin;               // torque de la ley de control sin la gravedad [N m] (cambio sin salto)

    // LQR (lqr_aero.m): tau = mgl*sin(theta) + K1*e - K2*theta_dot   [N m]
    float _lqrK1;                // [N m / rad]
    float _lqrK2;                // [N m s / rad]

    // MRAC con compensacion de gravedad (diseno en MATLAB Drive, Aeropendulum/MRAC: mrac_params.m)
    //   Modelo de referencia: xm' = Am*xm + Bm*r,   Am = [0 1; -wm^2 -2*zm*wm],  Bm = [0; wm^2]
    //   Ley de control:       tau = J*v + mgl*sin(theta)
    //                         v   = kx1*theta + kx2*theta_dot + kr*r + th*sin(theta)   [rad/s^2]
    //   Adaptacion (s = PB'*(x - xm); se congela mientras el torque satura):
    //     kx' = -gammaX * x * s,   kr' = -gammaR * r * s,   th' = -gammaTh * sin(theta) * s
    //   th solo aprende lo que mgl*sin(theta) no cancela (p. ej. error de ganancia del motor).
    //   Con modificacion sigma (C7) cada ley tiene ademas una fuga hacia su valor nominal p0:
    //     p' = -gamma * (senal * s + sigma * (p - p0))
    //   Sin ella, el ruido del gyro hace derivar kx2 (E[w*s] = PB2*var_gyro != 0) aunque el
    //   pendulo este quieto: mrac_deriva_sigma.m y python/analisis/graficar_mrac.py.
    float _mracWm;                           // Frecuencia natural del modelo [rad/s]
    float _mracZm;                           // Amortiguamiento del modelo [-]
    float _mracPB1, _mracPB2;                // P*[0; 1] con P = lyap(Am', diag(MRAC_Q1, MRAC_Q2))
    float _mracXm, _mracXmDot;               // Estados del modelo de referencia [rad, rad/s]
    float _mracKx1, _mracKx2, _mracKr, _mracTh;     // Parametros adaptativos [1/s^2, 1/s, 1/s^2, 1/s^2]
    float _mracGammaX, _mracGammaR, _mracGammaTh;   // Hiperparametros: tasas de adaptacion
    float _mracSigma;                        // Modificacion sigma (solo con CTRL_TIPO_MRAC_SIGMA) [-]
    void clampMRACParams();                  // cotas de seguridad (proyeccion simple)
    // Variables para el generador de secuencias (comando F)
    float _seqAngles[MAX_SEQ_REFS];
    int _seqCount;
    int _seqIndex;
    uint32_t _seqTimeMs;
    uint32_t _lastSeqTimeMs;

    // Parametros fisicos usados por el controlador (se mantienen para compatibilidad con scripts de calibracion)
    float _plantVoltage;         // Tension de alimentacion del puente H [V]
    float _J;                    // Inercia [kg m^2]
    float _mgl;                  // Par gravitacional maximo [N m]
    // Otros medidos (referencia): m1 = m2 = 0.012 kg, l1 = 0.159 m, l2 = 0.068 m

    // Modelo motor: tau = _kTorque * (|V| - _vDeadZone)   (python/analisis/curva_torque_rampa.py)
    float _kTorque;              // [N m / V]
    float _vDeadZone;            // [V] tension por debajo de la cual el motor no da torque
    float _torqueSat;            // [N m] torque a 100 % PWM (= _kTorque * (_plantVoltage - _vDeadZone))

    void initStateSpace(float J, float b, float mgl);
    void resetState();           // reinicia el estado de PID, H-inf, MRAC y _state (arranque desde reposo)
    void resetHinfState();
    void resetMRACState();
    void updatePrefilterAuto();
    static float anguloContinuo(float angulo360);   // 0..360 -> -90..270
    void PIDcontroller();
    void HinfController();
    void LQRcontroller();
    void MRACController();
    void applyTorque(float tauTotal);   // torque -> PWM, saturacion y _signoSaturacion
    float maxTorque();                  // torque disponible con _maxSpeedPWM [N m]

    // Funciones matematicas auxiliares
    float PWM2Voltage(float duty_PWM);
    float Voltage2PWM(float voltage);
    float Voltage2Torque(float voltage);
    float Torque2Voltage(float torque);

public:
    plantController(plantStatus* plantaPtr);

    // Acceso de solo lectura al estado actual y al modelo nominal en variables de estado
    const PlantState& getState() const { return _state; }
    const PlantStateSpace& getStateSpace() const { return _ssModel; }

    // Periodo fijo con el que se llama update() (lo fija el LoopTimer del .ino)
    void setSamplingTime(float Ts_seconds);
    float getSamplingTime() const { return _Ts; }

    // Ganancias del PID (comando K<kp>,<ki>,<kd>)
    void setPID(float Kp, float Ki, float Kd);
    float getKp() const { return _Kp; }
    float getKi() const { return _Ki; }
    float getKd() const { return _Kd; }
    float getTorqueSat() const { return _torqueSat; }

    // Reversa del motor: false -> el torque pedido se limita a >= 0 (saturacion inferior con anti-windup)
    void setReversa(bool permitir) { _permitirReversa = permitir; }
    bool getReversa() const { return _permitirReversa; }

    // Ganancias del LQR (comando L<k1>,<k2>), en N m/rad y N m s/rad (K de lqr_aero.m)
    void setLQR(float K1, float K2);
    float getLqrK1() const { return _lqrK1; }
    float getLqrK2() const { return _lqrK2; }

    // MRAC con compensacion de gravedad (comandos M, N, X, Y)
    void setMRACModel(float wm, float zm);                          // M<wm>,<zm>: tambien reinicia los parametros
    void setMRACGains(float gammaX, float gammaR, float gammaTh);   // N<gx>,<gr>,<gth>
    void setMRACSigma(float sigma);                                 // Y<sigma>: la usa C7 (MRAC sigma)
    void resetMRACGains();                                          // X: parametros a los valores nominales

    float getMracWm() const { return _mracWm; }
    float getMracZm() const { return _mracZm; }
    float getMracKx1() const { return _mracKx1; }
    float getMracKx2() const { return _mracKx2; }
    float getMracKr() const { return _mracKr; }
    float getMracTh() const { return _mracTh; }
    float getMracGammaX() const { return _mracGammaX; }
    float getMracGammaR() const { return _mracGammaR; }
    float getMracGammaTh() const { return _mracGammaTh; }
    float getMracSigma() const { return _mracSigma; }
    bool isMracActivo() const { return esTipoMRAC(_tipoControl); }
    float getMracGravedad() const { return _ssModel.mgl + _ssModel.J * _mracTh; }   // mgl estimado [N m]
    float getMracXmDeg() const { return _mracXm * (180.0f / PI); }

    // Seleccion de controlador (comando C<n>):
    //   0 = PID, 1..HINF_NUM_JUEGOS = H-inf, CTRL_TIPO_LQR = LQR, CTRL_TIPO_MRAC = MRAC,
    //   CTRL_TIPO_MRAC_SIGMA = MRAC con modificacion sigma.
    // Devuelve false si el tipo no existe o el juego H-inf se discretizo con otro Ts.
    bool setControllerType(int tipo);
    int getControllerType() const { return _tipoControl; }
    const HinfCoeffs* getHinf() const { return _hinf; }

    // Telemetria de torque [N m]
    float getTorqueCmd() const { return (_currentMode == CTRL_NONE) ? NAN : _tauCmd; }  // antes de saturar
    float getTorqueAplicado();   // segun el modelo del motor con el PWM realmente aplicado (saturado)

    // Prefiltro de referencia (comando W): tau < 0 -> automatico, 0 -> apagado, > 0 -> manual [s]
    // Automatico: Kp/Ki con PID, HinfCoeffs::tauPrefiltro con H-inf, LQR_TAU_PREFILTRO con LQR, 0 con MRAC
    void setPrefilter(float tau);
    float getPrefilterTau() const { return _tauPrefilter; }
    int getPrefilterOrden() const { return _prefilterOrden; }
    bool isPrefilterAuto() const { return _prefilterAuto; }

    // Configurador general de objetivos
    void setTarget(float targetAngle, float maxSpeedPWM, ControlMode mode = CTRL_PID_POSITION);

    // Configurador de secuencias de referencia (Comando F)
    void setSequence(float* angles, int count, uint32_t timePerRefMs, float maxSpeedPWM);

    void stop();

    // Referencia activa (NAN si el controlador no esta activo)
    float getSetpoint() const { return (_currentMode == CTRL_NONE) ? NAN : _setpointAngle; }

    // true mientras la secuencia de referencias (comando F) esta en curso
    bool isSequenceActive() const { return _currentMode == CTRL_SEQUENCE; }

    // Despachador maestro: llamar exactamente una vez por periodo Ts
    void update();
};

#endif