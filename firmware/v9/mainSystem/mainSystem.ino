#include <Arduino.h>
#include "systemConfig.h"
#include "plantStatus.h"
#include "plantController.h"
#include "syncMenu.h"
#include "loopTimer.h"

// ============================================================
// TIEMPOS
// ============================================================
const uint32_t TS_CONTROL_US = 4000;
const uint32_t TELEMETRIA_CADA_N_TICKS = 1;
const uint32_t TS_PERFILES_MS = 10;

// ============================================================
// GANANCIAS DEL PID
// ============================================================
const float KP_INICIAL = 27.0f;
const float KI_INICIAL = 27.0f;
const float KD_INICIAL = 7.5f;

// ============================================================
// GANANCIAS DEL LQR
// ============================================================
const float LQR_K1_INICIAL = 0.02865f;    // [N m / rad]
const float LQR_K2_INICIAL = 0.005017f;   // [N m s / rad]

// ============================================================
// MRAC CON COMPENSACION DE GRAVEDAD
// ============================================================
// tau = J*v + mgl*sin(theta),  v = kx1*theta + kx2*theta_dot + kr*ref + th*sin(theta)
// Diseno y barrido de las gamma: MATLAB Drive, Aeropendulum/MRAC (mrac_params.m, mrac_barrido_gamma.m)
// Modelo de referencia: xm'' + 2*zm*wm*xm' + wm^2*xm = wm^2*ref    (comando M<wm>,<zm>)
// Tasas de adaptacion (hiperparametros gamma)                       (comando N<gx>,<gr>,<gth>)
// Modificacion sigma, solo en C7: p' = -gamma*(senal*s + sigma*(p - p0))   (comando Y<sigma>)
//   (mrac_deriva_sigma.m: sin ella kx2 deriva con el ruido del gyro; 1e-3 casi no cambia el seguimiento)
const float MRAC_WM_INICIAL       = 2.5f;    // [rad/s]
const float MRAC_ZM_INICIAL       = 0.9f;    // [-]
const float MRAC_GAMMA_X_INICIAL  = 10.0f;   // kx1, kx2 (realimentacion de estado)
const float MRAC_GAMMA_R_INICIAL  = 10.0f;   // kr (prealimentacion de la referencia)
const float MRAC_GAMMA_TH_INICIAL = 50.0f;   // th (lo que mgl*sin(theta) no cancela)
const float MRAC_SIGMA_INICIAL    = 1e-3f;   // fuga hacia los valores nominales [-]

// ============================================================
// REVERSA DEL MOTOR
// ============================================================
const bool PERMITIR_REVERSA = false;

// ============================================================
// CONTROLADOR INICIAL
// ============================================================
// 0 = PID
// 1 = H-inf 'skst'
// 2 = H-inf 'skst2' (skst re-sintonizado con barrido_hinf_skst.py; reemplaza a 'dido')
// 3 = H-inf 'retardo'
// 4 = H-inf 'rapido' (Hinf_SKST_rapido.m + prefiltro de 2o orden)
// 5 = LQR  (CTRL_TIPO_LQR)
// 6 = MRAC con compensacion de gravedad (CTRL_TIPO_MRAC)
// 7 = MRAC con compensacion de gravedad y modificacion sigma (CTRL_TIPO_MRAC_SIGMA)
const int CONTROLADOR_INICIAL = 0;

// ============================================================
// PINES
// ============================================================
byte motorPins[] = {25, 26, 27};      // PWMA, AIN1, AIN2 (TB6612)
byte stbyPin = 33;
byte i2cPins[] = {21, 22};            // SDA, SCL
byte spiPins[] = {23, 19, 18, 5};     // MOSI, MISO, SCK, CS
byte mpuI2CAddress = 0x68;

SystemConfig sistema(spiPins, i2cPins, motorPins, stbyPin, mpuI2CAddress);
plantStatus planta(&sistema);
plantController controlador(&planta);
LoopTimer lazo(TS_CONTROL_US);
SyncMenu menu(&planta, &controlador, &lazo);

void setup() {
  sistema.start();
  planta.calibrateSensors();

  planta.setSamplingTime(TS_PERFILES_MS);
  controlador.setSamplingTime(lazo.periodSec());
  controlador.setPID(KP_INICIAL, KI_INICIAL, KD_INICIAL);
  controlador.setLQR(LQR_K1_INICIAL, LQR_K2_INICIAL);
  controlador.setMRACModel(MRAC_WM_INICIAL, MRAC_ZM_INICIAL);
  controlador.setMRACGains(MRAC_GAMMA_X_INICIAL, MRAC_GAMMA_R_INICIAL, MRAC_GAMMA_TH_INICIAL);
  controlador.setMRACSigma(MRAC_SIGMA_INICIAL);
  controlador.setReversa(PERMITIR_REVERSA);
  if (!controlador.setControllerType(CONTROLADOR_INICIAL)) {
    controlador.setControllerType(0);   // Ts distinto al de HINF_JUEGOS: se queda en PID
  }
}

void loop() {
  // Tareas sin requisito de tiempo estricto (cada iteracion)
  menu.processSerialCommands();
  planta.updateProfile();

  // Lazo de control a periodo fijo
  if (lazo.tick()) {
    static uint32_t contadorTelemetria = 0;

    planta.updateSensors();
    controlador.update();
    if (++contadorTelemetria >= TELEMETRIA_CADA_N_TICKS) {
      contadorTelemetria = 0;
      menu.transmitData(lazo.tickTimeUs());
    }

    lazo.endWork();
  }
}