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
// HIPERPARAMETROS DEL MRAC DIRECTO
// ============================================================
// Modelo de referencia: xm'' + 2*zeta*wn*xm' + wn^2*xm = wn^2*ref  (comando M<wn>,<zeta>)
// Adaptacion: tasas gamma y fuga sigma                             (comando N<gx1>,<gx2>,<gr>[,<sigma>])
// Ganancias nominales iniciales k0                                 (comando X<kx1_0>,<kx2_0>,<kr_0>)
const float MRAC_WN_INICIAL       = 4.0f;    // [rad/s]
const float MRAC_ZETA_INICIAL     = 1.0f;    // [-]
const float MRAC_GAMMA_X1_INICIAL = 0.03f;
const float MRAC_GAMMA_X2_INICIAL = 0.01f;
const float MRAC_GAMMA_R_INICIAL  = 0.03f;
const float MRAC_SIGMA_INICIAL    = 0.05f;

// ============================================================
// REVERSA DEL MOTOR
// ============================================================
const bool PERMITIR_REVERSA = false;

// ============================================================
// CONTROLADOR INICIAL
// ============================================================
// 0 = PID
// 1 = H-inf 'skst'
// 2 = H-inf 'dido'
// 3 = H-inf 'retardo'
// 4 = LQR  (CTRL_TIPO_LQR)
// 5 = MRAC (CTRL_TIPO_MRAC)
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
  controlador.setMRACModel(MRAC_WN_INICIAL, MRAC_ZETA_INICIAL);
  controlador.setMRACGains(MRAC_GAMMA_X1_INICIAL, MRAC_GAMMA_X2_INICIAL,
                           MRAC_GAMMA_R_INICIAL, MRAC_SIGMA_INICIAL);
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