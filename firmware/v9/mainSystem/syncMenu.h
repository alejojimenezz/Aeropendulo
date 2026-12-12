#ifndef SYNCMENU_H
#define SYNCMENU_H

#include <Arduino.h>
#include "plantStatus.h"
#include "plantController.h"
#include "loopTimer.h"

// Paquete binario de telemetria (69 bytes). Debe coincidir con FORMATO_PAQUETE en python/communicate.py
struct __attribute__((packed)) SensorDataPacket {
    uint8_t header[2];   // 0xAA 0xBB
    uint32_t timestamp;  // micros() del tick en que se leyeron los sensores
    float pwm;
    float angulo;
    float ax, ay, az;
    float gx, gy, gz;
    float ref;           // Referencia del controlador en grados (NaN si no hay control activo)
    float tauCmd;        // Torque pedido antes de saturar [N m] (NaN sin control)
    float tauAplicado;   // Torque del modelo del motor con el PWM aplicado [N m]
    float mracKx1;       // Parametros adaptativos del MRAC [1/s^2] (NaN si el controlador no es C6/C7)
    float mracKx2;       // [1/s]
    float mracKr;        // [1/s^2]
    float mracMgl;       // Gravedad estimada mgl + J*th [N m]
    uint8_t estado;      // 0=ninguno, 1=escalon, 2=rampa, 3=rampa_desc, 4=rampa_ascdesc, 5=secuencia (F)
    uint8_t controlador; // Controlador activo (el n de C<n>)
    uint8_t footer;      // 0xCC
};
static_assert(sizeof(SensorDataPacket) == 69, "Paquete de telemetria: actualizar FORMATO_PAQUETE en communicate.py");

class SyncMenu {
private:
    plantStatus* _planta;
    plantController* _controlador;
    LoopTimer* _lazo;

    void executeCommand(String input);
    void stopAll(bool eStop);
    void printGains();
    void printMracParams();
    void printControllers();
    void printLoopInfo();

public:
    SyncMenu(plantStatus* plantaPtr, plantController* ctrlPtr, LoopTimer* lazoPtr);

    void processSerialCommands();
    void transmitData(uint32_t sampleTimeUs);   // Envia un paquete (llamar desde el tick del lazo)
};

#endif