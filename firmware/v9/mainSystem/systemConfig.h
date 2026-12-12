#ifndef SYSTEMCONFIG_H
#define SYSTEMCONFIG_H

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include "driver/mcpwm.h" // Agregado para MCPWM

class SystemConfig {
private:
    byte* _pinSPI;
    byte* _pinI2C;
    byte _pinSTBY; 
    byte _i2cAddress; 
    
    bool _SDStatus;
    bool _I2CStatus;
    bool _SerialStatus;
    
    unsigned long _bauds;
    unsigned int timeout;

public:
    byte* motorPins; // [0] = PWMA, [1] = AIN1, [2] = AIN2

    Adafruit_MPU6050 mpu;

    SystemConfig(byte* spiPins, byte* i2cPins, byte* mPins, byte stbyPin, byte i2cAddress);
    bool start();

    bool mpuOK() const { return _I2CStatus; }   // false si el MPU6050 no respondio en start()
    byte mpuAddress() const { return _i2cAddress; }

    // Escalas del MPU6050 (se leen una vez en start() segun los rangos que dejo mpu.begin())
    float mpuAccLSB = 9.80665f / 16384.0f;      // [m/s^2 por cuenta]  (+-2 g)
    float mpuGyroLSB = 0.017453293f / 65.5f;    // [rad/s por cuenta]  (+-500 deg/s)
};

#endif