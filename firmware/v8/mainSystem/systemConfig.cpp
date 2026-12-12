#include "systemConfig.h"

static const uint16_t I2C_TIMEOUT_MS = 2;

SystemConfig::SystemConfig(byte* spiPins, byte* i2cPins, byte* mPins, byte stbyPin, byte i2cAddress) {
    _pinSPI = spiPins;
    _pinI2C = i2cPins;
    motorPins = mPins;
    _pinSTBY = stbyPin;
    _i2cAddress = i2cAddress;
    
    _bauds = 921600;
    timeout = 5000;
    
    _SDStatus = false;
    _I2CStatus = false;
    _SerialStatus = false;
}

bool SystemConfig::start() {
    Serial.begin(_bauds);
    unsigned long SerialTimer = millis(); 
    while (millis() - SerialTimer < timeout) {
        if (Serial) { _SerialStatus = true; break; }
        yield();
    }

    // --- Configuración H-Bridge y MCPWM ---
    pinMode(motorPins[1], OUTPUT); // AIN1
    pinMode(motorPins[2], OUTPUT); // AIN2
    
    if (_pinSTBY != 255) {
        pinMode(_pinSTBY, OUTPUT);
        digitalWrite(_pinSTBY, HIGH); // Despertar el driver
    }

    digitalWrite(motorPins[1], LOW);
    digitalWrite(motorPins[2], LOW);

    // Inicializar el pin de PWM para MCPWM (Unidad 0, Timer 0, Operador A)
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, motorPins[0]);
    
    // Configurar los parámetros del MCPWM
    mcpwm_config_t pwm_config;
    pwm_config.frequency = 20000;    // 20kHz
    pwm_config.cmpr_a = 0.0;         // Duty cycle inicial 0%
    pwm_config.cmpr_b = 0.0;
    pwm_config.counter_mode = MCPWM_UP_COUNTER;
    pwm_config.duty_mode = MCPWM_DUTY_MODE_0;
    
    mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &pwm_config);

    // --- Inicialización I2C y Sensores ---
    Wire.begin(_pinI2C[0], _pinI2C[1]);
    Wire.setClock(400000); 
    // Timeout de I2C: por defecto el ESP32 espera 50 ms. Con el motor en marcha el ruido traba el bus
    // y cada falla congelaba el lazo 12-13 ticks (huecos de ~50 ms en la telemetria, sin control).
    // Una lectura normal tarda ~0.4 ms a 400 kHz: con 2 ms una falla cuesta como mucho ~1 tick.
    Wire.setTimeOut(I2C_TIMEOUT_MS);
    Wire.beginTransmission(0x36);
    if (Wire.endTransmission() == 0) {
        if (_SerialStatus) Serial.println("AS5600 Encontrado.");
    } else {
        if (_SerialStatus) Serial.println("Error: AS5600 NO encontrado.");
    }

    if (!mpu.begin(_i2cAddress)) {
        if (_SerialStatus) Serial.println("Fallo al encontrar MPU6050");
        _I2CStatus = false;
    } else {
        if (_SerialStatus) Serial.println("MPU6050 Encontrado e Inicializado!");
        _I2CStatus = true;
        // Escalas para la lectura directa de plantStatus::leerMPU (mismas que usa la libreria de Adafruit)
        switch (mpu.getAccelerometerRange()) {
            case MPU6050_RANGE_16_G: mpuAccLSB = 9.80665f / 2048.0f; break;
            case MPU6050_RANGE_8_G:  mpuAccLSB = 9.80665f / 4096.0f; break;
            case MPU6050_RANGE_4_G:  mpuAccLSB = 9.80665f / 8192.0f; break;
            default:                 mpuAccLSB = 9.80665f / 16384.0f; break;
        }
        switch (mpu.getGyroRange()) {
            case MPU6050_RANGE_250_DEG:  mpuGyroLSB = 0.017453293f / 131.0f; break;
            case MPU6050_RANGE_1000_DEG: mpuGyroLSB = 0.017453293f / 32.8f; break;
            case MPU6050_RANGE_2000_DEG: mpuGyroLSB = 0.017453293f / 16.4f; break;
            default:                     mpuGyroLSB = 0.017453293f / 65.5f; break;
        }
    }

    // --- Configuración SPI y SD ---
    SPI.begin(_pinSPI[2], _pinSPI[1], _pinSPI[0], _pinSPI[3]);
    if (!SD.begin(_pinSPI[3], SPI)) {
        _SDStatus = false;
        if (_SerialStatus) Serial.println("Error: Fallo SD.");
    } else {
        _SDStatus = true;
    }

    return (_SDStatus && _I2CStatus);
}