#include "plantStatus.h"

plantStatus::plantStatus(SystemConfig* sysPtr){
    _sys = sysPtr; 
    _Ts_ms = 10;
    _currentProfile = PROFILE_NONE;
    currentFreq = 20000;
    
    offset_angulo = 0; offset_ax = 0; offset_ay = 0; offset_az = 0;
    offset_gx = 0; offset_gy = 0; offset_gz = 0;

    angulo_as5600 = 0;
    erroresAS5600 = 0;
    erroresMPU = 0;
    picosMPU = 0;
    _rechazosGyro = 0;
    ax = ay = az = gx = gy = gz = 0;
    currentDuty = 0;
    currentDirection = 0;
}


void plantStatus::setSamplingTime(uint32_t Ts_ms) {
    if (Ts_ms > 0) _Ts_ms = Ts_ms;
}


// ---------- Motor control ----------

void plantStatus::applyMotor(float duty, int direction, bool eStop) {
    // Saturacion del ciclo de trabajo entre 0.0% y 100.0%
    if (duty > 100.0) duty = 100.0;
    if (duty < 0.0) duty = 0.0;

    // Paro de emergencia (Freno en corto del TB6612)
    if (eStop) {
        digitalWrite(_sys->motorPins[1], HIGH); // AIN1
        digitalWrite(_sys->motorPins[2], HIGH); // AIN2
        currentDuty = 0.0;                      // Que la telemetria refleje el paro
        currentDirection = 0;
        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, 0.0);
        return;
    }

    // Control de dirección TB6612
    if (direction == 1) { // Horario
        digitalWrite(_sys->motorPins[1], HIGH);
        digitalWrite(_sys->motorPins[2], LOW);
    } 
    else if (direction == -1) { // Antihorario
        digitalWrite(_sys->motorPins[1], LOW);
        digitalWrite(_sys->motorPins[2], HIGH);
    } 
    else { // Coast (Libre) / Stop normal
        digitalWrite(_sys->motorPins[1], LOW);
        digitalWrite(_sys->motorPins[2], LOW);
        duty = 0.0;
    }

    // Aplicar porcentaje de PWM con mcpwm
    currentDuty = duty; // Guardar para telemetría
    currentDirection = (duty > 0.0) ? direction : 0;
    mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, duty);
}

// ---------- Lectura de Sensores ----------

void plantStatus::readAS5600() {
    Wire.beginTransmission(0x36); 
    Wire.write(0x0C); // CAMBIO IMPORTANTE: Leemos RAW_ANGLE en lugar de ANGLE para ignorar configuraciones internas pasadas
    // Con el motor en marcha el ruido puede trabar el bus: si falla, se mantiene el angulo anterior
    // (el timeout de I2C es corto, ver I2C_TIMEOUT_MS en systemConfig.cpp) y se cuenta el error.
    if (Wire.endTransmission(false) != 0) { erroresAS5600++; return; }
    if (Wire.requestFrom((uint16_t)0x36, (uint8_t)2, true) != 2) { erroresAS5600++; return; }
    
    if (Wire.available() == 2) {
        uint16_t angleData = Wire.read() << 8;
        angleData |= Wire.read();
        
        // 1. Calculamos el ángulo bruto
        float angulo_bruto = (angleData * 360.0f) / 4096.0f;
        
        // 2. Aplicamos el offset
        angulo_as5600 = angulo_bruto - offset_angulo;
        
        // 3. Forzamos un comportamiento circular estricto entre 0 y 360 grados
        if (angulo_as5600 < 0.0f) angulo_as5600 += 360.0f;
        if (angulo_as5600 >= 360.0f) angulo_as5600 -= 360.0f;
    }
}

// Lectura directa de ACCEL_OUT..GYRO_OUT (0x3B, 14 bytes) en UNA transaccion I2C.
// No se usa mpu.getEvent(): la libreria de Adafruit ignora si la lectura I2C fallo y arma accel/gyro con un
// buffer sin inicializar (basura que llegaba al PID/LQR por el gyro con el motor en marcha), y ademas lee
// los registros de rango en cada llamada (3 transacciones por ciclo en vez de 1).
bool plantStatus::_leerMPU(float a[3], float g[3]) {
    const uint8_t dir = _sys->mpuAddress();
    Wire.beginTransmission(dir);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint16_t)dir, (uint8_t)14, true) != 14) return false;
    uint8_t b[14];
    for (int i = 0; i < 14; i++) b[i] = Wire.read();
    for (int k = 0; k < 3; k++) {
        a[k] = (int16_t)((b[2 * k] << 8) | b[2 * k + 1]) * _sys->mpuAccLSB;
        g[k] = (int16_t)((b[8 + 2 * k] << 8) | b[9 + 2 * k]) * _sys->mpuGyroLSB;
    }
    return true;
}

void plantStatus::readMPU6050() {
    if (!_sys->mpuOK()) return;   // Sin MPU: gx..gz quedan en 0 (evita colgar el ESP32)

    float a[3], g[3];
    if (!_leerMPU(a, g)) { erroresMPU++; return; }   // se mantienen los valores anteriores

    // Plausibilidad: con el motor en marcha a veces llega una lectura I2C completa pero con bytes corruptos
    // (registro v8 2026-12-12_02-47-25: gz salta de -1.1 a -0.02 rad/s un tick y vuelve, con el angulo
    // avanzando suave; el PID respondia con saltos de PWM de 39 a 54 %). Fisicamente el brazo cambia como
    // mucho (tau_max + mgl)/J * Ts ~ 0.25 rad/s por tick: un salto mayor que GYRO_SALTO_MAX se descarta
    // (se mantiene la lectura anterior). Tras GYRO_RECHAZOS_MAX descartes seguidos se acepta igual
    // (un golpe real o un salto legitimo no deja el gyro congelado).
    const float GYRO_SALTO_MAX = 0.6f;    // [rad/s por lectura]
    const uint8_t GYRO_RECHAZOS_MAX = 3;
    const float nx = g[0] - offset_gx, ny = g[1] - offset_gy, nz = g[2] - offset_gz;
    const float salto = fmaxf(fabsf(nz - gz), fmaxf(fabsf(nx - gx), fabsf(ny - gy)));
    if (salto > GYRO_SALTO_MAX && _rechazosGyro < GYRO_RECHAZOS_MAX) {
        _rechazosGyro++;
        picosMPU++;
        return;
    }
    _rechazosGyro = 0;

    ax = a[0] - offset_ax;
    ay = a[1] - offset_ay;
    az = a[2] - offset_az;
    gx = nx;
    gy = ny;
    gz = nz;
}

void plantStatus::updateSensors() {
    readAS5600(); readMPU6050();
}

// ---------- Sensor Reading y Calibration ----------

void plantStatus::calibrateSensors() {
    // Ceros instantáneos sin Serial.print ni bloqueos de delay
    offset_angulo = 0; offset_ax = 0; offset_ay = 0; offset_az = 0;
    offset_gx = 0; offset_gy = 0; offset_gz = 0;

    // Promedio circular del angulo: un promedio aritmetico falla si el reposo
    // cae cerca del cruce 0/4095 (p. ej. 4090 y 5 promediarian ~2048 = 180°).
    float sum_sin = 0.0f, sum_cos = 0.0f;
    int angle_samples = 0;
    int mpu_samples = 0;
    const int num_samples = 20;

    for (int i = 0; i < num_samples; i++) {
        Wire.beginTransmission(0x36);
        Wire.write(0x0C);
        Wire.endTransmission(false);
        Wire.requestFrom((uint16_t)0x36, (uint8_t)2, true);

        if (Wire.available() == 2) {
            uint16_t rawAngle = Wire.read() << 8;
            rawAngle |= Wire.read();
            float a = rawAngle * (2.0f * PI / 4096.0f);
            sum_sin += sinf(a);
            sum_cos += cosf(a);
            angle_samples++;
        }

        float a[3], g[3];
        if (_sys->mpuOK() && _leerMPU(a, g)) {
            offset_ax += a[0];
            offset_ay += a[1];
            offset_az += a[2];
            offset_gx += g[0];
            offset_gy += g[1];
            offset_gz += g[2];
            mpu_samples++;
        }
    }

    if (mpu_samples > 0) {
        offset_ax /= mpu_samples; offset_ay /= mpu_samples; offset_az /= mpu_samples;
        offset_gx /= mpu_samples; offset_gy /= mpu_samples; offset_gz /= mpu_samples;
    }

    if (angle_samples > 0) {
        float avg = atan2f(sum_sin, sum_cos) * (180.0f / PI);   // -180..180
        if (avg < 0.0f) avg += 360.0f;
        offset_angulo = avg;
    }

}

// ---------- Generador de Perfiles ----------
void plantStatus::stopProfile() {
    _currentProfile = PROFILE_NONE; 
    // Aseguramos de que apague el motor por si acaso
    applyMotor(0.0, 0, false);
}

void plantStatus::startStep(float targetDuty, int direction, uint32_t duration_ms) {
    _currentProfile = PROFILE_STEP;
    _profileStartDuty = targetDuty;
    _profileDirection = direction;
    _profileDuration = duration_ms;
    _profileStartTime = millis();
    
    // Aplicar el escalón de inmediato
    applyMotor(_profileStartDuty, _profileDirection, false);
}

// Rampa escalonada: niveles Lk = min(k*stepSize, maxDuty), k = 1..N, cada uno durante stepTime_ms
bool plantStatus::_isRampProfile() const {
    return _currentProfile == PROFILE_RAMP ||
           _currentProfile == PROFILE_RAMP_DOWN ||
           _currentProfile == PROFILE_RAMP_UPDOWN;
}

float plantStatus::_rampDuty(uint32_t stepIndex) const {
    uint32_t N = _profileNumLevels;
    uint32_t level;  // indice 0..N-1 dentro de los niveles ascendentes
    switch (_currentProfile) {
        case PROFILE_RAMP_DOWN:   level = N - 1 - stepIndex; break;
        case PROFILE_RAMP_UPDOWN: level = (stepIndex < N) ? stepIndex : (2 * N - 2 - stepIndex); break;
        default:                  level = stepIndex; break;   // PROFILE_RAMP
    }
    float duty = (level + 1) * _profileStepSize;
    return (duty > _profileEndDuty) ? _profileEndDuty : duty;
}

void plantStatus::startRamp(float stepSize, uint32_t stepTime_ms, float maxDuty, int direction, MotorProfile type) {
    // Evitar divisiones por cero o parametros invalidos
    _profileStepSize = (stepSize > 0.0f) ? stepSize : 1.0f;
    _profileStepTime = (stepTime_ms > 0) ? stepTime_ms : 1000;
    if (maxDuty > 100.0f) maxDuty = 100.0f;
    if (maxDuty < _profileStepSize) maxDuty = _profileStepSize;
    if (type != PROFILE_RAMP_DOWN && type != PROFILE_RAMP_UPDOWN) type = PROFILE_RAMP;

    _profileNumLevels = (uint32_t)ceilf(maxDuty / _profileStepSize - 1e-4f);
    uint32_t totalSteps = (type == PROFILE_RAMP_UPDOWN) ? (2 * _profileNumLevels - 1) : _profileNumLevels;

    _currentProfile = type;
    _profileEndDuty = maxDuty;              // Tope de PWM
    _profileDirection = direction;
    _profileDuration = totalSteps * _profileStepTime;  // Duracion total derivada
    _profileStartTime = millis();

    _profileStartDuty = _rampDuty(0);       // Primer escalon (depende del tipo de rampa)
    applyMotor(_profileStartDuty, _profileDirection, false);
}

void plantStatus::updateProfile() {
    if (_currentProfile == PROFILE_NONE) return;

    uint32_t currentMillis = millis();
    uint32_t elapsed = currentMillis - _profileStartTime;

    // Condicion de finalizacion
    if (elapsed >= _profileDuration) {
        applyMotor(0.0, 0, false); // Coast al terminar
        _currentProfile = PROFILE_NONE;
        return;
    }

    if (_isRampProfile()) {
        uint32_t updateInterval_ms = _Ts_ms;
        static uint32_t lastProfileUpdate = 0;

        // Solo recalcula segun el tiempo, no en cada ciclo del procesador
        if (currentMillis - lastProfileUpdate >= updateInterval_ms) {
            lastProfileUpdate = currentMillis;

            // Escalon actual segun el tiempo transcurrido
            float steppedDuty = _rampDuty(elapsed / _profileStepTime);

            // Aplicar solo si cambio el escalon
            if (fabs(currentDuty - steppedDuty) >= 0.01f) {
                applyMotor(steppedDuty, _profileDirection, false);
            }
        }
    }
}