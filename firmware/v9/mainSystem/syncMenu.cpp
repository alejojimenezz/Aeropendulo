#include "syncMenu.h"

SyncMenu::SyncMenu(plantStatus* plantaPtr, plantController* ctrlPtr, LoopTimer* lazoPtr) {
    _planta = plantaPtr;
    _controlador = ctrlPtr;
    _lazo = lazoPtr;
}

void SyncMenu::processSerialCommands() {
    static String inputBuffer = "";
    const unsigned int MAX_CMD_LEN = 200;   // Evita crecer sin limite si nunca llega fin de linea

    while (Serial.available() > 0) {
        char c = (char)Serial.read();

        if (c == '\n' || c == '\r') {
            if (inputBuffer.length() > 0) {
                executeCommand(inputBuffer);
                inputBuffer = "";
            }
        } else if (inputBuffer.length() < MAX_CMD_LEN) {
            inputBuffer += c;
        }
    }
}

void SyncMenu::printMracParams() {
    const bool conSigma = (_controlador->getControllerType() == CTRL_TIPO_MRAC_SIGMA);
    Serial.printf("MRAC (C%d puro, C%d con sigma; activo: %s): wm=%.2f zm=%.2f | kx=(%.3f, %.3f) kr=%.3f th=%.3f "
                  "-> mgl estimado=%.5f N m | gamma x=%.2f r=%.2f th=%.2f | sigma=%.4f%s | prefiltro tau=%.3f s (%s)\n",
                  CTRL_TIPO_MRAC, CTRL_TIPO_MRAC_SIGMA,
                  conSigma ? "sigma" : (_controlador->isMracActivo() ? "puro" : "ninguno"),
                  _controlador->getMracWm(), _controlador->getMracZm(),
                  _controlador->getMracKx1(), _controlador->getMracKx2(),
                  _controlador->getMracKr(), _controlador->getMracTh(), _controlador->getMracGravedad(),
                  _controlador->getMracGammaX(), _controlador->getMracGammaR(), _controlador->getMracGammaTh(),
                  _controlador->getMracSigma(), conSigma ? "" : " (solo C7)",
                  _controlador->getPrefilterTau(), _controlador->isPrefilterAuto() ? "auto" : "manual");
}

void SyncMenu::printGains() {
    // Texto ASCII: communicate.py lo separa de los paquetes binarios y lo muestra como [ESP32]
    const HinfCoeffs* h = _controlador->getHinf();
    if (_controlador->isMracActivo()) {
        printMracParams();
    } else if (_controlador->getControllerType() == CTRL_TIPO_LQR) {
        Serial.printf("Controlador C%d = LQR: K1=%.5f N m/rad  K2=%.6f N m s/rad | prefiltro tau=%.3f s (%s)\n",
                      CTRL_TIPO_LQR, _controlador->getLqrK1(), _controlador->getLqrK2(),
                      _controlador->getPrefilterTau(), _controlador->isPrefilterAuto() ? "auto" : "manual");
    } else if (h == nullptr) {
        Serial.printf("Controlador C0 = PID: Kp=%.3f Ki=%.3f Kd=%.3f | prefiltro tau=%.3f s (%s)\n",
                      _controlador->getKp(), _controlador->getKi(), _controlador->getKd(),
                      _controlador->getPrefilterTau(), _controlador->isPrefilterAuto() ? "auto Kp/Ki" : "manual");
    } else {
        Serial.printf("Controlador C%d = H-inf '%s': k0=%.5f D=%.5f cS=%.5f orden=%d | prefiltro tau=%.3f s orden %d (%s)\n",
                      _controlador->getControllerType(), h->nombre, h->k0, h->D, h->cS, h->nF + 1,
                      _controlador->getPrefilterTau(), _controlador->getPrefilterOrden(),
                      _controlador->isPrefilterAuto() ? "auto" : "manual");
        Serial.printf("  (PID en espera: Kp=%.3f Ki=%.3f Kd=%.3f)\n",
                      _controlador->getKp(), _controlador->getKi(), _controlador->getKd());
    }
}

void SyncMenu::printControllers() {
    Serial.printf("Reversa del motor: %s\n", _controlador->getReversa() ? "permitida" : "NO (torque >= 0)");
    Serial.printf("Controladores: C0 = PID");
    for (int i = 0; i < HINF_NUM_JUEGOS; i++) Serial.printf(" | C%d = H-inf '%s'", i + 1, HINF_JUEGOS[i].nombre);
    Serial.printf(" | C%d = LQR | C%d = MRAC | C%d = MRAC sigma", CTRL_TIPO_LQR, CTRL_TIPO_MRAC, CTRL_TIPO_MRAC_SIGMA);
    Serial.printf("  (activo: C%d)\n", _controlador->getControllerType());
}

void SyncMenu::printLoopInfo() {
    Serial.printf("Lazo: Ts=%lu us | exec ultimo=%lu us, max=%lu us | jitter max=%lu us | overruns=%lu | "
                  "errores I2C: AS5600=%lu MPU=%lu | picos gyro descartados=%lu\n",
                  (unsigned long)_lazo->periodUs(), (unsigned long)_lazo->lastExecUs,
                  (unsigned long)_lazo->maxExecUs, (unsigned long)_lazo->maxJitterUs,
                  (unsigned long)_lazo->overruns, (unsigned long)_planta->erroresAS5600,
                  (unsigned long)_planta->erroresMPU, (unsigned long)_planta->picosMPU);
    _lazo->resetStats();
    _planta->erroresAS5600 = 0;
    _planta->erroresMPU = 0;
    _planta->picosMPU = 0;
}

void SyncMenu::stopAll(bool eStop) {
    _controlador->stop();                 // Detiene el controlador o la secuencia activa
    _planta->stopProfile();               // Detiene cualquier rampa en curso
    _planta->applyMotor(0.0, 0, eStop);   // Coast (S) o freno en corto (E)
}

void SyncMenu::executeCommand(String input) {
    input.trim();
    if (input.length() == 0) return;
    char cmd = toupper(input.charAt(0));

    if (cmd == 'Z') {
        stopAll(false);
        _planta->calibrateSensors();      // Nuevo cero con el sistema en reposo
    }
    else if (cmd == 'S') {
        stopAll(false);
    }
    else if (cmd == 'E') {
        stopAll(true);
    }
    else if (cmd == 'P') {
        // Formato: P<angulo>[,<pwm_max%>]
        _planta->stopProfile();
        int comaIdx = input.indexOf(',');
        float target = 0;
        float maxPWM = 100.0;
        if (comaIdx != -1) {
            target = input.substring(1, comaIdx).toFloat();
            maxPWM = input.substring(comaIdx + 1).toFloat();
        } else {
            target = input.substring(1).toFloat();
        }
        _controlador->setTarget(target, maxPWM, CTRL_PID_POSITION);
    }
    else if (cmd == 'F') {
        // Formato: F<ang1>,<ang2>,...,<angN>,<t_ms>   (max. MAX_SEQ_REFS referencias)
        _planta->stopProfile();

        float angles[MAX_SEQ_REFS];
        int count = 0;
        int startIdx = 1;
        int commaIdx = input.indexOf(',', startIdx);

        while (commaIdx != -1 && count < MAX_SEQ_REFS) {
            angles[count] = input.substring(startIdx, commaIdx).toFloat();
            count++;
            startIdx = commaIdx + 1;
            commaIdx = input.indexOf(',', startIdx);
        }

        if (commaIdx == -1 && count > 0 && startIdx < (int)input.length()) {
            uint32_t t_ms = input.substring(startIdx).toInt();
            _controlador->setSequence(angles, count, t_ms, 100.0f);
        } else {
            Serial.println("Secuencia F invalida.");
        }
    }
    else if (cmd == 'H' || cmd == 'A') {
        // Manual: H<pwm%> horario, A<pwm%> antihorario
        _controlador->stop();
        _planta->stopProfile();
        if (input.length() > 1) {
            float pwr = input.substring(1).toFloat();
            int dir = (cmd == 'H') ? 1 : -1;
            _planta->applyMotor(pwr, dir, false);
        }
    }
    else if (cmd == 'R' || cmd == 'D' || cmd == 'T') {
        // Formato: R|D|T<paso%>,<t_escalon_ms>[,<pwm_max%>]
        _controlador->stop();
        _planta->stopProfile();

        MotorProfile tipo = PROFILE_RAMP;
        if (cmd == 'D') tipo = PROFILE_RAMP_DOWN;
        else if (cmd == 'T') tipo = PROFILE_RAMP_UPDOWN;

        int c1 = input.indexOf(',');
        int c2 = input.indexOf(',', c1 + 1);

        if (c1 != -1) {
            float stepSize     = input.substring(1, c1).toFloat();
            uint32_t stepTime  = (c2 != -1) ? input.substring(c1 + 1, c2).toInt()
                                            : input.substring(c1 + 1).toInt();
            float maxDuty      = (c2 != -1) ? input.substring(c2 + 1).toFloat() : 100.0f;
            _planta->startRamp(stepSize, stepTime, maxDuty, -1, tipo);
        }
    }
    else if (cmd == 'K') {
        // Formato: K<kp>,<ki>,<kd>
        int c1 = input.indexOf(',');
        int c2 = (c1 != -1) ? input.indexOf(',', c1 + 1) : -1;
        int c3 = (c2 != -1) ? input.indexOf(',', c2 + 1) : -1;

        if (c1 != -1 && c2 != -1 && c3 == -1) {
            float kp = input.substring(1, c1).toFloat();
            float ki = input.substring(c1 + 1, c2).toFloat();
            float kd = input.substring(c2 + 1).toFloat();
            _controlador->setPID(kp, ki, kd);
        } else {
            Serial.println("Formato K invalido. Uso: K<kp>,<ki>,<kd>");
        }
        printGains();
    }
    else if (cmd == 'L') {
        // Formato: L<k1>,<k2>
        int c1 = input.indexOf(',');
        if (c1 != -1 && input.indexOf(',', c1 + 1) == -1) {
            _controlador->setLQR(input.substring(1, c1).toFloat(), input.substring(c1 + 1).toFloat());
        } else {
            Serial.println("Formato L invalido. Uso: L<k1>,<k2>");
        }
        printGains();
    }
    else if (cmd == 'M') {
        // Modelo de referencia MRAC: M<wm>,<zm>  (recalcula P y vuelve a los parametros nominales)
        int c1 = input.indexOf(',');
        if (c1 != -1 && input.indexOf(',', c1 + 1) == -1) {
            _controlador->setMRACModel(input.substring(1, c1).toFloat(),
                                       input.substring(c1 + 1).toFloat());
        } else {
            Serial.println("Formato M invalido. Uso: M<wm>,<zm>");
        }
        printMracParams();
    }
    else if (cmd == 'N') {
        // Hiperparametros gamma del MRAC: N<gx>,<gr>,<gth>
        int c1 = input.indexOf(',');
        int c2 = (c1 != -1) ? input.indexOf(',', c1 + 1) : -1;
        int c3 = (c2 != -1) ? input.indexOf(',', c2 + 1) : -1;

        if (c1 != -1 && c2 != -1 && c3 == -1) {
            _controlador->setMRACGains(input.substring(1, c1).toFloat(),
                                       input.substring(c1 + 1, c2).toFloat(),
                                       input.substring(c2 + 1).toFloat());
        } else {
            Serial.println("Formato N invalido. Uso: N<gx>,<gr>,<gth>");
        }
        printMracParams();
    }
    else if (cmd == 'Y') {
        // Modificacion sigma del MRAC: Y<sigma>  (la usa C7; Y0 la deja igual al MRAC puro)
        if (input.length() > 1) {
            _controlador->setMRACSigma(input.substring(1).toFloat());
        } else {
            Serial.println("Formato Y invalido. Uso: Y<sigma>  (Ej: Y0.001)");
        }
        printMracParams();
    }
    else if (cmd == 'X') {
        // Parametros adaptativos del MRAC a los valores nominales (olvida lo aprendido)
        _controlador->resetMRACGains();
        printMracParams();
    }
    else if (cmd == 'G') {
        printGains();
    }
    else if (cmd == 'W') {
        // Prefiltro de referencia: W -> automatico, W0 -> apagado, W<tau_s> -> manual
        _controlador->setPrefilter(input.length() > 1 ? input.substring(1).toFloat() : -1.0f);
        printGains();
    }
    else if (cmd == 'I') {
        printLoopInfo();
    }
    else if (cmd == 'C') {
        // Seleccion de controlador: C -> lista, C0 -> PID, C1..Cn -> H-inf, C5 -> LQR, C6 -> MRAC,
        // C7 -> MRAC con modificacion sigma (con 4 juegos H-inf)
        if (input.length() > 1) {
            String arg = input.substring(1);
            arg.trim();
            bool numero = arg.length() > 0;
            for (unsigned int i = 0; i < arg.length(); i++) numero = numero && isDigit(arg.charAt(i));
            if (!numero || !_controlador->setControllerType(arg.toInt())) {
                Serial.printf("Controlador invalido: '%s'. Uso: C0 = PID, C1..C%d = H-inf, C%d = LQR, "
                              "C%d = MRAC, C%d = MRAC sigma\n",
                              arg.c_str(), HINF_NUM_JUEGOS, CTRL_TIPO_LQR, CTRL_TIPO_MRAC, CTRL_TIPO_MRAC_SIGMA);
            }
        }
        printControllers();
        printGains();
    }
}

void SyncMenu::transmitData(uint32_t sampleTimeUs) {
    SensorDataPacket packet;
    packet.header[0] = 0xAA;
    packet.header[1] = 0xBB;
    packet.timestamp = sampleTimeUs;
    packet.pwm = _planta->currentDuty;
    packet.angulo = _planta->angulo_as5600;
    packet.ax = _planta->ax;
    packet.ay = _planta->ay;
    packet.az = _planta->az;
    packet.gx = _planta->gx;
    packet.gy = _planta->gy;
    packet.gz = _planta->gz;
    packet.ref = _controlador->getSetpoint();
    packet.tauCmd = _controlador->getTorqueCmd();
    packet.tauAplicado = _controlador->getTorqueAplicado();

    // Parametros del MRAC (para ver su evolucion y la deriva: python/analisis/graficar_mrac.py)
    const bool mrac = _controlador->isMracActivo();
    packet.mracKx1 = mrac ? _controlador->getMracKx1() : NAN;
    packet.mracKx2 = mrac ? _controlador->getMracKx2() : NAN;
    packet.mracKr  = mrac ? _controlador->getMracKr()  : NAN;
    packet.mracMgl = mrac ? _controlador->getMracGravedad() : NAN;
    packet.controlador = (uint8_t)_controlador->getControllerType();

    // Estado: perfil de motor (1=escalon, 2/3/4=rampas) o secuencia de referencias (5)
    uint8_t estado = (uint8_t)_planta->getProfile();
    if (estado == 0 && _controlador->isSequenceActive()) estado = ESTADO_SECUENCIA;
    packet.estado = estado;

    packet.footer = 0xCC;

    Serial.write((uint8_t*)&packet, sizeof(packet));
}