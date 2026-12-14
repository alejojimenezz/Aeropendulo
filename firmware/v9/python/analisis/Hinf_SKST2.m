%% H-infinito S / KS / T + perturbación de entrada, con compensación de gravedad  — juego 'skst2' (C2)
%
%   Mismo diseño que Hinf_SKST.m (C1), con los pesos re-sintonizados en
%   firmware/v9/python/analisis/barrido_hinf_skst.py. Debe dar el mismo K que
%   hinf_skst2_K.json salvo detalles numéricos (python-control: gamma = 1.472; MATLAB
%   R2025b: gamma = 1.482, el polo rápido sale en -431 en vez de -6e8; MF con motor 38.9° vs 39.3°):
%
%                    skst (C1)     skst2 (C2)
%       wb1          1.2 rad/s     3.5 rad/s
%       Wd           0.15 mgl      0.30 mgl     (2 x eps_max)
%       W3: tauU     0.045 s       0.3 s
%       W3: r_inf    2.5           1.2
%       prefiltro    no            1/(0.5 s + 1)   (W auto en el firmware)
%
%   tau = tau_c + mgl*sin(theta)
%
%   J*th'' + b*th' + mgl*sin(th) = tau   ->   J*th'' + b*th' = tau_c
%
%   La gravedad se cancela exactamente (no linealización), así que la planta
%   que ve el H-inf es la misma en todo el rango:  G = 1/(J s^2 + b s)
%
%   Planta generalizada:
%
%       di -->[Wd]--+
%                   v
%   r -->(+)-e->[K]-u->(+)-->[G]--+--> y        z1 = W1 e,  z2 = W2 u,  z3 = W3 y
%         ^-                      |
%         |_______________________|
%
%   min_K || T_{[r;di] -> [z1;z2;z3]} ||_inf  < gamma
%
%   Por qué el canal Wd: con ganancia real k en el actuador y feedforward
%   nominal,  J th'' + b th' = k tau_c + delta sin(th),  delta = (k-1) mgl.
%   Linealizando  delta sin(th) ~ delta sin(th0) + delta cos(th0) dth :
%     (a) delta sin(th0)      -> offset constante: PERTURBACIÓN (canal Wd)
%     (b) delta cos(th0) dth  -> error de rigidez: INCERTIDUMBRE MULTIPLICATIVA
%         INVERSA, w_iI = eps_max G;  robustez <=> ||w_iI S|| < 1 <=> K(0) > eps_max
%   Las dos piden K(0) grande. Sin Wd (mixsyn puro) K cancela el polo del
%   origen, K(0) ~ 1e-4 y el péndulo se pierde con un 15 % de error de ganancia.

clear; close all; clc

%% Planta
s = tf('s');
J   = 76.087e-6 + 13.282e-6 + 12e-3*6.8e-2^2 + 12e-3*159e-3^2;   % kg m^2
mgl = (12e-3*159e-3 - 12e-3*6.8e-2)*9.81;                         % N m (1.0713e-2, el del firmware)
%   OJO: mgl entra en W2 (dtau) y en Wd (eps_max). Con otro valor (p. ej. 0.0099) sale
%   otro K, distinto del que está en el firmware.
b   = 6.74e-4;                                                    % N m s/rad

tau_max = 0.01726;    % N m (100 % PWM)
tau_min = 0;          % hélice unidireccional

G = ss(1/(J*s^2 + b*s));                 % planta real (polo en el origen)

% hinfsyn no acepta polos de G sobre el eje jw, así que para la síntesis el
% integrador se corre un poco a la izquierda.
eps0  = 1e-3;                             % rad/s
Gsyn  = ss(1/(J*(s + eps0)*(s + b/J)));

%% Incertidumbre considerada
k_unc   = [0.85 1.15];     % error del mapa PWM -> torque (+/- 15 %)
tau_m   = 0.04;            % constante de tiempo motor+hélice, peor caso [s]
theta_d = 0.005;           % retardo (PWM, muestreo, cómputo), peor caso [s]

%% Torque disponible para tau_c (depende del ángulo)
%   tau_min - mgl*sin(th) <= tau_c <= tau_max - mgl*sin(th)
th_design = deg2rad(50);                  % ángulo con el que se dimensiona W2
dtau = @(th) min(mgl*sin(th) - tau_min, tau_max - mgl*sin(th));
fprintf('Margen de tau_c a %2.0f°: +/- %.4f Nm\n', rad2deg(th_design), dtau(th_design));

%% W1 : desempeño  (1/W1 = cota sobre S)
%   M1 : pico de S -> GM >= M1/(M1-1), PM >= 2 asin(1/(2 M1))   (M1 = 3: 3.5 dB, 19°)
%   A1 : |S(0)| -> error estacionario ~ A1 * escalón  (= resolución del encoder)
%   wb1: ancho de banda. skst (C1) usaba 1.2 rad/s; en el barrido, subirlo a 3.5 rad/s
%        refuerza la acción integral (Ki 0.0027 -> 0.0049 N m/(rad s) con Wd x1)
M1  = 3;
resEncoder = 0.3;                         % deg
theta_step = 30;                          % deg
A1  = resEncoder/theta_step;
wb1 = 3.5;                                % rad/s
W1  = (s/M1 + wb1)/(s + wb1*A1);

%% W2 : esfuerzo de control  (1/W2 = cota sobre KS)
%   |KS| * r_step <= margen de tau_c  ->  no satura ante escalones <= r_step
r_step = deg2rad(20);
W2 = tf(r_step/dtau(th_design));
cKS = 1/W2.Numerator{1};
wbMax = sqrt((-b^2 + sqrt(b^4 + 4*J^2*cKS^2))/(2*J^2));
fprintf('|KS| <= %.4g  ->  cota de ancho de banda wb <= %.2f rad/s (wb1 = %.2f)\n', cKS, wbMax, wb1);

%% W3 : robustez  (1/W3 = cota sobre T)   W3 = wI  (Skogestad & Postlethwaite, cap. 7)
%   wI = (tauU s + r0)/((tauU/r_inf) s + 1)
%   r0    : error relativo en DC = error de ganancia (15 %, con un poco de margen)
%   tauU  : la incertidumbre llega a ~100 % cerca de 1/tauU. El valor físico sería
%           tau_m + theta_d = 45 ms (skst, C1). Acá se usa 0.3 s: incertidumbre de 100 %
%           desde ~3 rad/s, para cubrir lo que el modelo no tiene (fricción, zona muerta,
%           motor). Obliga a T a caer antes y el H-inf pone adelanto de fase en el cruce:
%           la MF sube (con 50 ms de motor: ~32° -> ~40° con Wd x2), y ese margen se gasta
%           en más Wd. En el barrido, r0 y r_inf casi no cambian el resultado.
%   r_inf : nivel en alta frecuencia (C1: 2.5)
r0    = 0.16;
tauU  = 0.3;
r_inf = 1.2;
wI = (tauU*s + r0)/((tauU/r_inf)*s + 1);
W3 = wI;

% Verificación: wI debe quedar por encima del error relativo de plantas posibles.
% Con tauU = 0.3 s cubre de sobra en baja/media frecuencia; con r_inf = 1.2 puede NO
% cubrir el retardo puro en alta frecuencia (|e^{-theta s} - 1| llega a 2): por eso el
% chequeo que importa son los márgenes con motor + retardo de abajo.
wUnc = logspace(-2, 3, 400);
relErr = [];
for kk = [k_unc 1]
    for tm = [0 tau_m]
        for th0 = [0 theta_d]
            Gp = kk * tf(G) * exp(-th0*s) / (tm*s + 1);
            relErr(:, end+1) = abs(squeeze(freqresp((Gp - tf(G))/tf(G), wUnc))); %#ok<SAGROW>
        end
    end
end
mWI = abs(squeeze(freqresp(wI, wUnc)));
fprintf('wI cubre las plantas posibles: %s (margen mínimo %.3f)\n\n', ...
        string(all(mWI >= max(relErr, [], 2))), min(mWI - max(relErr, [], 2)));

figure('Name', 'Incertidumbre multiplicativa')
semilogx(wUnc, 20*log10(relErr), 'Color', [0.7 0.7 0.7]); hold on
semilogx(wUnc, 20*log10(mWI), 'r', 'LineWidth', 1.5)
yline(0, 'b--', '100 %'); grid on
xlabel('\omega [rad/s]'); ylabel('|(G_p - G)/G| [dB]')
title('Error relativo de plantas posibles (gris) y w_I (rojo)')

%% Síntesis
%   'inputDist': S / KS / T + perturbación de torque a la entrada (recomendado)
%   'mixsyn'   : S / KS / T clásico, para comparar (no cumple ||w_iI S|| < 1)
designMode = 'inputDist';
eps_max = (max(k_unc) - 1)*mgl;   % peor error de feedforward [N m] y de rigidez [N m/rad]
% Wd = 2 eps_max = 0.30 mgl (C1: 1 x eps_max). Más peso a la perturbación de torque a la
% entrada (error de feedforward, fricción) -> más acción integral: Ki ~0.0075 N m/(rad s).
% La fricción estática (~0.5 mN m medida el 2026-12-12) queda cubierta por el factor 2.
Wd = 2*eps_max;

switch designMode
    case 'mixsyn'
        [K, ~, gamma] = mixsyn(Gsyn, W1, W2, W3);
    case 'inputDist'
        Gd  = Gsyn;  Gd.InputName = 'ut';  Gd.OutputName = 'y';
        WdB = tf(Wd); WdB.InputName = 'di'; WdB.OutputName = 'dt';
        W1b = W1;    W1b.InputName = 'e';  W1b.OutputName = 'z1';
        W2b = W2;    W2b.InputName = 'u';  W2b.OutputName = 'z2';
        W3b = W3;    W3b.InputName = 'y';  W3b.OutputName = 'z3';
        Pg  = connect(Gd, WdB, sumblk('ut = u + dt'), sumblk('e = r - y'), ...
                      W1b, W2b, W3b, {'r','di','u'}, {'z1','z2','z3','e'});
        [K, ~, gamma] = hinfsyn(Pg, 1, 1);
end
fprintf('Modo %s: gamma = %.3f, orden de K = %d, K(0) = %.4g\n', designMode, gamma, order(K), dcgain(K));
fprintf('Polos de K: %s   (python-control: ~-6e8, -12.6, -4.97, -0.035; MATLAB R2025b: -431, -12.9, -4.95, -0.035)\n', mat2str(pole(K).', 4));
%   gamma > 1: el H-inf no cumple los pesos con holgura (queda a un factor gamma). Lo que
%   valida el diseño son los márgenes reales con motor y retardo y las simulaciones.

%% Lazo cerrado con la planta real (integrador puro)
L  = G*K;
S  = feedback(1, L);
T  = feedback(L, 1);
KS = feedback(K, G);

[Gm, Pm] = margin(L);
fprintf('Polo de lazo cerrado más lento: %.3g rad/s\n', max(real(pole(T))));
fprintf('Margen de ganancia = %.1f dB, margen de fase = %.1f deg, Ms = %.2f\n', ...
        20*log10(Gm), Pm, norm(S, inf));
% Márgenes con el motor (50 ms) y el retardo de la implementación digital (ZOH + cómputo,
% ~1.5 Ts = 6 ms a Ts = 4 ms). Barrido en Python: MF ~39°, MG ~12.5 dB.
Lmot = L/(0.05*s + 1)*exp(-0.006*s);
[GmM, PmM, ~, wcM] = margin(Lmot);
fprintf('Con motor 50 ms + 6 ms: MG = %.1f dB, MF = %.1f deg @ %.2f rad/s\n', 20*log10(GmM), PmM, wcM);

%% Verificación: cada especificación por separado
%   ||W1 S||  < 1        desempeño nominal
%   ||W2 KS|| < 1        no saturar ante r_step
%   ||W3 T||  < 1        estabilidad robusta (dinámica del motor, retardo, ganancia)
%   ||w_iI S|| < 1       estabilidad robusta (rigidez residual de la gravedad)
%   |W1 S| + |W3 T| < 1  desempeño robusto
wRP   = logspace(-3, 4, 3000);
mW1S  = abs(squeeze(freqresp(W1*S,  wRP)));
mW2KS = abs(squeeze(freqresp(W2*KS, wRP)));
mW3T  = abs(squeeze(freqresp(W3*T,  wRP)));
mWiS  = abs(squeeze(freqresp(eps_max*feedback(G, K), wRP)));   % eps_max G S
mRP   = mW1S + mW3T;
ok = @(x) ternary(max(x) < 1, 'CUMPLE', 'NO cumple');

fprintf('\n||W1 S||          = %.3f  %s\n', max(mW1S),  ok(mW1S));
fprintf('||W2 KS||         = %.3f  %s\n',   max(mW2KS), ok(mW2KS));
fprintf('||W3 T||          = %.3f  %s\n',   max(mW3T),  ok(mW3T));
fprintf('||w_iI S||        = %.3f  %s   (K(0) = %.3g vs eps_max = %.3g)\n', ...
        max(mWiS), ok(mWiS), abs(dcgain(K)), eps_max);
fprintf('max |W1S|+|W3T|   = %.3f  %s\n\n', max(mRP), ok(mRP));

figure('Name', 'Robustez')
semilogx(wRP, 20*log10(mW1S), 'b', wRP, 20*log10(mW3T), 'g', ...
         wRP, 20*log10(mRP), 'k', wRP, 20*log10(mWiS), 'm', 'LineWidth', 1.2); hold on
yline(0, 'r--', '1 (0 dB)'); grid on
xlabel('\omega [rad/s]'); ylabel('Magnitud [dB]')
legend('|W_1 S|', '|W_3 T|', '|W_1 S| + |W_3 T|', '|w_{iI} S|', 'Location', 'best')
title('Verificación de robustez')

%% Gráficas: funciones de lazo cerrado vs cotas
w  = logspace(-2, 3, 800);
dB = @(sys) 20*log10(abs(squeeze(freqresp(sys, w))));

fun  = {S, KS, T};
cot  = {1/W1, 1/W2, 1/W3};
lab  = {'S', 'KS', 'T'};
cotL = {'1/W_1', '1/W_2', '1/W_3'};

figure('Name', 'Sensibilidad mixta', 'Units', 'normalized', 'Position', [0.05 0.15 0.9 0.6])
tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
for i = 1:3
    nexttile
    mF = dB(fun{i});  mC = dB(cot{i});
    semilogx(w, mF, 'b', 'LineWidth', 1.8); hold on
    semilogx(w, mC, 'r--', 'LineWidth', 1.5)
    yline(0, 'k:')

    [pk, ip] = max(mF);                         % pico
    plot(w(ip), pk, 'bo', 'MarkerFaceColor', 'b')
    text(w(ip), pk, sprintf('  %.1f dB', pk), 'VerticalAlignment', 'bottom')

    yTop = max([mF; mC]) + 5;
    ylim([yTop - 80, yTop])                     % ventana de 80 dB
    xlim(w([1 end])); grid on; box on
    title([lab{i} '  vs  ' cotL{i}])
    xlabel('\omega [rad/s]'); ylabel('Magnitud [dB]')
    legend(lab{i}, cotL{i}, 'Location', 'best')
end

%% Prefiltro de referencia (2 GDL), igual que el firmware con W auto: F = 1/(tr s + 1)
%   La acción integral deja en T ceros lentos -> sobrepico con 1 GDL. El prefiltro lo baja
%   sin tocar el rechazo de perturbaciones. tr = 0 -> sin prefiltro (firmware: W0).
tr_pref = 0.5;                            % [s]  (tr_prefiltro de hinf_skst2_K.json)
if tr_pref > 0, F = 1/(tr_pref*s + 1); else, F = tf(1); end

%% Respuesta al escalón lineal
zT    = zero(T);
zSlow = zT(real(zT) < 0 & abs(zT) < 0.5*max(abs(pole(T))) & abs(zT) < 20);
st0 = stepinfo(T, 'SettlingTimeThreshold', 0.0125);
stF = stepinfo(F*T, 'SettlingTimeThreshold', 0.0125);
fprintf('Ceros lentos de T: %s\n', mat2str(zSlow.', 3));
fprintf('Escalón lineal: sin prefiltro OS = %.1f %%, ts = %.2f s | con prefiltro (tr = %.2f s) OS = %.1f %%, ts = %.2f s\n\n', ...
        st0.Overshoot, st0.SettlingTime, tr_pref, stF.Overshoot, stF.SettlingTime);

%% Simulación no lineal con compensación de gravedad, saturación y prefiltro
%   Escalones <= r_step (lo que garantiza W2). Escalones mayores saturan el
%   motor: es una limitación del diseño, se puede ver cambiando el perfil.
refProfile_deg = [50 30 70 40 80 120 90 50];
refSampleTime  = 10;
Ts = 1e-3;
t  = 0:Ts:refSampleTime*numel(refProfile_deg);
r  = deg2rad(refProfile_deg(min(floor(t/refSampleTime)+1, numel(refProfile_deg))));
% Referencia filtrada (misma discretización que el firmware: rf += (r - rf)*Ts/(tr + Ts))
rf = r;
if tr_pref > 0
    aF = Ts/(tr_pref + Ts);
    for k = 2:numel(t), rf(k) = rf(k-1) + (r(k) - rf(k-1))*aF; end
end

Kd = ss(c2d(K, Ts, 'tustin'));

% Plantas a simular: nominal + extremos. Controlador y feedforward usan el
% modelo nominal.  Actuador real: tau = k e^{-theta s}/(tau_m s + 1) sat(tau_c + mgl sin th)
simCases = struct( ...
    'name',  {'nominal', 'k=0.85, \tau_m=40ms, \theta=5ms', 'k=1.15, \tau_m=40ms, \theta=5ms'}, ...
    'k',     {1,          min(k_unc),                        max(k_unc)}, ...
    'tau_m', {0,          tau_m,                             tau_m}, ...
    'theta', {0,          theta_d,                           theta_d});
nC = numel(simCases);
TH = zeros(nC, numel(t)); TAU = TH; CMD = TH;

for c = 1:nC
    pc   = simCases(c);
    nDel = round(pc.theta/Ts);
    delayBuf = mgl*sin(r(1))*ones(1, nDel + 1);   % arranca quieto en r(1)
    tauAct   = pc.k*mgl*sin(r(1));
    xk = zeros(order(Kd), 1);
    x  = [r(1); 0];                               % [th; w]
    for k = 1:numel(t)
        e      = rf(k) - x(1);
        tau_c  = Kd.C*xk + Kd.D*e;
        xk     = Kd.A*xk + Kd.B*e;
        tauCmd = min(max(tau_c + mgl*sin(x(1)), tau_min), tau_max);
        delayBuf = [tauCmd, delayBuf(1:end-1)];
        tauDel = pc.k*delayBuf(end);
        if pc.tau_m > 0
            tauAct = tauAct + Ts/pc.tau_m*(tauDel - tauAct);
        else
            tauAct = tauDel;
        end
        TH(c, k) = x(1); TAU(c, k) = tauAct; CMD(c, k) = tauCmd;
        % Euler semi-implícito de J th'' + b th' + mgl sin(th) = tau
        wdot = (tauAct - b*x(2) - mgl*sin(x(1)))/J;
        x(2) = x(2) + Ts*wdot;
        x(1) = x(1) + Ts*x(2);
    end
    [OS, ts] = stepMetrics(t, rad2deg(TH(c,:)), refProfile_deg, refSampleTime, 1);
    fprintf('%-32s OS max = %5.2f deg, ts max (+/-1 deg) = %5.2f s, th en [%.1f, %.1f], saturadas = %d\n', ...
        strrep(strrep(pc.name, '\tau', 'tau'), '\theta', 'theta'), max(OS), max(ts), ...
        rad2deg(min(TH(c,:))), rad2deg(max(TH(c,:))), ...
        sum(CMD(c,:) <= tau_min + 1e-12 | CMD(c,:) >= tau_max - 1e-12));
end

colores = lines(nC);
figure('Name', 'Simulación no lineal')
subplot(2,1,1)
plot(t, rad2deg(r), 'k--'); hold on
plot(t, rad2deg(rf), 'k:')
for c = 1:nC, plot(t, rad2deg(TH(c,:)), 'Color', colores(c,:)); end
grid on; ylabel('\theta [deg]')
legend([{'r', 'r filtrada'}, {simCases.name}], 'Location', 'best')
title(sprintf('Planta nominal y extremos de la incertidumbre (prefiltro tr = %.2f s)', tr_pref))
subplot(2,1,2)
for c = 1:nC, plot(t, TAU(c,:), 'Color', colores(c,:)); hold on; end
plot(t, tau_max*ones(size(t)), 'r--'); grid on
ylabel('\tau_{real} [N m]'); xlabel('t [s]')
legend([strcat({'\tau_{real} '}, {simCases.name}), {'\tau_{max}'}], 'Location', 'best')

%% Comparación con el PI+D montado en el firmware (Aeropendulo/firmware/v9)
%   plantController.cpp::PIDcontroller, ganancias de mainSystem.ino (KP/KI/KD_INICIAL):
%     tau_c = J [ Kp e + Ki int(e) - Kd th'_f ],   e = r - th
%   - derivada sobre la medida: gyro con mediana-3 + EMA de constante TAU_GYRO_S = 1.35 ms
%   - anti-windup: integración condicional + límite |int| <= 2.5 tau_max/(J Ki)
%   - con el MISMO prefiltro que el H-inf (rf), para comparar solo los lazos de realimentación
%   Lazo de 2 GDL:  u = Kpi (r - y) - Kder y  ->  lazo de realimentación Kfb = Kpi + Kder
Kp_fw = 27;  Ki_fw = 27;  Kd_fw = 7.5;        % polo triple en s = -3
tauGyro = 1.35e-3;                          % [s]

Kpi  = J*(Kp_fw + Ki_fw/s);
Kder = J*Kd_fw*s/(tauGyro*s + 1);
Kfb  = Kpi + Kder;

Lp   = G*Kfb;
Sp   = feedback(1, Lp);
Tp   = feedback(Lp, 1);                     % complementaria (robustez)
KSp  = Sp*Kpi;                              % r -> tau_c (lo que acota W2)
Tryp = feedback(G, Kfb)*Kpi;                % r -> y

% L tiene doble integrador (fase -180° en w -> 0): margin() devuelve el cruce en w = 0.
% Se usan los cruces de fase en w > 0 (margen de reducción de ganancia, < 0 dB).
amP = allmargin(Lp);
gmP = amP.GainMargin(amP.GMFrequency > 1e-6);
fprintf('\n--- PI+D firmware (Kp = %g, Ki = %g, Kd = %g) ---\n', Kp_fw, Ki_fw, Kd_fw);
fprintf('Margen de ganancia = %s dB, margen de fase = %.1f deg, Ms = %.2f\n', ...
        mat2str(20*log10(gmP(:).'), 3), min(amP.PhaseMargin), norm(Sp, inf));
pW1S  = abs(squeeze(freqresp(W1*Sp,  wRP)));
pW2KS = abs(squeeze(freqresp(W2*KSp, wRP)));
pW3T  = abs(squeeze(freqresp(W3*Tp,  wRP)));
pWiS  = abs(squeeze(freqresp(eps_max*feedback(G, Kfb), wRP)));
pRP   = pW1S + pW3T;
fprintf('                    H-inf    PI+D\n');
fprintf('||W1 S||          = %6.3f  %6.3f\n', max(mW1S),  max(pW1S));
fprintf('||W2 KS||         = %6.3f  %6.3f\n', max(mW2KS), max(pW2KS));
fprintf('||W3 T||          = %6.3f  %6.3f\n', max(mW3T),  max(pW3T));
fprintf('||w_iI S||        = %6.3f  %6.3f\n', max(mWiS),  max(pWiS));
fprintf('max |W1S|+|W3T|   = %6.3f  %6.3f\n', max(mRP),   max(pRP));

stP = stepinfo(F*Tryp, 'SettlingTimeThreshold', 0.0125);
fprintf('Escalón lineal (prefiltro tr = %.2f s): H-inf OS = %.1f %%, ts = %.2f s | PI+D OS = %.1f %%, ts = %.2f s\n', ...
        tr_pref, stF.Overshoot, stF.SettlingTime, stP.Overshoot, stP.SettlingTime);

% Simulación no lineal del PI+D con las mismas plantas, el mismo perfil y el mismo prefiltro
alphaG = Ts/(tauGyro + Ts);
maxInt = 2.5*tau_max/(J*Ki_fw);
THp = zeros(nC, numel(t)); TAUp = THp;
for c = 1:nC
    pc   = simCases(c);
    nDel = round(pc.theta/Ts);
    delayBuf = mgl*sin(r(1))*ones(1, nDel + 1);
    tauAct   = pc.k*mgl*sin(r(1));
    x = [r(1); 0];  integ = 0;  gzF = 0;  satSign = 0;
    for k = 1:numel(t)
        e     = rf(k) - x(1);
        gzF   = alphaG*x(2) + (1 - alphaG)*gzF;
        if satSign*e <= 0, integ = integ + e*Ts; end
        integ = min(max(integ, -maxInt), maxInt);
        tauRaw = J*(Kp_fw*e + Ki_fw*integ - Kd_fw*gzF) + mgl*sin(x(1));
        tauCmd = min(max(tauRaw, tau_min), tau_max);
        satSign = (tauRaw > tau_max) - (tauRaw < tau_min);
        delayBuf = [tauCmd, delayBuf(1:end-1)];
        tauDel = pc.k*delayBuf(end);
        if pc.tau_m > 0
            tauAct = tauAct + Ts/pc.tau_m*(tauDel - tauAct);
        else
            tauAct = tauDel;
        end
        THp(c, k) = x(1); TAUp(c, k) = tauAct;
        wdot = (tauAct - b*x(2) - mgl*sin(x(1)))/J;
        x(2) = x(2) + Ts*wdot;
        x(1) = x(1) + Ts*x(2);
    end
    [OSh, tsh] = stepMetrics(t, rad2deg(TH(c,:)),  refProfile_deg, refSampleTime, 1);
    [OSp, tsp] = stepMetrics(t, rad2deg(THp(c,:)), refProfile_deg, refSampleTime, 1);
    fprintf('%-32s H-inf: OS %5.2f deg, ts %5.2f s | PI+D: OS %5.2f deg, ts %5.2f s\n', ...
        strrep(strrep(pc.name, '\tau', 'tau'), '\theta', 'theta'), ...
        max(OSh), max(tsh), max(OSp), max(tsp));
end

cH = [0 0.447 0.741];  cP = [0.850 0.325 0.098];
figure('Name', 'H-inf skst2 vs PI+D (firmware v9)', 'Units', 'normalized', 'Position', [0.03 0.05 0.94 0.85])
tl = tiledlayout(3, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('H-inf skst2  vs  PI+D firmware  (K_p = %g, K_i = %g, K_d = %g), prefiltro tr = %.2f s', ...
      Kp_fw, Ki_fw, Kd_fw, tr_pref))

% Fila 1: S, KS, T contra las cotas del diseño H-inf
funP = {Sp, KSp, Tp};
for i = 1:3
    nexttile
    mH = dB(fun{i});  mP = dB(funP{i});  mC = dB(cot{i});
    semilogx(w, mH, 'Color', cH, 'LineWidth', 1.8); hold on
    semilogx(w, mP, 'Color', cP, 'LineWidth', 1.8)
    semilogx(w, mC, 'k--', 'LineWidth', 1.2)
    yline(0, 'k:')
    yTop = max([mH; mP; mC]) + 5;
    ylim([yTop - 80, yTop]); xlim(w([1 end])); grid on; box on
    title(lab{i}); xlabel('\omega [rad/s]'); ylabel('Magnitud [dB]')
    legend(['H-inf ' lab{i}], ['PI+D ' lab{i}], cotL{i}, 'Location', 'best')
end

% Fila 2: escalón lineal (posición y torque) y verificación de robustez
tStep = linspace(0, 12, 2000);
nexttile
plot(tStep, step(F*T, tStep), 'Color', cH, 'LineWidth', 1.5); hold on
plot(tStep, step(F*Tryp, tStep), 'Color', cP, 'LineWidth', 1.5)
plot(tStep, step(T, tStep), ':', 'Color', cH, 'LineWidth', 1.2)
yline(1, 'k:'); grid on
xlabel('t [s]'); ylabel('\theta / r')
title('Escalón lineal r \rightarrow \theta')
legend('H-inf (prefiltro)', 'PI+D (prefiltro)', 'H-inf sin prefiltro', 'Location', 'southeast')

nexttile
plot(tStep, r_step*step(F*KS, tStep), 'Color', cH, 'LineWidth', 1.5); hold on
plot(tStep, r_step*step(F*KSp, tStep), 'Color', cP, 'LineWidth', 1.5)
yline( dtau(th_design), 'r--'); yline(-dtau(th_design), 'r--'); grid on
xlabel('t [s]'); ylabel('\tau_c [N m]')
title(sprintf('\\tau_c ante escalón de %.0f° (margen a %.0f° en rojo)', rad2deg(r_step), rad2deg(th_design)))
legend('H-inf', 'PI+D', 'Location', 'best')

nexttile
semilogx(wRP, 20*log10(mRP), 'Color', cH, 'LineWidth', 1.5); hold on
semilogx(wRP, 20*log10(pRP), 'Color', cP, 'LineWidth', 1.5)
semilogx(wRP, 20*log10(mWiS), ':', 'Color', cH, 'LineWidth', 1.5)
semilogx(wRP, 20*log10(pWiS), ':', 'Color', cP, 'LineWidth', 1.5)
yline(0, 'r--'); grid on; xlim(wRP([1 end]))
xlabel('\omega [rad/s]'); ylabel('Magnitud [dB]')
title('Robustez')
legend('H-inf |W_1S|+|W_3T|', 'PI+D |W_1S|+|W_3T|', 'H-inf |w_{iI}S|', 'PI+D |w_{iI}S|', 'Location', 'best')

% Fila 3: simulación no lineal (nominal y peor caso de ganancia baja)
nexttile([1 2])
plot(t, rad2deg(r), 'k--'); hold on
plot(t, rad2deg(TH(1,:)),  'Color', cH, 'LineWidth', 1.3)
plot(t, rad2deg(THp(1,:)), 'Color', cP, 'LineWidth', 1.3)
plot(t, rad2deg(TH(2,:)),  ':', 'Color', cH, 'LineWidth', 1.3)
plot(t, rad2deg(THp(2,:)), ':', 'Color', cP, 'LineWidth', 1.3)
grid on; xlabel('t [s]'); ylabel('\theta [deg]')
title('Simulación no lineal con prefiltro (con saturación y compensación de gravedad)')
legend('r', 'H-inf nominal', 'PI+D nominal', ['H-inf ' simCases(2).name], ['PI+D ' simCases(2).name], ...
       'Location', 'best')

nexttile
plot(t, TAU(1,:),  'Color', cH); hold on
plot(t, TAUp(1,:), 'Color', cP)
yline(tau_max, 'r--'); grid on
xlabel('t [s]'); ylabel('\tau_{real} [N m]')
title('Torque (nominal)')
legend('H-inf', 'PI+D', '\tau_{max}', 'Location', 'best')

%% ===================== funciones locales =====================
function [OS, ts] = stepMetrics(t, th_deg, prof, segTime, band)
    % OS: cuánto se pasa del valor final en la dirección del escalón [deg]
    % ts: tiempo desde el escalón hasta quedar dentro de +/- band [s]
    n = numel(prof); OS = zeros(1, n); ts = zeros(1, n);
    for j = 2:n
        sel = t >= (j-1)*segTime & t < j*segTime;
        tt  = t(sel) - (j-1)*segTime;  y = th_deg(sel);
        dirn  = sign(prof(j) - prof(j-1));
        OS(j) = max(0, max(dirn*(y - prof(j))));
        out   = find(abs(y - prof(j)) > band, 1, 'last');
        if isempty(out), ts(j) = 0;
        elseif out == numel(y), ts(j) = inf;
        else, ts(j) = tt(out + 1);
        end
    end
end

function out = ternary(c, a, b)
    if c, out = a; else, out = b; end
end
