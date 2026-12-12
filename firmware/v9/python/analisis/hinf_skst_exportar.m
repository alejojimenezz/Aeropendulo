%% Exporta el H-inf S/KS/T + perturbacion de entrada (Hinf_SKST.m) para el firmware v8
%
%   Copia de la parte de DISEÑO de Hinf_SKST.m (MATLAB Drive, Aeropendulum/Hinf/theOldWay),
%   designMode = 'inputDist'. Si se cambian los pesos alla, cambiarlos tambien aqui.
%   Sincronizado con Hinf_SKST.m del 2026-12-12 03:45 (r_step = 20 deg, sin prefiltro).
%
%   Salida: hinf_skst_K.json (junto a este archivo) con K(s) en espacio de estados. Lo lee
%   hinf_coeficientes.py, que separa, discretiza y escribe mainSystem/plantController.h (juego
%   'skst' = comando C1). Sin prefiltro (1 GDL): tr_prefiltro = 0 en el JSON, asi que con
%   W auto el firmware tampoco filtra la referencia para este juego.
%
%   Uso (desde esta carpeta):
%       matlab -batch "hinf_skst_exportar"
%       uv run --with control --with slycot python hinf_coeficientes.py

s = tf('s');
J   = 76.087e-6 + 13.282e-6 + 12e-3*6.8e-2^2 + 12e-3*159e-3^2;   % kg m^2
mgl = (12e-3*159e-3 - 12e-3*6.8e-2)*9.81;                         % N m
b   = 6.74e-4;                                                    % N m s/rad
tau_max = 0.01726;
tau_min = 0;

G    = ss(1/(J*s^2 + b*s));
eps0 = 1e-3;
Gsyn = ss(1/(J*(s + eps0)*(s + b/J)));

k_unc   = [0.85 1.15];
tau_m   = 0.04;
theta_d = 0.005;

th_design = deg2rad(50);
dtau = @(th) min(mgl*sin(th) - tau_min, tau_max - mgl*sin(th));

% W1: desempeño
M1 = 3; resEncoder = 0.3; theta_step = 30;
A1 = resEncoder/theta_step; wb1 = 1.2;
W1 = (s/M1 + wb1)/(s + wb1*A1);

% W2: esfuerzo
r_step = deg2rad(20);
W2 = tf(r_step/dtau(th_design));

% W3: robustez (wI)
r0 = 0.16; tauU = tau_m + theta_d; r_inf = 2.5;
W3 = (tauU*s + r0)/((tauU/r_inf)*s + 1);

% Sintesis con perturbacion de torque a la entrada
eps_max = (max(k_unc) - 1)*mgl;
Wd = eps_max;
Gd  = Gsyn;  Gd.InputName = 'ut';  Gd.OutputName = 'y';
WdB = tf(Wd); WdB.InputName = 'di'; WdB.OutputName = 'dt';
W1b = W1;    W1b.InputName = 'e';  W1b.OutputName = 'z1';
W2b = W2;    W2b.InputName = 'u';  W2b.OutputName = 'z2';
W3b = W3;    W3b.InputName = 'y';  W3b.OutputName = 'z3';
Pg  = connect(Gd, WdB, sumblk('ut = u + dt'), sumblk('e = r - y'), ...
              W1b, W2b, W3b, {'r','di','u'}, {'z1','z2','z3','e'});
[K, ~, gamma] = hinfsyn(Pg, 1, 1);
K = ss(K);

% Lazo con la planta real (igual que Hinf_SKST.m). 1 GDL: sin prefiltro.
L = G*K;  T = feedback(L, 1);  S = feedback(1, L);
[Gm, Pm] = margin(L);
st0 = stepinfo(T, 'SettlingTimeThreshold', 0.0125);
tr_ref = 0;

fprintf('gamma = %.3f, orden K = %d, K(0) = %.4g, GM = %.1f dB, PM = %.1f deg, Ms = %.2f, escalon lineal: OS = %.1f %%, ts = %.2f s\n', ...
        gamma, order(K), dcgain(K), 20*log10(Gm), Pm, norm(S, inf), st0.Overshoot, st0.SettlingTime);
fprintf('polos de K: %s\n', mat2str(pole(K).', 4));

out = struct('nombre', 'skst', 'origen', 'Hinf_SKST.m (designMode = inputDist)', ...
             'gamma', gamma, 'A', K.A, 'B', K.B, 'C', K.C, 'D', K.D, 'tr_prefiltro', tr_ref);
fid = fopen(fullfile(fileparts(mfilename('fullpath')), 'hinf_skst_K.json'), 'w');
fprintf(fid, '%s', jsonencode(out, 'PrettyPrint', true));
fclose(fid);
disp('Escrito hinf_skst_K.json');
