%% Exporta el H-inf "rapido" (Hinf_SKST_rapido.m) para el firmware v9 (juego 'rapido' = comando C4)
%
%   Copia de la parte de DISEÑO de Hinf_SKST_rapido.m (MATLAB Drive, Aeropendulum/Hinf/theOldWay).
%   Si se cambian los pesos alla, cambiarlos tambien aqui.
%
%   Respecto al juego 'skst' (hinf_skst_exportar.m) cambia:
%     - wb1 = 2.5 rad/s y W2 x0.6 (relW2): rechaza perturbaciones de torque mas rapido
%     - A1 = 1e-4: el modo lento de K queda en ~2e-4 rad/s (casi integrador, K(0) grande)
%     - prefiltro de referencia 1/(tr s+1)^2 (2 GDL): quita el sobrepico de 1 GDL.
%       El firmware lo aplica con ordenPrefiltro = 2 y tauPrefiltro = tr_prefiltro.
%   Planta e incertidumbre como Hinf_SKST_conflict_copy_Anon_2026_12_12.m: mgl medido = 0.0099,
%   k = 0.8..1.2, tau_m = 50 ms, retardo 8 ms, friccion estatica 0.5 mN m en Wd.
%
%   tr: Hinf_SKST_rapido.m lo elige con un barrido (menor tr sin saturar y con OS < 5° en la
%   familia no lineal); el prototipo dio 0.5 s. Si al correr Hinf_SKST_rapido.m sale otro valor,
%   ponerlo en tr_ref.
%
%   Salida: hinf_skst_rapido_K.json (lo lee hinf_coeficientes.py, juego 'rapido').
%   El JSON que esta en el repo se genero con python-control (mismo diseño, hinfsyn de slycot);
%   este script lo reemplaza por el de MATLAB.
%
%   Uso (desde esta carpeta):
%       matlab -batch "hinf_skst_rapido_exportar"
%       uv run --python 3.12 --with control --with slycot python hinf_coeficientes.py

s = tf('s');
J   = 76.087e-6 + 13.282e-6 + 12e-3*6.8e-2^2 + 12e-3*159e-3^2;   % kg m^2
mgl = 0.0099;                                                     % N m (medido, igual que _mgl del firmware)
b   = 6.74e-4;                                                    % N m s/rad
tau_max = 0.01726;
tau_min = 0;

G    = ss(1/(J*s^2 + b*s));
eps0 = 1e-3;
Gsyn = ss(1/(J*(s + eps0)*(s + b/J)));

k_unc   = [0.8 1.2];
tau_m   = 0.05;

th_design = deg2rad(50);
dtau = @(th) min(mgl*sin(th) - tau_min, tau_max - mgl*sin(th));

% W1: desempeño
M1 = 1.5; A1 = 1e-4; wb1 = 2.5;
W1 = (s/M1 + wb1)/(s + wb1*A1);

% W2: esfuerzo (relajado)
r_step = deg2rad(20);
relW2 = 0.6;
wm = 1/(0.8*tau_m);  N = 10;
W2 = relW2 * (r_step/dtau(th_design)) * (s/wm + 1)/(s/(N*wm) + 1);

% W3: pico de T + roll-off
Mt = 1.5; wz3 = 25; At = 1e-1;
tau3 = (1/Mt)/wz3;
W3 = (tau3*s + 1/Mt)/(At*tau3*s + 1);

% Perturbacion de torque a la entrada: error de feedforward + friccion estatica
eps_max = (max(k_unc) - 1)*mgl;
Wd = eps_max + 0.5e-3;

Gd  = Gsyn;  Gd.InputName = 'ut';  Gd.OutputName = 'y';
WdB = tf(Wd); WdB.InputName = 'di'; WdB.OutputName = 'dt';
W1b = W1;    W1b.InputName = 'e';  W1b.OutputName = 'z1';
W2b = W2;    W2b.InputName = 'u';  W2b.OutputName = 'z2';
W3b = W3;    W3b.InputName = 'y';  W3b.OutputName = 'z3';
Pg  = connect(Gd, WdB, sumblk('ut = u + dt'), sumblk('e = r - y'), ...
              W1b, W2b, W3b, {'r','di','u'}, {'z1','z2','z3','e'});
[K, ~, gamma] = hinfsyn(Pg, 1, 1);
K = ss(K);

% Prefiltro (2 GDL)
tr_ref = 0.5;
F = 1/(tr_ref*s + 1)^2;

L = G*K;  T = feedback(L, 1);  S = feedback(1, L);
[Gm, Pm] = margin(L);
st0 = stepinfo(T,   'SettlingTimeThreshold', 0.0125);
stF = stepinfo(T*F, 'SettlingTimeThreshold', 0.0125);
fprintf(['gamma = %.3f, orden K = %d, K(0) = %.4g, GM = %.1f dB, PM = %.1f deg, Ms = %.2f\n' ...
         'escalon lineal: sin F OS = %.1f %%, ts = %.2f s | con F (tr = %.2f s) OS = %.1f %%, ts = %.2f s\n'], ...
        gamma, order(K), dcgain(K), 20*log10(Gm), Pm, norm(S, inf), ...
        st0.Overshoot, st0.SettlingTime, tr_ref, stF.Overshoot, stF.SettlingTime);
fprintf('polos de K: %s\n', mat2str(pole(K).', 4));

out = struct('nombre', 'rapido', 'origen', 'Hinf_SKST_rapido.m (wb1 = 2.5, W2 x0.6, A1 = 1e-4) via hinf_skst_rapido_exportar.m', ...
             'gamma', gamma, 'A', K.A, 'B', K.B, 'C', K.C, 'D', K.D, 'tr_prefiltro', tr_ref);
fid = fopen(fullfile(fileparts(mfilename('fullpath')), 'hinf_skst_rapido_K.json'), 'w');
fprintf(fid, '%s', jsonencode(out, 'PrettyPrint', true));
fclose(fid);
disp('Escrito hinf_skst_rapido_K.json');
