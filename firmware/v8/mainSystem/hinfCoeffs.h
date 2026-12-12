#ifndef HINFCOEFFS_H
#define HINFCOEFFS_H

// ===========================================================================
// ARCHIVO GENERADO por python/analisis/hinf_coeficientes.py -- no editar a mano.
// Controladores H-infinito discretizados por ZOH. Juego i -> comando C<i+1>:
//   skst (Hinf_SKST.m, k0 = 0), dido (Hinf_dido.m), retardo (dido + motor de 50 ms).
//
//   e  = ref - theta                [rad]
//   uK = D*e + cS*xs + CF . xf      [N m]
//   xs <- aS*xs + bS*e              (modo lento, casi integrador: lleva anti-windup)
//   xf <- AF*xf + BF*e              (resto de K, forma modal real)
//   tau = mgl*sin(theta) + k0*e + uK
//   prefiltro de referencia: ordenPrefiltro polos iguales en -1/tauPrefiltro
//
// Los coeficientes solo valen para el Ts con el que se discretizaron (tsDiseno).
// ===========================================================================

#define HINF_MAX_FAST 4

struct HinfCoeffs {
    const char* nombre;
    float tsDiseno;                          // [s]
    float k0;                                // resorte virtual mgl*cos(th0) [N m/rad]
    float D;                                 // ganancia directa [N m/rad]
    float aS, bS, cS;                        // modo lento
    int nF;                                  // orden de la parte rapida (<= HINF_MAX_FAST)
    float AF[HINF_MAX_FAST][HINF_MAX_FAST];
    float BF[HINF_MAX_FAST];
    float CF[HINF_MAX_FAST];
    float tauPrefiltro;                      // prefiltro de referencia en modo auto [s]
    int ordenPrefiltro;                      // 1: 1/(tau s+1)   2: 1/(tau s+1)^2
};

static const HinfCoeffs HINF_JUEGOS[] = {
    {   // Hinf_SKST.m: S/KS/T + perturbacion de entrada, sin resorte virtual
        "skst",
        4.000000000e-03f,   // tsDiseno [s]
        0.000000000e+00f,   // k0 resorte virtual [N m/rad]
        1.456565620e-02f,   // D [N m/rad]
        9.999520012e-01f, 3.999904002e-03f, 2.741076091e-03f,   // aS, bS, cS (modo lento)
        2,   // nF
        {
            {8.008991059e-01f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 9.613764056e-01f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f}
        },
        {-4.430931351e-03f, 1.205646123e-03f, 0.000000000e+00f, 0.000000000e+00f},
        {-7.653063456e-04f, -3.553453776e-01f, 0.000000000e+00f, 0.000000000e+00f},
        0.000000000e+00f,   // tauPrefiltro auto [s]
        1   // ordenPrefiltro (1 o 2 polos iguales)
    },
    {   // Hinf_dido.m tal cual (sin retardo del motor)
        "dido",
        4.000000000e-03f,   // tsDiseno [s]
        6.885875125e-03f,   // k0 resorte virtual [N m/rad]
        5.569600451e-02f,   // D [N m/rad]
        9.999880001e-01f, 3.999976000e-03f, 3.249282375e-02f,   // aS, bS, cS (modo lento)
        1,   // nF
        {
            {9.305323048e-01f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f}
        },
        {3.859397564e-03f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
        {-8.771040912e-01f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
        5.000000000e-01f,   // tauPrefiltro auto [s]
        1   // ordenPrefiltro (1 o 2 polos iguales)
    },
    {   // como dido + retardo de 50 ms del motor en la planta, w_b=2, w_bT=15
        "retardo",
        4.000000000e-03f,   // tsDiseno [s]
        6.885875125e-03f,   // k0 resorte virtual [N m/rad]
        5.940056161e-02f,   // D [N m/rad]
        9.999920000e-01f, 3.999984000e-03f, 2.029302244e-02f,   // aS, bS, cS (modo lento)
        2,   // nF
        {
            {9.272147325e-01f, 4.540406240e-02f, 0.000000000e+00f, 0.000000000e+00f},
            {-4.540406240e-02f, 9.272147325e-01f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
            {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f}
        },
        {6.523296699e-03f, 4.069287381e-03f, 0.000000000e+00f, 0.000000000e+00f},
        {-6.052833960e-01f, 9.904781785e-02f, 0.000000000e+00f, 0.000000000e+00f},
        5.000000000e-01f,   // tauPrefiltro auto [s]
        1   // ordenPrefiltro (1 o 2 polos iguales)
    }
};

static const int HINF_NUM_JUEGOS = sizeof(HINF_JUEGOS) / sizeof(HINF_JUEGOS[0]);

#endif
