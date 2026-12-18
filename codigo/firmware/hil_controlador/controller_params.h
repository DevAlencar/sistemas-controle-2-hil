// Arquivo GERADO AUTOMATICAMENTE por codigo/python/projeto.py -- não editar.
// D(z) = (B0 + B1 z^-1) / (1 + A1 z^-1)   (avanço por emulação Tustin, Ts = 0.05 s)
// u[k] = -A1*u[k-1] + B0*e[k] + B1*e[k-1]
#ifndef CONTROLLER_PARAMS_H
#define CONTROLLER_PARAMS_H

#define TS_S    0.050000f
#define TS_MS   50
#define CTRL_B0 12.376716260f
#define CTRL_B1 -11.772974003f
#define CTRL_A1 -0.818602037f
#define U_MAX   15.000f

#endif
