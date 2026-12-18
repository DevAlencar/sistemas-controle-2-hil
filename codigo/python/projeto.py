"""
Projeto do controlador discreto D(z) por emulação (Tustin).

Planta:            Gp(s) = 1 / (s (s + 1))
Especificações:    Mp <= 16,3 %   e   T_p = 1 s   (degrau unitário)
Período:           T_s = 0,05 s

Este módulo concentra TODO o projeto (Etapa 1) e as funções reutilizadas
pelos demais scripts (simulação de referência, planta HIL e comparação).
"""
from __future__ import annotations

import json
from dataclasses import dataclass, asdict
from pathlib import Path

import numpy as np
import control as ct

# ---------------------------------------------------------------------------
# Parâmetros do problema
# ---------------------------------------------------------------------------
TS = 0.05            # período de amostragem T_s [s]
MP_ESPEC = 0.163     # sobressinal máximo (fração)
TP_ESPEC = 1.0       # tempo de pico T_p [s]
U_MAX = 15.0         # limite do atuador virtual (saturação) [unid. de controle]

RAIZ = Path(__file__).resolve().parents[2]
DIR_FIG = RAIZ / "relatorio" / "img"
DIR_DADOS = RAIZ / "codigo" / "dados"
DIR_FIRMWARE = RAIZ / "codigo" / "firmware" / "hil_controlador"

GP_S = ct.tf([1.0], [1.0, 1.0, 0.0])   # Gp(s) = 1/(s^2 + s)


# ---------------------------------------------------------------------------
# 1) Especificações -> polos dominantes desejados
# ---------------------------------------------------------------------------
def polos_desejados(mp: float = MP_ESPEC, tp: float = TP_ESPEC):
    """zeta a partir de Mp; omega_d = pi/T_p; omega_n = omega_d/sqrt(1-zeta^2)."""
    ln_mp = np.log(mp)
    zeta = -ln_mp / np.sqrt(np.pi**2 + ln_mp**2)
    wd = np.pi / tp
    wn = wd / np.sqrt(1.0 - zeta**2)
    sd = complex(-zeta * wn, wd)
    return zeta, wn, wd, sd


# ---------------------------------------------------------------------------
# 2) Discretização da planta com ZOH (forma analítica)
# ---------------------------------------------------------------------------
def gp_z_analitica(ts: float = TS) -> ct.TransferFunction:
    """
    Gp(z) = (1 - z^-1) Z{ Gp(s)/s } = (1 - z^-1) Z{ 1/(s^2 (s+1)) }

             (T - 1 + e^-T) z + (1 - e^-T - T e^-T)
    Gp(z) = ----------------------------------------
                      (z - 1)(z - e^-T)
    """
    a = np.exp(-ts)
    b1 = ts - 1.0 + a
    b0 = 1.0 - a - ts * a
    return ct.tf([b1, b0], np.polymul([1.0, -1.0], [1.0, -a]), ts)


# ---------------------------------------------------------------------------
# 3) Projeto em s (avanço de fase) e emulação por Tustin
# ---------------------------------------------------------------------------
@dataclass
class Projeto:
    ts: float
    zeta: float
    wn: float
    wd: float
    sd_real: float
    sd_imag: float
    zd_real: float
    zd_imag: float
    considera_zoh: bool
    a: float            # zero do avanço em s (cancela o polo s = -1)
    b: float            # polo do avanço em s
    K: float            # ganho do avanço em s
    phi_zoh_graus: float
    b0: float           # D(z) = (b0 + b1 z^-1) / (1 + a1 z^-1)
    b1: float
    a1: float
    zero_z: float
    polo_z: float


def projeta_avanco(considera_zoh: bool = True, ts: float = TS) -> Projeto:
    """
    C(s) = K (s + a)/(s + b), com a = 1 (cancelamento do polo da planta).

    Se considera_zoh=True, o atraso de meio período introduzido pelo ZOH é
    modelado pelo aproximante de Padé [0/1] (atraso de 1ª ordem)
        G_h(s) ~ e^{-s T/2} ~ (2/T) / (s + 2/T),
    e o polo b é obtido pela condição de ângulo aplicada a
        L(s) = C(s) G_h(s) Gp(s)  em  s = s_d.
    O ganho K vem da condição de módulo |L(s_d)| = 1.
    """
    zeta, wn, wd, sd = polos_desejados()
    a = 1.0
    gh = (2.0 / ts) / (sd + 2.0 / ts) if considera_zoh else 1.0
    # Com o zero em -1 cancelando o polo da planta, restam: 1/s, G_h e 1/(s+b)
    # Condição de ângulo: ang(G_h) - ang(s_d) - ang(s_d + b) = -180°
    phi_restante = np.angle(gh) - np.angle(sd)
    theta_b = phi_restante + np.pi           # ângulo exigido de (s_d + b)
    b = -sd.real + sd.imag / np.tan(theta_b)
    K = 1.0 / abs(gh / (sd * (sd + b)))

    C = ct.tf([K, K * a], [1.0, b])
    D = ct.c2d(C, ts, method="tustin")
    num = np.asarray(D.num[0][0], float)
    den = np.asarray(D.den[0][0], float)
    num, den = num / den[0], den / den[0]
    zd = np.exp(sd * ts)
    return Projeto(
        ts=ts, zeta=zeta, wn=wn, wd=wd, sd_real=sd.real, sd_imag=sd.imag,
        zd_real=zd.real, zd_imag=zd.imag, considera_zoh=considera_zoh,
        a=a, b=b, K=K, phi_zoh_graus=float(np.degrees(np.angle(gh))),
        b0=num[0], b1=num[1], a1=den[1],
        zero_z=-num[1] / num[0], polo_z=-den[1],
    )


def d_z(p: Projeto) -> ct.TransferFunction:
    return ct.tf([p.b0, p.b1], [1.0, p.a1], p.ts)


def c_s(p: Projeto) -> ct.TransferFunction:
    return ct.tf([p.K, p.K * p.a], [1.0, p.b])


# ---------------------------------------------------------------------------
# 4) Simulação da referência ideal (malha discreta D(z) Gp(z))
#    Implementa a MESMA equação a diferenças do firmware, com saturação.
# ---------------------------------------------------------------------------
def simula_malha_discreta(p: Projeto, r: np.ndarray, u_max: float = U_MAX,
                          d: np.ndarray | None = None, estado_saturado: bool = False):
    """
    Planta: y[k+1] = -a1p y[k] - a0p y[k-1] + b1p u[k] + b0p u[k-1]  (Gp(z))
    Controlador: u[k] = -a1 u[k-1] + b0 e[k] + b1 e[k-1], saturado em +-u_max.
    d: perturbação somada à entrada da planta (opcional).
    estado_saturado: se True, u[k-1] do controlador é o valor saturado; se False
    (padrão, igual ao firmware), é o valor calculado antes da saturação.
    """
    gz = gp_z_analitica(p.ts)
    nb = np.asarray(gz.num[0][0], float)
    na = np.asarray(gz.den[0][0], float)
    n = len(r)
    d = np.zeros(n) if d is None else d
    y = np.zeros(n + 1)
    u = np.zeros(n)
    up = np.zeros(n)
    e_ant = u_ant = 0.0
    for k in range(n):
        e = r[k] - y[k]
        uc = -p.a1 * u_ant + p.b0 * e + p.b1 * e_ant
        uk = float(np.clip(uc, -u_max, u_max))
        u[k] = uk
        up[k] = uk + d[k]            # entrada efetiva da planta (u + perturbação)
        # equação a diferenças de Gp(z): na = [1, na1, na2], nb = [nb1, nb2]
        y[k + 1] = (-na[1] * y[k] - (na[2] * y[k - 1] if k >= 1 else 0.0)
                    + nb[0] * up[k] + (nb[1] * up[k - 1] if k >= 1 else 0.0))
        e_ant, u_ant = e, (uk if estado_saturado else uc)
    return y[:n], u


# ---------------------------------------------------------------------------
# 5) Extração automática de métricas
# ---------------------------------------------------------------------------
def metricas(t: np.ndarray, y: np.ndarray, ref: float = 1.0, faixa: float = 0.02):
    """
    Métricas de um degrau de y[0] para a referência `ref`.

    O valor final adotado é a própria referência `ref` (e não a média da saída),
    pois a malha é do tipo 1. Com amplitude A = ref - y0:
      Mp     = (y_max - ref)/(ref - y0) * 100 %  (sobre a resposta normalizada);
      T_p    = instante do pico; nan se não houver sobressinal (Mp == 0);
      T_r    = tempo de subida 10-90 % de A (interpolação linear); nan se a
               resposta não cruzar algum dos níveis na janela;
      T_acom = primeiro instante a partir do qual |y - ref| <= faixa*|ref - y0|
               (faixa de +-2 % relativa à amplitude do degrau, em torno de ref);
      ess    = ref - média dos últimos 10 % das amostras.
    Se |A| < 1e-12 (sem degrau), todas as métricas são nan.
    """
    y = np.asarray(y, float)
    t = np.asarray(t, float)
    nan = float("nan")
    y0 = y[0]
    amp = ref - y0
    if abs(amp) < 1e-12:
        return {"Mp_pct": nan, "Tp_s": nan, "Tr_s": nan, "Tacom_s": nan, "ess": nan}
    yn = (y - y0) / amp                       # resposta normalizada 0 -> 1
    ipk = int(np.argmax(yn))
    mp = max(0.0, (yn[ipk] - 1.0) * 100.0)
    tp = t[ipk] - t[0] if mp > 0.0 else nan

    def cruza(nivel):
        acima = yn >= nivel
        if not acima.any():
            return nan                       # nível nunca atingido
        i = int(np.argmax(acima))
        if i == 0:
            return t[0]
        return t[i - 1] + (nivel - yn[i - 1]) * (t[i] - t[i - 1]) / (yn[i] - yn[i - 1])

    tr = cruza(0.9) - cruza(0.1)
    fora = np.where(np.abs(yn - 1.0) > faixa)[0]
    if len(fora) == 0:
        tacom = t[0]
    elif fora[-1] + 1 < len(t):
        tacom = t[fora[-1] + 1]
    else:
        tacom = nan
    n_final = max(1, int(0.1 * len(y)))
    ess = ref - np.mean(y[-n_final:])
    return {"Mp_pct": mp, "Tp_s": tp, "Tr_s": tr, "Tacom_s": tacom - t[0],
            "ess": ess}


def salva_json(obj, nome: str):
    """Salva em codigo/dados/. Valores nan são gravados como NaN (json.dump aceita)."""
    DIR_DADOS.mkdir(parents=True, exist_ok=True)
    with open(DIR_DADOS / nome, "w", encoding="utf-8") as f:
        json.dump(obj, f, indent=2, ensure_ascii=False, default=float)


def gera_header_firmware(p: Projeto):
    """Gera controller_params.h com os coeficientes da equação a diferenças."""
    DIR_FIRMWARE.mkdir(parents=True, exist_ok=True)
    txt = f"""// Arquivo GERADO AUTOMATICAMENTE por codigo/python/projeto.py -- não editar.
// D(z) = (B0 + B1 z^-1) / (1 + A1 z^-1)   (avanço por emulação Tustin, Ts = {p.ts} s)
// u[k] = -A1*u[k-1] + B0*e[k] + B1*e[k-1]
#ifndef CONTROLLER_PARAMS_H
#define CONTROLLER_PARAMS_H

#define TS_S    {p.ts:.6f}f
#define TS_MS   {int(round(p.ts * 1000))}
#define CTRL_B0 {p.b0:.9f}f
#define CTRL_B1 {p.b1:.9f}f
#define CTRL_A1 {p.a1:.9f}f
#define U_MAX   {U_MAX:.3f}f

#endif
"""
    (DIR_FIRMWARE / "controller_params.h").write_text(txt, encoding="utf-8")


if __name__ == "__main__":
    for zoh in (False, True):
        p = projeta_avanco(zoh)
        print(json.dumps(asdict(p), indent=2))
