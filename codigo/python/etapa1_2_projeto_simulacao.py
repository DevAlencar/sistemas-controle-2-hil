"""
Etapas 1 e 2 -- Projeto do controlador discreto e resposta temporal de referência.

Gera (em relatorio/img/):
  fig_pz_planta.pdf      polos e zeros de Gp(z)
  fig_lgr_z.pdf          lugar das raízes de D(z)Gp(z) no plano z
  fig_bode.pdf           resposta em frequência de malha aberta (margens)
  fig_degrau_ideal.pdf   resposta ao degrau (y e u) da malha discreta
  fig_emulacao_ingenua.pdf  efeito de ignorar o ZOH no projeto por emulação
Gera (em codigo/dados/):
  projeto.json, metricas_ideal.json, resposta_ideal.csv
Gera (em codigo/firmware/hil_controlador/):
  controller_params.h

Uso:  python etapa1_2_projeto_simulacao.py
"""
from dataclasses import asdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import control as ct

import estilo
from estilo import AZUL, LARANJA, AQUA, CINZA, CINZA_CLARO, num
from projeto import (TS, U_MAX, GP_S, DIR_FIG, DIR_DADOS, polos_desejados,
                     gp_z_analitica, projeta_avanco, d_z, c_s,
                     simula_malha_discreta, metricas, salva_json,
                     gera_header_firmware)

estilo.aplica()
DIR_FIG.mkdir(parents=True, exist_ok=True)
DIR_DADOS.mkdir(parents=True, exist_ok=True)


def circulo_unitario(ax):
    th = np.linspace(0, 2 * np.pi, 400)
    ax.plot(np.cos(th), np.sin(th), color=CINZA, lw=0.8, ls="--", label="Círculo unitário")
    ax.set_aspect("equal")
    ax.axhline(0, color=CINZA_CLARO, lw=0.6)
    ax.axvline(0, color=CINZA_CLARO, lw=0.6)


def curva_zeta_z(zeta, ts):
    """Lugar geométrico de amortecimento constante no plano z (semiplano superior)."""
    wn = np.linspace(0, np.pi / (ts * np.sqrt(1 - zeta**2)), 400)
    s = -zeta * wn + 1j * wn * np.sqrt(1 - zeta**2)
    z = np.exp(s * ts)
    return z


def main():
    zeta, wn, wd, sd = polos_desejados()
    zd = np.exp(sd * TS)
    print(f"zeta = {zeta:.4f}, wn = {wn:.4f} rad/s, wd = {wd:.4f} rad/s")
    print(f"s_d = {sd:.4f}   ->   z_d = e^(s_d Ts) = {zd:.5f}")

    # --- Planta discreta: analítica x python-control -----------------------
    gz = gp_z_analitica(TS)
    gz_ct = ct.c2d(GP_S, TS, method="zoh")
    print("Gp(z) analítica:", gz)
    print("Gp(z) c2d     :", gz_ct)
    assert np.allclose(np.asarray(gz.num[0][0]).ravel(),
                       np.asarray(gz_ct.num[0][0]).ravel(), atol=1e-12)
    assert np.allclose(np.asarray(gz.den[0][0]).ravel(),
                       np.asarray(gz_ct.den[0][0]).ravel(), atol=1e-12)

    # --- Projeto ------------------------------------------------------------
    p_ing = projeta_avanco(considera_zoh=False)
    p = projeta_avanco(considera_zoh=True)
    for nome, pp in (("ingênuo", p_ing), ("com ZOH", p)):
        print(f"[{nome}] C(s) = {pp.K:.4f} (s+{pp.a:.0f})/(s+{pp.b:.4f}) | "
              f"D(z) = ({pp.b0:.5f} + {pp.b1:.5f} z^-1)/(1 + {pp.a1:.5f} z^-1)")

    D = d_z(p)
    L = D * gz
    T = ct.feedback(L, 1)
    polos_mf = ct.poles(T)
    zeros_mf = ct.zeros(T)
    print("Polos MF:", np.round(polos_mf, 5), " |z| =", np.round(np.abs(polos_mf), 5))
    print("Zeros MF:", np.round(zeros_mf, 5))

    # --- Fig: polos e zeros da planta -------------------------------------
    # Painel da esquerda: plano z completo; da direita: detalhe perto de z = 1,
    # onde os polos z = 1 e z = e^-Ts = 0,951 ficam visualmente separados.
    pz, zz = ct.poles(gz), ct.zeros(gz)
    fig, axs = plt.subplots(1, 2, figsize=(6.4, 3.4),
                            gridspec_kw={"width_ratios": [1, 1]})
    for ax in axs:
        circulo_unitario(ax)
        ax.plot(pz.real, pz.imag, "x", color=AZUL, ms=9, mew=2, label="Polos de $G_p(z)$")
        ax.plot(zz.real, zz.imag, "o", color=LARANJA, ms=8, mfc="none", mew=1.8,
                label="Zero de $G_p(z)$")
        ax.set_xlabel("Re{z}")
    axs[0].set_ylabel("Im{z}")
    axs[0].set_xlim(-1.25, 1.25)
    axs[0].set_ylim(-1.25, 1.25)
    axs[0].set_title("Plano z completo")
    ax = axs[1]
    ax.set_aspect("auto")
    ax.set_xlim(0.93, 1.015)
    ax.set_ylim(-0.03, 0.03)
    ax.set_title("Detalhe próximo a z = 1")
    for zp, txt in ((1.0, "z = 1"), (np.exp(-TS), f"z = {num(np.exp(-TS), 3)}")):
        ax.annotate(txt, xy=(zp, 0.002), xytext=(zp, 0.008), fontsize=8, ha="center")
    # retângulo da região ampliada no painel completo
    axs[0].add_patch(plt.Rectangle((0.93, -0.03), 0.085, 0.06, fill=False,
                                   ec="#333333", lw=0.7))
    estilo.virgula(*axs)
    h, l = axs[0].get_legend_handles_labels()
    fig.legend(h, l, loc="lower center", ncol=3, bbox_to_anchor=(0.5, -0.02))
    fig.subplots_adjust(bottom=0.24, wspace=0.35)
    fig.savefig(DIR_FIG / "fig_pz_planta.pdf")
    plt.close(fig)

    # --- Fig: lugar das raízes em z -----------------------------------------
    # L(z) = k * D_n(z) Gp(z), com D_n = D/K_d normalizado; varre-se o ganho.
    num_L = np.polymul([p.b0, p.b1], np.asarray(gz.num[0][0], float))
    den_L = np.polymul([1.0, p.a1], np.asarray(gz.den[0][0], float))
    ks = np.concatenate([np.linspace(0, 0.05, 300), np.logspace(np.log10(0.05), 2.5, 2500)])
    ramos = np.array([np.sort_complex(np.roots(np.polyadd(den_L, k * num_L))) for k in ks])
    fig, axs = plt.subplots(1, 2, figsize=(6.6, 3.4))
    for ax, lim in zip(axs, ((-1.6, 1.25, -1.4, 1.4), (0.75, 1.03, -0.05, 0.25))):
        circulo_unitario(ax)
        for j in range(ramos.shape[1]):
            ax.plot(ramos[:, j].real, ramos[:, j].imag, ".", color=AZUL, ms=1.2)
        zc = curva_zeta_z(zeta, TS)
        ax.plot(zc.real, zc.imag, color=AQUA, lw=1.2, label=r"$\zeta = 0{,}5$")
        ax.plot(zc.real, -zc.imag, color=AQUA, lw=1.2)
        pol = np.roots(den_L)
        zer = np.roots(num_L)
        ax.plot(pol.real, pol.imag, "x", color="#333333", ms=8, mew=1.6, label="Polos MA")
        ax.plot(zer.real, zer.imag, "o", color="#333333", ms=7, mfc="none", mew=1.4,
                label="Zeros MA")
        ax.plot(polos_mf.real, polos_mf.imag, "s", color=LARANJA, ms=6,
                label="Polos MF (k = 1)")
        ax.plot([zd.real], [zd.imag], "*", color=AMARELO_SAFE, ms=11, mec="#333333",
                mew=0.5, label="$z_d$ desejado")
        ax.set_xlim(lim[0], lim[1])
        ax.set_ylim(lim[2], lim[3])
        ax.set_xlabel("Re{z}")
    axs[0].set_ylabel("Im{z}")
    axs[0].set_title("Plano z completo")
    axs[1].set_title("Detalhe próximo a z = 1")
    axs[1].set_aspect("auto")
    estilo.virgula(*axs)
    # legenda única abaixo dos dois painéis (não cobre os rótulos "Re{z}")
    h, l = axs[0].get_legend_handles_labels()
    fig.legend(h, l, loc="lower center", ncol=3, bbox_to_anchor=(0.5, -0.03))
    fig.subplots_adjust(bottom=0.27, wspace=0.3)
    fig.savefig(DIR_FIG / "fig_lgr_z.pdf")
    plt.close(fig)

    # --- Fig: Bode de malha aberta ------------------------------------------
    w = np.logspace(-1.5, np.log10(0.97 * np.pi / TS), 800)
    resp = L(np.exp(1j * w * TS))
    mag = 20 * np.log10(np.abs(resp))
    fase = np.degrees(np.unwrap(np.angle(resp)))
    gm, pm, wcg, wcp = ct.margin(L)
    print(f"MG = {20*np.log10(gm):.2f} dB em {wcg:.3f} rad/s ; Mphi = {pm:.2f}° em {wcp:.3f} rad/s")
    resp_s = (c_s(p) * GP_S)(1j * w)
    fig, axs = plt.subplots(2, 1, figsize=(6.4, 4.4), sharex=True)
    axs[0].semilogx(w, mag, color=AZUL, label="$D(z)G_p(z)$")
    axs[0].semilogx(w, 20 * np.log10(np.abs(resp_s)), color=CINZA, ls="--", lw=1.1,
                    label="$C(s)G_p(s)$ (contínuo)")
    axs[0].axhline(0, color=CINZA, lw=0.7)
    axs[0].set_ylabel("Módulo [dB]")
    axs[0].legend(loc="upper right")
    axs[1].semilogx(w, fase, color=AZUL)
    axs[1].semilogx(w, np.degrees(np.unwrap(np.angle(resp_s))), color=CINZA, ls="--", lw=1.1)
    axs[1].axhline(-180, color=CINZA, lw=0.7)
    axs[1].axvline(wcp, color=LARANJA, lw=0.8, ls=":")
    axs[1].annotate(f"$M_\\phi$ = {num(pm, 1)}°\n($\\omega_c$ = {num(wcp, 2)} rad/s)",
                    xy=(wcp, -180 + pm), xytext=(wcp * 2.2, -120),
                    arrowprops=dict(arrowstyle="->", color="#555555", lw=0.7), fontsize=8)
    axs[1].set_ylabel("Fase [°]")
    axs[1].set_xlabel("Frequência $\\omega$ [rad/s]  (até $\\omega_s/2 = \\pi/T_s$)")
    estilo.virgula(*axs, eixos="y")
    fig.savefig(DIR_FIG / "fig_bode.pdf")
    plt.close(fig)

    # --- Etapa 2: resposta ao degrau (referência ideal) ----------------------
    # horizonte de 8 s: mesma janela do ensaio HIL do degrau (Etapa 3), para
    # que e_ss (média dos últimos 10 % das amostras) seja comparável.
    n = int(round(8.0 / TS)) + 1
    t = np.arange(n) * TS
    r = np.ones(n)
    y, u = simula_malha_discreta(p, r)
    # verificação cruzada com python-control (sem saturação)
    _, y_ct = ct.step_response(T, t)
    print("Máx |y_eqdif - y_ct| =", np.max(np.abs(y - y_ct)))
    m = metricas(t, y)
    m_ct = metricas(t, y_ct)
    print("Métricas (eq. a diferenças):", m)
    print("Métricas (python-control)  :", m_ct)
    y_ing, u_ing = simula_malha_discreta(p_ing, r)
    m_ing = metricas(t, y_ing)
    print("Métricas emulação ingênua  :", m_ing)
    # resposta contínua ideal (C(s) Gp(s)), para referência
    tc = np.linspace(0, t[-1], 2000)
    _, yc = ct.step_response(ct.feedback(c_s(p) * GP_S, 1), tc)
    m_c = metricas(tc, yc)

    fig, axs = plt.subplots(2, 1, figsize=(6.4, 4.8), sharex=True,
                            gridspec_kw={"height_ratios": [3, 2]})
    ax = axs[0]
    ax.axhspan(0.98, 1.02, color=AQUA, alpha=0.12, lw=0, label="Faixa ±2 %")
    ax.step(t, r, where="post", color=CINZA, lw=1.0, ls="--", label="$r[k]$")
    ax.plot(t, y, "o-", color=AZUL, ms=2.5, lw=1.2, label="$y[k]$ (malha discreta)")
    ax.axhline(1 + 0.163, color=LARANJA, lw=0.8, ls=":", label="Limite $M_p$ = 16,3 %")
    ipk = int(np.argmax(y))
    ax.annotate(f"$M_p$ = {num(m['Mp_pct'])} %\n$T_p$ = {num(m['Tp_s'])} s",
                xy=(t[ipk], y[ipk]), xytext=(t[ipk] + 0.6, y[ipk] + 0.02),
                arrowprops=dict(arrowstyle="->", color="#555555", lw=0.7), fontsize=8)
    ax.annotate(f"$T_{{acom}}$ = {num(m['Tacom_s'])} s", xy=(m["Tacom_s"], 1.0),
                xytext=(m["Tacom_s"] + 0.5, 0.75),
                arrowprops=dict(arrowstyle="->", color="#555555", lw=0.7), fontsize=8)
    ax.set_ylabel("Saída")
    ax.set_ylim(-0.05, 1.3)
    ax.legend(loc="lower right", ncol=2)
    ax = axs[1]
    ax.step(t, u, where="post", color=LARANJA, lw=1.3, label="$u[k]$")
    ax.axhline(U_MAX, color=CINZA, lw=0.7, ls="--")
    ax.axhline(-U_MAX, color=CINZA, lw=0.7, ls="--", label=f"Saturação ±{U_MAX:.0f}")
    ax.set_ylabel("Controle $u[k]$")
    ax.set_xlabel("Tempo [s]")
    ax.legend(loc="upper right")
    estilo.virgula(*axs)
    fig.savefig(DIR_FIG / "fig_degrau_ideal.pdf")
    plt.close(fig)

    # --- Fig: emulação ingênua x emulação com ZOH ---------------------------
    fig, ax = plt.subplots(figsize=(6.4, 3.3))
    ax.plot(tc, yc, color=CINZA, lw=1.1, ls="--", label="Contínuo $C(s)G_p(s)$")
    ax.plot(t, y_ing, ".-", color=LARANJA, ms=3, lw=1.1,
            label=f"Tustin sem compensar ZOH ($M_p$ = {num(m_ing['Mp_pct'], 1)} %)")
    ax.plot(t, y, ".-", color=AZUL, ms=3, lw=1.1,
            label=f"Tustin com Padé [0/1] do ZOH ($M_p$ = {num(m['Mp_pct'], 1)} %)")
    ax.axhline(1.163, color=CINZA, lw=0.7, ls=":")
    ax.set_xlabel("Tempo [s]")
    ax.set_ylabel("Saída $y$")
    ax.set_ylim(-0.05, 1.3)
    ax.legend(loc="lower right")
    estilo.virgula(ax)
    fig.savefig(DIR_FIG / "fig_emulacao_ingenua.pdf")
    plt.close(fig)

    # --- Persistência ---------------------------------------------------------
    salva_json({"projeto": asdict(p), "projeto_ingenuo": asdict(p_ing),
                "Gp_z": {"num": np.asarray(gz.num[0][0], float).tolist(),
                         "den": np.asarray(gz.den[0][0], float).tolist()},
                "polos_mf": [[c.real, c.imag] for c in polos_mf],
                "zeros_mf": [[c.real, c.imag] for c in zeros_mf],
                "margens": {"MG_dB": 20 * np.log10(gm), "w_cg": wcg, "Mphi_graus": pm,
                            "w_cp": wcp},
                "u_max": U_MAX}, "projeto.json")
    salva_json({"ideal": m, "python_control": m_ct, "ingenuo": m_ing,
                "continuo": m_c, "u0": float(u[0]), "u_pico": float(np.max(np.abs(u)))},
               "metricas_ideal.json")
    np.savetxt(DIR_DADOS / "resposta_ideal.csv", np.column_stack([np.arange(n), t, r, y, u]),
               delimiter=",", header="k,t,r,y,u", comments="", fmt="%.8g")
    gera_header_firmware(p)
    print("Figuras em", DIR_FIG)


AMARELO_SAFE = "#f2a600"

if __name__ == "__main__":
    main()
