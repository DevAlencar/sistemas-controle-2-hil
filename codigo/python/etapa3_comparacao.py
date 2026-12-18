"""
Etapa 3 -- Comparação entre a saída real (HIL, controlador no Arduino) e a
resposta ideal da Etapa 2. Lê os CSV gerados por hil_planta.py.

Gera (em relatorio/img/):
  fig_hil_degrau.pdf          y e u: HIL x ideal (degrau unitário) + erro
  fig_hil_setpoint.pdf        experimento com mudanças de setpoint e perturbação
  fig_hil_saturacao.pdf       efeito da saturação no estado do controlador
  fig_hil_temporizacao.pdf    latência tick->atuação e período medido no PC
Gera (em codigo/dados/): metricas_hil.json

Lê também, se existirem, os arquivos <ensaio>_stats.json gravados por hil_planta.py
(erros de quadro e tempo de resposta 'U'->'Y' no PC); se faltarem, emite aviso.

O ensaio hil_setpoint_perturbacao_estado_saturado.csv deve ser obtido com o firmware
compilado com -DESTADO_SATURADO=1 (mesmo perfil e perturbação do Experimento 2).

Uso:  python etapa3_comparacao.py
"""
import csv
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import estilo
from estilo import AZUL, LARANJA, AQUA, CINZA, num
from projeto import (TS, U_MAX, DIR_FIG, DIR_DADOS, projeta_avanco,
                     simula_malha_discreta, metricas, salva_json)

estilo.aplica()


def le_csv(nome):
    with open(DIR_DADOS / nome) as f:
        linhas = list(csv.DictReader(f))
    return {c: np.array([float(l[c]) for l in linhas]) for c in linhas[0]}


def le_stats(nome_csv):
    """Lê <nome>_stats.json (gerado por hil_planta.py); None se não existir."""
    caminho = DIR_DADOS / (nome_csv.rsplit(".", 1)[0] + "_stats.json")
    if not caminho.exists():
        print(f"Aviso: {caminho.name} não encontrado (refaça o ensaio com a versão "
              f"atual de hil_planta.py para obter erros de quadro e tempo U->Y).")
        return None
    with open(caminho, encoding="utf-8") as f:
        return json.load(f)


def constante_tempo(t, err, t_min=1.0, err_min=1e-4):
    """
    Ajuste exponencial simples |err(t)| ~ A e^{-t/tau}: regressão linear de
    ln|err| para t >= t_min (descarta o transitório inicial dos polos dominantes)
    e |err| > err_min (acima do ruído de quantização do float32). Retorna tau [s].
    """
    t = np.asarray(t, float)
    err = np.abs(np.asarray(err, float))
    sel = (t >= t_min) & (err > err_min)
    if sel.sum() < 5:
        return float("nan")
    incl = np.polyfit(t[sel], np.log(err[sel]), 1)[0]
    return float(-1.0 / incl) if incl < 0 else float("nan")


def main():
    p = projeta_avanco(True)

    # ------------------------------------------------------------- degrau
    h = le_csv("hil_degrau.csv")
    t, r = h["t"], h["r"]
    y_id, u_id = simula_malha_discreta(p, r)
    m_hil = metricas(t, h["y"])
    m_id = metricas(t, y_id)
    erro_y = h["y"] - y_id
    erro_u = h["u"] - u_id
    print("Ideal:", m_id)
    print("HIL  :", m_hil)
    print(f"max|y_hil-y_id| = {np.max(np.abs(erro_y)):.3e} ; max|u_hil-u_id| = {np.max(np.abs(erro_u)):.3e}")

    fig, axs = plt.subplots(3, 1, figsize=(6.4, 6.2), sharex=True,
                            gridspec_kw={"height_ratios": [3, 2, 1.4]})
    ax = axs[0]
    ax.step(t, r, where="post", color=CINZA, ls="--", lw=1.0, label="$r[k]$")
    ax.plot(t, y_id, color=AZUL, lw=2.4, alpha=0.45, label="$y$ ideal (Etapa 2)")
    ax.plot(t, h["y"], "o", color=LARANJA, ms=2.6, label="$y[k]$ HIL (Arduino)")
    ax.axhline(1.163, color=CINZA, lw=0.7, ls=":")
    ax.set_ylabel("Saída")
    ax.legend(loc="lower right")
    ax = axs[1]
    ax.step(t, u_id, where="post", color=AZUL, lw=2.4, alpha=0.45, label="$u$ ideal")
    ax.step(t, h["u"], where="post", color=LARANJA, lw=1.0, label="$u[k]$ HIL")
    ax.set_ylabel("Controle")
    ax.legend(loc="upper right")
    ax = axs[2]
    ax.plot(t, erro_y * 1e6, color=AQUA, lw=1.2)
    ax.set_ylabel("$y_{HIL}-y_{id}$\n[$\\times 10^{-6}$]")
    ax.set_xlabel("Tempo [s]")
    estilo.virgula(*axs)
    fig.savefig(DIR_FIG / "fig_hil_degrau.pdf")
    plt.close(fig)

    # --------------------------------------------- setpoint + perturbação
    s = le_csv("hil_setpoint_perturbacao.csv")
    ts_, rs, ds = s["t"], s["r"], s["d"]
    ys_id, us_id = simula_malha_discreta(p, rs, d=ds)
    sat = (s["flags"].astype(int) & 1) > 0
    fig, axs = plt.subplots(3, 1, figsize=(6.4, 6.0), sharex=True,
                            gridspec_kw={"height_ratios": [3, 2, 1]})
    ax = axs[0]
    ax.step(ts_, rs, where="post", color=CINZA, ls="--", lw=1.0, label="$r[k]$")
    ax.plot(ts_, ys_id, color=AZUL, lw=2.4, alpha=0.45, label="$y$ ideal (simulado)")
    ax.plot(ts_, s["y"], color=LARANJA, lw=1.1, label="$y[k]$ HIL (Arduino)")
    ax.set_ylabel("Saída")
    ax.legend(loc="upper right", ncol=3)
    ax.set_ylim(-1.0, 3.0)
    ax = axs[1]
    ax.step(ts_, s["u"], where="post", color=LARANJA, lw=1.1, label="$u[k]$ HIL")
    ax.plot(ts_[sat], s["u"][sat], "o", color="#333333", ms=5, mfc="none",
            label="amostra saturada")
    ax.axhline(U_MAX, color=CINZA, lw=0.7, ls="--")
    ax.axhline(-U_MAX, color=CINZA, lw=0.7, ls="--", label=f"limites ±{U_MAX:.0f}")
    ax.set_ylabel("Controle")
    # folga acima de +U_MAX para a legenda não ficar sobre a linha do limite
    ax.set_ylim(-U_MAX * 1.3, U_MAX * 2.0)
    ax.legend(loc="upper right", ncol=3)
    ax = axs[2]
    ax.step(ts_, ds, where="post", color=AQUA, lw=1.3)
    ax.set_ylabel("Perturb. $d$")
    ax.set_xlabel("Tempo [s]")
    estilo.virgula(*axs)
    fig.savefig(DIR_FIG / "fig_hil_setpoint.pdf")
    plt.close(fig)

    # métricas por trecho (cada mudança de referência)
    trechos = []
    mud = np.where(np.diff(rs) != 0)[0] + 1
    inicios = np.concatenate([[0], mud])
    for i0 in inicios:
        i1 = next((j for j in inicios if j > i0), len(ts_))
        if ds[i0:i1].any():
            i1 = int(np.argmax(ds[i0:i1] != 0)) + i0
        ref = rs[i0]
        # em k = i0 a referência muda, mas y[i0] ainda é a saída anterior
        y_ini = s["y"][i0]
        yy = s["y"][i0:i1]
        tt = ts_[i0:i1] - ts_[i0]
        mm = metricas(tt, yy, ref=ref)
        mm.update({"t_ini": ts_[i0], "de": y_ini, "para": ref,
                   "n_saturadas": int(sat[i0:i1].sum())})
        trechos.append(mm)
        print("Trecho:", mm)
    # perturbação de entrada em degrau d (com r constante): regime teórico
    #   y_ss = r + d/D(1),  e_ss = r - y_ss = -d/D(1),  D(1) = (b0 + b1)/(1 + a1)
    i_d = np.where(ds != 0)[0]
    i_ini, i_fim = int(i_d[0]), int(i_d[-1])     # primeira/última amostra com d != 0
    r_d, amp_d = float(rs[i_fim]), float(ds[i_ini])
    D1 = (p.b0 + p.b1) / (1.0 + p.a1)
    y_ss_teo = r_d + amp_d / D1
    y_fim = float(s["y"][i_fim])
    y_fim_id = float(ys_id[i_fim])
    tt_d = ts_[i_ini:i_fim + 1] - ts_[i_ini]
    tau_hil = constante_tempo(tt_d, s["y"][i_ini:i_fim + 1] - y_ss_teo)
    tau_id = constante_tempo(tt_d, ys_id[i_ini:i_fim + 1] - y_ss_teo)
    print(f"Perturbação d = {amp_d:g} em t = [{ts_[i_ini]:.2f}, {ts_[i_fim]:.2f}] s, r = {r_d:g}")
    print(f"  D(1) = {D1:.4f} ; y_ss teórico = {y_ss_teo:.5f} ; e_ss = {-amp_d / D1:.4f}")
    print(f"  y no fim da perturbação: HIL = {y_fim:.5f} ; ideal = {y_fim_id:.5f}")
    print(f"  constante de tempo da convergência: HIL = {tau_hil:.3f} s ; ideal = {tau_id:.3f} s")
    print(f"max|y_hil-y_id| (exp. 2) = {np.max(np.abs(s['y'] - ys_id)):.3e}")

    # ------------------------------- saturação: estado saturado x não saturado
    v = le_csv("hil_setpoint_perturbacao_estado_saturado.csv")
    ys_sat, _ = simula_malha_discreta(p, v["r"], d=v["d"], estado_saturado=True)
    janela = (ts_ >= 15.0) & (ts_ < 22.0)
    jv = (v["t"] >= 15.0) & (v["t"] < 22.0)
    fig, axs = plt.subplots(2, 1, figsize=(6.4, 4.6), sharex=True,
                            gridspec_kw={"height_ratios": [3, 2]})
    ax = axs[0]
    ax.step(ts_[janela], rs[janela], where="post", color=CINZA, ls="--", lw=1.0, label="$r[k]$")
    ax.plot(v["t"][jv], ys_sat[jv], color=AQUA, lw=2.4, alpha=0.45)
    ax.plot(v["t"][jv], v["y"][jv], color=AQUA, lw=1.1,
            label="HIL: estado com $u$ saturado")
    ax.plot(ts_[janela], ys_id[janela], color=AZUL, lw=2.4, alpha=0.45)
    ax.plot(ts_[janela], s["y"][janela], color=LARANJA, lw=1.1,
            label="HIL: estado com $u$ não saturado")
    ax.set_ylabel("Saída")
    ax.legend(loc="upper right")
    ax = axs[1]
    ax.step(v["t"][jv], v["u"][jv], where="post", color=AQUA, lw=1.1, label="estado saturado")
    ax.step(ts_[janela], s["u"][janela], where="post", color=LARANJA, lw=1.1,
            label="estado não saturado")
    ax.axhline(-U_MAX, color=CINZA, lw=0.7, ls="--")
    ax.set_ylabel("Controle $u[k]$")
    ax.set_xlabel("Tempo [s]  (faixas largas claras: simulação ideal de cada estratégia)")
    ax.legend(loc="lower right")
    estilo.virgula(*axs)
    fig.savefig(DIR_FIG / "fig_hil_saturacao.pdf")
    plt.close(fig)
    i0v = int(np.where(np.diff(v["r"]) != 0)[0][1] + 1)
    i1v = int(np.argmax(v["d"] != 0))
    m_sat_antigo = metricas(v["t"][i0v:i1v] - v["t"][i0v], v["y"][i0v:i1v], ref=v["r"][i0v])
    m_sat_antigo["n_saturadas"] = int(((v["flags"][i0v:i1v].astype(int)) & 1).sum())
    print("Trecho 2->-0,5 com estado saturado (ESTADO_SATURADO=1):", m_sat_antigo)

    # ---------------------------------------------------------- temporização
    tp = np.concatenate([np.diff(h["t_pc"]), np.diff(s["t_pc"]), np.diff(v["t_pc"])]) * 1e3
    lat = np.concatenate([h["lat_us"], s["lat_us"], v["lat_us"]])
    fig, axs = plt.subplots(1, 2, figsize=(6.4, 2.8))
    axs[0].hist(lat, bins=20, color=AZUL, rwidth=0.9)
    axs[0].set_xlabel("Latência tick → $u[k]$ enviado [µs]")
    axs[0].set_ylabel("Nº de amostras")
    axs[1].hist(tp, bins=40, color=LARANJA, rwidth=0.9)
    axs[1].axvline(TS * 1e3, color=CINZA, ls="--", lw=0.8)
    axs[1].set_xlabel("Intervalo entre telemetrias no PC [ms]")
    estilo.virgula(*axs)
    fig.tight_layout()
    fig.savefig(DIR_FIG / "fig_hil_temporizacao.pdf")
    plt.close(fig)

    fl = np.concatenate([h["flags"], s["flags"], v["flags"]]).astype(int)

    # estatísticas gravadas pelo hil_planta.py (erros de quadro, tempo U->Y)
    nomes = ("hil_degrau.csv", "hil_setpoint_perturbacao.csv",
             "hil_setpoint_perturbacao_estado_saturado.csv")
    stats = {n: le_stats(n) for n in nomes}
    validos = [e for e in stats.values() if e is not None]
    n_tr = sum(e["t_resposta_ms"]["n"] for e in validos)
    estat_pc = {
        "ensaios_com_stats": [n for n, e in stats.items() if e is not None],
        "ensaios_sem_stats": [n for n, e in stats.items() if e is None],
        "erros_quadro_total": (int(sum(e["erros_quadro"] for e in validos))
                               if validos else None),
        "t_resposta_media_ms": (float(sum(e["t_resposta_ms"]["media"] * e["t_resposta_ms"]["n"]
                                          for e in validos if e["t_resposta_ms"]["n"]) / n_tr)
                                if n_tr else None),
        "t_resposta_max_ms": (float(max(e["t_resposta_ms"]["max"] for e in validos
                                        if e["t_resposta_ms"]["n"]))
                              if n_tr else None),
    }
    print("Estatísticas do PC (stats.json):", estat_pc)
    salva_json({
        "degrau": {"ideal": m_id, "hil": m_hil,
                   "max_erro_y": float(np.max(np.abs(erro_y))),
                   "max_erro_u": float(np.max(np.abs(erro_u)))},
        "setpoint": {"trechos": trechos,
                     "perturbacao": {
                         "t_ini_s": float(ts_[i_ini]), "t_fim_s": float(ts_[i_fim]),
                         "r": r_d, "amp": amp_d, "D1": D1,
                         "y_ss_teorico": y_ss_teo, "e_ss_teorico": -amp_d / D1,
                         "y_fim_perturbacao": y_fim,
                         "y_fim_perturbacao_ideal": y_fim_id,
                         "tau_convergencia_s": tau_hil,
                         "tau_convergencia_ideal_s": tau_id},
                     "max_erro_y": float(np.max(np.abs(s["y"] - ys_id))),
                     "n_saturadas": int(sat.sum()),
                     "trecho_estado_saturado": m_sat_antigo},
        "temporizacao": {"lat_media_us": float(lat.mean()), "lat_max_us": float(lat.max()),
                         "periodo_pc_media_ms": float(tp.mean()),
                         "periodo_pc_desvio_ms": float(tp.std()),
                         "periodo_pc_min_ms": float(tp.min()),
                         "periodo_pc_max_ms": float(tp.max()),
                         "n_amostras": int(len(fl)),
                         "atrasos": int(np.sum(fl & 2 > 0)),
                         "overruns": int(np.sum(fl & 4 > 0)),
                         **estat_pc},
    }, "metricas_hil.json")


if __name__ == "__main__":
    main()
