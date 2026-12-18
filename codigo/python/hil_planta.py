"""
Etapa 3 -- Planta simulada no computador (HIL via serial) + monitoramento em tempo real.

A planta contínua Gp(s) = 1/(s(s+1)) é integrada numericamente (RK4 com passos
internos) no computador. O controlador roda no Arduino Uno, temporizado pelo Timer1.

Fluxo por amostra k (ditado pelo microcontrolador):
  MCU: tick -> lê y[k] -> calcula u[k] -> envia 'U'(k, u[k]) -> envia 'T'(telemetria)
  PC : recebe 'U' -> mantém u[k] (+ perturbação d) constante por Ts (ZOH) e integra
       a EDO de t_k até t_k + Ts -> envia 'Y'(k+1, y[k+1]) antes do próximo tick.

Uso:
  python hil_planta.py --porta /dev/ttyACM0                       (interativo, com gráfico)
  python hil_planta.py --duracao 8 --perfil "0:1" --sem-grafico --csv degrau.csv
  python hil_planta.py --duracao 44 --perfil "0:1,8:2,16:-0.5" --perturbacao "24:36:3"

Ao salvar o CSV, grava-se ao lado um JSON <nome>_stats.json com as estatísticas do
ensaio (amostras, erros de quadro, tempo de resposta 'U'->'Y', flags e latência).

Teclas na janela do gráfico: seta p/ cima/baixo = referência +-0,5;  d = liga/desliga
perturbação de entrada (amplitude --amp-d);  s = salva CSV;  q = encerra.
"""
from __future__ import annotations

import argparse
import csv
import json
import queue
import struct
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import serial

from projeto import TS, U_MAX, DIR_DADOS

SYNC = b"\xA5\x5A"
TAM_CARGA_MCU = {ord("U"): 8, ord("T"): 19, ord("H"): 0}
FLAG_SAT, FLAG_ATRASO, FLAG_OVERRUN = 0x01, 0x02, 0x04


# ---------------------------------------------------------------------------
# Planta contínua: x1 = y, x2 = dy/dt ;  dx1 = x2 ; dx2 = -x2 + u
# ---------------------------------------------------------------------------
class PlantaContinua:
    def __init__(self, ts: float, sub_passos: int = 20):
        self.ts = ts
        self.h = ts / sub_passos
        self.n = sub_passos
        self.x = np.zeros(2)

    @staticmethod
    def f(x, u):
        return np.array([x[1], -x[1] + u])

    def passo(self, u: float) -> float:
        """Integra por Ts com u constante (ZOH) via RK4; retorna y(t_k + Ts)."""
        x, h = self.x, self.h
        for _ in range(self.n):
            k1 = self.f(x, u)
            k2 = self.f(x + 0.5 * h * k1, u)
            k3 = self.f(x + 0.5 * h * k2, u)
            k4 = self.f(x + h * k3, u)
            x = x + (h / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
        self.x = x
        return float(x[0])

    def reinicia(self):
        self.x = np.zeros(2)


# ---------------------------------------------------------------------------
# Protocolo
# ---------------------------------------------------------------------------
def quadro(tipo: str, carga: bytes = b"") -> bytes:
    t = ord(tipo)
    cs = (t + sum(carga)) & 0xFF
    return SYNC + bytes([t]) + carga + bytes([cs])


class LeitorQuadros:
    """Máquina de estados que extrai quadros válidos de um fluxo de bytes."""

    def __init__(self):
        self.buf = bytearray()
        self.erros = 0

    def alimenta(self, dados: bytes):
        self.buf += dados
        saida = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                del self.buf[:-1]
                break
            if i > 0:
                del self.buf[:i]
            if len(self.buf) < 3:
                break
            tipo = self.buf[2]
            n = TAM_CARGA_MCU.get(tipo)
            if n is None:
                self.erros += 1
                del self.buf[:2]
                continue
            if len(self.buf) < 4 + n:
                break
            carga = bytes(self.buf[3:3 + n])
            cs = self.buf[3 + n]
            if cs == (tipo + sum(carga)) & 0xFF:
                saida.append((chr(tipo), carga))
                del self.buf[:4 + n]
            else:
                self.erros += 1
                del self.buf[:2]
        return saida


def parse_perfil(txt: str):
    """'0:1,10:2' -> [(k=0, r=1), (k=200, r=2)] (tempos em segundos)."""
    itens = []
    if txt:
        for par in txt.split(","):
            t, r = par.split(":")
            itens.append((int(round(float(t) / TS)), float(r)))
    return sorted(itens)


def parse_perturbacao(txt: str):
    """'t_ini:t_fim:amp' -> (k_ini, k_fim, amp)."""
    if not txt:
        return None
    a, b, c = txt.split(":")
    return int(round(float(a) / TS)), int(round(float(b) / TS)), float(c)


# ---------------------------------------------------------------------------
# Laço HIL (thread dedicada, sensível ao tempo)
# ---------------------------------------------------------------------------
class HIL:
    def __init__(self, porta, baud, perfil, perturbacao, amp_d, duracao):
        self.ser = serial.Serial(porta, baud, timeout=0.002)
        self.planta = PlantaContinua(TS)
        self.leitor = LeitorQuadros()
        self.perfil = list(perfil)
        self.perturbacao = perturbacao
        self.amp_d = amp_d
        self.d_manual = False
        self.k_max = None if duracao is None else int(round(duracao / TS))
        self.fila_gui: queue.Queue = queue.Queue()
        self.registros = []           # linhas da telemetria
        self.d_hist = {}              # perturbação aplicada por amostra
        self.t_resposta = []          # tempo PC entre receber 'U' e enviar 'Y'
        self.rodando = threading.Event()
        self.fim = threading.Event()
        self.lock = threading.Lock()
        self.pend_cmd = []
        self.r_inicial = 0.0          # referência enviada no início (perfil em t = 0)

    # comandos assíncronos (teclado)
    def envia_referencia(self, r):
        with self.lock:
            self.pend_cmd.append(quadro("R", struct.pack("<f", r)))

    def perturbacao_em(self, k):
        d = self.amp_d if self.d_manual else 0.0
        if self.perturbacao and self.perturbacao[0] <= k < self.perturbacao[1]:
            d += self.perturbacao[2]
        return d

    def inicia(self):
        # A abertura da porta reinicia o Uno: aguarda o quadro 'H' (pronto)
        t_lim = time.time() + 4.0
        pronto = False
        while time.time() < t_lim and not pronto:
            for tipo, _ in self.leitor.alimenta(self.ser.read(64)):
                pronto |= tipo == "H"
        if not pronto:
            print("Aviso: quadro 'H' não recebido; prosseguindo mesmo assim.")
        self.ser.reset_input_buffer()
        self.planta.reinicia()
        r0 = 0.0
        while self.perfil and self.perfil[0][0] <= 0:
            r0 = self.perfil.pop(0)[1]
        self.r_inicial = r0
        self.ser.write(quadro("P"))
        self.ser.write(quadro("R", struct.pack("<f", r0)))
        self.ser.write(quadro("S"))
        self.rodando.set()

    def laco(self):
        try:
            while self.rodando.is_set():
                dados = self.ser.read(self.ser.in_waiting or 1)
                if not dados:
                    continue
                for tipo, carga in self.leitor.alimenta(dados):
                    if tipo == "U":
                        t_rx = time.perf_counter()
                        k, u = struct.unpack("<If", carga)
                        d = self.perturbacao_em(k)
                        self.d_hist[k] = d
                        y_prox = self.planta.passo(u + d)
                        saida = bytearray()
                        # mudanças de referência programadas valem em k+1
                        while self.perfil and self.perfil[0][0] <= k + 1:
                            saida += quadro("R", struct.pack("<f", self.perfil.pop(0)[1]))
                        with self.lock:
                            for c in self.pend_cmd:
                                saida += c
                            self.pend_cmd.clear()
                        saida += quadro("Y", struct.pack("<If", k + 1, y_prox))
                        self.ser.write(saida)
                        self.t_resposta.append(time.perf_counter() - t_rx)
                    elif tipo == "T":
                        k, r, y, u, lat, fl = struct.unpack("<IfffHB", carga)
                        lin = (k, k * TS, r, y, u, self.d_hist.get(k, 0.0), lat, fl,
                               time.perf_counter())
                        self.registros.append(lin)
                        self.fila_gui.put(lin)
                        if self.k_max is not None and k >= self.k_max:
                            self.rodando.clear()
        finally:
            try:
                self.ser.write(quadro("P"))
                self.ser.flush()
            except serial.SerialException:
                pass
            self.fim.set()

    def estatisticas(self) -> dict:
        """Estatísticas do ensaio (robusto a listas vazias ou com um registro)."""
        nan = float("nan")
        a = (np.array([(l[6], l[7], l[8]) for l in self.registros], float)
             if self.registros else np.zeros((0, 3)))
        fl = a[:, 1].astype(int)
        dt = np.diff(a[:, 2]) * 1e3                 # ms (vazio se < 2 registros)
        tr = np.array(self.t_resposta, float) * 1e3  # ms

        def med(v):
            return float(v.mean()) if v.size else nan

        def mx(v):
            return float(v.max()) if v.size else nan

        return {
            "n_amostras": int(len(a)),
            "erros_quadro": int(self.leitor.erros),
            "t_resposta_ms": {"media": med(tr), "max": mx(tr), "n": int(tr.size)},
            "saturacoes": int(np.sum(fl & FLAG_SAT > 0)),
            "atrasos": int(np.sum(fl & FLAG_ATRASO > 0)),
            "overruns": int(np.sum(fl & FLAG_OVERRUN > 0)),
            "latencia_us": {"media": med(a[:, 0]), "max": mx(a[:, 0])},
            "intervalo_pc_ms": {"media": med(dt),
                                "desvio": float(dt.std()) if dt.size else nan},
        }

    def salva_csv(self, caminho: Path):
        caminho.parent.mkdir(parents=True, exist_ok=True)
        with open(caminho, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["k", "t", "r", "y", "u", "d", "lat_us", "flags", "t_pc"])
            t0 = self.registros[0][8] if self.registros else 0.0
            for lin in self.registros:
                w.writerow([lin[0], f"{lin[1]:.3f}", f"{lin[2]:.6g}", f"{lin[3]:.8g}",
                            f"{lin[4]:.8g}", f"{lin[5]:.6g}", lin[6], lin[7],
                            f"{lin[8] - t0:.6f}"])
        print(f"CSV salvo em {caminho}")
        caminho_stats = caminho.with_name(caminho.stem + "_stats.json")
        with open(caminho_stats, "w", encoding="utf-8") as f:
            json.dump(self.estatisticas(), f, indent=2, ensure_ascii=False)
        print(f"Estatísticas salvas em {caminho_stats}")

    def resumo(self):
        if not self.registros:
            print(f"Nenhuma telemetria recebida. Erros de quadro: {self.leitor.erros}")
            return
        e = self.estatisticas()
        print(f"Amostras: {e['n_amostras']} | erros de quadro: {e['erros_quadro']}")
        print(f"Saturações: {e['saturacoes']} | medidas atrasadas: {e['atrasos']} | "
              f"overruns: {e['overruns']}")
        print(f"Latência MCU tick->u enviado: média {e['latencia_us']['media']:.0f} us, "
              f"máx {e['latencia_us']['max']:.0f} us")
        if e["t_resposta_ms"]["n"]:
            print(f"Resposta da planta no PC ('U'->'Y'): média {e['t_resposta_ms']['media']:.2f} ms, "
                  f"máx {e['t_resposta_ms']['max']:.2f} ms")
        if e["n_amostras"] >= 2:
            print(f"Intervalo entre telemetrias (relógio do PC): média "
                  f"{e['intervalo_pc_ms']['media']:.2f} ms, desvio "
                  f"{e['intervalo_pc_ms']['desvio']:.2f} ms")


# ---------------------------------------------------------------------------
# Monitor gráfico em tempo real (matplotlib, thread principal)
# ---------------------------------------------------------------------------
def monitor(hil: HIL, janela_s: float, csv_saida: Path):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    import estilo
    estilo.aplica()

    n = int(janela_s / TS)
    T, R, Y, U, S = (deque(maxlen=n) for _ in range(5))
    # r_alvo: referência comandada pelo teclado. É alterada SOMENTE pelas teclas
    # (partindo da referência inicial); a telemetria serve apenas para exibição,
    # evitando que uma telemetria antiga sobrescreva um comando recém-enviado.
    r_alvo = [hil.r_inicial]

    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True,
                                 gridspec_kw={"height_ratios": [3, 2]})
    fig.canvas.manager.set_window_title("HIL - Monitor em tempo real")
    lr, = a1.step([], [], where="post", color=estilo.CINZA, ls="--", lw=1.2, label="r[k]")
    ly, = a1.plot([], [], color=estilo.AZUL, lw=1.6, label="y[k] medido")
    a1.set_ylabel("Saída")
    a1.legend(loc="upper left")
    lu, = a2.step([], [], where="post", color=estilo.LARANJA, lw=1.4, label="u[k]")
    ls_, = a2.plot([], [], "o", color="#c0392b", ms=4, label="u saturado")
    a2.axhline(U_MAX, color=estilo.CINZA, ls="--", lw=0.8)
    a2.axhline(-U_MAX, color=estilo.CINZA, ls="--", lw=0.8)
    a2.set_ylim(-U_MAX * 1.2, U_MAX * 1.2)
    a2.set_ylabel("Controle u[k]")
    a2.set_xlabel("Tempo [s]")
    a2.legend(loc="upper left")
    txt = a1.text(0.99, 0.97, "", transform=a1.transAxes, ha="right", va="top",
                  fontsize=8, family="monospace")
    fig.text(0.01, 0.005, "↑/↓ (ou +/-): referência ±0,5   d: perturbação   s: salvar CSV   q: sair   (clique na janela antes)",
             fontsize=8, color="#555555")

    # desativa atalhos padrão do matplotlib que conflitam (ex.: 's' = salvar figura)
    for chave in [k for k in plt.rcParams if k.startswith("keymap.")]:
        plt.rcParams[chave] = []
    ultima_tecla = [""]

    def tecla(ev):
        ultima_tecla[0] = str(ev.key)
        if ev.key in ("up", "+", "="):
            r_alvo[0] += 0.5
            hil.envia_referencia(r_alvo[0])
        elif ev.key in ("down", "-"):
            r_alvo[0] -= 0.5
            hil.envia_referencia(r_alvo[0])
        elif ev.key == "d":
            hil.d_manual = not hil.d_manual
        elif ev.key == "s":
            hil.salva_csv(csv_saida)
        elif ev.key == "q":
            hil.rodando.clear()
            plt.close(fig)

    fig.canvas.mpl_connect("key_press_event", tecla)

    def atualiza(_):
        while True:
            try:
                k, t, r, y, u, d, lat, fl, _tp = hil.fila_gui.get_nowait()
            except queue.Empty:
                break
            T.append(t); R.append(r); Y.append(y); U.append(u); S.append(bool(fl & FLAG_SAT))
            txt.set_text(f"k={k:5d}  r={r:+.2f}  y={y:+.3f}  u={u:+.2f}\n"
                         f"lat={lat:4d} us  d={'ON ' if (hil.d_manual or d) else 'off'}  "
                         f"flags={fl:03b}  tecla='{ultima_tecla[0]}'")
        if T:
            lr.set_data(T, R); ly.set_data(T, Y); lu.set_data(T, U)
            ts_sat = [t for t, s in zip(T, S) if s]
            us_sat = [u for u, s in zip(U, S) if s]
            ls_.set_data(ts_sat, us_sat)
            a1.set_xlim(max(0, T[-1] - janela_s), max(janela_s, T[-1]))
            lo, hi = min(min(R), min(Y)), max(max(R), max(Y))
            pad = 0.15 * max(1.0, hi - lo)
            a1.set_ylim(lo - pad, hi + pad)
        if hil.fim.is_set():
            ani.event_source.stop()
        return lr, ly, lu, ls_, txt

    ani = FuncAnimation(fig, atualiza, interval=100, blit=False, cache_frame_data=False)
    plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--porta", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--duracao", type=float, default=None, help="duração [s] (padrão: até 'q')")
    ap.add_argument("--perfil", default="0:1", help="referência 't:r,t:r,...' (s)")
    ap.add_argument("--perturbacao", default="", help="perturbação de entrada 't_ini:t_fim:amp'")
    ap.add_argument("--amp-d", type=float, default=2.0, help="amplitude da perturbação manual (tecla d)")
    ap.add_argument("--janela", type=float, default=20.0, help="janela do gráfico [s]")
    ap.add_argument("--sem-grafico", action="store_true")
    ap.add_argument("--csv", default="hil_log.csv", help="arquivo de saída (em codigo/dados/)")
    a = ap.parse_args()

    hil = HIL(a.porta, a.baud, parse_perfil(a.perfil), parse_perturbacao(a.perturbacao),
              a.amp_d, a.duracao)
    hil.inicia()
    th = threading.Thread(target=hil.laco, daemon=True)
    th.start()
    saida = DIR_DADOS / a.csv
    try:
        if a.sem_grafico:
            while not hil.fim.is_set():
                time.sleep(0.1)
        else:
            monitor(hil, a.janela, saida)
            hil.rodando.clear()
    except KeyboardInterrupt:
        hil.rodando.clear()
    hil.fim.wait(2.0)
    hil.ser.close()
    hil.resumo()
    hil.salva_csv(saida)


if __name__ == "__main__":
    sys.exit(main())
