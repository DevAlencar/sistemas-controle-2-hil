"""Estilo comum dos gráficos do relatório (matplotlib)."""

import matplotlib.pyplot as plt

AZUL = "#257de0"      # série 1
LARANJA = "#f47230"   # série 2
AQUA = "#00b894"      # série 3
AMARELO = "#f2a600"   # série 4
CINZA = "#7a7a7a"     # referência / anotações
CINZA_CLARO = "#d0d0d0"


def aplica():
    plt.rcParams.update({
        "figure.figsize": (6.4, 3.6),
        "figure.dpi": 120,
        "savefig.bbox": "tight",
        "font.size": 9,
        "axes.titlesize": 9.5,
        "axes.labelsize": 9,
        "axes.edgecolor": "#9c9c9c",
        "axes.linewidth": 0.6,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "grid.color": "#e6e6e6",
        "grid.linewidth": 0.6,
        "lines.linewidth": 1.6,
        "legend.frameon": False,
        "legend.fontsize": 8,
        "xtick.color": "#555555",
        "ytick.color": "#555555",
    })


def num(x: float, casas: int = 2) -> str:
    """Formata um número com vírgula decimal (padrão brasileiro)."""
    return f"{x:.{casas}f}".replace(".", ",")


def _fmt_tick(x, _pos=None):
    s = f"{x:.6g}"
    if "e" in s:
        return f"{x:g}".replace(".", ",")
    return s.replace(".", ",").replace("-", "\u2212")


def virgula(*axs, eixos: str = "xy"):
    """Aplica vírgula decimal aos rótulos dos ticks (eixos lineares) dos eixos dados."""
    from matplotlib.ticker import FuncFormatter
    for ax in axs:
        if "x" in eixos and ax.get_xscale() == "linear":
            ax.xaxis.set_major_formatter(FuncFormatter(_fmt_tick))
        if "y" in eixos and ax.get_yscale() == "linear":
            ax.yaxis.set_major_formatter(FuncFormatter(_fmt_tick))
