"""Figura de identificación: relación PWM–velocidad en estado estable de cada rueda, medida en las
10 corridas reales con RST, contra la recta del modelo y = K·PWM."""
import os
DATOS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "datos", "corridas")
FIGS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "paper", "figuras")
import sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter
import identificar_carro as I
coma = FuncFormatter(lambda v, _: f"{v:g}".replace(".", ","))
plt.rcParams.update({"font.family": "DejaVu Serif", "font.size": 8,
                     "axes.spines.top": False, "axes.spines.right": False})
MOD = {1: ("Rueda izquierda", 0.765, (0.12, 0.47, 0.71)), 2: ("Rueda derecha", 0.835, (0.84, 0.15, 0.16))}
fig, ax = plt.subplots(figsize=(3.4, 2.4), dpi=300)
for m, (nom, K, col) in MOD.items():
    U, Y = [], []
    for f in I.CORRIDAS:
        d = pd.read_csv(os.path.join(DATOS, f), encoding="utf-8-sig"); d = d[d.auto_activo == 1]
        u = d[f"pwm_m{m}"].rolling(16, center=True).mean(); y = d[f"rpm_m{m}"].rolling(16, center=True).mean()
        ok = u.notna() & (y > 20); U += list(u[ok]); Y += list(y[ok])
    U, Y = np.array(U), np.array(Y)
    bins = np.arange(0, 270, 15); idx = np.digitize(U, bins)
    bu = [U[idx == i].mean() for i in range(1, len(bins)) if (idx == i).sum() > 40]
    by = [Y[idx == i].mean() for i in range(1, len(bins)) if (idx == i).sum() > 40]
    ax.plot(U[::7], Y[::7], ".", ms=1.2, color=col, alpha=0.15)
    ax.plot(bu, by, "o", ms=3.5, color=col, mec="white", mew=0.5, label=f"{nom}: promedio medido")
    x = np.linspace(0, 255, 50); ax.plot(x, K*x, "-", color=col, lw=1.2, label=f"Modelo $K={K:.3f}$".replace(".", "{,}"))
ax.set_xlim(0, 255); ax.set_ylim(0, 220); ax.grid(alpha=0.3)
ax.set_xlabel("PWM (0–255)"); ax.set_ylabel("Velocidad de la rueda [RPM]")
ax.legend(fontsize=6.5, loc="upper left", frameon=False)
ax.xaxis.set_major_formatter(coma); ax.yaxis.set_major_formatter(coma)
fig.tight_layout(); fig.savefig(os.path.join(FIGS, "identificacion_pwm_rpm.pdf"))
fig.savefig(os.path.join(FIGS, "identificacion_pwm_rpm.png"), dpi=200)
