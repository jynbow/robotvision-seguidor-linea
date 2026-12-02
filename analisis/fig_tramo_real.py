"""Tramo de 10 s de dos corridas reales con el mismo PID de seguimiento: lazo de velocidad RST en el
ESP32 (corrida antihoraria) y PI en el PC (corrida horaria). Rueda izquierda. Señales en escalera."""
import os
DATOS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "datos", "corridas")
FIGS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "paper", "figuras")
import numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter
coma = FuncFormatter(lambda v, _: f"{v:g}".replace(".", ","))
plt.rcParams.update({"font.family": "DejaVu Serif", "font.size": 7.5,
                     "axes.spines.top": False, "axes.spines.right": False})
CASOS = [("RST en el ESP32", "PIDRSTSINFF-1.csv", (0.12, 0.47, 0.71), 40.0),
         ("PI en el PC", "pidpissinff.csv", (0.84, 0.15, 0.16), 166.0)]   # tramos continuos, con saturación cercana al promedio de la corrida
DUR = 10.0
fig, axs = plt.subplots(2, 2, figsize=(3.45, 2.9), dpi=300, sharex=True, sharey="row")
for j, (nom, f, col, T0) in enumerate(CASOS):
    d = pd.read_csv(os.path.join(DATOS, f), encoding="utf-8-sig"); d = d[d.auto_activo == 1]
    t = d.tiempo_s.values - d.tiempo_s.values[0]; w = (t >= T0) & (t <= T0 + DUR); tt = t[w] - T0
    axs[0, j].plot(tt, d.ref_m1_rpm.values[w], "--", color="0.3", lw=0.8, drawstyle="steps-post", label="referencia")
    axs[0, j].plot(tt, d.rpm_m1.values[w], "-", color=col, lw=0.9, drawstyle="steps-post", label="medida")
    axs[1, j].plot(tt, d.pwm_m1.values[w], "-", color=col, lw=0.8, drawstyle="steps-post")
    axs[0, j].set_title(nom, fontsize=8)
    axs[1, j].set_xlabel("t [s]")
for a in axs.flat:
    a.grid(alpha=0.3); a.xaxis.set_major_formatter(coma); a.set_xlim(0, DUR)
axs[0, 0].set_ylabel("Velocidad [RPM]"); axs[0, 0].set_ylim(0, 200)
axs[1, 0].set_ylabel("PWM"); axs[1, 0].set_ylim(-5, 260)
axs[0, 0].legend(fontsize=6, frameon=False, loc="upper left")
fig.tight_layout(pad=0.4); fig.savefig(os.path.join(FIGS, "tramo_real.pdf"))
fig.savefig(os.path.join(FIGS, "tramo_real.png"), dpi=200)
