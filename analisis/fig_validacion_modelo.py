"""Validación del modelo provisional de los motores con datos de una corrida que no intervino en su
ajuste: se simula G(s)=K/(tau s+1) con el PWM registrado (retenido entre muestras, ~62 ms) y se compara
con la velocidad que reporta la telemetría. FIT = 100 (1 - ||y - yhat|| / ||y - media(y)||)."""
import os
DATOS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "datos", "corridas")
FIGS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "paper", "figuras")
import sys, numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import identificar_carro as I
coma = FuncFormatter(lambda v, _: f"{v:g}".replace(".", ","))
plt.rcParams.update({"font.family": "DejaVu Serif", "font.size": 7.5,
                     "axes.spines.top": False, "axes.spines.right": False})
MOD = {1: (0.765, 0.259), 2: (0.835, 0.302)}   # firmware M1 = izquierda, M2 = derecha
d = pd.read_csv(os.path.join(DATOS, "PIDRSTSINFF-1.csv"), encoding="utf-8-sig")
m = 1
segs = list(I.segmentos(d, m))
t, u, y = max(segs, key=lambda s: len(s[0]))      # tramo continuo más largo
Ts = np.median(np.diff(t)); yh = I.simular((*MOD[m], 0.0), u, y[0], Ts)
w = (t >= t[0] + 20) & (t <= t[0] + 35)
E, Y = [], []
for ts_, us_, ys_ in segs:                          # toda la corrida (todos los tramos)
    E.append(I.simular((*MOD[m], 0.0), us_, ys_[0], np.median(np.diff(ts_))) - ys_); Y.append(ys_)
E, Y = np.concatenate(E), np.concatenate(Y)
fit = 100*(1 - np.linalg.norm(E)/np.linalg.norm(Y - Y.mean())); rmse = np.sqrt(np.mean(E**2))
fig, (a1, a2) = plt.subplots(2, 1, figsize=(3.45, 2.7), dpi=300, sharex=True,
                             gridspec_kw=dict(height_ratios=[1.5, 1]))
tt = t[w] - t[w][0]
a1.plot(tt, y[w], color="0.2", lw=0.8, drawstyle="steps-post", label="medida (telemetría)")
a1.plot(tt, yh[w], color=(0.84, 0.15, 0.16), lw=1.0, label="modelo provisional")
a1.set_ylabel("Velocidad [RPM]"); a1.set_ylim(0, 200)
a1.legend(fontsize=6, frameon=False, loc="upper left", ncol=2)
a1.text(0.01, 0.80, f"corrida completa: FIT = {fit:.0f} %, RMSE = {rmse:.0f} RPM".replace(".", ","),
        transform=a1.transAxes, va="top", fontsize=6.5)
a2.plot(tt, u[w], color=(0.12, 0.47, 0.71), lw=0.8, drawstyle="steps-post")
a2.set_ylabel("PWM"); a2.set_xlabel("t [s]")
for a in (a1, a2): a.grid(alpha=0.3); a.xaxis.set_major_formatter(coma)
fig.tight_layout(h_pad=0.4)
fig.savefig(os.path.join(FIGS, "validacion_modelo.pdf"))
fig.savefig(os.path.join(FIGS, "validacion_modelo.png"), dpi=200)
print(f"FIT={fit:.1f} RMSE={rmse:.1f} n={len(t)}")
