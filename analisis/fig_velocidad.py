"""Figura del lazo de velocidad (rueda derecha). Sensibilidad a la incertidumbre de la ganancia de la
planta: el modelo de la Tabla de motores se multiplica por un factor g (g = 1: modelo provisional del
móvil; el modelo de banco del motor de 1500 RPM corresponde a g ~ 6 y el de 3000 RPM a g ~ 12).
(a) Porcentaje del tiempo con el PWM en un límite (0 o 255) en régimen, frente a g, para el RST del
    ESP32 y el PI del PC con Kalman y 1 o 2 muestras de retardo (20-40 ms).
(b), (c) Escalón de 0 a 100 RPM con g = 5: velocidad y PWM.
Señales discretas dibujadas en escalera (retenedor de orden cero)."""
import os
DATOS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "datos", "corridas")
FIGS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "paper", "figuras")
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter
import sim_velocidad as S
coma = FuncFormatter(lambda v, _: f"{v:g}".replace(".", ","))
plt.rcParams.update({"font.family": "DejaVu Serif", "font.size": 7.5,
                     "axes.spines.top": False, "axes.spines.right": False})
AZUL, ROJO, NAR = (0.12, 0.47, 0.71), (0.84, 0.15, 0.16), (0.95, 0.55, 0.1)

def sat(ley, g, **kw):
    v = []
    for s in range(6):
        t, y, m, p = S.simular(ley, S.K1*g, S.TAU1, T=6.0, semilla=s, **kw)
        f = t > 2; v.append(100*((p[f] == 0) | (p[f] == 255)).mean())
    return np.mean(v)

G = np.array([1, 1.5, 2, 2.5, 3, 3.5, 4, 5, 6, 7, 8])
casos = [("RST (ESP32)", dict(ley="rst"), AZUL, "-o"),
         ("PI (PC), 1 muestra de retardo", dict(ley="pi", retardo_pi=1), NAR, "-s"),
         ("PI (PC), 2 muestras de retardo", dict(ley="pi", retardo_pi=2), ROJO, "-^")]
fig, (a0, a1, a2) = plt.subplots(3, 1, figsize=(3.45, 4.3), dpi=300,
                                 gridspec_kw=dict(height_ratios=[1.1, 1, 0.8]))
for nom, kw, col, st in casos:
    a0.plot(G, [sat(K=None, g=g, **kw) if False else sat(kw["ley"], g, **{k: v for k, v in kw.items() if k != "ley"}) for g in G],
            st, color=col, lw=1.0, ms=3, label=nom)
a0.set_xlabel("factor de ganancia de la planta $g$"); a0.set_ylabel("PWM en 0 o 255 [%]")
a0.set_ylim(-3, 80); a0.legend(fontsize=6, frameon=False, loc="upper left"); a0.grid(alpha=0.3)
a0.set_title("(a)", loc="left", fontsize=7.5, pad=2)
g = 5.0
a1.axhline(100, color="0.5", lw=0.6, ls=":")
for nom, kw, col, ls in [("RST", dict(ley="rst"), AZUL, "-"), ("PI, 2 muestras", dict(ley="pi", retardo_pi=2), ROJO, "-")]:
    t, y, m, p = S.simular(K=S.K1*g, tau=S.TAU1, T=2.0, semilla=1, **kw)
    a1.plot(t, y, ls, color=col, lw=1.0, drawstyle="steps-post", label=nom)
    a2.plot(t, p, ls, color=col, lw=0.9, drawstyle="steps-post")
a1.set_ylabel("Velocidad [RPM]"); a1.set_ylim(0, 260); a1.legend(fontsize=6, frameon=False, loc="upper right")
a1.set_title("(b) $g=5$", loc="left", fontsize=7.5, pad=2)
a2.set_ylabel("PWM"); a2.set_ylim(-5, 260); a2.set_xlabel("t [s]")
a2.set_title("(c) $g=5$", loc="left", fontsize=7.5, pad=2)
for a in (a1, a2): a.set_xlim(0, 2); a.grid(alpha=0.3)
for a in (a0, a1, a2): a.xaxis.set_major_formatter(coma)
fig.tight_layout(h_pad=0.6); fig.savefig(os.path.join(FIGS, "velocidad_escalon.pdf"))
fig.savefig(os.path.join(FIGS, "velocidad_escalon.png"), dpi=200)
