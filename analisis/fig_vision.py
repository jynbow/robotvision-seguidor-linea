"""
fig_vision.py — Figuras de la Sección de procesamiento de imagen.

  figuras/vision_pipeline.pdf : etapas del pipeline de RobotVision sobre un
      cuadro real de la cámara del carro (video "ideal" del Drive del
      proyecto, convertido a gris), reproducidas con pipeline_vision.py.
  figuras/vision_estudio.pdf  : estudio preliminar del Drive (HSV, gamma,
      filtros de suavizado y umbral global).

Uso: python3 fig_vision.py <cuadro.png> <dir_drive>
"""
import sys, os
import numpy as np
import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(__file__))
import pipeline_vision as pv

plt.rcParams.update({"font.family": "serif", "font.size": 7,
                     "axes.titlesize": 7, "mathtext.fontset": "stix"})

frame_path, ddir = sys.argv[1], sys.argv[2]
out = os.path.join(os.path.dirname(__file__), "..", "figuras")
bgr = cv2.imread(frame_path)
r = pv.run(bgr)
rgb = lambda im: cv2.cvtColor(im, cv2.COLOR_BGR2RGB)

# (a) original con ROI y trapecio de la homografía
a = bgr.copy()
top, bot = r["roi"]
cv2.line(a, (0, top), (319, top), (0, 200, 255), 1)
cv2.polylines(a, [pv.SRC.astype(np.int32)], True, (0, 0, 255), 1)

# (e) vista cenital en gris
e = r["color_r"]

# (f) máscara rectificada: candidatos (azul) y contorno elegido (rojo)
f = cv2.cvtColor(r["mask_r"], cv2.COLOR_GRAY2BGR)
for c in r["contours"]:
    cv2.drawContours(f, [c], 0, (255, 120, 0), 1)
cv2.drawContours(f, [r["best"]], 0, (0, 0, 255), 2)

# (g) eje central, objetivo y error lateral
g = cv2.cvtColor((r["comp"] // 3), cv2.COLOR_GRAY2BGR)
P = r["path"].astype(np.int32)
cv2.polylines(g, [P.reshape(-1, 1, 2)], False, (0, 220, 0), 2)
tx, ty = r["target"]
cv2.line(g, (160, 0), (160, 239), (200, 200, 200), 1, cv2.LINE_AA)
cv2.line(g, (160, int(ty)), (int(tx), int(ty)), (0, 255, 255), 2)
cv2.circle(g, (int(tx), int(ty)), 5, (0, 255, 255), -1)

fig, ax = plt.subplots(2, 4, figsize=(7.16, 2.85))
panels = [
    (rgb(a), "(a) Cuadro QVGA, ROI y trapecio"),
    (None, "(b) Histograma de la ROI"),
    (r["binary"], r"(c) Umbral inverso $T=75$"),
    (rgb(e), "(d) Vista cenital (homografía)"),
    (r["mask_r"], "(e) Máscara rectificada"),
    (rgb(f), "(f) Candidatos y contorno elegido"),
    (rgb(g), "(g) Eje central y objetivo"),
    (None, None),
]
for k, (im, t) in enumerate(panels):
    axk = ax.flat[k]
    if k == 1:
        h = np.bincount(r["gray_roi"].ravel(), minlength=256) / r["gray_roi"].size * 100
        axk.fill_between(np.arange(256), h, color="0.35", lw=0)
        axk.axvline(75, color="r", lw=1)
        axk.axvline(r["otsu"], color="b", lw=1, ls="--")
        axk.text(78, h.max() * 0.92, "$T=75$", color="r")
        axk.text(r["otsu"] - 4, h.max() * 0.80, "Otsu=%d" % r["otsu"],
                 color="b", ha="right")
        axk.set_xlim(0, 255); axk.set_yticks([])
        axk.set_xlabel("nivel de gris", labelpad=1)
        axk.tick_params(length=2, pad=1)
        axk.set_title(t, pad=2)
        continue
    if k == 7:
        axk.axis("off")
        txt = (r"$e_n=\frac{x_{obj}-159.5}{160}=%.2f$" % r["e_n"] + "\n"
               r"$L_{obj}=80$ px de recorrido" + "\n"
               "Contornos: %d" % len(r["contours"]) + "\n"
               r"Área mín. 500 px, grosor mín. 10 px")
        axk.text(0.02, 0.5, txt, va="center", fontsize=7)
        continue
    axk.imshow(im, cmap="gray", vmin=0, vmax=255)
    axk.set_xticks([]); axk.set_yticks([])
    axk.set_title(t, pad=2)
fig.tight_layout(pad=0.3, w_pad=0.4, h_pad=0.6)
fig.savefig(os.path.join(out, "vision_pipeline.pdf"), dpi=300)
fig.savefig(os.path.join(out, "vision_pipeline.png"), dpi=200)
print("e_n=%.3f otsu=%.0f contornos=%d L=%.0f" %
      (r["e_n"], r["otsu"], len(r["contours"]), r["length"]))

# ---- Estudio preliminar (cuadros del Drive en el mismo instante) ----------
def grab(name, t):
    cap = cv2.VideoCapture(os.path.join(ddir, name))
    cap.set(cv2.CAP_PROP_POS_MSEC, t * 1000)
    ok, im = cap.read()
    return rgb(im)

T = float(sys.argv[3]) if len(sys.argv) > 3 else 11.0
est = [("hsv.mp4", "(a) Espacio HSV"),
       ("gamma050.mp4", r"(b) Gamma $\gamma=0.5$"),
       ("gamma150.mp4", r"(c) Gamma $\gamma=1.5$"),
       ("prom3.mp4", "(d) Promedio $3\\times3$"),
       ("med3.mp4", "(e) Mediana $3\\times3$"),
       (None, "(f) Umbral fijo, otro video")]
fig, ax = plt.subplots(2, 3, figsize=(3.5, 1.95))
for axk, (nm, t) in zip(ax.flat, est):
    if nm is None:
        im = cv2.imread(os.path.join(ddir, "cuadro_10_umbralizado.png"))
        axk.imshow(rgb(im))
    else:
        axk.imshow(grab(nm, T))
    axk.set_xticks([]); axk.set_yticks([])
    axk.set_title(t, pad=1.5, fontsize=6.5)
fig.tight_layout(pad=0.2, w_pad=0.3, h_pad=0.4)
fig.savefig(os.path.join(out, "vision_estudio.pdf"), dpi=300)
fig.savefig(os.path.join(out, "vision_estudio.png"), dpi=200)
