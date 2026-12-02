"""
eval_vision.py — Evaluación cuantitativa de variantes del umbral sobre los dos videos del estudio
preliminar (buena iluminación y oscuro), con el resto del pipeline idéntico (pipeline_vision.py).

Referencia (semiautomática, verificada visualmente en hojas de contacto):
  en la imagen corregida en gris, fila Y_REF, perfil suavizado; la cinta es el valle más oscuro.
  Hay línea si el contraste (mediana del perfil - mínimo) supera C_MIN niveles; su centro es el
  punto medio del tramo cuyo nivel es menor que (mínimo + mediana)/2.

Métricas por método:
  detección correcta  : hay línea en la referencia y el método entrega componente que cruza Y_REF
                        con centro a menos de TOL px del centro de referencia
  falso positivo      : el método entrega línea en un cuadro sin línea en la referencia, o la
                        entrega a más de TOL px de la referencia
  error de posición   : |centro método - centro referencia| en los cuadros correctos [px y cm]
  tiempo              : tiempo medio del pipeline completo por cuadro [ms] (este PC)
"""
import sys, os, time
import numpy as np, cv2
sys.path.insert(0, os.path.dirname(__file__))
import pipeline_vision as pv

Y_REF, C_MIN, TOL = 200, 25, 40          # fila de evaluación (imagen corregida), contraste, tolerancia px
PX_CM = 4.0 / 160.0                       # 160 px = 4 cm (calibración del artículo)

def referencia(bgr):
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    H = cv2.getPerspectiveTransform(pv.SRC, pv.DST)
    g = cv2.warpPerspective(gray, H, (320, 240)).astype(float)
    prof = cv2.GaussianBlur(g[Y_REF-2:Y_REF+3].mean(0).reshape(1, -1), (1, 9), 0).ravel()
    prof = prof[4:-4]; off = 4
    med, mn = np.median(prof), prof.min()
    if med - mn < C_MIN:
        return None
    k = int(np.argmin(prof)); lvl = (mn + med) / 2
    a = k
    while a > 0 and prof[a-1] < lvl: a -= 1
    b = k
    while b < len(prof)-1 and prof[b+1] < lvl: b += 1
    return off + (a + b) / 2.0

def umbral(gray_roi, metodo):
    if metodo == "fijo":
        return cv2.threshold(gray_roi, 75, 255, cv2.THRESH_BINARY_INV)[1]
    if metodo == "fijo110":
        return cv2.threshold(gray_roi, 110, 255, cv2.THRESH_BINARY_INV)[1]
    if metodo == "otsu":
        return cv2.threshold(gray_roi, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)[1]
    if metodo == "adaptativo":
        return cv2.adaptiveThreshold(gray_roi, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                     cv2.THRESH_BINARY_INV, 51, 15)
    if metodo == "mediana+fijo":
        return cv2.threshold(cv2.medianBlur(gray_roi, 3), 75, 255, cv2.THRESH_BINARY_INV)[1]
    if metodo == "hsv_v+otsu":     # canal V de HSV (máximo de B,G,R) con Otsu
        v = cv2.cvtColor(cv2.cvtColor(gray_roi, cv2.COLOR_GRAY2BGR), cv2.COLOR_BGR2HSV)[..., 2]
        return cv2.threshold(v, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)[1]
    raise ValueError(metodo)

def correr(bgr, metodo):
    h, w = bgr.shape[:2]
    top = h * pv.ROI_TOP // 100
    gray_roi = cv2.cvtColor(bgr[top:], cv2.COLOR_BGR2GRAY)
    binary = np.zeros((h, w), np.uint8); binary[top:] = umbral(gray_roi, metodo)
    _, mask = pv.rectify(bgr, binary)
    if mask.mean() / 255 > 0.95:
        return None
    best, _ = pv.select_contour(mask)
    if best is None:
        return None
    comp = np.zeros_like(mask); cv2.drawContours(comp, [best], 0, 255, cv2.FILLED)
    xs = np.where(comp[Y_REF] > 0)[0]
    if len(xs) == 0:
        return np.nan                      # hay línea pero no cruza la fila de evaluación
    return (xs.min() + xs.max()) / 2.0

# Etiquetas verificadas a mano en las hojas de contacto (cuadro -> sin línea / ambiguo)
SIN_LINEA = {"oscuro.mp4": set(range(95, 176)) | set(range(345, 386))}
AMBIGUOS = {"oscuro.mp4": {80, 85, 90, 180, 340, 390, 395}}

def cuadros(video, cada=5):
    cap = cv2.VideoCapture(video); i = 0
    while True:
        ok, im = cap.read()
        if not ok: break
        if i % cada == 0: yield i, im
        i += 1

RES = {}
if __name__ == "__main__":
    metodos = ["fijo", "fijo110", "otsu", "adaptativo", "mediana+fijo", "hsv_v+otsu"]
    for video in sys.argv[1:]:
        nom = os.path.basename(video)
        F = [(i, im) for i, im in cuadros(video) if i not in AMBIGUOS.get(nom, set())]
        ref = [None if i in SIN_LINEA.get(nom, set()) else referencia(im) for i, im in F]
        n_lin = sum(r is not None for r in ref)
        print(f"\n{nom}: {len(F)} cuadros, {n_lin} con línea en la referencia")
        for m in metodos:
            ok = fp = fn = fp0 = 0; err = []; t0 = time.perf_counter()
            for (_, im), r in zip(F, ref):
                x = correr(im, m)
                if r is None:
                    if x is not None: fp += 1; fp0 += 1
                    continue
                if x is None or (isinstance(x, float) and np.isnan(x)):
                    fn += 1; continue
                if abs(x - r) <= TOL: ok += 1; err.append(abs(x - r))
                else: fp += 1
            dt = (time.perf_counter() - t0) / len(F) * 1000
            e = np.array(err) if err else np.array([np.nan])
            RES.setdefault(m, []).append((nom, ok, n_lin, fn, fp, len(F) - n_lin, e, dt))
            print(f"  {m:13s} correctas {100*ok/n_lin:5.1f} %  no detecta {fn:3d}  falsas {fp:3d} (en cuadros sin línea {fp0}/{len(F)-n_lin})  "
                  f"error medio {e.mean():5.1f} px ({e.mean()*PX_CM:.2f} cm)  {dt:5.1f} ms/cuadro")
