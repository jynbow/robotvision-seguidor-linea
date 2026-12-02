"""
pipeline_vision.py — Reproducción en Python/OpenCV del pipeline de visión de
RobotVision (src/image_preprocess.cpp + src/vision.cpp), con los mismos
parámetros por defecto del código C++:

  ROI 30–100 % (ImageSettings::roi_top / roi_bottom)
  gris -> umbral manual inverso 75 (THRESH_BINARY_INV), gamma 1, sin blur,
  sin ecualización ni morfología (valores por defecto de ImageSettings)
  homografía del trapecio (74,130)-(220,130)-(319,239)-(0,239) -> 320x240
  contornos externos, área >= 500 px, grosor >= 10 px, puntaje 0.50/0.35/0.15
  eje central por transformada de distancia + camino de costo mínimo (Dijkstra)
  suavizado por media móvil de radio 6, objetivo a 80 px de recorrido.

Se usa sólo para generar las figuras del artículo; no es el código del carro.
"""
import sys, heapq
import numpy as np
import cv2

ROI_TOP, ROI_BOTTOM = 30, 100
THRESH = 75
SRC = np.float32([[74, 130], [220, 130], [319, 239], [0, 239]])
DST = np.float32([[0, 0], [319, 0], [319, 239], [0, 239]])
MIN_AREA, MIN_THICK = 500, 10
LOOKAHEAD_PX = 80


def preprocess(bgr):
    """Devuelve gris de la ROI, máscara binaria (tamaño completo) y la ROI."""
    h, w = bgr.shape[:2]
    top = h * ROI_TOP // 100
    bottom = h * ROI_BOTTOM // 100
    gray_roi = cv2.cvtColor(bgr[top:bottom], cv2.COLOR_BGR2GRAY)
    _, bin_roi = cv2.threshold(gray_roi, THRESH, 255, cv2.THRESH_BINARY_INV)
    otsu, _ = cv2.threshold(gray_roi, 0, 255,
                            cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
    binary = np.zeros((h, w), np.uint8)          # negro fuera de la ROI
    binary[top:bottom] = bin_roi
    gray = np.zeros((h, w), np.uint8)
    gray[top:bottom] = gray_roi
    return gray, gray_roi, binary, (top, bottom), otsu


def rectify(bgr, binary):
    H = cv2.getPerspectiveTransform(SRC, DST)
    color = cv2.warpPerspective(bgr, H, (320, 240), flags=cv2.INTER_LINEAR)
    mask = cv2.warpPerspective(binary, H, (320, 240), flags=cv2.INTER_NEAREST)
    return color, mask


def thickness(contour, shape):
    m = np.zeros(shape, np.uint8)
    cv2.drawContours(m, [contour], 0, 255, cv2.FILLED)
    m = cv2.copyMakeBorder(m, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=0)
    d = cv2.distanceTransform(m, cv2.DIST_L2, 3)
    return 2.0 * d.max()


def select_contour(mask):
    cs, _ = cv2.findContours(mask.copy(), cv2.RETR_EXTERNAL,
                             cv2.CHAIN_APPROX_NONE)
    cands = []
    for c in cs:
        a = cv2.contourArea(c)
        if a < MIN_AREA or len(c) < 3:
            continue
        t = thickness(c, mask.shape)
        if t < MIN_THICK:
            continue
        near = c[:, 0, 1].max() / (mask.shape[0] - 1)
        cands.append((c, a, near))
    if not cands:
        return None, cs
    amax = max(a for _, a, _ in cands)
    # Sin cuadro previo el término temporal es igual al de área (vision.cpp)
    best = max(cands, key=lambda k: 0.50 * k[1] / amax + 0.35 * k[1] / amax
               + 0.15 * k[2])
    return best[0], cs


def center_path(component):
    """Eje central: transformada de distancia + Dijkstra (media resolución)."""
    s = 2
    m = cv2.resize(component, (component.shape[1] // s, component.shape[0] // s),
                   interpolation=cv2.INTER_NEAREST)
    m = (m > 127).astype(np.uint8) * 255
    p = cv2.copyMakeBorder(m, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=0)
    clr = cv2.distanceTransform(p, cv2.DIST_L2, 3)[1:-1, 1:-1]
    h, w = m.shape
    ys = np.where(m.any(axis=1))[0]
    if len(ys) == 0:
        return []
    max_y = ys.max()
    band = max(4, h // 20)
    best, start = -1, None
    for y in range(max(0, max_y - band), max_y + 1):
        for x in np.where(m[y] > 0)[0]:
            sc = clr[y, x] - 0.002 * abs(x - (w - 1) / 2) + 0.01 * (y - (max_y - band))
            if sc > best:
                best, start = sc, (x, y)
    # BFS de pasos
    steps = -np.ones((h, w), int)
    steps[start[1], start[0]] = 0
    q = [start]
    nb = [(-1, -1), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1)]
    i = 0
    while i < len(q):
        x, y = q[i]; i += 1
        for dx, dy in nb:
            nx, ny = x + dx, y + dy
            if 0 <= nx < w and 0 <= ny < h and m[ny, nx] and steps[ny, nx] < 0:
                steps[ny, nx] = steps[y, x] + 1
                q.append((nx, ny))
    ms = steps.max()
    far = steps >= int(ms * 0.9)
    score = np.where(far, clr + 3.0 * steps / max(ms, 1), -1)
    gy, gx = np.unravel_index(np.argmax(score), score.shape)
    # Dijkstra con penalización de bordes
    cost = np.full((h, w), np.inf)
    par = {}
    cost[start[1], start[0]] = 0
    pq = [(0.0, start)]
    while pq:
        c, (x, y) = heapq.heappop(pq)
        if c != cost[y, x]:
            continue
        if (x, y) == (gx, gy):
            break
        for dx, dy in nb:
            nx, ny = x + dx, y + dy
            if 0 <= nx < w and 0 <= ny < h and m[ny, nx]:
                st = 1.4142 if dx and dy else 1.0
                nc = c + st * (1 + 6.0 / (clr[ny, nx] + 0.5))
                if nc < cost[ny, nx]:
                    cost[ny, nx] = nc
                    par[(nx, ny)] = (x, y)
                    heapq.heappush(pq, (nc, (nx, ny)))
    path = [(gx, gy)]
    while path[-1] != start:
        path.append(par[path[-1]])
    path.reverse()
    return [(x * s + 1, y * s + 1) for x, y in path]


def smooth(path, r=6):
    P = np.array(path, float)
    out = np.empty_like(P)
    for i in range(len(P)):
        out[i] = P[max(0, i - r):min(len(P), i + r + 1)].mean(axis=0)
    return out


def target_on_path(P, dist):
    seg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    if seg[-1] <= dist:
        return P[-1], seg
    k = np.searchsorted(seg, dist)
    t = (dist - seg[k - 1]) / (seg[k] - seg[k - 1])
    return P[k - 1] + t * (P[k] - P[k - 1]), seg


def run(bgr):
    gray, gray_roi, binary, roi, otsu = preprocess(bgr)
    color_r, mask_r = rectify(bgr, binary)
    best, cs = select_contour(mask_r)
    out = dict(gray=gray, gray_roi=gray_roi, binary=binary, roi=roi, otsu=otsu,
               color_r=color_r, mask_r=mask_r, contours=cs, best=best)
    if best is None:
        return out
    comp = np.zeros_like(mask_r)
    cv2.drawContours(comp, [best], 0, 255, cv2.FILLED)
    path = smooth(center_path(comp))
    tgt, seg = target_on_path(path, LOOKAHEAD_PX)
    e_n = np.clip((tgt[0] - 159.5) / 160.0, -1.5, 1.5)
    out.update(comp=comp, path=path, target=tgt, e_n=e_n, length=seg[-1])
    return out


if __name__ == "__main__":
    for f in sys.argv[1:]:
        r = run(cv2.imread(f))
        print(f, "otsu=%.0f" % r["otsu"], "n_contornos=%d" % len(r["contours"]),
              "e_n=%s" % (("%.2f" % r["e_n"]) if "e_n" in r else "SIN LINEA"),
              "L=%s" % (("%.0f" % r["length"]) if "length" in r else "-"))
