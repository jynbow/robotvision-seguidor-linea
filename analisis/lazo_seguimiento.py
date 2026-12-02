"""Margenes del lazo de seguimiento con un modelo cinematico linealizado.

Modelo (linea recta, angulos pequenos):
  e_theta' = Delta/47.7 * 1/(tau s + 1)      (giro producido por Delta, con el lazo de velocidad como 1er orden)
  e_y'     = v * e_theta
  e        = (e_y + (L - d) e_theta) / 4 cm  (medida corregida, ec. y_n)
  phi_deg  = 57.3 * e_theta
  Delta    = C(s) e + Kh phi_deg,  C(s) = Kp + Ki/s + Kd s
  retardo de la medida: e^{-s Td}  (un cuadro de 40 ms + ~10 ms de red en un sentido)
Lazo abierto:
  G(s) = [C(s) (v/s + L - d)/4 + 57.3 Kh] e^{-s Td} / (47.7 s (tau s + 1))
"""
import numpy as np

KP, KI, KD, KH = 8.0, 2.4, 0.5, 1.0
D_CORR = 2.0          # cm
TD = 0.05             # s

def lazo(w, L, v, tau, kh=KH, td=TD):
    s = 1j * w
    C = KP + KI / s + KD * s
    return (C * (v / s + L - D_CORR) / 4 + 57.3 * kh) * np.exp(-s * td) / (47.7 * s * (tau * s + 1))

def margenes(L, v, tau, kh=KH, td=TD):
    w = np.logspace(-2, 2, 200000)
    G = lazo(w, L, v, tau, kh, td)
    i = np.where(np.diff(np.sign(np.abs(G) - 1)))[0][-1]
    mf = (np.degrees(np.angle(G[i])) + 360) % 360 - 180
    return w[i], mf

if __name__ == "__main__":
    print("L[cm] v[cm/s] tau[s] | wc[rad/s] MF[deg] | sin Kh: wc MF")
    for L in (18.5, 21.7):
        for v in (15.2, 22.6):          # 121 y 180 RPM con r_w = 1,2 cm
            for tau in (0.2, 0.5):
                wc, mf = margenes(L, v, tau)
                wc0, mf0 = margenes(L, v, tau, kh=0)
                print(f"{L:5.1f} {v:6.1f} {tau:5.1f} | {wc:6.2f} {mf:6.0f} | {wc0:6.2f} {mf0:6.0f}")
