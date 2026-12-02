"""Identificación del modelo de cada motor a partir de las corridas reales con RST.
Datos: PWM aplicado y velocidad de la rueda que el hub reporta por telemetría (una muestra cada
~62 ms en el registro del PC). Modelo: primer orden con desplazamiento por la zona muerta,
    y[k+1] = a y[k] + b u[k] + c,   K = b/(1-a),  tau = -Ts/ln(a),  u0 = -c/b.
Se ajusta por error de salida (se simula el modelo con el PWM medido y se minimiza la diferencia
con la velocidad medida), que es menos sensible al ruido que el ajuste de un paso."""
import numpy as np, pandas as pd, sys
from scipy.optimize import least_squares
CORRIDAS = ["PIDRSTSINFF.csv", "PIDRSTSINFF-1.csv", "fuzzyrstsinFF.csv",
            "robotvision_graficas_MAMDANI_sinFF_2026-11-28T15-39-30-058Z.csv", "LQRRSTSINFF.csv"]

def segmentos(d, m):
    """Tramos continuos con el control activo y muestras cada ~62 ms."""
    t = d.tiempo_s.values; ok = (d.auto_activo.values == 1)
    cortes = np.where((np.diff(t) > 0.09) | ~ok[1:])[0] + 1
    for s in np.split(np.arange(len(t)), cortes):
        s = s[ok[s]]
        if len(s) > 40:
            yield t[s], d[f"pwm_m{m}"].values[s].astype(float), d[f"rpm_m{m}"].values[s].astype(float)

def simular(p, u, y0, Ts):
    K, tau, u0 = p; a = np.exp(-Ts/tau); y = np.empty_like(u); y[0] = y0
    for k in range(len(u)-1):
        y[k+1] = a*y[k] + K*(1-a)*max(u[k] - u0, 0.0)
    return y

def identificar(m, carpeta="."):
    segs = [sg for f in CORRIDAS for sg in segmentos(pd.read_csv(f"{carpeta}/{f}", encoding="utf-8-sig"), m)]
    Ts = np.median(np.concatenate([np.diff(s[0]) for s in segs]))
    def res(p): return np.concatenate([simular(p, u, y[0], Ts) - y for _, u, y in segs])
    sol = least_squares(res, [1.0, 0.3, 10.0], bounds=([0.05, 0.03, -100], [20, 2.0, 150]))
    rms = np.sqrt(np.mean(sol.fun**2)); sy = np.std(np.concatenate([y for *_, y in segs]))
    return sol.x, rms, 100*(1 - rms/sy), Ts, segs

if __name__ == "__main__":
    for m, rueda in [(1, "izquierda (M1 firmware)"), (2, "derecha (M2 firmware)")]:
        (K, tau, u0), rms, fit, Ts, segs = identificar(m)
        print(f"motor {m} {rueda}: K={K:.3f} RPM/PWM  tau={tau:.3f} s  zona muerta={u0:.1f} PWM  "
              f"RMS={rms:.1f} RPM  ({len(segs)} tramos, Ts={Ts*1000:.0f} ms)")
