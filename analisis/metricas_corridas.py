"""Métricas de las corridas reales con PID de seguimiento (lazo de velocidad RST o PI)."""
import os
DATOS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "datos", "corridas")
FIGS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "paper", "figuras")
import numpy as np, pandas as pd
R_W, CPR = 0.012, 140
UMBRAL_RPM = 65   # referencias consideradas (por encima de los dos umbrales de apagado)
CORRIDAS = [("PID + RST", "horario", "PIDRSTSINFF.csv"),
            ("PID + RST", "antihorario", "PIDRSTSINFF-1.csv"),
            ("PID + PI", "horario", "pidpissinff.csv")]

def metricas(f, carpeta=None):
    d = pd.read_csv(os.path.join(carpeta or DATOS, f), encoding="utf-8-sig"); a = d[d.auto_activo == 1]
    T = a.tiempo_s.iloc[-1] - a.tiempo_s.iloc[0]
    dist = np.mean([(a[f"encoder_m{m}"].iloc[-1] - a[f"encoder_m{m}"].iloc[0]) for m in (1, 2)]) * 2*np.pi*R_W/CPR
    v = a.linea_detectada == 1
    out = dict(T=T, dist=dist, vmed=dist/T, refmax=max(a.ref_m1_rpm.max(), a.ref_m2_rpm.max()),
               linea=100*v.mean(), elat=4*np.sqrt((a.error_norm[v]**2).mean()))
    ev, p0, p255, dp = [], [], [], []
    for m in (1, 2):
        r, y, p = a[f"ref_m{m}_rpm"].values, a[f"rpm_m{m}"].values, a[f"pwm_m{m}"].values
        on = r >= UMBRAL_RPM
        ev.append(np.sqrt(((r - y)[on]**2).mean())); p0.append(100*(p[on] == 0).mean())
        p255.append(100*(p[on] >= 255).mean()); both = on[1:] & on[:-1]  # pares de muestras consecutivas con el lazo encendido
        dp.append(np.sqrt((np.diff(p)[both]**2).mean()))
    out.update(evel=np.mean(ev), pwm0=np.mean(p0), pwm255=np.mean(p255), dpwm=np.mean(dp))
    return out

if __name__ == "__main__":
    for ley, sentido, f in CORRIDAS:
        m = metricas(f)
        print(f"{ley:10s} {sentido:12s} " + " ".join(f"{k}={v:.2f}" for k, v in m.items()))
