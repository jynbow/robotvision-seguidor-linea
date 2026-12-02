"""Simulación del lazo de velocidad de una rueda (motor 1) para el paper.
Modelo incremental alrededor del punto de operación: G(s) = K/(tau s + 1).
- Planta integrada con paso de 1 ms; PWM retenido 20 ms (ZOH) y saturado a 0..255.
- Encoder de 140 cuentas por vuelta de rueda: la velocidad medida es el conteo entero de los
  últimos 20 ms (cuantización de 21,43 RPM), como en el firmware.
- RST del hub: usa la velocidad cruda del encoder, sin filtro (firmware).
- PI del PC: usa la velocidad filtrada por el Kalman del hub (telemetría), con una muestra de
  retardo de la telemetría y otra de la petición HTTP por Wi-Fi."""
import numpy as np

Ts, dt, CPR, U0 = 0.02, 0.001, 140, 0.0        # periodo, paso de integración, cuentas; modelo sin zona muerta
K1, TAU1 = 0.835, 0.302                         # rueda derecha (Tabla de motores)
RST1 = dict(t0=0.082943517, t1=0.066179960, s0=0.412665062, s1=-0.263541586, r0=0.412665062, r1=-0.263541586)
KG = 0.4375                                     # ganancia estacionaria del Kalman (Q = 49, R = 144)

def simular(ley, K, tau, ref_rpm=100.0, T=2.0, kp=2.545, ki=8.154, retardo_pi=2, semilla=0, kalman=True):
    rng = np.random.default_rng(semilla)
    n = int(round(T/Ts)); sub = int(round(Ts/dt))
    y = 0.0; pos = rng.uniform(0, 1)            # velocidad real [RPM] y posición en cuentas (fase aleatoria)
    u = 0.0; uabs = U0
    r_prev = rc_prev = e_prev = 0.0             # estados del RST
    integ = 0.0; yf = 0.0; cola = [0.0]*retardo_pi
    T_, Y, M, P = [], [], [], []
    for k in range(n):
        r = ref_rpm if k >= 1 else 0.0
        cuentas_ini = np.floor(pos)
        for _ in range(sub):                    # planta continua durante el periodo, con PWM fijo
            y += dt/tau*(K*(uabs - U0) - y)
            pos += (y + 0.0)/60.0*CPR*dt         # la rueda gira a y RPM sobre el punto de operación
        med = (np.floor(pos) - cuentas_ini)*60.0/(CPR*Ts)   # velocidad cuantizada del encoder
        if ley == "rst":
            rc = (RST1["t0"]*r + RST1["t1"]*r_prev - RST1["s1"]*rc_prev)/RST1["s0"]
            e = rc - med
            u = u + RST1["r0"]*e + RST1["r1"]*e_prev
            r_prev, rc_prev, e_prev = r, rc, e
        else:                                   # PI en el PC
            yf = yf + KG*(med - yf) if kalman else med   # Kalman del hub
            cola.append(yf); med_pc = cola.pop(0)   # retardo de telemetría y de la petición HTTP
            e = r - med_pc
            u_cand = kp*e + integ + ki*Ts*e
            if 0 - U0 < u_cand < 255 - U0: integ += ki*Ts*e      # integración condicional
            u = kp*e + integ
        uabs = float(np.clip(np.round(U0 + u), 0, 255))
        u = uabs - U0
        T_.append(k*Ts); Y.append(y); M.append(med); P.append(uabs)
    return np.array(T_), np.array(Y), np.array(M), np.array(P)

def polos_rst(K, tau):
    """Polos del lazo RST con la medida promedio del encoder, (z+1)/(2z)."""
    a = np.exp(-Ts/tau); b = K*(1 - a)
    c = np.polyadd(np.polymul(np.polymul([1, -1], [1, -a]), [2, 0]),
                   np.polymul([b*RST1["r0"], b*RST1["r1"]], [1, 1]))
    return np.roots(c)

def polos_pi(K, tau, kp, ki, retardo=2):
    """Polos del PI del PC con Kalman y 'retardo' muestras de retardo."""
    a = np.exp(-Ts/tau); b = K*(1 - a)
    num = np.polymul([kp + ki*Ts, -kp], [b*KG]); den = np.polymul(np.polymul([1, -1], [1, -a]), [1, -(1 - KG)])
    den = np.polymul(den, [1] + [0]*retardo)
    num = np.concatenate([np.zeros(len(den) - len(num)), num])
    return np.roots(den + num)

if __name__ == "__main__":
    print("polos RST |p|max = %.3f   PI (Kalman + 2 muestras) |p|max = %.3f" %
          (abs(polos_rst(K1, TAU1)).max(), abs(polos_pi(K1, TAU1, 2.545, 8.154)).max()))
    casos = [("RST hub", dict(ley="rst")), ("PI ideal", dict(ley="pi", retardo_pi=0, kalman=False)),
             ("PI PC", dict(ley="pi"))]
    for lbl, kw in casos:
        R = [simular(K=K1, tau=TAU1, semilla=s0, **kw) for s0 in range(20)]
        t = R[0][0]; Y = np.array([r[1] for r in R]); P = np.array([r[3] for r in R])
        ym = Y.mean(0); i5 = np.where(abs(ym - 100) > 5)[0]; ts = t[i5[-1]+1] if i5[-1]+1 < len(t) else np.nan
        fin = t > 1.2
        print("%-9s ts5%%=%.2f s  sobrepico=%.1f%%  rizado y=%.1f RPM  PWM std=%.1f  PWM max=%.0f" %
              (lbl, ts, ym.max()-100, Y[:, fin].std(), P[:, fin].std(), P.max()))
