# Controladores del carro: un archivo por controlador

Separación del 28/11/2026. Cada controlador está en su propio archivo, en `include/controladores/` (y `src/controladores/`). El resultado numérico es **idéntico bit a bit** al de antes de separar. Se verificó así:

- Una huella de más de 130 000 salidas de los cuatro controladores de posición, con 32 combinaciones de opciones, más el TS, el FIS, el LQR y el PI.
- Las pruebas existentes y la simulación del LQR de pose.
- En el firmware, el código máquina de las 5377 funciones es igual.

## Mapa

| Archivo | Qué es | Ley en la página |
|---|---|---|
| `controladores/comun.h` | Número de ley, saturación y geometría nominal (r = 1.2 cm, D = 12 cm) | — |
| `controladores/ley_pid.h` | **PID** de posición: e = r − y, retardo extra, derivada filtrada, integral con anti-windup | 0 |
| `controladores/ley_ts.h` | **Difuso Takagi-Sugeno** de orden 0 (15 reglas, función pura) | 1 |
| `controladores/ley_mamdani.h` | **Difuso Mamdani** puro: e_n, de_n, salida = FIS·G | 2 |
| `controladores/fis_motor.h` | Lector y evaluador del `.fis` de MATLAB (motor del Mamdani) | 2 |
| `controladores/ley_lqr.h` | **LQR por cámara** de 3 estados (Riccati, φ[k−1]) | 3 |
| `controladores/ley_lqr_pose.h` | **LQR de pose** (x, y, θ) con encoders y memoria de la línea | 4 |
| `controladores/lqr_pose_params.h` | Constantes del LQR de pose | 4 |
| `controladores/feedforward.h` | **Feedforward** de curvatura, común a todas las leyes | todas |
| `controladores/coordinador_posicion.h` | Coordinador (ver abajo) | 0–3 |
| `controladores/pi_velocidad.h` / `src/controladores/pi_velocidad.cpp` | **PI de velocidad** en el PC: ley y diseño | Velocidad: PI en el PC |
| `controladores/rst_hub.h` | **RST de velocidad** del hub: ecuaciones, coeficientes y envío SPD | Velocidad: RST en la ESP32 |
| `3_firmware_hub_ESP32/UDP_LISTENER_ESP32/rst_velocidad.h` | El RST que de verdad corre en la ESP32 | — |
| `3_firmware_hub_ESP32/UDP_LISTENER_ESP32/kalman_velocidad.h` | Kalman de la velocidad de cada rueda (hub) | — |

**Qué hace el coordinador.** No es un controlador. Se encarga de:

- validar la foto;
- predecir y buscar cuando se pierde la línea;
- aplicar la zona muerta;
- fijar la velocidad base según la curva y la rampa de arranque;
- elegir la ley y sumarle el feedforward;
- aplicar el tope de giro, el filtro y la rampa (solo PID y TS);
- saturar cada rueda.

**Archivos que quedaron con el nombre viejo.** `classic_position_pid_controller.h`, `pose_lqr.h`, `pose_lqr_params.h` y `fis_engine.h` solo redirigen a los nuevos, para no romper las pruebas viejas. `position_laws.h` es el índice de las leyes.

## Dónde sale lo que cada controlador manda

Para encontrarlo, buscar `>>> SALIDA` en el código.

| Controlador | Archivo | Qué sale |
|---|---|---|
| PID | `ley_pid.h`, función `output()` | ΔRPM = Kp·e + Ki·∫e + Kd·de/dt + Kh·ángulo + FF |
| TS | `ley_ts.h`, función `delta_rpm()` | ΔRPM = u_TS·G_u |
| Mamdani | `ley_mamdani.h`, función `step()` | ΔRPM = u_FIS·G |
| LQR | `ley_lqr.h`, función `step()` | u [rad/s] → ΔRPM = 47.746·u, más `base_factor` |
| Feedforward | `feedforward.h`, función `delta()` | Δ_FF = K_ff·base·κ·D/2 |
| Coordinador (leyes 0–3) | `coordinador_posicion.h` | izquierda = base + Δ, derecha = (base − Δ)·trim [RPM] |
| LQR de pose (ley 4) | `main.cpp` | `out.left_rpm`, `out.right_rpm` |
| Envío, modo RST | `rst_hub.h` | UDP `SPD:<izq>:<der>` → el RST del hub genera el PWM |
| Envío, modo PI en el PC | `pi_velocidad.h` + `pc_speed_loop.cpp` | PWM 0..255 por HTTP `pair_start` |
| RST (firmware) | `rst_velocidad.h`, función `calculateRSTControl()` | PWM con signo, entre −255 y 255 |

## Comprobar que un cambio no altera ningún resultado

```
cmake --build out/build/cmd-release --target ControladoresGolden
out\build\cmd-release\ControladoresGolden.exe
```

El programa imprime una "huella" de todas las salidas.

1. Córrelo antes del cambio y anota la huella.
2. Haz el cambio y córrelo otra vez.
3. Si la huella es la misma, ningún número cambió.

Con GCC en Linux la huella de referencia es `ca78a45c1cea4ed5`. Con MSVC puede ser otra, porque usa otras funciones exp y tan; en ese caso compara siempre antes y después en el mismo PC.

## Optimizaciones aplicadas (sin cambiar resultados)

- **Mamdani: 3.7 veces más rápido** (de 5.2 µs a 1.4 µs por evaluación).
  - Las pertenencias de la salida en los 101 puntos se calculan una sola vez, al leer el `.fis`. Antes se recalculaban en cada foto: 25 reglas × 101 puntos, con exp() en cada uno.
  - Los métodos (and, or, imp, agg, defuzz) y el tipo de cada función de pertenencia se convierten a código numérico al cargar el archivo, en vez de comparar textos.
- **TS:** se saltan las reglas cuya entrada tiene pertenencia 0, y las tablas son `constexpr`.
- **Cero advertencias:**
  - En el PC: `-Wall -Wextra` en todo el programa, y `-Wshadow -Wconversion -Wpedantic` en los controladores.
  - En el firmware: `--warnings all`. Había 11 advertencias de C++20 por `volatile` y por campos sin iniciar en LEDC.
- **Código muerto quitado:** una asignación de `control_error` en la búsqueda que nunca se leía.
