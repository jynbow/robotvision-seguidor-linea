# Revisión de la separación de controladores y lista de mejoras

28/11/2026. Revisión independiente del código separado en `2_codigo_PC/include/controladores/` y `3_firmware_hub_ESP32/UDP_LISTENER_ESP32/`. Todo lo de esta revisión se hizo **sin cambiar ningún resultado numérico** de los controladores. Las mejoras de la sección 4 sí cambian el comportamiento, así que quedan propuestas para decidir.

---

## 1. Verificación: la separación no cambió nada

| Qué se comprobó | Cómo | Resultado |
|---|---|---|
| Leyes 0–3 (PID, TS, Mamdani, LQR) + FF + coordinador | Arnés propio, independiente de la prueba "golden": 4000 escenarios × 300 fotos = **1.2 millones de salidas**. Combina leyes, FF on/off, las dos fuentes de κ, "sin límites", retardo, r ≠ 0, pérdidas de línea, búsqueda, telemetría y el `.fis` real. Se compiló contra el código de antes (`respaldo_antes_separar`) y contra el nuevo, con -O0 y -O2. | **Huella idéntica** (`33e439c216f5a2d8`). Prueba de mutación: cambiar un 0.5 por 0.51 en el FF sí cambia la huella, así que el arnés detecta cambios. |
| Ley 4 (LQR de pose) | Simulación `pose_lqr_sim` en 3 escenarios, código viejo frente a nuevo | Salida idéntica byte a byte |
| PI de velocidad | Comparación línea a línea | Mismas fórmulas (diseño y paso); solo cambió de archivo |
| Firmware del hub | Compilado viejo y nuevo con el core esp32 4.0.0, función por función | 5906 funciones iguales. La única diferencia es una barrera `memw` en `writeCommandLed` (el LED), que no tiene efecto funcional |
| Compilación en tu PC (MSVC) | `COMPILAR_ROBOTVISION.cmd` | Compiló bien: `RobotVision.exe` del 28/11 a las 21:03 |

## 2. Errores y advertencias

| Dónde | Nivel | Resultado |
|---|---|---|
| PC, todos los .cpp (Linux y compilación cruzada para Windows con MinGW) | `-Wall -Wextra` | **0 advertencias, 0 errores** |
| PC, controladores | `-Wpedantic -Wshadow -Wconversion` | 0 |
| PC, controladores | Extra-estrictos: `-Wsign-conversion` (67), `-Wdouble-promotion` (17), `-Wfloat-equal` (15) | Son de estilo: índices `int` en `std::array`, float→double a propósito y comparaciones exactas de caché. No son errores. Limpiarlos es opcional |
| Firmware hub | `--warnings all` | **0** (el código de antes tenía 7, por `volatile ++`) |
| cppcheck (análisis estático) | warning + performance + style | Ningún error real; solo sugerencias de estilo |

**Corregido en esta revisión** (sin efecto en el control):

- `src/udp_controller.cpp`: `#pragma comment(lib, "ws2_32.lib")` ahora solo aplica con MSVC. En MinGW/CLion daba advertencia, y el enlace ya lo hace CMake.
- `tests/lateral_angle_regression.cpp`: **la prueba fallaba desde antes de separar.** Esperaba el arco de búsqueda viejo (80/50 RPM), pero el 19/11 se cambió a arco de radio fijo (50/122.7 RPM). Ahora calcula el valor esperado con la fórmula de `config.h`.

Todas las pruebas pasan: position_laws, two_vector, curve_memory, lateral_angle, calibration, image_study, video_playback, pose_lqr_sim.

---

## 3. ⚠️ Antes de seguir con las corridas del paper

1. **"PID sin límites" está en 1.** Así está en `1_ejecutar/robotvision_controladores.json`, y también es el valor por defecto en `config.h` (línea 390).
   - Con eso el PID corre sin zona muerta, sin recortes, sin anti-windup, sin filtro y sin rampa: es el modo de la prueba de inestabilidad.
   - Si las corridas del PID para el paper se hicieron así, hay que repetirlas con 0.
   - Recomiendo además cambiar el valor por defecto a 0 en `config.h`.
2. **El error no es el mismo en las 4 leyes** (detalle en 4.1). Conviene decirlo en el paper o unificarlo antes de comparar.

---

## 4. Mejoras propuestas (cambian el comportamiento)

Prioridad: 🔴 alta (afecta resultados o la comparación del paper) · 🟡 media · ⚪ baja.

### 4.1 Coordinador (común a todas las leyes)

- 🔴 **Unificar el error de entrada.**
  - PID: e = r − y, con la cámara llevada al eje (2 cm·tanθ) y zona muerta.
  - TS: error de la cámara con zona muerta, sin llevarlo al eje.
  - Mamdani: error crudo, sin zona muerta ni proyección.
  - LQR: e·`semi_m`, con su propia proyección d·tanφ.

  Con entradas distintas, la comparación entre controladores mezcla el efecto de la ley con el del sensor.
- 🔴 **Unificar la escala del error.** En el PID e = 1 equivale a 4 cm (medio ancho de suelo). En el LQR (`semi_m` = 2.4 cm) y en los comentarios del Mamdani equivale a 2.4 cm. Hay que usar la misma, medida con cinta métrica.
- 🟡 **Piso de 50 RPM en la rueda interna.** `usable()` sube a 50 RPM cualquier rueda que quede por debajo, salvo en curva fuerte (severidad ≥ 0.55).
  - Con Vmax = 95, el diferencial útil queda limitado a unos 45 RPM.
  - Es una no linealidad que ningún diseño (LQR, Mamdani) tuvo en cuenta.
- 🟡 **El tope de 6 RPM en recta solo existe para PID y TS**, no para Mamdani ni LQR. Además recorta el FF en curvas suaves. Hay que igualar o documentar.
- 🟡 **La geometría está repartida y desactualizada.**
  - `WHEEL_TRACK_CM` = 10.1 cm (arco de búsqueda) frente a los 12 cm medidos.
  - El FF toma D del parámetro del LQR de pose.
  - Mamdani y LQR usan las constantes de simulación.

  Debería haber una sola fuente de geometría (r = 1.2 cm, D = 12 cm).
- ⚪ El trim del motor derecho (0.96) multiplica (base − Δ), así que también escala el giro. Sería mejor aplicarlo solo a la base, o calibrarlo en el hub.
- ⚪ Las leyes suponen 40 ms entre fotos y el dt real varía. Se podría pasar dt a todas, y en el LQR rediseñar K si dt cambia mucho.

### 4.2 PID (ley 0)

- 🟡 **Derivada sobre la medida y no sobre el error** (−dy/dt). Hoy, si cambias r, la derivada da un salto (derivative kick).
- 🟡 **Anti-windup por retro-cálculo** en vez de integración condicional. Con el tope de 6 RPM en recta, la integral casi nunca se acepta.
- ⚪ **K_ángulo trabaja en grados** y se suma a un error normalizado. Usar radianes o normalizar el ángulo deja las ganancias con unidades coherentes.
- ⚪ La zona muerta (0.04 y 2°) puede producir un ciclo límite pequeño; vale la pena probar valores menores.

### 4.3 Difuso TS (ley 1)

- 🟡 La entrada es el error en la fila de la cámara, no en el eje. Usar el mismo e = r − y del PID haría justa la comparación.
- ⚪ La tabla de reglas y los singletons están fijos en el código. Leerlos de un archivo, como el Mamdani, permitiría ajustarlos sin recompilar.
- ⚪ G_u = 30 RPM fijo. Se podría optimizar en MATLAB con el modelo del carro (`MODELO_CARRO_IDENTIFICACION`).

### 4.4 Difuso Mamdani (ley 2)

- 🟡 **La derivada usa el error ya saturado.** de_n sale de e_n = sat(k_e·e). Si el error pasa de 1, de_n vale 0 justo cuando más se necesita. Hay que calcular de_n con el error sin saturar.
- 🟡 **Sin acción integral.** En curvas largas queda un error permanente (el FF lo compensa en parte). Opción: PD-difuso + término I.
- ⚪ Los métodos lom/mom dan salida a escalones ("mesetas"); centroid es más suave.
- ⚪ Quitar de la página y del JSON los parámetros que ya no se usan (`g_u`, `kv_vel`).

### 4.5 LQR (ley 3)

- 🔴 **`semi_m` = 0.024 m y la cámara da 4 cm**: ver 4.1. Con la escala equivocada, la K óptima se aplica a un estado mal medido.
- 🟡 **φ[k−1] como retardo de la medida.** Lo correcto es meter el retardo en el modelo (estado aumentado) y diseñar K con él. Pasar la medida vieja sin rediseñar solo quita fase.
- 🟡 **Diseñar K con la base real** y no con Vmax. Durante la rampa y con `base_factor` la velocidad real es menor. Rediseñar cuesta 7.7 µs, así que se puede hacer en cada foto.
- ⚪ Sin integrador: agregar un estado ∫p (LQI) elimina el error en curvas sin depender del FF.

### 4.6 LQR de pose (ley 4)

- 🔴 **CPR del encoder.** El hub tiene 140 por defecto (`DEFAULT_PPR`) y el motor real es de 271. Si en la NVS del hub (`r_ppr`) no está guardado 271, la odometría tiene un error de escala del 94 %. Hay que verificarlo en la página del hub.
- 🟡 La calibración de la cámara es inconsistente: el trapecio da 23.4 cm y el modelo pinhole otro valor. Medir con cinta en 20 y 25 cm.
- ⚪ Su `kappa_ff` es aparte del K_ff global. Unificar ayudaría a la comparación con y sin FF.

### 4.7 Feedforward

- 🟡 **La fuente 0 no es FF "puro".** El arco hacia v2 incluye el error lateral, así que parte de la acción es realimentación.
- 🟡 **La fuente 1 usa solo 3 puntos de unos 5 cm de cinta**, así que es ruidosa. Mejor ajustar un círculo por mínimos cuadrados a todo `ground_path`, o usar la curvatura de la memoria de camino de la ley 4.
- ⚪ D sale de `lqr_pose.track_m`. Mejor usar la geometría común de 4.1.

### 4.8 PI de velocidad (PC)

- 🔴 **Probablemente el modelo es de los motores viejos.** K y τ de `pi_velocidad.h` están marcados como "PROVISIONAL" y vienen de `lazo_velocidad.m`. Si se identificaron con los N20 de 1500 RPM, no sirven para los actuales de 3000 RPM, cuya ganancia casi se duplicó. Hay que reidentificar y rediseñar.
- 🟡 **Transporte.** Manda un POST HTTP por cada muestra por WiFi, y la latencia variable produce los tirones. Mejor UDP, o el PI dentro del hub.
- ⚪ Por debajo de 50 RPM apaga el lazo y borra la integral, lo que causa arranque-parada a baja velocidad. Tampoco puede invertir el giro (PWM 0..255).

### 4.9 RST del hub (firmware)

- 🔴 **El RST M2 tiene el numerador del controlador S(z) copiado del M1.** El prefiltro es 0.4266/−0.3107 pero el controlador usa 0.4127/−0.2635, iguales a M1. El comentario del código dice que se dejó así "como aparece en la captura". Parece un error al transcribir el bloque de Simulink. Hay que revisar el diseño; requiere poder flashear.
- 🟡 `DEFAULT_PPR` = 140 (ver 4.6). El comentario del Kalman también supone 140.
- ⚪ Q y R del Kalman están marcados como preliminares; se pueden ajustar con datos reales del motor de 3000 RPM.

---

## 5. Orden sugerido

1. Poner "PID sin límites" en 0 y revisar `r_ppr` en el hub. No requiere programar.
2. Unificar la escala y la fuente del error (4.1). Es lo que más pesa en la comparación del paper.
3. Arreglar la derivada del Mamdani (de_n sin saturar) y el `semi_m` del LQR.
4. Reidentificar los motores de 3000 RPM y rediseñar el PI y el RST (este último cuando se pueda flashear).

Después de cada cambio, correr `ControladoresGolden`: la huella debe cambiar solo cuando se quiere cambiar el comportamiento.
