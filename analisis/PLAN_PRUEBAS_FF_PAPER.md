# Plan de pruebas para el paper: controladores con y sin feedforward

Objetivo: comparar las 5 leyes de posición del espcar, cada una **sin FF** y **con FF** de curvatura, en la misma pista y con las mismas condiciones, y sacar métricas y figuras listas para el paper.

---

## 1. Qué cambió en el código (ya preparado)

**Interruptor común de feedforward para todas las leyes.** Está en la página, en el grupo nuevo **"Feedforward (todas las leyes)"**, que aparece primero en el selector EDITAR.

| Recuadro | Valores | Qué hace |
|---|---|---|
| FF ACTIVO | 0 = sin FF, 1 = con FF | Interruptor de las pruebas |
| K_ff | 1 = nominal (0 a 5) | Escala del FF |
| Fuente de curvatura | 0 = punto lejano v2, 1 = cinta (3 puntos) | De dónde sale κ |

**Ley del FF**, idéntica para las leyes 0–3:

  Δ_FF = K_ff · base · κ · D/2,  con D = 0.12 m

- Fuente 0: κ = 2·x₂ / (x₂² + y₂²), el arco que va del eje al punto lejano.
- Fuente 1: κ = 4·Área / (|ab|·|bc|·|ca|), con 3 puntos de la cinta.
- κ pasa por un pasa-bajos (α = 0.5) y se limita a ±40 1/m.
- Mamdani y LQR (ley 3) usan su base final.

| Ley | Nº | Cómo entra el FF |
|---|---|---|
| PID clásico | 0 | u = Kp·e + Ki·∫e + Kd·ė + Kh·ángulo **+ Δ_FF** |
| Difuso TS | 1 | Δ = TS(e, ángulo) **+ Δ_FF** |
| Difuso Mamdani (puro) | 2 | Δ = FIS(e, ė)·G **+ Δ_FF** |
| LQR | 3 | Δ = −K·[p, φ[k−1], u_prev]·47.7 **+ Δ_FF** |
| LQR de pose | 4 | Su propio FF ω_r = v·κ, con κ de la memoria de camino. El interruptor solo lo prende o apaga; K_ff y la fuente **no** le aplican |

**Registro automático:**
- Los CSV se nombran solos: `robotvision_control_<LEY>_<sinFF|conFF>_<fecha>.csv`, por ejemplo `robotvision_control_MAMDANI_conFF_2026-11-28T10-15-02.csv`.
- La primera línea del CSV dice la ley, ff_on, K_ff y la fuente.
- Columna nueva: `ff_rpm`, el aporte del FF en cada muestra.
- La línea de estado de la página muestra **"CON FF" / "SIN FF"** junto a la ley.

Probado en simulación del controlador: con FF = 0 la salida es idéntica a la de antes; con FF = 1 y una curva a la derecha (κ ≈ 1.2 1/m), las 4 leyes agregan +9.5 RPM de diferencial.

---

## 2. Preparación (una sola vez, ~10 min)

- [ ] **Instalar el código.**
  - Si la USB está conectada a Claude, se sube directo.
  - Si no: copiar `INSTALAR_FF.cmd` y la carpeta `paquete_ff` a `D:\Control\RobotVision\` y darle doble clic. Hace respaldo en `respaldo_antes_ff_global`.
- [ ] **Compilar:** cerrar RobotVision y ejecutar `2_codigo_PC\COMPILAR_ROBOTVISION.cmd`.
- [ ] Abrir RobotVision y verificar que en EDITAR aparezca **"Feedforward (todas las leyes)"**.
- [ ] Verificación rápida con el carro levantado (ruedas al aire):
  - Poner FF ACTIVO = 1.
  - Poner la cinta curvada frente a la cámara.
  - En DATOS, `ff_rpm` debe ser distinto de 0.
  - Con la curva a la derecha debe ser positivo (rueda izquierda más rápida).
- [ ] Crear la carpeta del día, por ejemplo `D:\Control\RobotVision\pruebas_paper_2026-11-28\`, para guardar todos los CSV.

---

## 3. Condiciones fijas (iguales en las 30 corridas)

Revisarlas antes de empezar y no tocarlas durante las pruebas.

- [ ] **PID sin límites = 0** (está en 1 desde la prueba de inestabilidad).
- [ ] **PID retardo extra = 0**.
- [ ] **PID: referencia r = 0**.
- [ ] **Lazo de velocidad: RST en la ESP32**, no el PI del PC, que va a tirones.
- [ ] **Vmax visión:** un solo valor para todas las corridas. Sugerido: el más alto con el que las 10 configuraciones completan la vuelta, probablemente 100–130 RPM.
- [ ] **K_ff = 1** y **fuente = 0**. Las variantes van aparte, en la sección 6.
- [ ] **Fuente del error** (1 punto / 2 vectores): la misma para todas.
- [ ] **Ganancias de cada ley:** las mejores que ya tienes. Exportar o copiar `1_ejecutar\robotvision_controladores.json` a la carpeta del día, para que el paper pueda citar los valores exactos.
- [ ] Misma pista, mismo punto de salida y mismo sentido de giro.
- [ ] Batería cargada. Medir el voltaje al inicio de cada bloque de ley y anotarlo.
- [ ] Misma iluminación (la cámara es sensible a esto).

---

## 4. Matriz de pruebas: 5 leyes × 2 FF × 3 repeticiones = 30 corridas

Cada corrida es **1 vuelta completa** desde el punto de salida.

Para no sesgar con la batería, **dentro de cada ley se alternan sin y con FF** (S, C, S, C, S, C) en vez de hacer las tres sin FF seguidas.

| ID | Ley | FF | Rep | ¿Vuelta completa? | Pérdidas visibles | Observaciones |
|---|---|---|---|---|---|---|
| 01 | 0 PID | sin | 1 | ☐ | | |
| 02 | 0 PID | con | 1 | ☐ | | |
| 03 | 0 PID | sin | 2 | ☐ | | |
| 04 | 0 PID | con | 2 | ☐ | | |
| 05 | 0 PID | sin | 3 | ☐ | | |
| 06 | 0 PID | con | 3 | ☐ | | |
| 07 | 1 TS | sin | 1 | ☐ | | |
| 08 | 1 TS | con | 1 | ☐ | | |
| 09 | 1 TS | sin | 2 | ☐ | | |
| 10 | 1 TS | con | 2 | ☐ | | |
| 11 | 1 TS | sin | 3 | ☐ | | |
| 12 | 1 TS | con | 3 | ☐ | | |
| 13 | 2 Mamdani | sin | 1 | ☐ | | |
| 14 | 2 Mamdani | con | 1 | ☐ | | |
| 15 | 2 Mamdani | sin | 2 | ☐ | | |
| 16 | 2 Mamdani | con | 2 | ☐ | | |
| 17 | 2 Mamdani | sin | 3 | ☐ | | |
| 18 | 2 Mamdani | con | 3 | ☐ | | |
| 19 | 3 LQR | sin | 1 | ☐ | | |
| 20 | 3 LQR | con | 1 | ☐ | | |
| 21 | 3 LQR | sin | 2 | ☐ | | |
| 22 | 3 LQR | con | 2 | ☐ | | |
| 23 | 3 LQR | sin | 3 | ☐ | | |
| 24 | 3 LQR | con | 3 | ☐ | | |
| 25 | 4 LQR pose | sin | 1 | ☐ | | |
| 26 | 4 LQR pose | con | 1 | ☐ | | |
| 27 | 4 LQR pose | sin | 2 | ☐ | | |
| 28 | 4 LQR pose | con | 2 | ☐ | | |
| 29 | 4 LQR pose | sin | 3 | ☐ | | |
| 30 | 4 LQR pose | con | 3 | ☐ | | |

Si una corrida falla por algo externo (se cae el WiFi, alguien mueve la pista, se tropieza el carro), se repite y se anota. Si falla porque el controlador pierde la línea, **eso es un resultado**: se guarda el CSV y se marca "no completó".

**Tiempo estimado:** unos 3 min por corrida (preparar, correr, exportar). En total, 1.5 a 2 horas con cambios de batería.

---

## 5. Procedimiento de cada corrida

1. Elegir la ley en el selector de ley de posición.
2. EDITAR → "Feedforward" → poner **FF ACTIVO** en 0 o 1. Confirmar en la línea de estado que dice "SIN FF" o "CON FF".
3. Poner el carro en el punto de salida.
4. Abrir **DATOS / AUTOTUNE PID** → **BORRAR DATOS** → **INICIAR REGISTRO**.
5. Arrancar el control y dejar que dé 1 vuelta.
6. Detener el carro → **DETENER REGISTRO** → **EXPORTAR CSV + AJUSTE**.
7. Mover el CSV a la carpeta del día. El nombre ya trae la ley y el FF; no hay que renombrarlo.
8. Marcar la fila en la tabla.

Opcional: grabar video con el celular de 1 corrida sin FF y 1 con FF por ley, para el paper o la presentación.

---

## 6. Pruebas extra (si sobra tiempo; aportan al paper)

**A. Barrido de K_ff.** Hacerlo con la ley que mejor salió y con el Mamdani: K_ff = 0.5, 1.0 y 1.5, con 2 repeticiones cada uno. Muestra si el FF nominal, el que sale de la cinemática, es el óptimo.

**B. Fuente de κ.** Comparar fuente 0 (v2) contra fuente 1 (cinta) con K_ff = 1, en 1 o 2 leyes.

**C. Velocidad.** Repetir el mejor par (sin/con FF) a una Vmax más alta. El FF debería ayudar más a mayor velocidad, porque la parte del giro que hay que anticipar crece con v.

En estas pruebas el nombre del CSV no incluye K_ff ni la fuente, así que conviene ponerlas en una subcarpeta aparte, por ejemplo `extra_Kff_0.5`. La primera línea del CSV sí guarda esos valores.

---

## 7. Análisis (MATLAB, automático)

Con todos los CSV en la carpeta del día:

```matlab
R = analizar_corridas_ff('D:\Control\RobotVision\pruebas_paper_2026-11-28');
```

**Genera en esa carpeta:**
- `resumen_corridas.csv`: una fila por corrida.
- `resumen_ley_ff.csv`: media y desviación por ley y FF. Es la tabla del paper.
- `fig_rms_error.png` y `fig_esfuerzo.png`: barras agrupadas sin FF / con FF por ley.
- `fig_e_t_<LEY>.png`: e(t) sin FF frente a con FF para cada ley.

**Métricas** (solo con el carro andando):

| Métrica | Qué mide |
|---|---|
| rms_e, max_e, iae | Error lateral normalizado (precisión del seguimiento) |
| rms_e_cm | Error en cm, desde el vector v3 al eje |
| rms_u | Esfuerzo de control (RMS de ΔRPM) |
| rms_du | Suavidad: los volantazos dan valores grandes |
| ff_frac | Qué parte del giro la pone el FF |
| pct_linea, perdidas | Robustez: tiempo con la línea vista y número de pérdidas |
| v_media, duracion | Velocidad media y tiempo de vuelta |

El script se probó en Octave con datos sintéticos; las tablas salen bien. Las figuras se generan en MATLAB normal.

---

## 8. Advertencias para interpretar (van en la discusión del paper)

- **PID y TS** tienen un tope de diferencial de **6 RPM en recta**, que crece solo en las curvas detectadas. Ese tope también recorta el FF en curvas suaves. **Mamdani y LQR no tienen ese tope.** Hay que mencionarlo para que la comparación sea justa.
- **LQR (ley 3)** usa φ[k−1] por pedido del ingeniero, lo que agrega 40 ms de retardo en el ángulo.
- **LQR de pose (ley 4)** es sensible a la calibración: CPR del encoder (140 o 271, sin confirmar) y geometría de la cámara. Si no completa la vuelta, reportarlo como limitación.
- **Mamdani** es puro: G fija, sin ganancia por velocidad y sin reducir la base.
- El FF solo actúa con la línea detectada. Durante la recuperación (línea perdida) vale 0.
