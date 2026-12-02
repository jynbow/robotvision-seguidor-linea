# Cambios de la versión 0 a la versión 1 del paper

Respuesta punto por punto a las dos revisiones (bloques A y B del plan).

## Bloque A — texto y matemáticas

| Observación | Cambio en la v1 |
|---|---|
| Enfoque educativo sin evaluación de aprendizaje | Título nuevo (opción 1 de la revisión 2, por confirmar con el director). El paper ahora es de ingeniería: plataforma + comparación de arquitecturas. Se quitó "educación" de las palabras clave. |
| Sección II de Objetivos (formato de informe) | Integrada al final de la Introducción: objetivo general y seis específicos con un solo verbo de Bloom cada uno, en un párrafo. |
| Comparación PI vs RST injusta | Se demuestra que la realimentación del RST equivale a un PI incremental: Kp = −r1 = 0,264 y Ki = (r0 + r1)/Ts = 7,46. Nueva Tabla VIII con todas las variables que cambian entre arquitecturas. El texto ya no dice "el RST es mejor", sino "la arquitectura local funcionó mejor; no se pueden separar las causas". |
| Retardo de red no medido; atribución causal | Se usa la latencia medida (unos 20 ms, falta el método) y la antigüedad de la telemetría en los registros (mediana 16 ms, P95 46 ms). Con 1–2 muestras de retardo, el PI es estable con el modelo, así que el retardo **no** explica la oscilación. Nueva explicación, presentada como hipótesis: la incertidumbre de la ganancia de los motores (ver bloque B). |
| Umbrales de apagado distintos (50 vs 65 RPM) | Los indicadores de velocidad se recalcularon solo con referencia ≥ 65 RPM para las tres corridas. La diferencia se mantiene: 5–9 % frente a 47 % del tiempo con el PWM en un límite. |
| RST diseñado para otro modelo, sin procedimiento | Se reconstruyó el diseño: con el modelo de banco del motor de 1500 RPM (rueda derecha: a = 0,6236, b = 1,904), los coeficientes del firmware salen exactos de la ecuación diofántica. Da P = 1 − 0,838 q⁻¹ + 0,122 q⁻², con polos en 0,651 y 0,187 y ganancia estática 1 en las dos ruedas. Se agregó la ecuación (10). |
| Signo de la ec. (7) | Ahora es Δ = −47,7 ω, y se aclara que Δ > 0 gira en sentido horario. |
| Ec. (13) con d en vez de L | Se explica que la corrección con d = 2 cm es parcial (llevarla al eje exige L ≥ 18,5 cm) y que el lazo es un seguidor con punto de anticipación. |
| Dinámica del error de Kanayama (ec. 9) sin uso | Eliminada. Se conserva solo la definición del error en el marco del robot. |
| "Error lateral" mal nombrado | Ahora se llama "desplazamiento del punto de anticipación", condicionado a la detección. Se reporta también su percentil 95 y se discute el sesgo por excluir los tramos sin línea. |
| "No inventa línea" (afirmación absoluta) | Eliminada: la evaluación muestra que el umbral fijo marcó línea en 17 de 26 cuadros vacíos. |
| Pesos de la ecuación del puntaje S | Se explica el papel de cada término y que los pesos se ajustaron de forma empírica, sin análisis de sensibilidad. |
| Homografía sin verificación métrica | Se aclara que solo está calibrada la escala horizontal de la fila inferior. |
| Etiqueta "(Drive)" en la Fig. 3f | Corregida a "Umbral global, otro cuadro". |
| Costos en COP | Tabla con columnas en COP y USD. Se advierte que el PC no se incluye en el costo. |
| Ruedas 23×40 mm vs r = 1,2 cm; batería de 8,4 V | Se deja pendiente la verificación del diámetro de las ruedas. Se aclara la tensión de la batería frente a motores de 6 V. |
| Símbolos repetidos | Kp,v y Ki,v para el lazo de velocidad; Kp,l, Ki,l y Kd,l para el seguimiento. |
| Lenguaje de informe | Se reescribieron las expresiones señaladas ("ver la línea", "armar y comunicar", "se olvida", etc.). |
| Símbolos "dañados" (A_mix, δ, φ, signo menos) | No estaban dañados en el PDF: era un problema de cómo se extrajo el texto. No se cambió nada. |

## Bloque B — análisis con los datos existentes

- **Validación del modelo (nueva Fig. 4):** con una corrida que no intervino en el ajuste, el modelo da FIT 21 % y RMSE 33 RPM, y subestima la velocidad con PWM bajo. El ajuste por error de salida sobre datos en lazo cerrado da zona muerta negativa, así que se declara que la identificación en lazo abierto queda pendiente.
- **Robustez ante incertidumbre de ganancia (nueva Tabla VI y Fig. 6 rehecha):**
  - Factor de ganancia crítico del PI: 6,9 sin retardo, 3,8–3,9 con 1 muestra, 2,7 con 2 muestras, 1,0 con 9 muestras.
  - Factor de ganancia crítico del RST: 82.
  - El modelo de banco tiene una ganancia de 6 a 12 veces la del modelo del robot.
  - Con g = 6, la simulación da 16–44 % del tiempo con el PWM en un límite; en la pista se midió 47 %.
- **Pérdidas de línea (en la Tabla VII):**
  - Por minuto: 28 / 15 / 13.
  - Duración media / máxima: 0,4 / 1,1 s; 0,7 / 5,4 s; 1,8 / 24 s.
  - Todas se recuperaron.
- **Evaluación cuantitativa de los umbrales (nueva Tabla V):**
  - Métodos: fijo 75, fijo 110, Otsu y adaptativo.
  - Datos: los dos videos del Drive; en el video oscuro se marcaron a mano los 26 cuadros sin cinta.
  - Conclusión: ningún umbral global resuelve a la vez el cambio de iluminación y los cuadros vacíos.
- **Cuantización del encoder:**
  - Flancos por periodo: 3 a 65 RPM, 4,7 a 100 RPM y 8,4 a 180 RPM; resolución relativa del 33, 21 y 12 %.
  - Efecto de una cuenta sobre el PWM: 5,6 unidades con el RST, 52 con el PI y unas 23 con el PI después del Kalman.
- **Interacción de los lazos en cascada:** el lazo interno tiene un ancho de banda de 2 a 5 rad/s y el externo cruza 0 dB cerca de 0,8 rad/s (margen de fase de unos 45°). La separación es de 2,5 a 6 veces, marginal.
- **Estado del arte:** 10 referencias nuevas, todas de 2019–2026 (revistas IEEE TII, TIE, TMech, Sensors, Robotics, PeerJ CS, iJOE, CMC, IASC y EAEF). Se agregó la Tabla I comparativa, solo con datos verificados en las fuentes.

## Pendientes (en rojo en el PDF)
- Título: confirmarlo con el director.
- Programa y correo de Nicolás.
- Diámetro efectivo de las ruedas.
- CPU y RAM del PC usado en las corridas.
- Método con el que se midió la latencia de 20 ms.
- Enlace al repositorio.
- Modelo del error lateral como apéndice.
- Páginas exactas de la referencia de Branz et al.

## Bloque C — necesita el carro
- 5–10 corridas por configuración, en las mismas condiciones.
- Diseño 2×2: PI y RST, cada uno en el PC y en el ESP32.
- Medir el retardo de cada paso con marcas de tiempo.
- Identificar los motores en lazo abierto (escalones o PRBS) y caracterizar la zona muerta.
- Registrar todas las muestras en el ESP32.
- Usar una cámara cenital como referencia de la posición.
- Calibrar la homografía con una cuadrícula y medir la pista.
