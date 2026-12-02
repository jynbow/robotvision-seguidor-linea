# Recuperación fuerte al perder la línea durante una curva

## Comportamiento implementado

- Mientras la línea es visible se conserva el PID de posición y su respuesta suave.
- Si la línea desaparece cuando el carro ya estaba girando, el controlador conserva el último sentido de giro.
- En ese estado se introduce un error virtual de magnitud `1.5` y un ángulo virtual de `45 grados`, con el signo del último giro.
- El error virtual atraviesa el mismo PID de posición; no se sustituye por una referencia fija independiente.
- Se usa la rampa rápida de recuperación para que el primer comando después de perder la línea tenga suficiente fuerza.
- Cuando vuelve a detectarse la línea, el controlador abandona inmediatamente el refuerzo y vuelve a usar el error visual real.

## Diagnóstico

La página y el CSV incluyen:

- `error_control_norm`: error que realmente recibió el PID. Puede seguir siendo grande aunque el error visual no exista.
- `volantazo`: vale `1` mientras está activo el refuerzo por pérdida durante una curva.

## Valores actuales

- Giro previo mínimo por delta: `0.5 RPM`.
- Giro previo mínimo por ángulo: `2 grados`.
- Error virtual de recuperación: `1.5`.
- Ángulo virtual de recuperación: `45 grados`.
- Delta mínimo efectivo del volantazo: `40 RPM` a Vmax 80, aumentando
  proporcionalmente y limitado a `90 RPM`.

Durante `SIN LINEA`, la telemetría publica también el equivalente del error
virtual: aproximadamente `+/-1.5` normalizado y `+/-240 px` para la imagen de
320 px. Por tanto, la gráfica y el CSV muestran el valor usado por el control,
en lugar de sustituirlo por cero.

## Verificación realizada

- Compilación Release de `RobotVision` y `RobotVisionVideo`: correcta.
- Pruebas automáticas de control lateral, estudio de imagen, reproducción de video y memoria de curvas: correctas.
- La prueba lateral confirma que, al perder la línea durante un giro, el error de control no queda en cero y el delta aumenta hacia el mismo lado.
- Falta la comprobación física con el carro y las ruedas en el piso.

## Respaldo anterior

`respaldos/antes_volantazo_perdida_linea_20261029_165759`
