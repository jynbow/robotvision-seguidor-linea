# Primera prueba completa: visión + RST de velocidad

Este modo conecta la visión completa con los dos lazos RST ya identificados.

## Qué hace

- RobotVision aplica umbral, ROI y perspectiva cenital.
- Hough obtiene dos tramos: cercano y lejano, unidos como una polilínea.
- El PC calcula `deltaRPM` y envía `SPD:<RPM_M1>:<RPM_M2>` en cada cuadro nuevo.
- Recta: aproximadamente `120/120 RPM`.
- Giro: `M1 izquierda = base + deltaRPM`; `M2 derecha = base - deltaRPM`.
- En una esquina la base baja hacia `80 RPM` y la rueda interior puede parar.
- La ESP convierte cada referencia en PWM con el RST propio de esa rueda y su encoder.

## Procedimiento seguro

1. Levantar el carro para que las dos ruedas puedan girar sin tocar el piso.
2. Cargar `UDP_LISTENER_ESP32.ino` en la ESP32 normal.
3. Encender el sistema. El TB6612 inicia en `STANDBY` y los motores no deben girar.
4. Abrir `http://192.168.4.1` y pulsar `Toggle Driver`. Debe indicar `Driver ON`.
5. Ejecutar RobotVision y abrir `http://localhost:8081`.
6. Colocar una línea claramente visible y aproximadamente centrada ante la cámara.
7. Pulsar `ACTIVAR PRUEBA VISIÓN (20 s)` y aceptar la advertencia.
8. Confirmar que el camino rojo/amarillo tenga dos tramos y que el punto azul
   marque la unión de Hough. Observar además referencias, RPM, `delta-u` y PWM.
9. Pulsar STOP ante cualquier comportamiento inesperado. Un comando manual cancela
   inmediatamente la prueba automática.

## Resultado mínimo esperado

- Ambos encoders deben mostrar RPM positivas cuando la referencia es positiva.
- Cada PWM puede ser diferente aunque ambas referencias sean iguales.
- Las RPM deben acercarse a sus referencias sin quedar en PWM máximo.
- Al mover la línea a la derecha debe aumentar M1 y disminuir M2; a la izquierda,
  debe ocurrir lo contrario.
- Al ocultar la línea, ambos motores deben detenerse.

## Protecciones incorporadas

- Pérdida de línea o cámara: referencias `0,0`.
- Más de 500 ms sin paquete `SPD`: STOP local en la ESP32.
- RPM con signo contrario durante tres muestras: falla enclavada y STOP.
- Sobrevelocidad superior a 3300 RPM: falla enclavada y STOP.
- Para liberar una falla se debe enviar un comando manual STOP.
- La prueba termina automáticamente después de 20 segundos.

## Qué registrar

Copiar varias líneas `[RST]` del monitor serial, especialmente:

`SP`, `RPM`, `dU` y `PWM` de M1 y M2.

Con esos datos se ajustan primero la velocidad base y después las ganancias de
dirección; no se deben cambiar a la vez que los coeficientes RST.
