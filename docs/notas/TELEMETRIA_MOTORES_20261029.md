# Telemetría sincronizada de motores — 2026-10-29

## Problema corregido

RobotVision consultaba `/getAllData` por HTTP. Al vencer una consulta, sustituía
la muestra completa por ceros aunque el carro siguiera moviéndose.

## Funcionamiento nuevo

- La tarea de encoders genera una muestra cada 20 ms.
- En ese mismo ciclo se capturan cuentas, RPM, PWM físico aplicado y referencias.
- Una cola de 32 muestras separa la medición del envío para no bloquear encoders.
- La ESP32 transmite cada muestra por UDP al puerto 4211 del PC.
- RobotVision se suscribe automáticamente mediante `TEL:SUB`.
- Las pérdidas de comunicación ya no se convierten en RPM/PWM falsos de cero.
- El registro CSV crea una fila por cada muestra nueva de motor, independiente
  de la frecuencia de cuadros de la cámara.

## Columnas nuevas del CSV

- `motor_sample_ms`
- `telemetria_valida`
- `secuencia_motor`
- `encoder_m1`
- `encoder_m2`

Se mantienen error visual, ángulo, delta, referencias, RPM y PWM de ambos motores.

## Gráficas en la página principal

El botón `GRÁFICAS EN VIVO` abre, dentro de la misma página, cinco gráficas:

- Error lateral y ángulo.
- Referencias y RPM medidas de ambos motores.
- PWM aplicado y delta de RPM.
- Cuentas de ambos encoders.
- Error normalizado, detección de línea y validez de telemetría.

La ventana visible puede seleccionarse entre 10, 30, 60 y 120 segundos. El
historial está limitado a 6.500 muestras y el dibujo a aproximadamente 12,5 Hz;
la recepción y el CSV continúan a 50 Hz aunque el panel esté cerrado.

## Archivos modificados

- `UDP_LISTENER_ESP32/UDP_LISTENER_ESP32.ino`
- `include/config.h`
- `src/motor_telemetry.cpp`
- `src/main.cpp`

## Verificación

- RobotVision y RobotVisionVideo: compilación Release correcta.
- LateralAngleTests, ImageStudyTests, VideoPlaybackTests y CurveMemoryTests: OK.
- Firmware ESP32 de motores: compilación correcta, 77 % flash y 25 % RAM global.
- Falta la prueba física de recepción continua porque requiere el carro conectado.

## Instalación necesaria

1. Cargar nuevamente `UDP_LISTENER_ESP32.ino` en la ESP32 de motores.
2. Ejecutar el RobotVision normal; el ejecutable activo ya fue actualizado.
3. Iniciar un registro y comprobar que `secuencia_motor` aumenta de uno en uno y
   que `motor_sample_ms` avanza aproximadamente 20 ms por fila.

## Respaldo

`respaldos/antes_telemetria_udp_20261029_151945`
