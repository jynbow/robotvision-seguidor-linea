# Identificacion de motores

Abre UDP_LISTENER_ESP32.ino junto a motor_identification.h en Arduino IDE y
carga el sketch a la ESP32 de motores. La pagina se sirve directamente desde
la ESP, sin ejecutar el programa de vision del PC.

1. Conectate a ESP32_Control y abre http://192.168.4.1/identificacion.
2. Entra al modo identificacion y habilita el driver con las ruedas levantadas.
3. Selecciona un solo motor, elige adelante o atras, escribe 0-255 y pulsa
   Aplicar/Enter. Los botones -1 y +1 aplican inmediatamente un paso de duty.
   Al aplicar un valor, el firmware obliga al otro motor a permanecer en cero.
4. Detener pone solamente ese motor a cero. STOP ambos detiene las dos ruedas.
5. Antes de invertir el sentido, deten el motor y espera a que deje de girar.
6. Salir detiene ambos motores y deshabilita el driver.

## Control RST de velocidad

1. Entra al modo identificacion y habilita el driver.
2. En **Control RST de velocidad**, escribe por separado la referencia RPM de
   la rueda izquierda M1 y la derecha M2. Se admite 0 o 50-3000 RPM.
3. Elige adelante o atras y pulsa **Aplicar referencias RPM**.
4. Cada controlador compara su referencia con la RPM medida por su encoder y
   calcula su propio PWM. La pagina muestra SP, RPM y PWM de las dos ruedas.
5. Pulsa **Detener ambos** para terminar la prueba.

Para cambiar de adelante a atras o viceversa, primero se deben detener ambos
motores. El control se ejecuta cada 20 ms. Por la asignacion indicada, el RST
M1 del diagrama controla la rueda derecha fisica y el RST M2 la izquierda.
Los bloques de ruido de Simulink no se ejecutan en la ESP32.

## Grabacion CSV

### Ensayo automatico recomendado

1. Selecciona el motor y el sentido.
2. Pulsa **Iniciar ensayo automatico**.
3. La ESP aplica PWM 100 durante 15 segundos para estabilizar la rueda.
4. Sin detenerla, inicia la captura y conserva PWM 100 durante 3 segundos.
5. Cambia automaticamente a PWM 110 y registra otros 4 segundos.
6. Finalmente pone el PWM en cero y cierra la captura.
7. Pulsa **Descargar CSV**. Se obtienen cerca de 1400 muestras: 7 segundos
   registrados cada 5 ms.

Los tiempos y el cambio de PWM los ejecuta la ESP, por lo que no dependen del
retardo del navegador. **Cancelar ensayo**, **STOP ambos**, cerrar la pagina o
perder la conexion detiene los motores y la captura.

### Grabacion manual

1. Selecciona el motor que vas a probar.
2. Pulsa Iniciar grabacion. Durante la captura no se permite cambiar de motor.
3. Aplica los valores de duty que necesites. La propia ESP guarda una muestra
   cada 5 ms; no depende de la frecuencia de actualización del navegador.
4. Pulsa Detener grabacion y despues Descargar CSV.

La RPM se calcula en una ventana móvil de 20 ms actualizada cada 5 ms. El CSV
contiene tiempo, motor, sentido, duty absoluto 0-255, PWM con signo, RPM medida,
cuenta acumulada y periodo de muestreo. La memoria permite 2000 muestras, es
decir, aproximadamente 10 segundos por ensayo. La ESP no necesita tarjeta SD.

PWM: 8 bits, 5 kHz; porcentaje = 100 * abs(PWM aplicado) / 255.
Valores 1-4 ahora se aplican: ya no se fuerzan a cero. No implica que el motor
venza la friccion a esos valores. La inversion electrica de M1 se conserva.

La ESP bloquea las referencias de velocidad durante la identificacion PWM y el RST
no modifica el PWM. STOP conserva prioridad. La pagina renueva una senal cada
200 ms; al perderla, la ESP pone ambos PWM en cero en aproximadamente 1 s.
Recuperar la conexion no vuelve a aplicar automaticamente el duty.

La lectura RPM encoder es la muestra sin Kalman; RPM Kalman es la estimacion
filtrada existente. Para identificar transitorios utiliza preferentemente la
lectura sin filtrar: el filtro agrega dinamica propia.

Conversion existente: RPM = delta_cuentas * 60 / (CPR * dt_segundos) * factor.
CPR predeterminado = 140; intervalo nominal = 20 ms; factor predeterminado = 1.
La pantalla muestra los valores efectivos cargados de memoria y el intervalo real.
La formula es correcta si CPR representa cuentas decodificadas por vuelta del
eje que se quiere medir. El firmware cuenta cambios en ambos canales (cuadratura
x4). No multiplicar ni dividir 140 por cuatro sin comprobar como se midio.
Con 140 cuentas y 20 ms, una cuenta equivale a unas 21.43 RPM (factor 1).

Para comprobar CPR, deja el driver apagado, anota la cuenta de cada encoder,
gira su rueda exactamente diez vueltas y divide el cambio absoluto por diez.
Si difiere de 140, se debe corregir la calibracion antes de confiar en las RPM.
La precision fisica y el signo de los encoders requieren esta comprobacion.

Cambios compilables con Arduino-ESP32; no cargados automaticamente a hardware.
