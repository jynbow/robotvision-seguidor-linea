# Memoria temporal de curvas — 2026-09-03

> Estado actual: DESACTIVADA al restaurar el controlador lateral/angular. No se continúa sin línea; lo siguiente documenta la implementación anterior, conservada para referencia.

## Funcionamiento

RobotVision mantiene Pure Pursuit mientras ve la linea. Solo arma memoria si
reconoce una curva de 55 a 130 grados durante tres cuadros nuevos consecutivos,
con sentido consistente y un tramo metrico suficiente. Guarda la polilinea
vista y el rumbo de salida en coordenadas relativas al suelo.

El PC consulta /getAllData de la ESP de motores cada 100 ms, en un hilo separado
y con plazo HTTP total de 180 ms. Integra las cuentas reales de ambas ruedas:
distancia = cuentas * pi * diametro / CPR; giro = (distancia izquierda -
distancia derecha) / separacion entre ruedas. No estima movimiento a partir de
PWM ni de referencias RPM. Se usan diametro 2 cm y via 10.1 cm.

Cuando desaparece la cinta, pero siguen llegando imagenes y encoders validos,
transforma el tramo guardado a la posicion estimada actual. Pure Pursuit pasa
a una anticipacion de 8 cm sobre ese tramo, aunque ya este en la zona ciega
de la camara. Avanza hasta la curva y gira segun la trayectoria recordada:
no repite sin mas el ultimo angulo ni gira inmediatamente al ver la esquina.

La salida sigue siendo referencias RPM por UDP a los PID existentes, con
rampa y filtro. En memoria ninguna rueda pide mas de 100 RPM; la base habitual
es 60 RPM y puede bajar para respetar ese limite. Puede pivotar sobre una rueda,
pero no ordena reversa en esta maniobra.

La recuperacion exige tres cuadros nuevos consecutivos compatibles con la
posicion y orientacion de la salida guardada. Puede reconocer la prolongacion
visible de esa salida, aunque antes no cupiera en la imagen. No usa esa
prolongacion para avanzar sin vision mas alla del tramo almacenado.

## Paradas y limites

- Recta perdida sin curva confirmada: parada normal.
- Memoria anterior a 3.5 segundos sin nueva curva: no inicia recuperacion.
- Video sin cuadro nuevo durante 250 ms: no continua a ciegas.
- Mascara casi enteramente oscura (95% de primer plano): descarta memoria.
  Esto NO es un detector general de obstaculos ni de todas las formas de tapar
  la camara; por ejemplo, una hoja blanca puede parecer suelo sin cinta.
- Encoders viejos (>350 ms), invalidez, fallo PID, driver apagado, cambio de
  CPR, reinicio de ESP o reset de cuentas: aborta la recuperacion.
- Sin avance medido en las ruedas durante 800 ms: aborta.
- Durante la perdida: maximo 5 segundos, 30 cm de recorrido de ruedas y hasta
  130 grados acumulados (o el giro restante previsto +20 grados, si es menor).
- Si se acaba el tramo guardado sin vision compatible: aborta.
- STOP y mando manual prevalecen; el mando de la propia ESP tambien cancela
  la prueba automatica.
- Una recuperacion abortada desactiva la prueba. No reanuda el movimiento
  sola: requiere volver a activarla.

Los limites no se amplian automaticamente por detectar lineas intermitentes.

## Que actualizar

1. Compilar y cargar UDP_LISTENER_ESP32 en la ESP NORMAL de motores.
   Se amplio solo la telemetria: snapshot coherente, version 2, reloj de muestra,
   CPR y marcadores de reinicio. No se cambiaron ganancias, PID, pines ni PWM.
2. Recompilar RobotVision (CMake incorpora src/motor_telemetry.cpp), reiniciarlo
   y recargar localhost con Ctrl+F5.
3. La ESP-CAM no cambia y no necesita volver a cargarse.
4. En el panel, activar MEMORIA SOLO EN CURVAS CERRADAS; viene seleccionada.
   SIN ENC significa que no hay telemetria v2 reciente y habilitada: no se
   permite recuperar a ciegas, aunque el seguimiento visual normal funcione.

## Prueba fisica pendiente

Primero ruedas levantadas y comprobacion de STOP; despues una curva de cinta
claramente marcada, lentamente, sobre suelo despejado (nunca sobre una mesa
sin barreras). Buscar CURVA ... GUARDADA antes de perder la cinta, despues
SIGUIENDO CURVA RECORDADA y finalmente VISION RECUPERADA.

Es estimacion por encoders, no posicion absoluta. Deslizamiento, juego mecanico,
medidas aproximadas, iluminacion y errores de segmentacion pueden desviarla.
Tampoco hay sincronizacion exacta entre exposicion y odometria: se usan cuadros
y muestras recientes recibidos en el PC. No garantiza cualquier curva cerrada
ni funcionamiento a velocidad maxima; necesita ensayo y calibracion real.

## Verificacion realizada

Pruebas C++ aisladas: avance/rotacion y signos de odometria; wrap de contadores;
reinicio, salto imposible y muestras viejas; confirmacion y rechazo de cuadros
duplicados; giros izquierdo/derecho; recuperacion consistente; oclusion y corte
de video; agotamiento por tiempo, distancia, giro y falta de avance; simulacion
cinematica de una L fuera del campo de vision. Tambien revision de sintaxis de
los tres modulos PC modificados. No se movio el carro ni se cargo firmware.

El objetivo CMake CurveMemoryTests ejecuta la logica sin camara, red ni motores
y esta excluido de la construccion normal.
