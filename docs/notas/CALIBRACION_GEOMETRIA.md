# Calibracion del suelo — 2026-09-03

> Control actual: lateral/angular, no Pure Pursuit. Se conserva esta calibración del detector; las secciones sobre cálculo de curvatura describen el controlador retirado.

Medidas en cm confirmadas: altura de lente 5; eje a lente horizontal 15;
borde inferior visible a 18.5 del eje; superior a 34.5; ancho inferior 8
(4 por lado). Via centro a centro 10.1; diametro de ambas ruedas 2.

## Que usa ahora RobotVision

- Conserva la segmentacion, contornos y camino central en pixeles.
- Proyecta los puntos al suelo con origen en el centro del eje motriz.
- Ajusta un modelo pinhole con altura, offset y extremos visibles. Respeta
  el recorte superior del 10%: las distancias corresponden a la vista procesada
  en la que se midieron, no a un video con otro recorte. No usa una regla
  lineal de pixeles a centimetros.
- La anticipacion es radial desde el eje: 25 cm inicialmente, ajustable 19–34.
  Selecciona el primer cruce del camino con esa distancia; si el camino es
  mas corto, usa su extremo sin extrapolarlo.
- Pure Pursuit: kappa = 2 X / (X^2 + Y^2), en cm^-1. Giro = kappa * 10.1 / 2.
  Se conservan filtro, rampa, limites y salida RPM izquierda/derecha = base
  +/- delta. Los PID de la ESP no cambian. El diametro 2 convierte RPM a
  velocidad central de referencia en cm/s; no es velocidad real medida.
- Giros y longitud visible se calculan en cm; se mantiene el overlay sobre
  la imagen. La separacion entre ruedas ya no es un deslizador de sensibilidad.

Es una calibracion APROXIMADA: suelo plano, lente centrada, sin yaw/roll,
centro optico ideal y sin correccion de distorsion. El ancho superior es
estimado por el modelo, no medido. Cambiar lente, montaje o recorte requiere
recalibrar. No se ve la pista entre el eje y 18.5 cm. Esto no añade odometria,
memoria de curvas ni garantia de completar un giro de 90 grados.

## Camara tapada: fallo reproducido en PC

Con OpenCV 4.11 del equipo, distanceTransform de una mascara completamente
blanca devuelve FLT_MAX. El grosor 2 * radio convertido a float se vuelve inf.
El JSON escrito manualmente era invalido, y el navegador no actualizaba ni el
video ni los datos aunque la ESP siguiera enviando cuadros.

Ahora se rechazan mascaras con al menos 95% de area de linea, se añade borde
cero al calculo de distancias y se validan valores finitos antes de control/JSON.
El comportamiento esperado es video oscuro con SIN LINEA y referencia cero
en seguimiento. No se modificaron firmware de camara, exposicion ni FPS.

## Verificacion pendiente con el robot

1. Recompilar SOLO RobotVision cuando se quiera aplicar; reiniciar y recargar
   localhost. No hay que cargar firmware a ninguna ESP por este cambio.
2. Sin activar seguimiento, comprobar X/Y del objetivo con marcas medidas
   sobre suelo plano. Si se cambia anticipacion, Y del objetivo centrado debe
   seguirla mientras haya pista suficiente.
3. Con seguimiento desactivado, tapar y destapar: el contador de cuadros debe
   continuar, y aparecer/desaparecer SIN LINEA.
4. Solo despues, comprobar parada por perdida de linea con ruedas levantadas
   y hacer prueba lenta sobre suelo despejado.

Se reprodujo el overflow con la DLL OpenCV local y se verificaron numericamente
extremos, simetria y proyeccion inversa. tests/calibration_regression.cpp contiene
pruebas C++ independientes; no se ha compilado ni ejecutado el robot automaticamente.
