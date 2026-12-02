# Diagnóstico de red y persistencia de gráficas — 2026-10-30

## Gráfica de red

La ventana `GRÁFICAS EN VIVO` incluye una sexta gráfica:

- `TX COMANDO`: pulso cuando RobotVision envía un comando UDP a la ESP32.
- `RX MOTOR`: cantidad de paquetes nuevos de telemetría recibidos en el periodo.
- `RX CÁMARA`: cantidad de cuadros nuevos recibidos en el periodo.
- `RED OK`: vale 1 solamente si cámara, telemetría y envío de comandos están recientes.
- `AUTO ACTIVO`: permite distinguir una caída de red de una desactivación del seguidor.
- `FALLA MOTOR`: refleja el bit de falla recibido desde la ESP32.

El texto superior muestra la edad del último cuadro y del último paquete de
motor en milisegundos, totales TX/RX y paquetes de telemetría perdidos. El canal
se actualiza cada 50 ms aunque no lleguen paquetes, para que una caída quede
registrada en vez de congelar la gráfica.

`MOTOR ONLINE` ahora depende de recibir telemetría de la ESP32. El éxito local
de `sendto()` ya no se interpreta incorrectamente como confirmación remota.

## Guardar y recuperar

- `GUARDAR`: conserva hasta 6500 muestras en el almacenamiento local del navegador.
- `RECUPERAR`: recupera esa sesión y pausa la captura para poder revisarla.
- `EXPORTAR`: descarga simultáneamente un JSON recuperable y un CSV con todas
  las señales de las gráficas, usando la misma marca de tiempo.
- `IMPORTAR`: abre un JSON exportado anteriormente.
- `PAUSAR / VOLVER EN VIVO`: alterna entre revisión y adquisición en tiempo real.

## Error al perder la línea

Después de haber detectado una línea válida, cualquier pérdida activa el error
virtual grande con el último sentido conocido, incluso si simultáneamente cae la
cámara. El error publicado en gráfica y el usado por el controlador es
aproximadamente `+/-1.5`, equivalente a `+/-240 px` en una imagen de 320 px.
La recuperación no depende ya de superar previamente 3 RPM de delta.

## Verificación

- Reconstrucción limpia completa: correcta.
- Pruebas de control lateral, procesamiento, video y memoria de curvas: correctas.
- Página HTTP servida: correcta.
- Sintaxis JavaScript de la página final: correcta.
- Falta validar físicamente la pérdida de paquetes y la recuperación con el carro.

## Respaldo

`respaldos/antes_grafica_red_error_persistente_20261030_100556`
