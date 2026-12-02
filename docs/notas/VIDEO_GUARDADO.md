# Estudio de ROI, histogramas y umbral

Abre `Abrir_video_guardado.cmd`, selecciona el video y visita **http://localhost:8082**.
El primer cuadro queda pausado. Esta direccion muestra tres vistas sincronizadas:
video original, mascara umbralizada y linea construida por el detector.
Puedes escribir un umbral manual entre 0 y 255 o seleccionar Otsu automatico.
El estudio detallado por etapas sigue disponible en **http://localhost:8082/analisis**.
Con la camara real, la misma pagina esta en **http://localhost:8081/analisis**.
No abras dos clientes del stream de la ESP-CAM simultaneamente.

## Orden sugerido

1. Pausa una recta o curva que tenga un borde de pista que distraiga.
2. Ajusta Inicio y Final de ROI, en porcentajes contados desde arriba.
3. Compara grises originales e histograma: solo cuentan los pixeles dentro de la ROI.
4. Mueve el umbral manual: gris <= umbral se convierte en blanco.
5. Compara con Otsu, sin asumir que su propuesta siempre encuentra la cinta.
6. Prueba ecualizacion global o CLAHE solo si hace falta; observa el segundo histograma.
7. Agrega suavizado o limpieza uno por uno y comprueba otros cuadros.

Valores iniciales: ROI 30-100 %, umbral manual 75, ecualizacion apagada,
suavizado apagado y limpieza apagada. No son ajustes finales para tu pista.
Los dos histogramas comparten escala vertical: porcentaje de pixeles ROI por nivel.
El histograma de grises originales se toma ANTES del suavizado; el segundo DESPUES
del suavizado/ecualizacion y ANTES del umbral. El porcentaje blanco corresponde a
la mascara ANTES de limpieza.

Las cinco vistas son PNG sin overlays del detector. Conservan las dimensiones del
video; el navegador solo adapta el tamano visual manteniendo proporcion.
Fuera de la ROI hay negro de relleno, excluido del histograma y de los candidatos.
La ROI no rectifica perspectiva. No se usa la calibracion en cm ni Pure Pursuit;
los angulos del detector son angulos aparentes de imagen, no angulos fisicos del piso.

## Compartido y seguro

La camara y el AVI usan `preprocess_image` y el mismo detector.
Guardar/Cargar ajustes usa JSON version 2 (ROI en pixeles); los perfiles metricos
anteriores no se importan en esta pagina. Carga el mismo JSON en el carro para
repetir la configuracion; no se aplica automaticamente al reiniciar.
El modo archivo sigue sin abrir conexiones a camara, ESP ni UDP. Tampoco se activa
el calculo de movimiento al abrirlo. Los PID y el firmware de la camara no cambian.
La pagina de estudio no tiene mandos de motor. En vivo rechaza ajustar mientras
hay una prueba automatica activa; detener cualquier mando manual antes de estudiar.

Las vistas de estudio se actualizan aproximadamente 5 veces/s para limitar el
costo de PNG. La captura y el detector siguen procesando los cuadros recibidos.
En pausa un cambio de parametro vuelve a procesar el mismo cuadro.
Los tiempos del programa incluyen el costo de estudio cuando esta pagina esta abierta.
El archivo no demuestra el comportamiento del motor ni la estabilidad del lazo cerrado.
