# RobotVision — robot seguidor de línea con visión artificial y control distribuido

Robot diferencial de bajo costo (unos 110 USD sin el PC) que sigue una línea con una cámara
ESP32-S3. La imagen se procesa en un PC (C++ y OpenCV) y la velocidad de las ruedas se regula en un
ESP32 con un controlador RST, o en el PC con un PI. Este repositorio acompaña al artículo
*"Diseño y validación experimental de un robot seguidor de línea de bajo costo con visión
artificial y control distribuido"* (Escuela Colombiana de Ingeniería Julio Garavito, 2026).

![Robot](hardware/carro_foto.jpg)

## Contenido

| Carpeta | Qué hay |
|---|---|
| `pc/RobotVision/` | Programa del PC (C++17, OpenCV 4.11, Crow, Asio): visión, PID de seguimiento, PI de velocidad remoto, interfaz web y registro de corridas. |
| `pc/ejecucion/` | Archivos de configuración usados en las corridas (`robotvision_controladores.json`) y el lanzador. |
| `firmware/hub_motores_esp32/` | Firmware del ESP32 de los motores: punto de acceso Wi-Fi, UDP, encoders X4, RST a 50 Hz, filtro de Kalman de la telemetría. |
| `firmware/camara_esp32s3/` | Firmware de la cámara Freenove ESP32-S3 (stream MJPEG). |
| `hardware/` | Esquema eléctrico a nivel de pines y foto del robot. |
| `datos/corridas/` | Registros de las corridas en pista (CSV y JSON). |
| `datos/videos/` | Videos de la cámara usados en la evaluación de los umbrales. |
| `analisis/` | Scripts de Python que calculan las métricas y generan las figuras del artículo. |
| `paper/` | Fuente LaTeX del artículo, figuras, PDF y lista de referencias con enlaces. |
| `docs/notas/` | Notas de desarrollo (calibración, controladores, telemetría, diagnósticos). |

## Hardware

| Componente | Detalle |
|---|---|
| Cámara | Freenove ESP32-S3 con OV2640, QVGA 320×240, JPEG |
| Control de motores | ESP32-WROOM-32 |
| Driver | TB6612FNG (VM directo de la batería) |
| Motores | 2 × N20 6 V, 10:1, encoder de cuadratura (140 cuentas por vuelta de rueda en X4) |
| Ruedas | 23 mm de diámetro + goma (radio 12 mm), separación 120 mm |
| Energía | LiPo 2S 7,4 V; 2 × MP1584EN a 5 V (cámara y ESP32) |

Pines del ESP32 de los motores (ver `hardware/diagrama_carro.pdf`):

| Señal | GPIO | Señal | GPIO |
|---|---|---|---|
| PWMA | 13 | PWMB | 14 |
| AIN1 / AIN2 | 32 / 33 | BIN1 / BIN2 | 27 / 26 |
| STBY | 25 | Encoder izq. (J9) A/B | 23 / 22 |
| | | Encoder der. (J10) A/B | 5 / 18 |

> Los motores son de 6 V y el driver recibe la tensión de la batería (hasta 8,4 V). Para no superar
> 6 V de tensión media, el PWM debería limitarse a `255·6/Vbat` (182 con la batería llena). El
> firmware actual no aplica ese límite.

## Red

| Equipo | Dirección |
|---|---|
| ESP32 de los motores (punto de acceso `ESP32_Control`, clave `12345678`) | 192.168.4.1, UDP 4210 |
| Cámara | 192.168.4.50, stream en `http://192.168.4.50:81/stream` |
| PC | telemetría en UDP 4211; interfaz en `http://localhost:8081` |

La clave es la de la red local del robot, no da acceso a ninguna otra red. Cámbiela en ambos
firmwares si lo prefiere.

## Compilar y ejecutar

**Firmware.** Abra `firmware/hub_motores_esp32/UDP_LISTENER_ESP32/UDP_LISTENER_ESP32.ino` y
`firmware/camara_esp32s3/bese_trasmision_video/bese_trasmision_video.ino` en Arduino IDE con el
núcleo ESP32 de Espressif y cárguelos en cada tarjeta. El TB6612 arranca en standby; se habilita
desde la interfaz.

**Programa del PC (Windows).** Requiere Visual Studio 2022 (C++ y CMake) y OpenCV 4.11 en
`C:/opencv/build` (o defina `OpenCV_DIR`). Crow y Asio vienen en `pc/RobotVision/include`.

```bat
cd pc\RobotVision
COMPILAR_ROBOTVISION.cmd
```

Para ejecutarlo, conecte el PC a la red `ESP32_Control`, copie `robotvision_controladores.json`
junto al ejecutable y abra `http://localhost:8081`. El ejecutable compilado con sus DLL está en la
sección *Releases* del repositorio.

## Reproducir los resultados del artículo

Con Python 3, `numpy`, `pandas`, `matplotlib` y `opencv-python`:

```bash
cd analisis
python metricas_corridas.py      # Tabla de resultados en pista (referencias >= 65 RPM)
python fig_tramo_real.py         # Tramo de 10 s de cada arquitectura
python fig_validacion_modelo.py  # Validación del modelo provisional (FIT 21 %)
python fig_velocidad.py          # Sensibilidad del lazo de velocidad a la ganancia
python lazo_seguimiento.py       # Márgenes del lazo de seguimiento
python eval_vision.py ../datos/videos/gray.mp4 ../datos/videos/oscuro.mp4   # Evaluación de umbrales
```

Las corridas del artículo son `PIDRSTSINFF.csv` (PID + RST, horario), `PIDRSTSINFF-1.csv`
(PID + RST, antihorario) y `pidpissinff.csv` (PID + PI remoto, horario). Las demás corresponden a
otros controladores de seguimiento (LQR, difusos) que no se analizan en el artículo.

## Estado y limitaciones

Es una versión de investigación. Los resultados del artículo se basan en tres corridas, y la causa
de la oscilación del PI remoto es una hipótesis que aún debe confirmarse (ver la Sección IX del
artículo). Faltan los archivos de fabricación de la PCB y del chasis.

## Licencia

Código y documentación bajo licencia MIT (ver `LICENSE`). Crow (BSD-3) y Asio (Boost Software
License) conservan sus licencias.

## Autores

John Alejandro Martínez González y Nicolás Cárdenas Bernal, Programa de Ingeniería Electrónica,
Escuela Colombiana de Ingeniería Julio Garavito. Director: Enrique Estupiñán Escalante.
