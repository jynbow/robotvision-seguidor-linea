/**********************************************************************
  Filename    : Video Web Server
  Description : Muestra en una página web las imágenes capturadas por la cámara del ESP32S3.
  Auther      : www.freenove.com
  Modificación: 2022/11/01
**********************************************************************/

#include "esp_camera.h"        // Librería para controlar la cámara del ESP32
#include <WiFi.h>              // Librería para la conexión WiFi
#include "esp32-hal-rgb-led.h" // LED RGB: incluido en Arduino-ESP32 3.x

// Selección del modelo de cámara (en este caso el ESP32S3 con PSRAM incorporada)
#define CAMERA_MODEL_ESP32S3_EYE 

#include "camera_pins.h"       // Archivo con las definiciones de pines específicos para la cámara

// Red creada por la ESP32 que controla los motores.
const char* ssid     = "ESP32_Control";
const char* password = "12345678";

// Dirección fija: se mantiene igual aunque se reinicie cualquiera de las ESP.
// Se usa .50 para evitar colisiones con los primeros clientes DHCP del AP.
const IPAddress CAMERA_IP(192, 168, 4, 50);
const IPAddress GATEWAY_IP(192, 168, 4, 1);
const IPAddress SUBNET_MASK(255, 255, 255, 0);

// Perfil de baja latencia. La cámara y el PC trabajan a la misma resolución.
constexpr framesize_t STREAM_FRAME_SIZE = FRAMESIZE_QVGA; // 320x240
constexpr int STREAM_JPEG_QUALITY = 20; // menor número = mayor calidad/peso

// Ajustes para iluminación exterior variable. La exposición, ganancia y
// balance de blancos se adaptan automáticamente. El techo de ganancia bajo
// evita amplificar demasiado el ruido cuando el cielo se oscurece.
constexpr int STREAM_AE_LEVEL = -2;

// LED WS2812 integrado de la Freenove ESP32-S3 WROOM.
// GPIO48 es el pin de datos del LED, no un PWM LEDC de la cámara.
// No usar GPIO4 (flash de otras ESP-CAM): aquí es la línea SDA del sensor.
// Se deja apagado para evitar reflejos en el piso y en la cinta.
constexpr uint8_t CAMERA_LIGHT_GPIO = 48;
constexpr uint8_t CAMERA_LIGHT_BRIGHTNESS = 128;

void cameraLightInit(void) {
  // Se envía una sola vez. El WS2812 conserva el color sin ocupar el loop
  // ni actualizarlo por cada cuadro de video.
  rgbLedWrite(CAMERA_LIGHT_GPIO,
              CAMERA_LIGHT_BRIGHTNESS,
              CAMERA_LIGHT_BRIGHTNESS,
              CAMERA_LIGHT_BRIGHTNESS);
  Serial.printf("[LED] Luz camara: GPIO=%u | RGB=%u/%u/%u\n",
                CAMERA_LIGHT_GPIO, CAMERA_LIGHT_BRIGHTNESS,
                CAMERA_LIGHT_BRIGHTNESS, CAMERA_LIGHT_BRIGHTNESS);
}

// Declaración anticipada de funciones para inicializar la cámara y el servidor web
void cameraInit(void);
void startCameraServer();

// -------------------------------------
// Función de configuración (se ejecuta una vez al iniciar)
// -------------------------------------
void setup() {
  Serial.begin(115200);             // Inicia la comunicación serie para mensajes de depuración
  Serial.setDebugOutput(true);      // Habilita mensajes detallados en el monitor serie
  Serial.println();

  cameraLightInit();                // Iluminación blanca máxima desde el arranque
  cameraInit();                     // Inicializa la cámara
  // Conexión de baja latencia a la red del carro.
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.setHostname("ecibot-camera");
  if (!WiFi.config(CAMERA_IP, GATEWAY_IP, SUBNET_MASK)) {
    Serial.println("ERROR: no se pudo configurar la IP fija");
  }
  WiFi.begin(ssid, password);

  // No quedar bloqueada indefinidamente si el AP aún no ha arrancado.
  const uint32_t connectionStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - connectionStart < 20000) {
    delay(250);
    Serial.print(".");              // Muestra puntos mientras espera la conexión
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nNo se encontro ESP32_Control. Reiniciando en 2 s...");
    delay(2000);
    ESP.restart();
  }

  Serial.println("");
  Serial.println("WiFi connected"); // Mensaje cuando se logra conectar

  startCameraServer();             // Inicia el servidor web para mostrar la cámara en el navegador

  // Muestra la dirección IP donde puedes ver la imagen de la cámara
  Serial.print("Camera Ready! Use 'http://");
  Serial.print(WiFi.localIP());   // Muestra la IP local asignada por el router
  Serial.println("' to connect");
}

// -------------------------------------
// Bucle principal (se ejecuta continuamente)
// -------------------------------------
void loop() {
  // El servidor corre en otra tarea. Si el enlace cae, AutoReconnect conserva
  // la misma IP; este mensaje ayuda a distinguir WiFi de una falla de cámara.
  static wl_status_t previousStatus = WL_CONNECTED;
  const wl_status_t currentStatus = WiFi.status();
  if (currentStatus != previousStatus) {
    Serial.printf("[WiFi] Estado: %d\n", static_cast<int>(currentStatus));
    previousStatus = currentStatus;
  }
  static uint32_t lastSignalReport = 0;
  if (currentStatus == WL_CONNECTED && millis() - lastSignalReport >= 5000) {
    lastSignalReport = millis();
    Serial.printf("[WiFi] IP=%s RSSI=%d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
  }
  delay(100);
}

// -------------------------------------
// Inicialización de la cámara
// -------------------------------------
void cameraInit(void){
  // Inicializar toda la estructura es obligatorio con esp32-camera actual.
  // Si se deja sin inicializar, sccb_i2c_port y jpeg_buffer_size contienen
  // valores aleatorios: puede aparecer "SCCB bus is still busy" o
  // "Frame buffer malloc failed" aunque los pines y la PSRAM estén bien.
  camera_config_t config = {};

  // Configuración de los canales PWM usados internamente para la cámara
  config.ledc_channel = LEDC_CHANNEL_0;    // Valor válido: 0-15 (dependiendo del hardware)
  config.ledc_timer = LEDC_TIMER_0;        // Valor válido: 0-7

  // Mapeo de pines de datos (D0 a D7) - definidos en camera_pins.h para el modelo ESP32S3_EYE
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;

  // Pines de señal de sincronización y control de imagen
  config.pin_xclk = XCLK_GPIO_NUM;      // Reloj maestro XCLK para la cámara (GPIO válido, típicamente GPIO 0, 4, 12, 15...)
  config.pin_pclk = PCLK_GPIO_NUM;      // Reloj de píxeles (GPIO válido)
  config.pin_vsync = VSYNC_GPIO_NUM;    // Sincronización vertical (GPIO válido)
  config.pin_href = HREF_GPIO_NUM;      // Sincronización horizontal (GPIO válido)

  // Pines de control de la interfaz SCCB (similar a I2C)
  config.pin_sccb_sda = SIOD_GPIO_NUM;  // Línea SDA SCCB (GPIO válido)
  config.pin_sccb_scl = SIOC_GPIO_NUM;  // Línea SCL SCCB (GPIO válido)
  config.sccb_i2c_port = 0;              // Puerto SCCB/I2C interno de la cámara

  // Pines de energía y reinicio
  config.pin_pwdn = PWDN_GPIO_NUM;      // Pin para apagar/encender la cámara (puede ser -1 si no se usa)
  config.pin_reset = RESET_GPIO_NUM;    // Pin para reiniciar la cámara (puede ser -1 si no se usa)

  // Prueba de mayor velocidad: 24 MHz es el máximo nominal del OV2640.
  // Si aparecen JPEG corruptos, FB-OVF o EV-VSYNC-OVF, volver a 20 MHz.
  config.xclk_freq_hz = 24000000;

  // Tamaño del cuadro a capturar (resolución)
  // Ejemplos de valores aceptados: FRAMESIZE_QQVGA (160x120), FRAMESIZE_QVGA (320x240),
  // FRAMESIZE_HVGA (480x320), FRAMESIZE_VGA (640x480), FRAMESIZE_SVGA (800x600), FRAMESIZE_XGA (1024x768), FRAMESIZE_SXGA (1280x1024), FRAMESIZE_UXGA (1600x1200)
  config.frame_size = STREAM_FRAME_SIZE;

  // Formato del píxel (JPEG para transmisión por red)
  // Opciones: PIXFORMAT_RGB565, PIXFORMAT_YUV422, PIXFORMAT_GRAYSCALE, PIXFORMAT_JPEG
  config.pixel_format = PIXFORMAT_JPEG; // JPEG es recomendable para streaming

  // Configuración de memoria
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;  
  // Modos disponibles:
  // CAMERA_GRAB_WHEN_EMPTY: captura solo si el buffer está vacío
  // CAMERA_GRAB_LATEST: siempre captura la imagen más reciente (mejor para streaming en vivo)
  config.fb_location = CAMERA_FB_IN_PSRAM;    
  // Ubicación del frame buffer:
  // CAMERA_FB_IN_DRAM (memoria interna, menos capacidad)
  // CAMERA_FB_IN_PSRAM (memoria externa, mayor capacidad si hay PSRAM)

  config.jpeg_quality = STREAM_JPEG_QUALITY;
  config.jpeg_buffer_size = 0; // 0: el controlador calcula el tamaño adecuado
  // Calidad JPEG (1 - 63):
  // 1 = máxima calidad y tamaño grande
  // 63 = mínima calidad y tamaño pequeño
  // Valor típico: entre 10 y 20 (menor valor = mejor calidad)

  config.fb_count = 1;  
  // Número de frame buffers:
  // 1 o 2 típicamente. Más buffers requieren más memoria RAM (si hay PSRAM, puedes usar más)

  // Si se detecta PSRAM (memoria adicional)
  if(psramFound()){
    config.jpeg_quality = STREAM_JPEG_QUALITY;
    config.fb_count = 2;                     // Doble buffer: continuo sin acumular retraso
    config.grab_mode = CAMERA_GRAB_LATEST;  // Captura siempre la imagen más reciente para menor latencia
  } else {
    // Sin PSRAM, limita configuración para ahorrar memoria
    config.frame_size = STREAM_FRAME_SIZE;
    config.jpeg_quality = 20;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    config.fb_location = CAMERA_FB_IN_DRAM;
  }

  // Inicializa la cámara con la configuración definida
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x", err);  // Si falla, muestra código de error
    return;
  }

  // Ajustes iniciales del sensor de imagenz
  sensor_t * s = esp_camera_sensor_get();  // Obtiene el sensor actual

  s->set_framesize(s, STREAM_FRAME_SIZE);
  s->set_quality(s, STREAM_JPEG_QUALITY);
  // La cámara está montada girada 180 grados. Para corregirla en el origen
  // se necesitan ambas transformaciones; vflip solo la dejaría espejada.
  s->set_vflip(s, 1);
  s->set_hmirror(s, 1);
  s->set_brightness(s, -1); // Protege las zonas claras y los reflejos.
  s->set_contrast(s, 1);    // Mejora la separación entre cinta y piso.
  s->set_saturation(s, -1); // El color no es necesario para la umbralización.

  // Modo automático limitado para adaptarse a sol, nubes y sombra.
  const int exposureCtrlResult = s->set_exposure_ctrl(s, 1);
  const int aec2Result = s->set_aec2(s, 1);
  const int aeLevelResult = s->set_ae_level(s, STREAM_AE_LEVEL);
  const int gainCtrlResult = s->set_gain_ctrl(s, 1);
  const int gainCeilingResult = s->set_gainceiling(s, GAINCEILING_2X);
  const int whiteBalanceResult = s->set_whitebal(s, 1);
  const int awbGainResult = s->set_awb_gain(s, 1);

  Serial.printf("[Camera] Exposicion automatica limitada: AE_LEVEL=%d | "
                "GAIN_MAX=2X | AWB=ON\n", STREAM_AE_LEVEL);
  if (exposureCtrlResult != 0 || aec2Result != 0 ||
      aeLevelResult != 0 || gainCtrlResult != 0 ||
      gainCeilingResult != 0 || whiteBalanceResult != 0 ||
      awbGainResult != 0) {
    Serial.printf("[Camera] AVISO ajuste sensor: expCtrl=%d aec2=%d "
                  "aeLevel=%d gainCtrl=%d gainCeiling=%d wb=%d awbGain=%d\n",
                  exposureCtrlResult, aec2Result, aeLevelResult,
                  gainCtrlResult, gainCeilingResult, whiteBalanceResult,
                  awbGainResult);
  }
}
