// Licencia y Copyright del código
// SPDX-License-Identifier: Apache-2.0
// Copyright 2015-2016 Espressif Systems (Shanghai) PTE LTD
//
// Licencia bajo el Apache License, Version 2.0
//
// Solo se puede usar este archivo bajo los términos de la licencia

// Incluye las cabeceras necesarias de ESP-IDF
#include "esp_http_server.h"    // Servidor HTTP de ESP-IDF
#include "esp_timer.h"          // Temporizador de ESP-IDF
#include "esp_camera.h"         // Control de la cámara
#include "img_converters.h"     // Conversión de imágenes

// Archivo de configuración de proyecto
#include "sdkconfig.h"

// Incluye la cabecera de Arduino
#include "Arduino.h"

// Si se usa el framework Arduino con ESP32 y está habilitado el log
#if defined(ARDUINO_ARCH_ESP32) && defined(CONFIG_ARDUHAL_ESP_LOG)
#include "esp32-hal-log.h"     // Logs para Arduino
#define TAG ""                 // Etiqueta vacía para logs
#else
#include "esp_log.h"           // Logs estándar de ESP-IDF
static const char *TAG = "camera_httpd";   // Etiqueta para logs
#endif

// Estructura para enviar los datos JPG como "chunks" al cliente
typedef struct
{
    httpd_req_t *req;      // Petición HTTP
    size_t len;            // Longitud del buffer
} jpg_chunking_t;

// Define el boundary que separará los frames en el stream (multipart)
#define PART_BOUNDARY "123456789000000000000987654321"

// Define los encabezados del stream de video
static const char *_STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *_STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *_STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\nX-Timestamp: %d.%06d\r\n\r\n";

// Variables para manejar los servidores HTTP
httpd_handle_t stream_httpd = NULL;   // Servidor para streaming
httpd_handle_t camera_httpd = NULL;   // Servidor para la interfaz principal

// Prueba QVGA con límite de 40 FPS sin acumular cuadros viejos. La captura usa
// CAMERA_GRAB_LATEST y dos buffers cuando hay PSRAM.
static constexpr int64_t MIN_FRAME_INTERVAL_US = 1000000 / 40;

// Handler del streaming de video
static esp_err_t stream_handler(httpd_req_t *req)
{
    camera_fb_t *fb = NULL;             // Framebuffer de la cámara
    struct timeval _timestamp;          // Timestamp del frame
    esp_err_t res = ESP_OK;             // Resultado
    size_t _jpg_buf_len = 0;            // Longitud del buffer JPG
    uint8_t *_jpg_buf = NULL;           // Buffer JPG
    char part_buf[128];                 // Buffer real de caracteres para el header
    uint32_t metric_frames = 0;
    uint64_t metric_jpeg_bytes = 0;
    int64_t metric_capture_us = 0;
    int64_t metric_send_us = 0;
    int64_t metric_cycle_us = 0;
    int64_t metric_start_us = esp_timer_get_time();

    // Establece el tipo de respuesta como multipart
    res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
    if (res != ESP_OK)
    {
        return res;
    }

    // Cabeceras adicionales
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");
    httpd_resp_set_hdr(req, "X-Framerate", "40");

    while (true) // Bucle de streaming infinito
    {
        const int64_t frame_start = esp_timer_get_time();
        const int64_t capture_start = frame_start;
        fb = esp_camera_fb_get();    // Captura un frame
        const int64_t capture_end = esp_timer_get_time();
        if (!fb)
        {
            ESP_LOGE(TAG, "Camera capture failed");
            res = ESP_FAIL;
        }
        else
        {
            // Guarda el timestamp del frame
            _timestamp.tv_sec = fb->timestamp.tv_sec;
            _timestamp.tv_usec = fb->timestamp.tv_usec;
            if (fb->format != PIXFORMAT_JPEG)   // Si no está en JPEG, convierte
            {
                bool jpeg_converted = frame2jpg(fb, 80, &_jpg_buf, &_jpg_buf_len); // Convierte a JPEG
                esp_camera_fb_return(fb);     // Devuelve el framebuffer
                fb = NULL;
                if (!jpeg_converted)
                {
                    ESP_LOGE(TAG, "JPEG compression failed");
                    res = ESP_FAIL;
                }
            }
            else
            {
                _jpg_buf_len = fb->len;    // Usa el buffer JPEG tal cual
                _jpg_buf = fb->buf;
            }
        }
        const size_t sent_jpeg_len = _jpg_buf_len;
        const int64_t send_start = esp_timer_get_time();
        if (res == ESP_OK)
        {
            res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY)); // Envía boundary
        }
        if (res == ESP_OK)
        {
            size_t hlen = snprintf(part_buf, sizeof(part_buf), _STREAM_PART,
                                   _jpg_buf_len, _timestamp.tv_sec,
                                   _timestamp.tv_usec);
            res = httpd_resp_send_chunk(req, part_buf, hlen); // Envía encabezado del frame
        }
        if (res == ESP_OK)
        {
            res = httpd_resp_send_chunk(req, (const char *)_jpg_buf, _jpg_buf_len); // Envía datos JPEG
        }
        if (fb)
        {
            esp_camera_fb_return(fb);  // Devuelve framebuffer si se usó directamente
            fb = NULL;
            _jpg_buf = NULL;
        }
        else if (_jpg_buf)
        {
            free(_jpg_buf);   // Libera buffer si fue convertido
            _jpg_buf = NULL;
        }
        if (res != ESP_OK)    // Si hay error, sale
        {
            ESP_LOGI(TAG, "res != ESP_OK : %d , break!", res);
            break;
        }

        const int64_t used_us = esp_timer_get_time() - frame_start;
        const int64_t send_us = esp_timer_get_time() - send_start;
        ++metric_frames;
        metric_jpeg_bytes += sent_jpeg_len;
        metric_capture_us += capture_end - capture_start;
        metric_send_us += send_us;
        metric_cycle_us += used_us;

        const int64_t metric_now_us = esp_timer_get_time();
        const int64_t metric_elapsed_us = metric_now_us - metric_start_us;
        if (metric_elapsed_us >= 1000000 && metric_frames > 0) {
            const float count = static_cast<float>(metric_frames);
            const float actual_fps = count * 1000000.0f /
                                     static_cast<float>(metric_elapsed_us);
            Serial.printf(
                "[STREAM] FPS=%.1f | JPEG=%.1f kB | captura=%.2f ms | envio=%.2f ms | ciclo=%.2f ms\n",
                actual_fps,
                static_cast<float>(metric_jpeg_bytes) / count / 1024.0f,
                static_cast<float>(metric_capture_us) / count / 1000.0f,
                static_cast<float>(metric_send_us) / count / 1000.0f,
                static_cast<float>(metric_cycle_us) / count / 1000.0f);
            metric_frames = 0;
            metric_jpeg_bytes = 0;
            metric_capture_us = 0;
            metric_send_us = 0;
            metric_cycle_us = 0;
            metric_start_us = metric_now_us;
        }
        if (used_us < MIN_FRAME_INTERVAL_US) {
            delay(static_cast<uint32_t>((MIN_FRAME_INTERVAL_US - used_us) / 1000));
        }
    }
    ESP_LOGI(TAG, "Stream exit!");
    return res;
}

// Analiza parámetros GET de la URL
static esp_err_t parse_get(httpd_req_t *req, char **obuf)
{
    char *buf = NULL;
    size_t buf_len = 0;

    buf_len = httpd_req_get_url_query_len(req) + 1;   // Longitud de la query
    if (buf_len > 1)
    {
        buf = (char *)malloc(buf_len);               // Reserva memoria
        if (!buf)
        {
            httpd_resp_send_500(req);                // Error interno
            return ESP_FAIL;
        }
        if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK)
        {
            *obuf = buf;                             // Devuelve el buffer
            return ESP_OK;
        }
        free(buf);                                   // Libera si no funciona
    }
    httpd_resp_send_404(req);                        // No encontrado
    return ESP_FAIL;
}

// HTML de la página de inicio
const char index_web[]=R"rawliteral(
<html>
  <head>
    <title>Video Streaming Demonstration</title>
  </head>
  <body>
    <p><h1>Video Streaming Demonstration</h1></p>
    <p><img id="stream" src=""/></p>
  </body>
  <script>
  document.addEventListener('DOMContentLoaded', function (event) {
    var baseHost = document.location.origin
    var streamUrl = baseHost + ':81'
    const view = document.getElementById('stream')
    view.src = `${streamUrl}/stream`
  });
  </script>
</html>)rawliteral";

// Handler para "/" que muestra la página web
static esp_err_t index_handler(httpd_req_t *req)
{
  esp_err_t err;
  err = httpd_resp_set_type(req, "text/html");   // Respuesta HTML
  sensor_t *s = esp_camera_sensor_get();         // Obtiene el sensor de la cámara
  if (s != NULL)
  {
      err = httpd_resp_send(req, (const char *)index_web, sizeof(index_web)); // Envía HTML
  }
  else
  {
      ESP_LOGE(TAG, "Camera sensor not found");  // Error si no hay cámara
      err = httpd_resp_send_500(req);
  }
  return err;
}

// Función que inicia los servidores HTTP
void startCameraServer()
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();  // Configuración por defecto
    // Cada servidor registra una ruta; dos entradas dejan margen sin reservar
    // las 16 estructuras que no se utilizaban.
    config.max_uri_handlers = 2;
    config.lru_purge_enable = true;
    config.recv_wait_timeout = 3;
    config.send_wait_timeout = 3;

    // URI para la página de inicio
    httpd_uri_t index_uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = index_handler,
        .user_ctx = NULL};

    // URI para el streaming
    httpd_uri_t stream_uri = {
        .uri = "/stream",
        .method = HTTP_GET,
        .handler = stream_handler,
        .user_ctx = NULL}; 
    
    // Inicia servidor para la página principal
    ESP_LOGI(TAG, "Starting web server on port: '%d'", config.server_port);
    if (httpd_start(&camera_httpd, &config) == ESP_OK)
    {
        httpd_register_uri_handler(camera_httpd, &index_uri);
    }

    // Inicia servidor para el streaming en el puerto siguiente
    config.server_port += 1;
    config.ctrl_port += 1;
    ESP_LOGI(TAG, "Starting stream server on port: '%d'", config.server_port);
    if (httpd_start(&stream_httpd, &config) == ESP_OK)
    {
        httpd_register_uri_handler(stream_httpd, &stream_uri);
    }
}
