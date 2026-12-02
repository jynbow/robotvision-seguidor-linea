#pragma once
// =============================================================================
// vision.h  —  Pipeline OpenCV: lectura MJPEG + procesamiento + detección
// =============================================================================

#include "config.h"
#include "file_playback.h"
#include "image_preprocess.h"
#include <opencv2/opencv.hpp>
#include <thread>
#include <atomic>
#include <functional>

// Callback que se llama cada vez que hay un frame nuevo procesado
// Parámetros: frame_original_con_overlay, frame_binario_con_overlay, LineResult
using FrameCallback = std::function<void(const cv::Mat&, const cv::Mat&, const LineResult&)>;
using CameraUrlProvider = std::function<std::string()>;

class VisionModule {
public:
    explicit VisionModule(SharedState& state,
                          std::string cam_url = CAM_STREAM_URL,
                          CameraUrlProvider camera_url_provider = {});
    ~VisionModule();

    // Inicia el hilo de captura y procesamiento
    void start();

    // Detiene el hilo de forma segura
    void stop();

    // Ajustes en tiempo de ejecución (desde WebSocket)
    void playback_command(const std::string& action);
    void request_reprocess() { ++parameter_revision_; }
    void set_threshold(int val);
    void set_local_contrast(int val);
    void set_min_line_area(int val);
    void set_min_line_thickness(int val);
    void set_opening(int val);
    void set_closing(int val);
    void set_lookahead(int val);
    void set_image_setting(const std::string& name, int value);

private:
    // Hilo principal de visión
    void vision_loop();

    // Pipeline de procesamiento
    cv::Mat preprocess(const cv::Mat& frame, cv::Mat& binary_out);
    LineResult detect_line(const cv::Mat& binary);
    void draw_overlay(cv::Mat& original, cv::Mat& processed_bgr,
                      const LineResult& line);

    // Codifica un cv::Mat a JPEG y luego a Base64
    static std::string mat_to_b64(const cv::Mat& frame, int quality = JPEG_QUALITY);

    // Abre el stream MJPEG con reintentos
    bool open_stream(cv::VideoCapture& cap);

    // Actualiza la URL si la ESP-CAM recibió otra IP por DHCP
    bool refresh_camera_url();

    FilePlayback file_;
    std::atomic<uint64_t> parameter_revision_{0};
    SharedState&  state_;
    std::string   cam_url_;
    CameraUrlProvider camera_url_provider_;
    std::thread  thread_;
    std::atomic<bool> running_{false};

    // Parámetros ajustables (atómicos para thread safety sin mutex)
    std::atomic<int> min_line_area_{MIN_LINE_AREA_PX};
    std::atomic<int> min_line_thickness_{MIN_LINE_THICKNESS_PX};
    std::atomic<int> lookahead_px_{80};

    // Memoria corta del contorno correcto. detect_line se ejecuta únicamente
    // desde el hilo de vision, por lo que estos campos no requieren atomicos.
    cv::Point2f previous_contour_center_{0.0f, 0.0f};
    bool previous_contour_valid_ = false;
    int contour_miss_frames_ = CONTOUR_MEMORY_MAX_MISSES + 1;

    std::mutex image_settings_mutex_;
    ImageSettings image_settings_;
    ImageStages image_stages_;
    bool study_this_frame_ = false;
    uint64_t last_study_ms_ = 0;
    std::string encode_study(uint64_t sequence, uint64_t frame_index,
                             uint64_t epoch, const LineResult& line,
                             const cv::Mat& line_overlay);

};
