// =============================================================================
// vision.cpp  —  Pipeline completo de visión: MJPEG → OpenCV → WebSocket data
// =============================================================================

#include "vision.h"
#include "ground_geometry.h"
#include "two_vector.h"
#include <sstream>
#include <locale>
#include <iostream>
#include <cmath>
#include <chrono>
#include <utility>
#include <algorithm>
#include <queue>
#include <vector>
#include <limits>

// ─── Base64 encode (sin dependencias externas) ────────────────────────────────
static const char B64_TABLE[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static std::string base64_encode(const unsigned char* data, size_t len) {
    std::string out;
    out.reserve(((len + 2) / 3) * 4);
    for (size_t i = 0; i < len; i += 3) {
        uint32_t n = (uint32_t)data[i] << 16;
        if (i + 1 < len) n |= (uint32_t)data[i+1] << 8;
        if (i + 2 < len) n |= (uint32_t)data[i+2];
        out += B64_TABLE[(n >> 18) & 63];
        out += B64_TABLE[(n >> 12) & 63];
        out += (i + 1 < len) ? B64_TABLE[(n >> 6) & 63] : '=';
        out += (i + 2 < len) ? B64_TABLE[ n       & 63] : '=';
    }
    return out;
}

// ─── Constructor / Destructor ─────────────────────────────────────────────────

VisionModule::VisionModule(SharedState& state,
                           std::string cam_url,
                           CameraUrlProvider camera_url_provider)
    : state_(state),
      cam_url_(std::move(cam_url)),
      camera_url_provider_(std::move(camera_url_provider)) {}

VisionModule::~VisionModule() { stop(); }

// ─── Control del hilo ─────────────────────────────────────────────────────────

void VisionModule::start() {
    running_ = true;
    thread_ = std::thread(&VisionModule::vision_loop, this);
    std::cout << "[Vision] Hilo iniciado. Conectando a: " << cam_url_ << "\n";
}

void VisionModule::stop() {
    running_ = false;
    if (thread_.joinable()) thread_.join();
    std::cout << "[Vision] Hilo detenido.\n";
}

// ─── Setters thread-safe ──────────────────────────────────────────────────────

void VisionModule::playback_command(const std::string& action) {
    if (state_.offline) { file_.command(action); request_reprocess(); }
}

void VisionModule::set_threshold(int val) {
    set_image_setting("threshold", val);
}
void VisionModule::set_local_contrast(int val) {
    set_image_setting("contrast", val);
    set_image_setting("equalization", val > 0 ? 2 : 0);
}
void VisionModule::set_min_line_area(int val) {
    min_line_area_ = std::clamp(val, 100, 50000);
}
void VisionModule::set_min_line_thickness(int val) {
    min_line_thickness_ = std::clamp(val, 2, 60);
}
void VisionModule::set_opening(int val) {
    set_image_setting("opening", val);
}
void VisionModule::set_closing(int val) {
    set_image_setting("closing", val);
}
void VisionModule::set_lookahead(int val) {
    lookahead_px_ = std::clamp(val, 10, 400);
}


void VisionModule::set_image_setting(const std::string& name, int value) {
    std::lock_guard<std::mutex> lock(image_settings_mutex_);
    auto& s=image_settings_;
    if(name=="roi_top") s.roi_top=std::clamp(value,0,s.roi_bottom-10);
    else if(name=="roi_bottom") s.roi_bottom=std::clamp(value,s.roi_top+10,100);
    else if(name=="threshold") s.threshold=std::clamp(value,0,255);
    else if(name=="threshold_mode") s.threshold_mode=std::clamp(value,0,1);
    else if(name=="gamma_x100") s.gamma_x100=std::clamp(value,20,300);
    else if(name=="equalization") s.equalization=std::clamp(value,0,2);
    else if(name=="contrast") s.contrast=std::clamp(value,0,30);
    else if(name=="blur") s.blur=std::clamp(value,0,5);
    else if(name=="closing") s.closing=std::clamp(value,0,12);
    else if(name=="opening") s.opening=std::clamp(value,0,6);
    else if(name=="study_reset") s=ImageSettings{};
}

// ─── Apertura del stream con reintentos ──────────────────────────────────────

bool VisionModule::open_stream(cv::VideoCapture& cap) {
    if (state_.offline) return false;
    // Timeouts cortos: ante una caída de WiFi se reconecta en segundos y no se
    // queda bloqueado durante los ~30 s predeterminados de FFMPEG.
    const std::vector<int> capture_params = {
        cv::CAP_PROP_OPEN_TIMEOUT_MSEC, 5000,
        cv::CAP_PROP_READ_TIMEOUT_MSEC, 3000
    };
    cap.open(cam_url_, cv::CAP_FFMPEG, capture_params);

    // Algunas compilaciones antiguas de FFMPEG no aceptan parámetros al abrir.
    if (!cap.isOpened())
        cap.open(cam_url_, cv::CAP_FFMPEG);

    if (!cap.isOpened())
        cap.open(cam_url_);  // fallback CAP_ANY

    if (cap.isOpened()) {
        // ── CRÍTICO PARA LATENCIA: buffer mínimo ─────────────────────────────
        // Sin esto, FFMPEG acumula 4-10 frames → latencia 400-800ms fija
        cap.set(cv::CAP_PROP_BUFFERSIZE, 1);
        std::cout << "[Vision] Stream conectado: " << cam_url_
                  << " | buffer=1 frame\n";
        return true;
    }

    std::cerr << "[Vision] ERROR: No se pudo conectar: " << cam_url_ << "\n";
    return false;
}

bool VisionModule::refresh_camera_url() {
    if (state_.offline || !camera_url_provider_) return false;

    std::string discovered_url = camera_url_provider_();
    if (discovered_url.empty()) return false;

    if (discovered_url != cam_url_) {
        std::cout << "[Vision] Nueva dirección de cámara: "
                  << discovered_url << "\n";
        cam_url_ = std::move(discovered_url);
    }
    return true;
}

// ─── Hilo principal de visión ─────────────────────────────────────────────────

void VisionModule::vision_loop() {
    cv::VideoCapture cap;
    using Clock = std::chrono::steady_clock;

    // FPS counter
    auto fps_start = Clock::now();
    int  fps_count = 0;
    int  consecutive_read_failures = 0;
    uint32_t stream_open_count = 0;
    uint64_t frames_total = 0;
    uint64_t read_failures_total = 0;
    auto last_frame_received = Clock::time_point{};
    float cycle_max_window_ms = 0.0f;
    VisionTiming timing_avg;

    const auto elapsed_ms = [](Clock::time_point begin, Clock::time_point end) {
        return std::chrono::duration<float, std::milli>(end - begin).count();
    };
    const auto update_average = [](float& average, float sample) {
        constexpr float alpha = 0.10f;
        average = average <= 0.0f ? sample : average + alpha * (sample - average);
    };

    if (state_.offline) {
        file_.open(cam_url_);
        std::lock_guard<std::mutex> lk(state_.mtx);
        state_.playback = file_.status();
    }

    while (running_) {
        // --- Conectar o reconectar si es necesario ---
        if (!state_.offline && !cap.isOpened()) {
            {
                std::lock_guard<std::mutex> lk(state_.mtx);
                state_.cam_connected = false;
            }
            std::cout << "[Vision] Intentando conectar al stream...\n";

            // La cámara usa IP fija; la consulta al AP se conserva como
            // respaldo si se prueba temporalmente otro firmware.
            refresh_camera_url();

            if (!open_stream(cap)) {
                std::this_thread::sleep_for(std::chrono::seconds(2));
                continue;
            }
            ++stream_open_count;
            {
                std::lock_guard<std::mutex> lk(state_.mtx);
                state_.cam_connected = true;
                state_.timing.reconnects = stream_open_count > 0
                    ? stream_open_count - 1 : 0;
            }
        }

        // --- Capturar un frame ---
        // No hacer tres grab() consecutivos: en un stream HTTP cada grab puede
        // esperar un JPEG nuevo, lo que añadía latencia y descartaba 2 de cada
        // 3 imágenes antes de procesarlas.
        const auto cycle_start = Clock::now();
        const auto receive_start = cycle_start;
        cv::Mat frame;
        bool read_ok = false;
        bool source_frame = true;
        if (state_.offline) {
            const double now_ms = std::chrono::duration<double,std::milli>(
                Clock::now().time_since_epoch()).count();
            auto result = file_.poll(frame, parameter_revision_.load(), now_ms);
            {
                std::lock_guard<std::mutex> lk(state_.mtx);
                state_.playback = file_.status();
                state_.cam_connected = !state_.playback.ended &&
                    state_.playback.frame_index > 0;
                if (state_.playback.paused || state_.playback.ended) state_.fps = 0;
            }
            if (result == FilePlayback::Result::Waiting) {
                // Espera corta interrumpible: pausa/STOP no esperan un periodo completo.
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                if (file_.status().paused) {
                    fps_start = Clock::now(); fps_count = 0;
                    last_frame_received = Clock::time_point{};
                }
                continue;
            }
            source_frame = result == FilePlayback::Result::Frame;
            read_ok = !frame.empty();
        } else read_ok = cap.read(frame);
        const auto receive_end = Clock::now();

        if (!read_ok || frame.empty()) {
            ++consecutive_read_failures;
            ++read_failures_total;
            {
                // Fail-safe: nunca controlar con la última línea válida si el
                // JPEG actual llegó incompleto o corrupto.
                std::lock_guard<std::mutex> lk(state_.mtx);
                state_.cam_connected = false;
                state_.line = LineResult{};
                state_.timing.read_failures = read_failures_total;
            }
            if (consecutive_read_failures >= 2) {
                std::cerr << "[Vision] Dos lecturas inválidas — reconectando...\n";
                cap.release();
                consecutive_read_failures = 0;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }
        consecutive_read_failures = 0;
        const float frame_period_ms = last_frame_received.time_since_epoch().count() == 0
            ? 0.0f : elapsed_ms(last_frame_received, receive_end);
        last_frame_received = receive_end;
        {
            std::lock_guard<std::mutex> lk(state_.mtx);
            state_.cam_connected = !state_.offline || !file_.status().ended;
        }

        // --- Pipeline de procesamiento ---
        const auto preprocess_start = Clock::now();
        const uint64_t study_now_ms=std::chrono::duration_cast<std::chrono::milliseconds>(
            preprocess_start.time_since_epoch()).count();
        study_this_frame_=state_.analysis_requested_until_ms.load()>study_now_ms;
        cv::Mat binary;
        cv::Mat original_resized = preprocess(frame, binary);
        const auto preprocess_end = Clock::now();

        const auto detection_start = preprocess_end;
        LineResult line = detect_line(binary);
        const auto detection_end = Clock::now();

        // --- Overlay visual ---
        const auto overlay_start = detection_end;
        const bool need_web_output=
            state_.ui_client_count.load(std::memory_order_relaxed)>0 ||
            study_this_frame_;
        cv::Mat overlay_orig;
        cv::Mat overlay_proc;
        if(need_web_output) {
            overlay_orig=original_resized.clone();
            cv::cvtColor(binary,overlay_proc,cv::COLOR_GRAY2BGR);
            draw_overlay(overlay_orig,overlay_proc,line);
        }
        const auto overlay_end = Clock::now();

        // --- Codificar a Base64 para WebSocket ---
        // Solo codifica si el hilo de broadcast ya consumió el frame anterior
        // Así el pipeline nunca se atasca esperando imencode
        // El stream y el procesamiento ya son QVGA: no redimensionar otra vez.
        const auto encode_start = overlay_end;
        std::string b64_orig;
        std::string b64_proc;
        if(state_.ui_client_count.load(std::memory_order_relaxed)>0) {
            b64_orig=mat_to_b64(overlay_orig,55);
            b64_proc=mat_to_b64(overlay_proc,60);
        }
        std::string study_json;
        if(study_this_frame_) {
            uint64_t seq; { std::lock_guard<std::mutex> lock(state_.mtx); seq=state_.frame_sequence+1; }
            study_json=encode_study(seq,state_.offline ? file_.status().frame_index:0,
                                   state_.offline ? file_.status().epoch:0,
                                   line,overlay_orig);
            last_study_ms_=study_now_ms;
        }
        const auto encode_end = Clock::now();

        const float receive_ms   = elapsed_ms(receive_start, receive_end);
        const float preprocess_ms = elapsed_ms(preprocess_start, preprocess_end);
        const float detection_ms  = elapsed_ms(detection_start, detection_end);
        const float overlay_ms    = elapsed_ms(overlay_start, overlay_end);
        const float encode_ms     = elapsed_ms(encode_start, encode_end);
        const float compute_ms    = elapsed_ms(preprocess_start, encode_end);
        const float cycle_ms      = elapsed_ms(cycle_start, encode_end);
        // Base64 agrega aproximadamente 4/3; revertirlo estima los JPEG reales.
        const float payload_kb = static_cast<float>(
            (b64_orig.size() + b64_proc.size()) * 0.75 / 1024.0);

        update_average(timing_avg.receive_decode_ms, receive_ms);
        update_average(timing_avg.preprocess_ms, preprocess_ms);
        update_average(timing_avg.detection_ms, detection_ms);
        update_average(timing_avg.overlay_ms, overlay_ms);
        update_average(timing_avg.web_encode_ms, encode_ms);
        update_average(timing_avg.compute_ms, compute_ms);
        update_average(timing_avg.cycle_ms, cycle_ms);
        if (frame_period_ms > 0.0f)
            update_average(timing_avg.frame_period_ms, frame_period_ms);
        update_average(timing_avg.web_payload_kb, payload_kb);
        cycle_max_window_ms = std::max(cycle_max_window_ms, cycle_ms);
        timing_avg.cycle_max_ms = cycle_max_window_ms;
        if (source_frame) ++frames_total;

        // --- Actualizar estado compartido (swap atómico) ---
        {
            std::lock_guard<std::mutex> lk(state_.mtx);
            state_.frame_original_b64  = std::move(b64_orig);
            state_.frame_processed_b64 = std::move(b64_proc);
            state_.line = line;
            if(!study_json.empty()) {
                state_.analysis_json=std::move(study_json);
                state_.analysis_frame_sequence=state_.frame_sequence+1;
            }
            ++state_.frame_sequence; // Incluye volver a analizar el cuadro pausado.
            state_.frame_received_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                receive_end.time_since_epoch()).count();
            timing_avg.frames_total = frames_total;
            timing_avg.read_failures = read_failures_total;
            timing_avg.reconnects = stream_open_count > 0 ? stream_open_count - 1 : 0;
            state_.timing = timing_avg;
        }

        // --- Calcular FPS ---
        if (source_frame) fps_count++;
        auto now = Clock::now();
        double elapsed = std::chrono::duration<double>(now - fps_start).count();
        if (elapsed >= 1.0) {
            float fps = (float)(fps_count / elapsed);
            {
                std::lock_guard<std::mutex> lk(state_.mtx);
                state_.fps = fps;
                state_.timing.cycle_max_ms = cycle_max_window_ms;
            }
            fps_count = 0;
            cycle_max_window_ms = 0.0f;
            fps_start = now;
        }
    }

    cap.release();
}

// ─── Preprocesamiento ─────────────────────────────────────────────────────────

cv::Mat VisionModule::preprocess(const cv::Mat& frame, cv::Mat& binary_out) {
    cv::Mat oriented=frame;
    if(ROTATE_FRAME_180) cv::rotate(frame,oriented,cv::ROTATE_180);
    ImageSettings settings;
    { std::lock_guard<std::mutex> lock(image_settings_mutex_); settings=image_settings_; }
    image_stages_=preprocess_image(oriented,settings,study_this_frame_);
    if (!ENABLE_PERSPECTIVE) {
        binary_out=image_stages_.cleaned;
        return image_stages_.original;
    }

    // Los puntos se calibraron a 320x240. Se escalan para que los videos de
    // prueba con otra resolución utilicen exactamente la misma geometría.
    const float sx=static_cast<float>(oriented.cols)/PROC_WIDTH;
    const float sy=static_cast<float>(oriented.rows)/PROC_HEIGHT;
    const std::vector<cv::Point2f> source={
        {PERSPECTIVE_TOP_LEFT_X*sx,PERSPECTIVE_TOP_Y*sy},
        {PERSPECTIVE_TOP_RIGHT_X*sx,PERSPECTIVE_TOP_Y*sy},
        {PERSPECTIVE_BOTTOM_RIGHT_X*sx,(PROC_HEIGHT-1)*sy},
        {PERSPECTIVE_BOTTOM_LEFT_X*sx,(PROC_HEIGHT-1)*sy}
    };
    const std::vector<cv::Point2f> destination={
        {0.0f,0.0f},{static_cast<float>(oriented.cols-1),0.0f},
        {static_cast<float>(oriented.cols-1),static_cast<float>(oriented.rows-1)},
        {0.0f,static_cast<float>(oriented.rows-1)}
    };
    const cv::Mat homography=cv::getPerspectiveTransform(source,destination);
    cv::Mat perspective_color;
    cv::warpPerspective(image_stages_.original,perspective_color,homography,
                        oriented.size(),cv::INTER_LINEAR,cv::BORDER_CONSTANT);
    cv::warpPerspective(image_stages_.cleaned,binary_out,homography,
                        oriented.size(),cv::INTER_NEAREST,cv::BORDER_CONSTANT);
    return perspective_color;
}

// ─── Detección de línea: contorno principal + ajuste lineal ───────────────────

static cv::Mat build_skeleton(const cv::Mat& component_mask) {
    cv::Mat work = component_mask.clone();
    cv::Mat skeleton = cv::Mat::zeros(work.size(), CV_8UC1);
    cv::Mat eroded, opened, residue;
    const cv::Mat element = cv::getStructuringElement(
        cv::MORPH_CROSS, cv::Size(3, 3));

    // Reducir la cinta llena a un eje central de un píxel.
    for (int iteration = 0;
         iteration < std::max(component_mask.rows, component_mask.cols);
         ++iteration) {
        cv::erode(work, eroded, element);
        cv::dilate(eroded, opened, element);
        cv::subtract(work, opened, residue);
        cv::bitwise_or(skeleton, residue, skeleton);
        work = eroded;
        if (cv::countNonZero(work) == 0) break;
    }
    return skeleton;
}

struct HoughSegment {
    cv::Point2f a;
    cv::Point2f b;
    bool valid=false;
};

static HoughSegment best_hough_segment(const cv::Mat& skeleton,int y0,int y1,
                                       bool near_part) {
    y0=std::clamp(y0,0,skeleton.rows-1);
    y1=std::clamp(y1,y0+1,skeleton.rows);
    const cv::Rect band(0,y0,skeleton.cols,y1-y0);
    std::vector<cv::Vec4i> lines;
    cv::HoughLinesP(skeleton(band),lines,1.0,CV_PI/180.0,
                    HOUGH_THRESHOLD,HOUGH_MIN_LENGTH_PX,HOUGH_MAX_GAP_PX);
    HoughSegment best;
    float best_score=-1.0f;
    const float center=0.5f*(skeleton.cols-1);
    for(const auto& l:lines) {
        cv::Point2f p1(static_cast<float>(l[0]),static_cast<float>(l[1]+y0));
        cv::Point2f p2(static_cast<float>(l[2]),static_cast<float>(l[3]+y0));
        const float length=cv::norm(p2-p1);
        if(length<HOUGH_MIN_LENGTH_PX) continue;
        const float closest_to_car=std::max(p1.y,p2.y);
        const float closest_to_front=std::min(p1.y,p2.y);
        const cv::Point2f reference=near_part
            ? (p1.y>=p2.y ? p1:p2) : (p1.y<=p2.y ? p1:p2);
        float score=length;
        score+=near_part ? 0.20f*closest_to_car
                         : 0.20f*(skeleton.rows-1-closest_to_front);
        score-=0.04f*std::abs(reference.x-center);
        if(score>best_score) {best_score=score;best={p1,p2,true};}
    }
    return best;
}

static bool line_at_y(const cv::Point2f& a,const cv::Point2f& b,float y,
                      float& x) {
    const float dy=b.y-a.y;
    if(std::abs(dy)<2.0f) return false;
    x=a.x+(y-a.y)*(b.x-a.x)/dy;
    return std::isfinite(x);
}

static bool line_intersection(const HoughSegment& first,
                              const HoughSegment& second,cv::Point2f& out) {
    const cv::Point2f r=first.b-first.a,s=second.b-second.a;
    const float denominator=r.x*s.y-r.y*s.x;
    if(std::abs(denominator)<1.0e-4f) return false;
    const cv::Point2f q=second.a-first.a;
    const float t=(q.x*s.y-q.y*s.x)/denominator;
    out=first.a+t*r;
    return std::isfinite(out.x)&&std::isfinite(out.y);
}

static void append_dense_segment(std::vector<cv::Point>& path,
                                 cv::Point2f from,cv::Point2f to) {
    const float length=cv::norm(to-from);
    const int steps=std::max(1,static_cast<int>(std::ceil(length/2.0f)));
    for(int i=0;i<=steps;++i) {
        const float t=static_cast<float>(i)/steps;
        const cv::Point2f p=from+t*(to-from);
        cv::Point rounded(static_cast<int>(std::lround(p.x)),
                          static_cast<int>(std::lround(p.y)));
        if(path.empty()||path.back()!=rounded) path.push_back(rounded);
    }
}

// Dos ajustes independientes impiden que una curva o una L se conviertan en
// una sola diagonal. La polilínea sale desde el carro, pasa por la unión y
// continúa por el tramo lejano.
static std::vector<cv::Point> trace_two_part_hough(const cv::Mat& centerline,
                                                   cv::Point& join) {
    const int split=static_cast<int>(std::lround(
        centerline.rows*HOUGH_SPLIT_RATIO));
    const int overlap=static_cast<int>(std::lround(
        centerline.rows*HOUGH_OVERLAP_RATIO));
    HoughSegment near_line=best_hough_segment(
        centerline,split-overlap,centerline.rows,true);
    HoughSegment far_line=best_hough_segment(
        centerline,0,split+overlap,false);
    if(!near_line.valid||!far_line.valid) return {};

    cv::Point2f near_start=near_line.a.y>=near_line.b.y
        ? near_line.a:near_line.b;
    cv::Point2f near_end=near_line.a.y>=near_line.b.y
        ? near_line.b:near_line.a;
    cv::Point2f far_start,far_end;
    if(cv::norm(far_line.a-near_end)<=cv::norm(far_line.b-near_end)) {
        far_start=far_line.a; far_end=far_line.b;
    } else {far_start=far_line.b; far_end=far_line.a;}

    float extrapolated_x=0.0f;
    if(line_at_y(near_line.a,near_line.b,
                 static_cast<float>(centerline.rows-1),extrapolated_x)&&
       extrapolated_x>=-0.20f*centerline.cols&&
       extrapolated_x<=1.20f*centerline.cols) {
        near_start={std::clamp(extrapolated_x,0.0f,
                    static_cast<float>(centerline.cols-1)),
                    static_cast<float>(centerline.rows-1)};
    }
    if(line_at_y(far_line.a,far_line.b,0.0f,extrapolated_x)&&
       extrapolated_x>=-0.20f*centerline.cols&&
       extrapolated_x<=1.20f*centerline.cols) {
        far_end={std::clamp(extrapolated_x,0.0f,
                 static_cast<float>(centerline.cols-1)),0.0f};
    }

    cv::Point2f junction;
    const bool intersection_ok=line_intersection(near_line,far_line,junction)&&
        junction.x>=-0.15f*centerline.cols&&junction.x<=1.15f*centerline.cols&&
        junction.y>=split-2.0f*overlap&&junction.y<=split+2.0f*overlap;
    if(!intersection_ok) junction=0.5f*(near_end+far_start);
    junction.x=std::clamp(junction.x,0.0f,static_cast<float>(centerline.cols-1));
    junction.y=std::clamp(junction.y,0.0f,static_cast<float>(centerline.rows-1));
    join={static_cast<int>(std::lround(junction.x)),
          static_cast<int>(std::lround(junction.y))};

    std::vector<cv::Point> path;
    append_dense_segment(path,near_start,junction);
    append_dense_segment(path,junction,far_end);
    return path;
}

static std::vector<cv::Point> order_skeleton_path(const cv::Mat& skeleton) {
    std::vector<cv::Point> pixels;
    cv::findNonZero(skeleton, pixels);
    if (pixels.size() < 2) return {};

    // Iniciar en el extremo más cercano al carro: abajo y cerca del centro.
    int max_y = 0;
    for (const auto& p : pixels) max_y = std::max(max_y, p.y);
    const int center_x = skeleton.cols / 2;
    cv::Point start = pixels.front();
    int best_center_distance = skeleton.cols + 1;
    for (const auto& p : pixels) {
        if (p.y < max_y - 10) continue;
        int center_distance = std::abs(p.x - center_x);
        if (center_distance < best_center_distance) {
            best_center_distance = center_distance;
            start = p;
        }
    }

    const int width = skeleton.cols;
    const int height = skeleton.rows;
    auto index_of = [width](int x, int y) { return y * width + x; };
    std::vector<int> distance(width * height, -1);
    std::vector<int> parent(width * height, -1);
    std::queue<cv::Point> pending;
    pending.push(start);
    distance[index_of(start.x, start.y)] = 0;
    cv::Point farthest = start;

    constexpr int DX[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    constexpr int DY[8] = {-1,-1,-1,  0, 0,  1, 1, 1};
    while (!pending.empty()) {
        cv::Point current = pending.front();
        pending.pop();
        int current_index = index_of(current.x, current.y);
        if (distance[current_index] >
            distance[index_of(farthest.x, farthest.y)]) {
            farthest = current;
        }

        for (int k = 0; k < 8; ++k) {
            int nx = current.x + DX[k];
            int ny = current.y + DY[k];
            if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;
            if (skeleton.at<uchar>(ny, nx) == 0) continue;
            int next_index = index_of(nx, ny);
            if (distance[next_index] >= 0) continue;
            distance[next_index] = distance[current_index] + 1;
            parent[next_index] = current_index;
            pending.emplace(nx, ny);
        }
    }

    std::vector<cv::Point> path;
    int cursor = index_of(farthest.x, farthest.y);
    const int start_index = index_of(start.x, start.y);
    while (cursor >= 0) {
        path.emplace_back(cursor % width, cursor / width);
        if (cursor == start_index) break;
        cursor = parent[cursor];
    }
    if (path.empty() || path.back() != start) return {};
    std::reverse(path.begin(), path.end());
    return path;
}

static std::vector<cv::Point> trace_component_center(const cv::Mat& component) {
    // Trabajar a media resolución reduce mucho el costo sin perder la forma de
    // la pista. A diferencia del esqueleto morfológico, la máscara permanece
    // conectada incluso en trapezoides anchos y esquinas de 90 grados.
    constexpr int scale = 2;
    cv::Mat mask;
    cv::resize(component, mask,
               cv::Size(std::max(1, component.cols / scale),
                        std::max(1, component.rows / scale)),
               0.0, 0.0, cv::INTER_NEAREST);
    cv::threshold(mask, mask, 127, 255, cv::THRESH_BINARY);

    // Un marco negro garantiza distancias finitas incluso si la cinta toca
    // todos los bordes de la imagen.
    cv::Mat padded, padded_clearance;
    cv::copyMakeBorder(mask, padded, 1, 1, 1, 1,
                       cv::BORDER_CONSTANT, cv::Scalar(0));
    cv::distanceTransform(padded, padded_clearance, cv::DIST_L2, 3);
    cv::Mat clearance = padded_clearance(cv::Rect(1, 1, mask.cols, mask.rows));

    const int width = mask.cols;
    const int height = mask.rows;
    const int total = width * height;
    auto index_of = [width](int x, int y) { return y * width + x; };

    int max_y = -1;
    for (int y = 0; y < height; ++y) {
        if (cv::countNonZero(mask.row(y)) > 0) max_y = y;
    }
    if (max_y < 0) return {};

    // Inicio: zona inferior de la cinta y lo más lejos posible de sus bordes.
    cv::Point start(-1, -1);
    float best_start_score = -1.0f;
    const int band = std::max(4, height / 20);
    const float center_x = (width - 1) * 0.5f;
    for (int y = std::max(0, max_y - band); y <= max_y; ++y) {
        for (int x = 0; x < width; ++x) {
            if (mask.at<uchar>(y, x) == 0) continue;
            float score = clearance.at<float>(y, x)
                        - 0.002f * std::abs(x - center_x)
                        + 0.01f * (y - (max_y - band));
            if (score > best_start_score) {
                best_start_score = score;
                start = {x, y};
            }
        }
    }
    if (start.x < 0) return {};

    constexpr int DX[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    constexpr int DY[8] = {-1,-1,-1,  0, 0,  1, 1, 1};

    // Primera pasada rápida: obtener la zona más lejana siguiendo solamente
    // píxeles de la pista.
    std::vector<int> steps(total, -1);
    std::queue<cv::Point> pending;
    pending.push(start);
    steps[index_of(start.x, start.y)] = 0;
    int max_steps = 0;
    while (!pending.empty()) {
        cv::Point current = pending.front();
        pending.pop();
        int current_steps = steps[index_of(current.x, current.y)];
        max_steps = std::max(max_steps, current_steps);
        for (int k = 0; k < 8; ++k) {
            int nx = current.x + DX[k];
            int ny = current.y + DY[k];
            if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;
            int ni = index_of(nx, ny);
            if (mask.at<uchar>(ny, nx) == 0 || steps[ni] >= 0) continue;
            steps[ni] = current_steps + 1;
            pending.emplace(nx, ny);
        }
    }
    if (max_steps < 2) return {};

    // Dentro del extremo lejano se elige el punto más centrado en la cinta.
    cv::Point goal = start;
    float best_goal_score = -1.0f;
    const int far_threshold = static_cast<int>(max_steps * 0.90f);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            int s = steps[index_of(x, y)];
            if (s < far_threshold) continue;
            float score = clearance.at<float>(y, x)
                        + 3.0f * static_cast<float>(s) / max_steps;
            if (score > best_goal_score) {
                best_goal_score = score;
                goal = {x, y};
            }
        }
    }

    // Segunda pasada: camino de costo mínimo, penalizando los bordes. Esto
    // lleva la trayectoria por el centro y solo redondea el interior de una L.
    using QueueNode = std::pair<float, int>;
    std::priority_queue<QueueNode, std::vector<QueueNode>,
                        std::greater<QueueNode>> open;
    const float infinity = std::numeric_limits<float>::infinity();
    std::vector<float> cost(total, infinity);
    std::vector<int> parent(total, -1);
    const int start_index = index_of(start.x, start.y);
    const int goal_index = index_of(goal.x, goal.y);
    cost[start_index] = 0.0f;
    open.push({0.0f, start_index});

    while (!open.empty()) {
        auto [current_cost, current_index] = open.top();
        open.pop();
        if (current_cost != cost[current_index]) continue;
        if (current_index == goal_index) break;
        int x = current_index % width;
        int y = current_index / width;

        for (int k = 0; k < 8; ++k) {
            int nx = x + DX[k];
            int ny = y + DY[k];
            if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;
            if (mask.at<uchar>(ny, nx) == 0) continue;
            int next_index = index_of(nx, ny);
            float edge_clearance = clearance.at<float>(ny, nx);
            float step = (DX[k] != 0 && DY[k] != 0) ? 1.4142f : 1.0f;
            float next_cost = current_cost +
                step * (1.0f + 6.0f / (edge_clearance + 0.5f));
            if (next_cost < cost[next_index]) {
                cost[next_index] = next_cost;
                parent[next_index] = current_index;
                open.push({next_cost, next_index});
            }
        }
    }
    if (!std::isfinite(cost[goal_index])) return {};

    std::vector<cv::Point> path;
    for (int cursor = goal_index; cursor >= 0; cursor = parent[cursor]) {
        int small_x = cursor % width;
        int small_y = cursor / width;
        path.emplace_back(
            std::clamp(small_x * scale + scale / 2, 0, component.cols - 1),
            std::clamp(small_y * scale + scale / 2, 0, component.rows - 1));
        if (cursor == start_index) break;
    }
    if (path.empty() || path.back().x != start.x * scale + scale / 2 ||
        path.back().y != start.y * scale + scale / 2) {
        return {};
    }
    std::reverse(path.begin(), path.end());
    return path;
}

static std::vector<cv::Point> fit_line_fallback(
    const std::vector<cv::Point>& contour, int width, int height) {
    cv::Vec4f fitted;
    cv::fitLine(contour, fitted, cv::DIST_L2, 0.0, 0.01, 0.01);
    float vx = fitted[0];
    float vy = fitted[1];
    if (std::abs(vy) < 0.10f) return {};
    float a = vx / vy;
    float c = fitted[2] - a * fitted[3];
    std::vector<cv::Point> path;
    for (int y = height - 1; y >= 0; y -= 2) {
        int x = static_cast<int>(std::lround(a * y + c));
        if (x >= 0 && x < width) path.emplace_back(x, y);
    }
    return path;
}

static std::vector<cv::Point2f> smooth_path(const std::vector<cv::Point>& path) {
    std::vector<cv::Point2f> smoothed(path.size());
    constexpr int radius = 6;
    for (int i = 0; i < static_cast<int>(path.size()); ++i) {
        int first = std::max(0, i - radius);
        int last = std::min(static_cast<int>(path.size()) - 1, i + radius);
        cv::Point2f sum(0.0f, 0.0f);
        for (int j = first; j <= last; ++j) {
            sum.x += static_cast<float>(path[j].x);
            sum.y += static_cast<float>(path[j].y);
        }
        smoothed[i] = sum * (1.0f / static_cast<float>(last - first + 1));
    }
    return smoothed;
}

static float normalize_angle(float angle_deg) {
    while (angle_deg > 180.0f) angle_deg -= 360.0f;
    while (angle_deg < -180.0f) angle_deg += 360.0f;
    return angle_deg;
}

static float path_heading(const cv::Point2f& from, const cv::Point2f& to) {
    // La parte superior de la imagen corresponde al frente del carro.
    return std::atan2(to.x - from.x, from.y - to.y) *
           180.0f / static_cast<float>(CV_PI);
}

static size_t index_at_distance(const std::vector<float>& cumulative,
                                float wanted_distance) {
    auto it = std::lower_bound(cumulative.begin(), cumulative.end(),
                               wanted_distance);
    if (it == cumulative.end()) return cumulative.size() - 1;
    return static_cast<size_t>(std::distance(cumulative.begin(), it));
}

static float estimate_contour_thickness(
    const std::vector<cv::Point>& contour, const cv::Size& image_size) {
    if (contour.size() < 3) return 0.0f;

    cv::Rect bounds = cv::boundingRect(contour) &
                      cv::Rect(0, 0, image_size.width, image_size.height);
    if (bounds.empty()) return 0.0f;

    // Medir el diámetro de la mayor circunferencia que cabe dentro del
    // contorno. Una junta larga conserva un valor pequeño aunque tenga mucha
    // área; la cinta, por ser ancha, supera el umbral de grosor.
    cv::Mat local_mask = cv::Mat::zeros(bounds.height + 2, bounds.width + 2, CV_8UC1);
    std::vector<std::vector<cv::Point>> one_contour{contour};
    cv::drawContours(local_mask, one_contour, 0, cv::Scalar(255), cv::FILLED,
                     cv::LINE_8, cv::noArray(), 0,
                     cv::Point(1 - bounds.x, 1 - bounds.y));

    cv::Mat distance;
    cv::distanceTransform(local_mask, distance, cv::DIST_L2, 3);
    double max_radius = 0.0;
    cv::minMaxLoc(distance, nullptr, &max_radius);
    const float thickness = static_cast<float>(2.0 * max_radius);
    return std::isfinite(thickness) ? thickness : 0.0f;
}

LineResult VisionModule::detect_line(const cv::Mat& binary) {
    LineResult result;
    result.lookahead_setting_px = static_cast<float>(lookahead_px_.load());
    result.lookahead_used_px = result.lookahead_setting_px;
    if (++contour_miss_frames_ > CONTOUR_MEMORY_MAX_MISSES)
        previous_contour_valid_ = false;
    if (binary.empty()) return result;
    const double fraction = static_cast<double>(cv::countNonZero(binary)) /
                            static_cast<double>(std::max<size_t>(1,binary.total()));
    // Tapar la lente produce blanco en el umbral inverso: no es una linea.
    // Seguir publicando el cuadro y SIN LINEA, para que el control pare.
    if (fraction >= MAX_LINE_MASK_FRACTION) {
        result.scene_obscured = true;
        return result;
    }

    // Buscar regiones blancas. La línea oscura se volvió blanca durante el
    // umbral inverso; se selecciona el contorno externo de mayor área.
    std::vector<std::vector<cv::Point>> contours;
    cv::Mat contour_input = binary.clone();
    cv::findContours(contour_input, contours,
                     cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

    struct ContourCandidate {
        int index = -1;
        double area = 0.0;
        float thickness = 0.0f;
        cv::Point2f center{0.0f, 0.0f};
        float near_score = 0.0f;
    };
    std::vector<ContourCandidate> candidates;
    double maximum_candidate_area = 0.0;
    const double minimum_area = static_cast<double>(min_line_area_.load());
    const float minimum_thickness =
        static_cast<float>(min_line_thickness_.load());
    for (int i = 0; i < static_cast<int>(contours.size()); ++i) {
        double area = cv::contourArea(contours[i]);
        if (area < minimum_area || contours[i].size() < 3) continue;

        const float thickness =
            estimate_contour_thickness(contours[i], binary.size());
        if (thickness < minimum_thickness) continue;

        const cv::Moments moments = cv::moments(contours[i]);
        cv::Point2f center;
        if (std::fabs(moments.m00) > 1.0e-6) {
            center = {static_cast<float>(moments.m10 / moments.m00),
                      static_cast<float>(moments.m01 / moments.m00)};
        } else {
            const cv::Rect bounds = cv::boundingRect(contours[i]);
            center = {bounds.x + bounds.width * 0.5f,
                      bounds.y + bounds.height * 0.5f};
        }
        int maximum_y = 0;
        for (const auto& point : contours[i]) maximum_y = std::max(maximum_y, point.y);
        const float near_score = static_cast<float>(maximum_y) /
            static_cast<float>(std::max(1, binary.rows - 1));
        candidates.push_back({i, area, thickness, center, near_score});
        maximum_candidate_area = std::max(maximum_candidate_area, area);
    }

    int best_index = -1;
    double best_area = 0.0;
    float best_thickness = 0.0f;
    cv::Point2f best_center{0.0f, 0.0f};
    float best_score = -1.0f;
    for (const auto& candidate : candidates) {
        const float area_score = static_cast<float>(candidate.area /
            std::max(1.0, maximum_candidate_area));
        float temporal_score = area_score;
        if (previous_contour_valid_) {
            const float distance = cv::norm(candidate.center - previous_contour_center_);
            temporal_score = std::exp(-distance / CONTOUR_TEMPORAL_DISTANCE_PX);
        }
        const float score = CONTOUR_SCORE_AREA_WEIGHT * area_score +
            CONTOUR_SCORE_TEMPORAL_WEIGHT * temporal_score +
            CONTOUR_SCORE_NEAR_WEIGHT * candidate.near_score;
        if (score > best_score) {
            best_score = score;
            best_area = candidate.area;
            best_index = candidate.index;
            best_thickness = candidate.thickness;
            best_center = candidate.center;
        }
    }

    if (best_index < 0 ||
        contours[best_index].size() < 2) {
        return result;
    }

    const int width  = binary.cols;
    const int height = binary.rows;

    // Aislar el contorno ganador y recorrer continuamente su eje central.
    // Conservar toda la polilinea evita reemplazar una curva por dos diagonales
    // y entrega al controlador un objetivo que permanece sobre la cinta.
    cv::Mat component = cv::Mat::zeros(binary.size(), CV_8UC1);
    cv::drawContours(component, contours, best_index, cv::Scalar(255),
                     cv::FILLED);
    std::vector<cv::Point> center_seed=trace_component_center(component);
    std::vector<cv::Point> raw_path=std::move(center_seed);
    result.hough_two_part=false;
    if (raw_path.size() < 2) {
        // Respaldo conservador: una recta sigue funcionando aunque el trazado
        // de camino no pueda resolver una segmentación anómala.
        raw_path = fit_line_fallback(contours[best_index], width, height);
    }
    if (raw_path.size() < 2) return result;

    std::vector<cv::Point2f> path = smooth_path(raw_path);
    std::vector<float> cumulative(path.size(), 0.0f);
    for (size_t i = 1; i < path.size(); ++i) {
        cumulative[i] = cumulative[i - 1] + cv::norm(path[i] - path[i - 1]);
    }
    result.path_length_px = cumulative.back();
    if (result.path_length_px < MIN_PATH_LENGTH_PX) return result;

    // Medir primero la curvatura de toda la polilinea. Esto permite acortar la
    // mirada antes de escoger el objetivo y evita atravesar una U en diagonal.
    const size_t initial_a=index_at_distance(cumulative,3.0f);
    const size_t initial_b=index_at_distance(cumulative,15.0f);
    const float initial_heading=path_heading(path[initial_a],path[initial_b]);
    float strongest_turn=0.0f,corner_distance=0.0f;
    for(float d=15;d+20<=result.path_length_px;d+=5) {
        const size_t a=index_at_distance(cumulative,d),b=index_at_distance(cumulative,d+20);
        const float change=normalize_angle(path_heading(path[a],path[b])-initial_heading);
        if(std::abs(change)>std::abs(strongest_turn)) strongest_turn=change;
        if(corner_distance==0 && std::abs(change)>=CORNER_THRESHOLD_DEG*0.60f)
            corner_distance=cumulative[a];
    }
    result.turn_angle_deg=strongest_turn;
    result.corner_detected=std::abs(strongest_turn)>=CORNER_THRESHOLD_DEG;
    result.corner_distance_px=result.corner_detected ? corner_distance:0.0f;

    const float turn_severity = std::clamp(
        (std::fabs(strongest_turn) - DYNAMIC_LOOKAHEAD_TURN_START_DEG) /
        (DYNAMIC_LOOKAHEAD_FULL_TURN_DEG - DYNAMIC_LOOKAHEAD_TURN_START_DEG),
        0.0f, 1.0f);
    const float proximity = corner_distance > 0.0f
        ? std::clamp(1.0f - corner_distance /
            std::max(1.0f, result.lookahead_setting_px * 1.5f), 0.0f, 1.0f)
        : 0.0f;
    result.curve_severity = turn_severity * (0.35f + 0.65f * proximity);
    const float dynamic_ratio = 1.0f - result.curve_severity *
        (1.0f - DYNAMIC_LOOKAHEAD_MIN_RATIO);
    result.lookahead_used_px = std::clamp(
        result.lookahead_setting_px * dynamic_ratio,
        10.0f, result.lookahead_setting_px);

    // Objetivo y angulo en la imagen. El lateral se toma en el objetivo; el
    // angulo se obtiene de la tangente local alrededor de ese objetivo.
    const cv::Point2f start = path.front();
    const size_t goal_index=index_at_distance(cumulative,result.lookahead_used_px);
    cv::Point2f target=path[goal_index];
    if(goal_index>0) {
        const float segment=cumulative[goal_index]-cumulative[goal_index-1];
        if(segment>0) {
            const float t=std::clamp((result.lookahead_used_px-cumulative[goal_index-1])/segment,0.0f,1.0f);
            target=path[goal_index-1]+t*(path[goal_index]-path[goal_index-1]);
        }
    }
    result.lookahead_x=target.x; result.lookahead_y=target.y;
    const float image_center_x=(width-1)*0.5f;
    result.lateral_error_px=target.x-image_center_x;
    result.lateral_error_norm=std::clamp(result.lateral_error_px/(width*0.5f),-1.5f,1.5f);
    const float tangent_start_distance = std::max(
        0.0f, result.lookahead_used_px - LOCAL_HEADING_HALF_WINDOW_PX);
    const float tangent_end_distance = std::min(
        result.path_length_px,
        result.lookahead_used_px + LOCAL_HEADING_HALF_WINDOW_PX);
    const size_t tangent_start_index = index_at_distance(cumulative, tangent_start_distance);
    const size_t tangent_end_index = index_at_distance(cumulative, tangent_end_distance);
    result.angle_ref = tangent_end_index > tangent_start_index
        ? path_heading(path[tangent_start_index], path[tangent_end_index])
        : path_heading(start, target);
    result.angle_deg=REFERENCE_ANGLE+result.angle_ref;
    result.contour_area = static_cast<float>(best_area);
    result.line_thickness_px = best_thickness;
    result.contour_score = std::max(0.0f, best_score);

    // Mantener x=a*y+c para compatibilidad con la página. La trayectoria
    // utilizada por el algoritmo es la polilínea path_points.
    float delta_y = target.y - start.y;
    if (std::abs(delta_y) >= 1.0f) {
        result.line_a = (target.x - start.x) / delta_y;
        result.line_c = start.x - result.line_a * start.y;
    } else {
        result.line_a = (target.x >= start.x) ? -1000.0f : 1000.0f;
        result.line_c = start.x - result.line_a * start.y;
    }

    result.pt1x = static_cast<int>(std::lround(start.x));
    result.pt1y = static_cast<int>(std::lround(start.y));
    result.pt2x = static_cast<int>(std::lround(target.x));
    result.pt2y = static_cast<int>(std::lround(target.y));

    // Conservar una muestra ligera del camino para dibujarlo en los overlays.
    for (size_t i = 0; i < path.size(); i += 5) {
        result.path_points.push_back({
            static_cast<int>(std::lround(path[i].x)),
            static_cast<int>(std::lround(path[i].y))});
    }
    const PathPoint last_point{
        static_cast<int>(std::lround(path.back().x)),
        static_cast<int>(std::lround(path.back().y))};
    if (result.path_points.empty() ||
        result.path_points.back().x != last_point.x ||
        result.path_points.back().y != last_point.y) {
        result.path_points.push_back(last_point);
    }

    // ── Camino en el suelo (cm, X derecha, Y adelante, origen en el eje) y DOS VECTORES
    // Cada punto del camino rectificado se lleva a la imagen original con la
    // homografia inversa y de ahi al suelo con el modelo pinhole (GroundGeometry).
    {
        static const GroundGeometry ground;
        std::vector<cv::Point2f> rect_pts, orig_pts;
        std::vector<size_t> rect_index;
        for (size_t i = 0; i < path.size(); i += 2) { rect_pts.push_back(path[i]); rect_index.push_back(i); }
        if (rect_index.back() != path.size() - 1) { rect_pts.push_back(path.back()); rect_index.push_back(path.size() - 1); }
        if (ENABLE_PERSPECTIVE) {
            const float sx = static_cast<float>(width) / PROC_WIDTH;
            const float sy = static_cast<float>(height) / PROC_HEIGHT;
            const std::vector<cv::Point2f> source = {
                {PERSPECTIVE_TOP_LEFT_X * sx, PERSPECTIVE_TOP_Y * sy},
                {PERSPECTIVE_TOP_RIGHT_X * sx, PERSPECTIVE_TOP_Y * sy},
                {PERSPECTIVE_BOTTOM_RIGHT_X * sx, (PROC_HEIGHT - 1) * sy},
                {PERSPECTIVE_BOTTOM_LEFT_X * sx, (PROC_HEIGHT - 1) * sy}};
            const std::vector<cv::Point2f> destination = {
                {0.0f, 0.0f}, {static_cast<float>(width - 1), 0.0f},
                {static_cast<float>(width - 1), static_cast<float>(height - 1)},
                {0.0f, static_cast<float>(height - 1)}};
            cv::perspectiveTransform(rect_pts, orig_pts,
                                     cv::getPerspectiveTransform(destination, source));
        } else {
            orig_pts = rect_pts;
        }
        result.ground_path.clear();
        for (const auto& q : orig_pts) result.ground_path.push_back(ground.project(q.x, q.y, width, height));
        result.path_length_cm = 0.0f;
        for (size_t i = 1; i < result.ground_path.size(); ++i)
            result.path_length_cm += static_cast<float>(
                ground_distance(result.ground_path[i], result.ground_path[i - 1]));

        // v1 = inicio de la linea vista, v2 = final, v3 = v2 - v1
        const TwoVector tv = compute_two_vector(result.ground_path);
        result.vec_valid = tv.valid;
        result.vec_near_x_cm = static_cast<float>(tv.near_x);
        result.vec_near_y_cm = static_cast<float>(tv.near_y);
        result.vec_far_x_cm = static_cast<float>(tv.far_x);
        result.vec_far_y_cm = static_cast<float>(tv.far_y);
        result.vec_angle_deg = static_cast<float>(tv.phi_deg);
        result.vec_axle_error_cm = static_cast<float>(tv.e_axle_cm);
        const cv::Point2f pn = path[rect_index[std::min(tv.near_index, rect_index.size() - 1)]];
        const cv::Point2f pf = path[rect_index[std::min(tv.far_index, rect_index.size() - 1)]];
        result.vec_near_px_x = static_cast<int>(std::lround(pn.x));
        result.vec_near_px_y = static_cast<int>(std::lround(pn.y));
        result.vec_far_px_x = static_cast<int>(std::lround(pf.x));
        result.vec_far_px_y = static_cast<int>(std::lround(pf.y));
    }

    if (!line_values_finite(result)) return LineResult{};
    result.detected = true;
    previous_contour_center_ = best_center;
    previous_contour_valid_ = true;
    contour_miss_frames_ = 0;
    return result;
}

// ─── Overlay visual ───────────────────────────────────────────────────────────

void VisionModule::draw_overlay(cv::Mat& orig, cv::Mat& proc, const LineResult& line) {
    const int width = orig.cols;
    const int height = orig.rows;
    const int center_x = width / 2;
    const int reference_y = static_cast<int>(std::lround(
        (height - 1) * LOOKAHEAD_Y_RATIO));

    // Referencia real calculada con las dimensiones de la imagen, no con
    // constantes de otro tamaño.
    for (int y = 0; y < height; y += 20) {
        int y2 = std::min(y + 10, height - 1);
        cv::line(orig, {center_x, y}, {center_x, y2}, cv::Scalar(0, 200, 0), 1);
        cv::line(proc, {center_x, y}, {center_x, y2}, cv::Scalar(0, 200, 0), 1);
    }
    cv::line(orig, {0, reference_y}, {width - 1, reference_y},
             cv::Scalar(255, 180, 0), 1, cv::LINE_AA);
    cv::line(proc, {0, reference_y}, {width - 1, reference_y},
             cv::Scalar(255, 180, 0), 1, cv::LINE_AA);

    // La imagen mostrada ya es la ROI rectificada. Esta línea indica dónde se
    // separan las dos mediciones Hough (lejana arriba, cercana abajo).
    const int split_y=static_cast<int>(std::lround(height*HOUGH_SPLIT_RATIO));
    cv::line(orig,{0,split_y},{width-1,split_y},cv::Scalar(255,200,0),1);
    cv::line(proc,{0,split_y},{width-1,split_y},cv::Scalar(255,200,0),1);
    if (line.detected) {
        // El centro de la pista se dibuja como camino. En una L sigue los dos
        // brazos y deja de aparecer la diagonal del ajuste global.
        for (size_t i = 1; i < line.path_points.size(); ++i) {
            cv::Point previous(line.path_points[i - 1].x,
                               line.path_points[i - 1].y);
            cv::Point current(line.path_points[i].x,
                              line.path_points[i].y);
            cv::line(orig, previous, current,
                     cv::Scalar(0, 0, 255), 3, cv::LINE_AA);
            cv::line(proc, previous, current,
                     cv::Scalar(0, 255, 255), 3, cv::LINE_AA);
        }
        if(line.hough_two_part) {
            cv::circle(orig,{line.hough_join_x,line.hough_join_y},6,
                       cv::Scalar(255,0,0),-1,cv::LINE_AA);
            cv::circle(proc,{line.hough_join_x,line.hough_join_y},6,
                       cv::Scalar(255,0,0),-1,cv::LINE_AA);
            cv::putText(proc,"HOUGH 2 TRAMOS",{15,height-12},
                        cv::FONT_HERSHEY_SIMPLEX,0.42,
                        cv::Scalar(255,200,0),1,cv::LINE_AA);
        }

        // Se dibujan v2 (azul, centro inferior -> punto lejano) y v3 = v2 - v1
        // (amarillo, punto cercano -> lejano). v1 se sigue calculando, no se dibuja.
        if (line.vec_valid) {
            const cv::Point base(center_x, height - 1);
            const cv::Point pn(line.vec_near_px_x, line.vec_near_px_y);
            const cv::Point pf(line.vec_far_px_x, line.vec_far_px_y);
            for (cv::Mat* img : {&orig, &proc}) {
                // v1 (cerca) ya no se dibuja: solo v2 (lejos, azul) y v3 (medio, amarillo)
                cv::arrowedLine(*img, base, pf, cv::Scalar(255, 120, 0), 2, cv::LINE_AA, 0, 0.06);
                cv::arrowedLine(*img, pn, pf, cv::Scalar(0, 230, 255), 3, cv::LINE_AA, 0, 0.12);
            }
            char vb[96];
            snprintf(vb, sizeof(vb), "v3: %+.1f deg  e_eje %+.2f cm", line.vec_angle_deg,
                     line.vec_axle_error_cm);
            cv::putText(proc, vb, {15, height - 30}, cv::FONT_HERSHEY_SIMPLEX, 0.42,
                        cv::Scalar(0, 230, 255), 1, cv::LINE_AA);
        }

        int measured_x = std::clamp(
            static_cast<int>(std::lround(line.lookahead_x)), 0, width - 1);
        int measured_y = std::clamp(
            static_cast<int>(std::lround(line.lookahead_y)), 0, height - 1);
        cv::Point measured(measured_x, measured_y);
        cv::circle(orig, measured, 6, cv::Scalar(255, 0, 255), -1, cv::LINE_AA);
        cv::circle(proc, measured, 6, cv::Scalar(255, 0, 255), -1, cv::LINE_AA);
        cv::arrowedLine(orig, {center_x, height - 1}, measured,
                        cv::Scalar(0, 255, 255), 2, cv::LINE_AA, 0, 0.15);

        // Ecuación estable y errores útiles para el controlador.
        char buf[128];
        snprintf(buf, sizeof(buf), "Objetivo: %.1f / %.1f px  mirada %.0f/%.0f",
                 line.lookahead_x, line.lookahead_y,
                 line.lookahead_used_px, line.lookahead_setting_px);
        cv::putText(orig, buf, {15, 30},
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(50, 255, 50), 2);

        snprintf(buf, sizeof(buf), "Lat %+.1f px  Ang imagen %+.1f deg",
                 line.lateral_error_px, line.angle_ref);
        cv::putText(orig, buf, {15, 58},
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 220, 255), 2);

        if (line.corner_detected) {
            const char* direction = line.turn_angle_deg >= 0.0f
                ? "GIRO DERECHA" : "GIRO IZQUIERDA";
            snprintf(buf, sizeof(buf), "%s %+.0f deg %.1f px",
                     direction, line.turn_angle_deg, line.corner_distance_px);
            cv::putText(orig, buf, {15, 86},
                        cv::FONT_HERSHEY_SIMPLEX, 0.45,
                        cv::Scalar(0, 165, 255), 2);
            cv::putText(proc, direction, {15, 30},
                        cv::FONT_HERSHEY_SIMPLEX, 0.45,
                        cv::Scalar(0, 165, 255), 2);
        }
    } else {
        cv::putText(orig, "SIN LINEA", {15, 40},
                    cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 0, 255), 2);
        cv::putText(proc, "SIN LINEA", {15, 40},
                    cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 0, 255), 2);
    }
}

// ─── Codificación JPEG → Base64 ───────────────────────────────────────────────

std::string VisionModule::mat_to_b64(const cv::Mat& frame, int quality) {
    thread_local std::vector<int> params={cv::IMWRITE_JPEG_QUALITY,quality};
    thread_local std::vector<uchar> buf;
    params[1]=quality;
    buf.clear();
    cv::imencode(".jpg", frame, buf, params);
    return base64_encode(buf.data(), buf.size());
}

std::string VisionModule::encode_study(uint64_t sequence, uint64_t frame_index,
                                       uint64_t epoch, const LineResult& line,
                                       const cv::Mat& line_overlay) {
    const auto& f=image_stages_; const auto& s=f.settings;
    const auto png=[](const cv::Mat& img) {
        thread_local std::vector<uchar> bytes;
        bytes.clear();
        cv::imencode(".png",img,bytes,{cv::IMWRITE_PNG_COMPRESSION,1});
        return base64_encode(bytes.data(),bytes.size());
    };
    std::ostringstream out; out.imbue(std::locale::classic()); out<<std::fixed; out.precision(3);
    out<<"{\"sequence\":"<<sequence<<",\"frame_index\":"<<frame_index<<",\"epoch\":"<<epoch
       <<",\"width\":"<<f.original.cols<<",\"height\":"<<f.original.rows
       <<",\"roi_y\":"<<f.roi.y<<",\"roi_height\":"<<f.roi.height
       <<",\"pixels\":"<<f.pixels<<",\"mean\":"<<f.mean
       <<",\"threshold_used\":"<<f.applied_threshold<<",\"otsu\":"<<f.otsu_threshold
       <<",\"foreground_percent\":"<<f.foreground_percent
       <<",\"line_detected\":"<<(line.detected ? "true":"false")
       <<",\"path_point_count\":"<<line.path_points.size()
       <<",\"contour_area\":"<<line.contour_area
       <<",\"line_thickness\":"<<line.line_thickness_px
       <<",\"settings\":{\"roi_top\":"<<s.roi_top<<",\"roi_bottom\":"<<s.roi_bottom
       <<",\"threshold\":"<<s.threshold<<",\"threshold_mode\":"<<s.threshold_mode
       <<",\"gamma_x100\":"<<s.gamma_x100
       <<",\"equalization\":"<<s.equalization<<",\"contrast\":"<<s.contrast
       <<",\"blur\":"<<s.blur<<",\"closing\":"<<s.closing<<",\"opening\":"<<s.opening<<"}";
    const auto hist=[&](const char* name,const std::array<int,256>& values) {
        out<<",\""<<name<<"\":[";
        for(size_t i=0;i<values.size();++i) {if(i)out<<",";out<<values[i];}
        out<<"]";
    };
    hist("histogram",f.histogram); hist("adjusted_histogram",f.adjusted_histogram);
    out<<",\"original\":\""<<png(f.original)<<"\",\"gray\":\""<<png(f.gray)
       <<"\",\"adjusted\":\""<<png(f.adjusted)<<"\",\"thresholded\":\""<<png(f.thresholded)
       <<"\",\"cleaned\":\""<<png(f.cleaned)
       <<"\",\"line_overlay\":\""<<png(line_overlay)<<"\"}";
    return out.str();
}
