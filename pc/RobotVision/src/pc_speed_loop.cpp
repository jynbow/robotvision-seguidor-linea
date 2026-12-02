// =============================================================================
// pc_speed_loop.cpp  —  Lazo de velocidad elegible: RST del hub o PI en el PC
// =============================================================================
// Ver pc_speed_loop.h para el porqué de cada decisión.

#include "pc_speed_loop.h"
#include "udp_controller.h"
#include "controladores/pi_velocidad.h"
#include "controladores/rst_hub.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>

#ifdef _WIN32
  #include <winsock2.h>
  #include <ws2tcpip.h>
  using http_socket_t = SOCKET;
  #define HTTP_INVALID INVALID_SOCKET
  #define HTTP_CLOSE(s) closesocket(s)
#else
  #include <arpa/inet.h>
  #include <fcntl.h>
  #include <sys/select.h>
  #include <sys/socket.h>
  #include <unistd.h>
  using http_socket_t = int;
  #define HTTP_INVALID (-1)
  #define HTTP_CLOSE(s) ::close(s)
#endif

namespace {

uint64_t now_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

// El modelo de las ruedas y la ley del PI estan en controladores/pi_velocidad.h
constexpr int   HTTP_TIMEOUT_MS = 250;          // por petición
constexpr int   PI_MAX_HTTP_FAILURES = 5;       // seguidas -> se detiene el seguidor
constexpr uint64_t PI_REFERENCE_STALE_MS = 500; // sin referencias nuevas -> PWM 0

// ─── Cliente HTTP mínimo ─────────────────────────────────────────────────────
// La ESP32 (WebServer de Arduino) atiende una petición por conexión y la
// cierra, así que cada llamada abre un socket TCP nuevo. Devuelve el código
// HTTP (200, 409, ...) o -1 si no hubo respuesta a tiempo.
int http_request(const char* method, const std::string& path,
                 const std::string& form_body, std::string* reply_text = nullptr) {
    http_socket_t s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s == HTTP_INVALID) return -1;

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(80);
    inet_pton(AF_INET, MOTOR_ESP_IP, &addr.sin_addr);

    // connect() con tiempo límite: socket no bloqueante + select()
#ifdef _WIN32
    u_long nonblocking = 1;
    ioctlsocket(s, FIONBIO, &nonblocking);
#else
    const int flags = fcntl(s, F_GETFL, 0);
    fcntl(s, F_SETFL, flags | O_NONBLOCK);
#endif
    connect(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    fd_set write_set;
    FD_ZERO(&write_set);
    FD_SET(s, &write_set);
    timeval tv{};
    tv.tv_sec = HTTP_TIMEOUT_MS / 1000;
    tv.tv_usec = (HTTP_TIMEOUT_MS % 1000) * 1000;
    if (select(static_cast<int>(s) + 1, nullptr, &write_set, nullptr, &tv) <= 0) {
        HTTP_CLOSE(s);
        return -1;
    }
    int so_error = 0;
    socklen_t len = sizeof(so_error);
    getsockopt(s, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&so_error), &len);
    if (so_error != 0) { HTTP_CLOSE(s); return -1; }

    // De vuelta a bloqueante, con tiempo límite de envío y recepción
#ifdef _WIN32
    nonblocking = 0;
    ioctlsocket(s, FIONBIO, &nonblocking);
    const DWORD timeout = HTTP_TIMEOUT_MS;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout));
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout));
#else
    fcntl(s, F_SETFL, flags);
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
#endif

    // Mismo formato que usa la página de identificación del hub
    // (fetch con body URLSearchParams).
    std::string request = std::string(method) + " " + path + " HTTP/1.1\r\n"
        "Host: " + MOTOR_ESP_IP + "\r\n"
        "Connection: close\r\n";
    if (std::strcmp(method, "POST") == 0) {
        request += "Content-Type: application/x-www-form-urlencoded\r\n"
                   "Content-Length: " + std::to_string(form_body.size()) + "\r\n";
    }
    request += "\r\n" + form_body;
    if (send(s, request.data(), static_cast<int>(request.size()), 0) !=
        static_cast<int>(request.size())) {
        HTTP_CLOSE(s);
        return -1;
    }

    // Leer hasta tener la línea de estado y el cuerpo (respuestas cortas)
    std::string response;
    char buffer[512];
    while (response.size() < 4096) {
        const int n = recv(s, buffer, sizeof(buffer), 0);
        if (n <= 0) break;
        response.append(buffer, n);
    }
    HTTP_CLOSE(s);
    int status = -1;
    if (response.rfind("HTTP/1.", 0) == 0 && response.size() >= 12)
        status = std::atoi(response.c_str() + 9);
    if (reply_text) {
        const auto body = response.find("\r\n\r\n");
        *reply_text = body == std::string::npos ? "" : response.substr(body + 4);
    }
    return status;
}

int ident_post(const std::string& body, std::string* reply = nullptr) {
    return http_request("POST", "/api/identificacion", body, reply);
}

} // namespace

// ─── Diseño del PI de cada rueda: controladores/pi_velocidad.cpp ───────────
WheelPiDesign design_wheel_pi(float K, float tau, float Ts, float ts_settle) {
    const auto d = pi_velocidad::disenar(K, tau, Ts, ts_settle);
    return {d.plant_gain_rpm_per_pwm, d.plant_tau_s, d.kp, d.ki};
}

SpeedOutput::SpeedOutput(UdpController& udp, SharedState& state)
    : udp_(udp), state_(state),
      left_(design_wheel_pi(pi_velocidad::LEFT_K, pi_velocidad::LEFT_TAU)),
      right_(design_wheel_pi(pi_velocidad::RIGHT_K, pi_velocidad::RIGHT_TAU)) {}

SpeedOutput::~SpeedOutput() { shutdown(); }

void SpeedOutput::set_status(const std::string& text) {
    std::lock_guard<std::mutex> lk(state_.mtx);
    state_.speed_loop_status = text;
}

void SpeedOutput::start() {
    if (state_.offline || running_) return;
    running_ = true;
    thread_ = std::thread([this] { pi_thread(); });
    VelocityPiSettings g;
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        g = state_.velocity_pi;
    }
    std::cout << "[Velocidad] PI en PC listo. Izq: Kp=" << g.kp_left << " Ki=" << g.ki_left
              << " | Der: Kp=" << g.kp_right << " Ki=" << g.ki_right << "\n";
}

void SpeedOutput::shutdown() {
    if (!running_) return;
    if (hub_mode_.load() == VelocityLoop::PcPi) {
        std::string msg;
        leave_pi_mode(msg);
    }
    running_ = false;
    if (thread_.joinable()) thread_.join();
}

void SpeedOutput::set_references(float left_rpm, float right_rpm) {
    if (hub_mode_.load() == VelocityLoop::PcPi) {
        std::lock_guard<std::mutex> lk(ref_mtx_);
        ref_left_ = left_rpm;
        ref_right_ = right_rpm;
        ref_ms_ = now_ms();
        std::lock_guard<std::mutex> lk2(state_.mtx);
        state_.speed_ref_m1_rpm = left_rpm;
        state_.speed_ref_m2_rpm = right_rpm;
        return;
    }
    // >>> SALIDA FISICA (modo RST): UDP "SPD" al hub; el RST de la ESP32 genera
    // el PWM (controladores/rst_hub.h)
    rst_hub::enviar_referencias(udp_, left_rpm, right_rpm, state_);
}

void SpeedOutput::stop_motors() {
    {
        std::lock_guard<std::mutex> lk(ref_mtx_);
        ref_left_ = ref_right_ = 0.0f;
        ref_ms_ = now_ms();
    }
    if (hub_mode_.load() == VelocityLoop::PcPi) {
        // Cero inmediato sin esperar al hilo; el hub sigue en modo PI.
        ident_post("action=pair_start&pwm1=0&pwm2=0&direction=1");
    }
}

bool SpeedOutput::enter_pi_mode(std::string& message) {
    if (state_.offline) { message = "Modo video: no hay hub"; return false; }
    // 1) entrar al modo identificación (apaga el RST y los motores)
    std::string reply;
    int code = ident_post("action=enter", &reply);
    if (code != 200) {
        message = "El hub no respondió al cambio a PI (enter: " + std::to_string(code) + ")";
        return false;
    }
    // 2) habilitar el driver (STBY = HIGH) con los dos PWM en cero
    code = ident_post("action=enable", &reply);
    if (code != 200) {
        message = "El hub rechazó habilitar el driver: " + reply;
        ident_post("action=exit");
        http_request("GET", "/toggleDriver", "");
        return false;
    }
    {
        std::lock_guard<std::mutex> lk(ref_mtx_);
        ref_left_ = ref_right_ = 0.0f;
        ref_ms_ = now_ms();
    }
    hub_mode_.store(VelocityLoop::PcPi);
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        state_.hub_in_pi = true;
    }
    message = "Hub en modo PWM directo: PI de velocidad en el PC";
    set_status("PI EN PC ACTIVO");
    return true;
}

bool SpeedOutput::leave_pi_mode(std::string& message) {
    // El hilo deja de mandar PWM antes de salir del modo.
    hub_mode_.store(VelocityLoop::HubRst);
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        state_.hub_in_pi = false;
    }
    ident_post("action=stop");
    const int exit_code = ident_post("action=exit");   // deja STBY en LOW
    // Después de "exit" el driver queda deshabilitado con certeza, así que un
    // solo toggle lo vuelve a habilitar para el RST (no hay ambigüedad).
    const int toggle_code = http_request("GET", "/toggleDriver", "");
    if (exit_code != 200 || toggle_code != 200) {
        message = "Revisa el hub: exit=" + std::to_string(exit_code) +
                  " toggleDriver=" + std::to_string(toggle_code);
        set_status("REVISAR HUB");
        return false;
    }
    message = "Hub de vuelta al RST";
    set_status("RST EN ESP32");
    return true;
}

bool SpeedOutput::prepare_for_vision(std::string& message) {
    const VelocityLoop wanted = selected_.load();
    if (wanted == hub_mode_.load()) { message.clear(); return true; }
    return wanted == VelocityLoop::PcPi ? enter_pi_mode(message)
                                        : leave_pi_mode(message);
}

bool SpeedOutput::prepare_for_manual(std::string& message) {
    if (hub_mode_.load() == VelocityLoop::HubRst) { message.clear(); return true; }
    return leave_pi_mode(message);
}

// ─── Hilo del PI ─────────────────────────────────────────────────────────────
// Se ejecuta una vez por cada muestra NUEVA de telemetría (el hub mide cada
// 20 ms). dt sale del reloj del hub (sample_ms), no del PC, así que el jitter
// de la red no altera la integral.
void SpeedOutput::pi_thread() {
    uint64_t last_sequence = 0;
    uint32_t last_sample_ms = 0;
    float integral_left = 0.0f, integral_right = 0.0f;
    int failures = 0;

    while (running_) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        if (hub_mode_.load() != VelocityLoop::PcPi) {
            integral_left = integral_right = 0.0f;
            last_sequence = 0;
            failures = 0;
            continue;
        }

        MotorTelemetry motor;
        {
            std::lock_guard<std::mutex> lk(state_.mtx);
            motor = state_.motor_telemetry;
        }
        const uint64_t t = now_ms();
        const bool fresh = motor.valid && motor.received_ms > 0 &&
            t >= motor.received_ms && t - motor.received_ms <= MOTOR_TELEMETRY_FRESH_MS;
        if (fresh && motor.sequence == last_sequence) continue;   // esperar muestra nueva

        float ref_left, ref_right;
        uint64_t ref_ms;
        {
            std::lock_guard<std::mutex> lk(ref_mtx_);
            ref_left = ref_left_; ref_right = ref_right_; ref_ms = ref_ms_;
        }
        // Seguridad: sin telemetría o sin referencias recientes -> PWM 0
        if (!fresh || t - ref_ms > PI_REFERENCE_STALE_MS) {
            ref_left = ref_right = 0.0f;
        }

        float dt = 0.020f;
        if (fresh && last_sequence != 0 && motor.sample_ms > last_sample_ms)
            dt = std::clamp((motor.sample_ms - last_sample_ms) / 1000.0f, 0.005f, 0.200f);
        if (fresh) { last_sequence = motor.sequence; last_sample_ms = motor.sample_ms; }

        // Un paso del PI de cada rueda (controladores/pi_velocidad.h).
        // Constantes vigentes (se pueden cambiar en vivo desde la pagina)
        VelocityPiSettings gains;
        {
            std::lock_guard<std::mutex> lk(state_.mtx);
            gains = state_.velocity_pi;
        }
        const float min_ref = gains.min_reference_rpm;
        const float measured_left = fresh ? motor.left_measured_rpm : 0.0f;
        const float measured_right = fresh ? motor.right_measured_rpm : 0.0f;
        const int pwm_left = static_cast<int>(std::lround(pi_velocidad::paso(
            gains.kp_left, gains.ki_left, ref_left, measured_left, dt, min_ref,
            integral_left)));
        const int pwm_right = static_cast<int>(std::lround(pi_velocidad::paso(
            gains.kp_right, gains.ki_right, ref_right, measured_right, dt, min_ref,
            integral_right)));

        // >>> SALIDA FISICA (modo PI en PC): PWM 0..255 por HTTP pair_start
        // pwm1 = firmware M1 = rueda izquierda; pwm2 = M2 = derecha
        char body[96];
        std::snprintf(body, sizeof(body),
                      "action=pair_start&pwm1=%d&pwm2=%d&direction=1",
                      pwm_left, pwm_right);
        std::string reply;
        const int code = ident_post(body, &reply);
        if (code == 200) {
            failures = 0;
        } else if (++failures >= PI_MAX_HTTP_FAILURES) {
            // El hub no acepta el PWM (sin red, driver apagado, falla): detener
            // el seguidor. El hub ya apaga los motores solo tras 1 s sin órdenes.
            std::cerr << "[Velocidad] PI: el hub rechazó " << failures
                      << " PWM seguidos (" << code << " " << reply << ")\n";
            {
                std::lock_guard<std::mutex> lk(state_.mtx);
                state_.vision_test_enabled = false;
                state_.speed_ref_m1_rpm = state_.speed_ref_m2_rpm = 0.0f;
                state_.speed_loop_status = "PI DETENIDO: EL HUB NO RESPONDE (" +
                    std::to_string(code) + ")";
            }
            std::lock_guard<std::mutex> lk(ref_mtx_);
            ref_left_ = ref_right_ = 0.0f;
            failures = 0;
        }
        if (!fresh) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}
