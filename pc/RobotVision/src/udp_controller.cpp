// =============================================================================
// udp_controller.cpp  —  Socket UDP para enviar comandos al ESP32 Motor
// =============================================================================

#include "udp_controller.h"
#include <iostream>
#include <cstring>
#include <map>
#include <algorithm>
#include <cstdio>
#include <chrono>

namespace {
uint64_t monotonic_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
}

// Multiplataforma: Windows vs Linux/macOS
#ifdef _WIN32
  #include <winsock2.h>
  #include <ws2tcpip.h>
  #ifdef _MSC_VER                       // solo MSVC entiende este pragma;
  #pragma comment(lib, "ws2_32.lib")    // con MinGW lo enlaza CMake (ws2_32)
  #endif
  using socket_t = SOCKET;
  #define INVALID_SOCK INVALID_SOCKET
  #define CLOSE_SOCK(s) closesocket(s)
#else
  #include <sys/socket.h>
  #include <arpa/inet.h>
  #include <unistd.h>
  using socket_t = int;
  #define INVALID_SOCK (-1)
  #define CLOSE_SOCK(s) ::close(s)
#endif

// Tabla de comandos: clave legible → payload UDP
static const std::map<std::string, std::string> CMD_TABLE = {
    {"forward",  CMD_FORWARD},
    {"backward", CMD_BACKWARD},
    {"left",     CMD_LEFT},
    {"right",    CMD_RIGHT},
    {"stop",     CMD_STOP},
};

// ─── Constructor ──────────────────────────────────────────────────────────────

UdpController::UdpController(bool preview_only) : preview_only_(preview_only) {}

UdpController::~UdpController() { close(); }

// ─── Inicialización ───────────────────────────────────────────────────────────

bool UdpController::init() {
    if (preview_only_) return true; // No socket, ni siquiera para STOP.
#ifdef _WIN32
    // En Windows es obligatorio inicializar Winsock antes de usar sockets
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        std::cerr << "[UDP] WSAStartup falló\n";
        return false;
    }
#endif

    // Crear socket UDP (SOCK_DGRAM = sin conexión, ideal para comandos rápidos)
    sock_fd_ = (int)socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);

    if (sock_fd_ == (int)INVALID_SOCK) {
        std::cerr << "[UDP] ERROR creando socket\n";
        return false;
    }

    initialized_ = true;
    std::cout << "[UDP] Socket inicializado. Target: "
              << MOTOR_ESP_IP << ":" << MOTOR_UDP_PORT << "\n";
    return true;
}

// ─── Envío de datagramas ─────────────────────────────────────────────────────

bool UdpController::send_payload(const std::string& payload,
                                 const std::string& state_label,
                                 SharedState& state,
                                 bool verbose) {
    if (preview_only_ || state.offline) {
        std::lock_guard<std::mutex> lk(state.mtx);
        state.motor_connected = false;
        state.last_command = "PREVISTA (NO ENVIADA)";
        return true;
    }
    if (!initialized_) {
        std::cerr << "[UDP] Socket no inicializado\n";
        return false;
    }

    std::lock_guard<std::mutex> socket_lock(socket_mutex_);

    // Configurar dirección destino (ESP32 Motor)
    struct sockaddr_in dest{};
    dest.sin_family      = AF_INET;
    dest.sin_port        = htons(MOTOR_UDP_PORT);
    dest.sin_addr.s_addr = inet_addr(MOTOR_ESP_IP);

    // Enviar el datagrama UDP
    int sent = sendto(
        sock_fd_,
        payload.c_str(),
        (int)payload.size(),
        0,
        (struct sockaddr*)&dest,
        sizeof(dest)
    );

    if (sent < 0) {
        std::cerr << "[UDP] ERROR enviando '" << state_label << "'\n";
        std::lock_guard<std::mutex> lk(state.mtx);
        state.motor_connected = false;
        ++state.network.command_tx_failures;
        state.network.command_last_tx_ms = monotonic_ms();
        state.network.command_last_ok = false;
        return false;
    }

    if (verbose) {
        std::cout << "[UDP] → " << state_label << " | " << payload
                  << " → " << MOTOR_ESP_IP << ":" << MOTOR_UDP_PORT << "\n";
    }

    {
        std::lock_guard<std::mutex> lk(state.mtx);
        // sendto() solo confirma que Windows aceptó el datagrama; UDP no
        // confirma que la ESP32 lo recibió. El estado MOTOR ONLINE lo decide
        // exclusivamente la telemetría de retorno.
        state.last_command    = state_label;
        ++state.network.command_tx_packets;
        state.network.command_last_tx_ms = monotonic_ms();
        state.network.command_last_ok = true;
    }
    return true;
}

bool UdpController::send_command(const std::string& key, SharedState& state) {
    auto it = CMD_TABLE.find(key);
    if (it == CMD_TABLE.end()) {
        std::cerr << "[UDP] Comando desconocido: " << key << "\n";
        return false;
    }
    float manual_speed = MANUAL_STRAIGHT_RPM;
    {
        std::lock_guard<std::mutex> lk(state.mtx);
        manual_speed = std::clamp(state.manual_speed_rpm,
                                  MANUAL_SPEED_MIN_RPM,
                                  MANUAL_SPEED_MAX_RPM);
    }
    float rpm_m1 = 0.0f;
    float rpm_m2 = 0.0f;
    if (key == "forward") {
        rpm_m1 = manual_speed;
        rpm_m2 = manual_speed;
    } else if (key == "backward") {
        rpm_m1 = -manual_speed;
        rpm_m2 = -manual_speed;
    } else if (key == "left") {
        rpm_m1 = manual_speed * MANUAL_TURN_INNER_RATIO;
        rpm_m2 = manual_speed;
    } else if (key == "right") {
        rpm_m1 = manual_speed;
        rpm_m2 = manual_speed * MANUAL_TURN_INNER_RATIO;
    }

    std::string payload = it->second;
    if (key != "stop") {
        char dynamic_payload[64];
        std::snprintf(dynamic_payload, sizeof(dynamic_payload),
                      "SPD:%.1f:%.1f", rpm_m1, rpm_m2);
        payload = dynamic_payload;
    }
    const bool sent = send_payload(payload, key, state, true);
    if (sent) {
        std::lock_guard<std::mutex> lk(state.mtx);
        state.speed_ref_m1_rpm = rpm_m1;
        state.speed_ref_m2_rpm = rpm_m2;
        state.vision_delta_rpm = 0.5f * (rpm_m1 - rpm_m2);
        state.last_command = key;
    }
    return sent;
}

bool UdpController::send_speed_references(float rpm_m1, float rpm_m2,
                                          SharedState& state) {
    rpm_m1 = std::clamp(rpm_m1, -VISION_TEST_MAX_RPM, VISION_TEST_MAX_RPM);
    rpm_m2 = std::clamp(rpm_m2, -VISION_TEST_MAX_RPM, VISION_TEST_MAX_RPM);

    char payload[64];
    std::snprintf(payload, sizeof(payload), "SPD:%.1f:%.1f", rpm_m1, rpm_m2);
    const bool sent = send_payload(payload, "vision-speed", state, false);
    if (sent) {
        std::lock_guard<std::mutex> lk(state.mtx);
        state.speed_ref_m1_rpm = rpm_m1;
        state.speed_ref_m2_rpm = rpm_m2;
    }
    return sent;
}

// ─── Cierre ───────────────────────────────────────────────────────────────────

void UdpController::close() {
    if (preview_only_) return;
    if (initialized_ && sock_fd_ != (int)INVALID_SOCK) {
        CLOSE_SOCK(sock_fd_);
        sock_fd_      = (int)INVALID_SOCK;
        initialized_  = false;
    }
#ifdef _WIN32
    WSACleanup();
#endif
    std::cout << "[UDP] Socket cerrado.\n";
}
