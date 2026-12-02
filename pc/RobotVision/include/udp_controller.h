#pragma once
// =============================================================================
// udp_controller.h  —  Envío de comandos UDP al ESP32 Motor
// =============================================================================

#include "config.h"
#include <string>
#include <mutex>

class UdpController {
public:
    explicit UdpController(bool preview_only = false);
    ~UdpController();

    // Inicializa el socket UDP
    bool init();

    // Envía un comando al ESP32 Motor
    // key: "forward", "backward", "left", "right", "stop"
    bool send_command(const std::string& key, SharedState& state);

    // Envía referencias de velocidad al RST de cada rueda en la ESP32.
    // Formato: SPD:<RPM_M1_IZQUIERDA>:<RPM_M2_DERECHA>
    bool send_speed_references(float rpm_m1, float rpm_m2, SharedState& state);

    // Cierra el socket
    void close();

private:
    bool send_payload(const std::string& payload,
                      const std::string& state_label,
                      SharedState& state,
                      bool verbose);

    const bool preview_only_;
    int sock_fd_ = -1;
    bool initialized_ = false;
    std::mutex socket_mutex_;
};
