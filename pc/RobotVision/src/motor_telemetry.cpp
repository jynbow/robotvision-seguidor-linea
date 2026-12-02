#include "motor_telemetry.h"
#include "asio.hpp"

#include <array>
#include <chrono>
#include <cstring>
#include <iostream>
#include <thread>

namespace {

constexpr uint32_t UDP_TELEMETRY_MAGIC = 0x33544D52UL;

#pragma pack(push, 1)
struct MotorTelemetryPacketV3 {
    uint32_t magic;
    uint16_t version;
    uint16_t packet_size;
    uint32_t sequence;
    uint32_t sample_ms;
    uint32_t uptime_ms;
    uint32_t boot_id;
    uint32_t reset_epoch;
    int32_t encoder1;
    int32_t encoder2;
    int32_t cpr;
    uint8_t flags;
    uint8_t reserved[3];
    float setpoint1;
    float setpoint2;
    float rpm1;
    float rpm2;
    float pwm1;
    float pwm2;
};
#pragma pack(pop)

static_assert(sizeof(MotorTelemetryPacketV3) == 68,
              "El paquete UDP debe coincidir con el firmware ESP32");

uint64_t monotonic_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool packet_is_valid(const MotorTelemetryPacketV3& p) {
    const uint32_t age = p.uptime_ms - p.sample_ms;
    return p.magic == UDP_TELEMETRY_MAGIC && p.version == 3 &&
        p.packet_size == sizeof(MotorTelemetryPacketV3) && age <= 200 &&
        p.cpr >= 10 && p.cpr <= 100000 &&
        std::isfinite(p.rpm1) && std::isfinite(p.rpm2) &&
        std::isfinite(p.pwm1) && std::isfinite(p.pwm2) &&
        std::isfinite(p.setpoint1) && std::isfinite(p.setpoint2);
}

MotorTelemetry decode_packet(const MotorTelemetryPacketV3& p,
                             uint64_t received_ms) {
    MotorTelemetry sample;
    sample.valid = true;
    sample.driver_enabled = (p.flags & 0x01) != 0;
    sample.fault = (p.flags & 0x06) != 0;
    sample.manual_active = (p.flags & 0x08) != 0;
    sample.left_count = p.encoder1;
    sample.right_count = p.encoder2;
    sample.cpr = p.cpr;
    sample.sample_ms = p.sample_ms;
    sample.boot_id = p.boot_id;
    sample.reset_epoch = p.reset_epoch;
    sample.left_setpoint_rpm = p.setpoint1;
    sample.right_setpoint_rpm = p.setpoint2;
    sample.left_measured_rpm = p.rpm1;
    sample.right_measured_rpm = p.rpm2;
    sample.left_pwm = p.pwm1;
    sample.right_pwm = p.pwm2;
    sample.received_ms = received_ms;
    sample.sequence = p.sequence;
    return sample;
}

} // namespace

void motor_telemetry_loop(SharedState& state, std::atomic<bool>& running) {
    if (state.offline) return;

    asio::io_context io;
    asio::ip::udp::socket socket(io);
    asio::error_code ec;
    socket.open(asio::ip::udp::v4(), ec);
    if (!ec) socket.set_option(asio::socket_base::reuse_address(true), ec);
    if (!ec) socket.bind(
        {asio::ip::udp::v4(), MOTOR_TELEMETRY_UDP_PORT}, ec);
    if (!ec) socket.non_blocking(true, ec);
    if (ec) {
        std::cerr << "[Telemetria UDP] No se pudo abrir el puerto "
                  << MOTOR_TELEMETRY_UDP_PORT << ": " << ec.message() << "\n";
        return;
    }

    const asio::ip::udp::endpoint motor_endpoint(
        asio::ip::make_address(MOTOR_ESP_IP), MOTOR_UDP_PORT);
    const auto expected_address = asio::ip::make_address(MOTOR_ESP_IP);
    const std::string subscription = "TEL:SUB";
    std::array<uint8_t, 256> buffer{};
    MotorTelemetry last;
    uint64_t last_subscription_ms = 0;
    uint32_t last_packet_sequence = 0;
    uint32_t last_packet_boot_id = 0;
    bool warned = false;

    std::cout << "[Telemetria UDP] Escuchando muestras sincronizadas en puerto "
              << MOTOR_TELEMETRY_UDP_PORT << "\n";

    while (running) {
        const uint64_t now_ms = monotonic_ms();
        if (now_ms - last_subscription_ms >= 1000) {
            socket.send_to(asio::buffer(subscription), motor_endpoint, 0, ec);
            if (!ec) {
                std::lock_guard<std::mutex> lk(state.mtx);
                ++state.network.telemetry_subscription_tx;
            }
            last_subscription_ms = now_ms;
        }

        bool received_any = false;
        while (running) {
            asio::ip::udp::endpoint sender;
            ec.clear();
            const size_t bytes = socket.receive_from(
                asio::buffer(buffer), sender, 0, ec);
            if (ec == asio::error::would_block || ec == asio::error::try_again)
                break;
            if (ec) break;
            if (sender.address() != expected_address)
                continue;
            if (bytes != sizeof(MotorTelemetryPacketV3)) {
                std::lock_guard<std::mutex> lk(state.mtx);
                ++state.network.telemetry_rx_invalid;
                continue;
            }

            MotorTelemetryPacketV3 packet{};
            std::memcpy(&packet, buffer.data(), sizeof(packet));
            if (!packet_is_valid(packet)) {
                std::lock_guard<std::mutex> lk(state.mtx);
                ++state.network.telemetry_rx_invalid;
                continue;
            }

            MotorTelemetry sample = decode_packet(packet, monotonic_ms());
            {
                std::lock_guard<std::mutex> lk(state.mtx);
                if (last_packet_sequence != 0 &&
                    last_packet_boot_id == packet.boot_id &&
                    packet.sequence > last_packet_sequence + 1) {
                    state.network.telemetry_rx_lost +=
                        packet.sequence - last_packet_sequence - 1;
                }
                ++state.network.telemetry_rx_packets;
                state.network.telemetry_last_rx_ms = sample.received_ms;
                state.motor_telemetry = sample;
                state.motor_connected = true;
            }
            last_packet_sequence = packet.sequence;
            last_packet_boot_id = packet.boot_id;
            last = sample;
            received_any = true;
            if (warned) {
                std::cout << "[Telemetria UDP] Muestras de encoder recuperadas.\n";
                warned = false;
            }
        }

        if (!received_any && last.valid && now_ms >= last.received_ms &&
            now_ms - last.received_ms > MOTOR_TELEMETRY_FRESH_MS) {
            // Conservar el último valor real, pero marcarlo vencido. Nunca
            // sustituir una pérdida de red por RPM/PWM falsos iguales a cero.
            last.valid = false;
            {
                std::lock_guard<std::mutex> lk(state.mtx);
                state.motor_telemetry = last;
                state.motor_connected = false;
            }
            if (!warned) {
                std::cout << "[Telemetria UDP] Sin muestras recientes; se conserva "
                             "la última lectura sin inventar ceros.\n";
                warned = true;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    socket.close(ec);
}
