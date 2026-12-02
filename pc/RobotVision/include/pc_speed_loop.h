#pragma once
// =============================================================================
// pc_speed_loop.h  —  Selección del lazo de VELOCIDAD de las ruedas
// =============================================================================
//
// Dos opciones, elegidas desde la página:
//
//  RST (ESP32)  El de siempre. El PC manda la referencia de RPM de cada rueda
//               por UDP ("SPD:<M1>:<M2>") y el RST del hub cierra el lazo a 20 ms.
//
//  PI  (PC)     El PC cierra el lazo. Lee las RPM medidas de la telemetría UDP
//               (una muestra cada 20 ms del hub), calcula el PI de cada rueda y
//               le manda al hub el PWM (0..255) de las dos ruedas en UN solo
//               mensaje HTTP:
//                   POST /api/identificacion  action=pair_start&pwm1=..&pwm2=..&direction=1
//               Ese comando ya existe en el firmware (modo identificación), así
//               que NO hay que cargarle código a la ESP32. El hub apaga los
//               motores solo si deja de recibirlo durante 1 s (seguridad propia).
//
// La ley del PI y su diseno estan en controladores/pi_velocidad.h; el RST del
// hub se documenta en controladores/rst_hub.h. Aqui queda el transporte.
//
// PI usado (carpeta 01 de velocidad / lazo_velocidad.m, tipo 'pid'):
//   u = Kp e + I,   I <- I + Ki e dt  (integración condicional = anti-windup)
//   u saturado a 0..255; con referencia < 50 RPM: u = 0 e I = 0 (como el firmware)
//   Kp = pd(1 - pd)/(n1 pd + n0),  Ki = Kp (1 - a)/Ts,  pd = e^(-4 Ts/0.5),  Ts = 20 ms
//   con el modelo PROVISIONAL de cada rueda K/(tau s + 1):
//     derecha:   K = 0.835 RPM/PWM, tau = 0.302 s  ->  Kp = 2.545, Ki = 8.154
//     izquierda: K = 0.765 RPM/PWM, tau = 0.259 s  ->  Kp = 2.396, Ki = 8.902
//   Las ganancias se calculan en el código con esas fórmulas (no están escritas
//   a mano), así que si se reidentifican los motores basta cambiar K y tau.
//
// Diferencia con la simulación: aquí entre la medida y el PWM hay red WiFi
// (telemetría UDP + petición HTTP), del orden de 10–40 ms. La simulación del PI
// no tiene ese retardo; con ts = 0.5 s (cruce cerca de 8 rad/s) 40 ms quitan
// unos 18° de margen de fase. El PI usa el dt real entre muestras del hub.
// =============================================================================

#include "config.h"
#include <atomic>
#include <mutex>
#include <string>
#include <thread>

class UdpController;

enum class VelocityLoop : int {
    HubRst = 0,   // RST dentro de la ESP32 (referencias por UDP)
    PcPi = 1      // PI en el PC (PWM por HTTP)
};

inline const char* velocity_loop_key(VelocityLoop v) {
    return v == VelocityLoop::PcPi ? "pi_pc" : "rst_hub";
}
inline const char* velocity_loop_name(VelocityLoop v) {
    return v == VelocityLoop::PcPi ? "PI en el PC" : "RST en la ESP32";
}

// Parámetros de diseño del PI (planta provisional, ver arriba)
struct WheelPiDesign {
    float plant_gain_rpm_per_pwm;
    float plant_tau_s;
    float kp;   // PWM/RPM
    float ki;   // PWM/(RPM s)
};
WheelPiDesign design_wheel_pi(float K, float tau, float Ts = 0.020f, float ts_settle = 0.5f);

class SpeedOutput {
public:
    SpeedOutput(UdpController& udp, SharedState& state);
    ~SpeedOutput();

    void start();   // lanza el hilo del PI (no hace nada en modo video)
    void shutdown();// deja el hub en modo RST (normal) y termina el hilo

    // Referencias del seguidor de línea. En RST salen por UDP; en PI las toma
    // el hilo del PI. Debe llamarse con state.command_mtx tomado.
    void set_references(float left_rpm, float right_rpm);

    // Lazo elegido en la página (no toca el hub; eso pasa al activar el seguidor)
    VelocityLoop selected() const { return selected_.load(); }
    void select(VelocityLoop loop) { selected_.store(loop); }

    // Pone el hub en el modo que pide el lazo elegido. Bloqueante (HTTP).
    // Devuelve false y un mensaje si el hub rechazó el cambio.
    bool prepare_for_vision(std::string& message);

    // Antes de un comando manual: el mando manual siempre usa el RST del hub.
    bool prepare_for_manual(std::string& message);

    // Cero inmediato en el modo que esté activo (STOP).
    void stop_motors();

    bool hub_in_pi_mode() const { return hub_mode_.load() == VelocityLoop::PcPi; }

    WheelPiDesign left_design() const { return left_; }
    WheelPiDesign right_design() const { return right_; }

private:
    bool enter_pi_mode(std::string& message);
    bool leave_pi_mode(std::string& message);
    void pi_thread();
    void set_status(const std::string& text);

    UdpController& udp_;
    SharedState& state_;
    std::atomic<VelocityLoop> selected_{VelocityLoop::HubRst};
    std::atomic<VelocityLoop> hub_mode_{VelocityLoop::HubRst};
    std::atomic<bool> running_{false};
    std::thread thread_;

    std::mutex ref_mtx_;
    float ref_left_ = 0.0f, ref_right_ = 0.0f;
    uint64_t ref_ms_ = 0;

    WheelPiDesign left_{}, right_{};
};
