#pragma once
// =============================================================================
// controladores/ley_pid.h  —  LEY 0: PID clasico de POSICION lateral
// =============================================================================
//
//   r(t) ──(+)── e(t) ──┬── Kp e ──────────────┐
//          ^(-)         ├── Ki ∫e dt ──────────┤(+)── u = ΔRPM ──> ruedas
//          │            └── Kd de/dt (filtrada)┤
//        y(t)               Kh · angulo ───────┤
//                           Δ_FF (feedforward) ┘
//
// y(t): salida MEDIDA = posicion del carro respecto a la cinta en el EJE de las
//       ruedas, normalizada (1 = medio ancho de suelo = 4 cm). La camara ve la
//       cinta desplazada +x  =>  el carro esta en -x respecto a ella (signo -).
//       La medida se lleva de la fila de la camara al eje con el angulo:
//       offset = d_cam·tan(angulo) (camara a eje en la pagina).
// r(t): REFERENCIA = donde se quiere el carro respecto a la cinta
//       (pagina: "PID: referencia r" en cm; 0 = centrado sobre la cinta).
// e(t) = r(t) - y(t); con r = 0 es el error de siempre.
//
// Opciones de la pagina (solo ley 0):
//   "PID retardo extra" N: el PID usa e[k-N] (retardo puro de N fotos ~40 ms).
//   "PID sin limites" = 1: sin zona muerta, recortes del error y de la integral,
//                          anti-windup, tope en recta, filtro ni rampa.
//
// Este archivo solo calcula la ley. La zona muerta, el tope de giro en recta,
// el filtro, la rampa y la saturacion de cada rueda los aplica el coordinador
// (coordinador_posicion.h), igual para PID y TS.
// =============================================================================

#include "config.h"
#include "comun.h"
#include <algorithm>
#include <array>
#include <cmath>

namespace position_laws {
namespace pid {

// Ganancias vigentes (saturadas a rangos sanos)
struct Gains {
    float kp = 0.0f, ki = 0.0f, kd = 0.0f, k_heading = 0.0f;
};

inline Gains gains_from(const PositionControlSettings& s) {
    Gains g;
    g.kp = std::clamp(s.pid_kp, 0.0f, 500.0f);
    g.ki = std::clamp(s.pid_ki, 0.0f, 200.0f);
    g.kd = std::clamp(s.pid_kd, 0.0f, 50.0f);
    g.k_heading = std::clamp(s.heading_gain, 0.0f, 10.0f);
    return g;
}

class Controller {
public:
    // Retardo extra maximo: 31 fotos
    static constexpr int DELAY_BUF = 32;

    void reset() {
        integral_ = 0.0f;
        previous_error_ = 0.0f;
        filtered_derivative_ = 0.0f;
        derivative_initialized_ = false;
        delay_head_ = delay_count_ = 0;
        r_ = y_ = 0.0f;
    }

    // Sin linea o al volver de la busqueda: integral y derivada desde cero.
    void clear_dynamics() {
        integral_ = 0.0f;
        filtered_derivative_ = 0.0f;
        derivative_initialized_ = false;
    }

    // ── 1) Error del lazo e = r - y (con el retardo extra de la pagina) ──
    // image_error, angle_deg: medida de la camara (ya con zona muerta si aplica).
    // Se llama en TODAS las leyes: el coordinador usa e para la telemetria y
    // para recordar hacia donde buscar la linea si se pierde.
    float error(float image_error, float angle_deg, const PositionControlSettings& s,
                bool sin_limites) {
        // Extrapola la linea desde la camara hacia atras hasta el eje del
        // carro. El ancho rectificado completo equivale al ancho fisico
        // calibrado del suelo. El limite evita que un angulo espurio de un
        // solo cuadro domine el control.
        const float angle_rad = std::clamp(angle_deg, -45.0f, 45.0f) * (PI_F / 180.0f);
        const float half_width_cm = PERSPECTIVE_GROUND_WIDTH_CM * 0.5f;
        const float offset_cm = std::clamp(s.camera_axle_offset_cm, 0.0f, 10.0f);
        const float offset_norm = std::clamp(
            offset_cm * std::tan(angle_rad) / half_width_cm, -0.50f, 0.50f);

        y_ = -(image_error - offset_norm);
        r_ = std::clamp(s.pid_ref_cm, -3.0f, 3.0f) / half_width_cm;
        const float error_now = sin_limites ? (r_ - y_)
            : std::clamp(r_ - y_, -1.5f, 1.5f);

        // Retardo extra (solo ley 0): e[k-N]. Un retardo puro quita fase sin
        // cambiar la ganancia; con N grande el lazo se vuelve inestable.
        delay_buf_[static_cast<std::size_t>(delay_head_)] = error_now;
        const int n_delay = s.position_law == 0
            ? std::clamp(static_cast<int>(std::lround(s.pid_delay_samples)), 0, DELAY_BUF - 1)
            : 0;
        if (delay_count_ < DELAY_BUF) ++delay_count_;
        const int n_used = std::min(n_delay, delay_count_ - 1);
        const float e = delay_buf_[static_cast<std::size_t>(
            (delay_head_ - n_used + DELAY_BUF) % DELAY_BUF)];
        delay_head_ = (delay_head_ + 1) % DELAY_BUF;
        return e;
    }

    // ── 2) Derivada filtrada de e (se actualiza en todas las leyes) ──
    void update_derivative(float e, float dt_s) {
        float derivative = 0.0f;
        if (derivative_initialized_)
            derivative = (e - previous_error_) / dt_s;
        else
            derivative_initialized_ = true;
        previous_error_ = e;
        filtered_derivative_ += POSITION_PID_D_FILTER_ALPHA *
            (derivative - filtered_derivative_);
    }

    // ── 3) Integral candidata (se acepta o no segun el anti-windup) ──
    float candidate_integral(float e, float dt_s, bool sin_limites) const {
        const float limit = sin_limites ? 1.0e6f : POSITION_PID_INTEGRAL_LIMIT;
        return std::clamp(integral_ + e * dt_s, -limit, limit);
    }

    // ── 4) Salida del PID (solo ley 0) ──
    // ff_delta: feedforward en RPM (0 si esta apagado).
    // delta_limit: tope de giro que fija el coordinador (recta/curva).
    // >>> SALIDA DEL PID: delta RPM = Kp e + Ki ∫e + Kd de/dt + Kh ang + FF
    float output(float e, float angle_deg, float ff_delta, float candidate,
                 float delta_limit, bool sin_limites, const Gains& g) {
        const auto pid_for = [&](float integral) {
            return g.kp * e + g.ki * integral +
                g.kd * filtered_derivative_ + g.k_heading * angle_deg + ff_delta;
        };
        const float pid_delta = pid_for(candidate);
        const bool saturated = std::fabs(pid_delta) > delta_limit;
        // Anti-windup por integracion condicional: solo se acepta la integral
        // nueva si no satura o si la salida ya empuja en contra del error.
        if (sin_limites || !saturated || pid_delta * e <= 0.0f)
            integral_ = candidate;
        return std::clamp(pid_for(integral_), -delta_limit, delta_limit);
    }

    float r() const { return r_; }            // ultima referencia (normalizada)
    float y() const { return y_; }            // ultima medida (normalizada)
    float integral() const { return integral_; }

private:
    float integral_ = 0.0f;
    float previous_error_ = 0.0f;
    float filtered_derivative_ = 0.0f;
    bool derivative_initialized_ = false;
    std::array<float, DELAY_BUF> delay_buf_{};
    int delay_head_ = 0, delay_count_ = 0;
    float r_ = 0.0f, y_ = 0.0f;
};

} // namespace pid
} // namespace position_laws
