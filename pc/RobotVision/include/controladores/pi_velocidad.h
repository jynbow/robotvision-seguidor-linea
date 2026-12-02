#pragma once
// =============================================================================
// controladores/pi_velocidad.h  —  PI de VELOCIDAD de cada rueda (corre en el PC)
// =============================================================================
// Opcion "PI en el PC" del lazo de velocidad (la otra es el RST del hub,
// rst_hub.h). El transporte (telemetria UDP de entrada, PWM por HTTP de salida)
// esta en pc_speed_loop.cpp; aqui solo va la matematica del controlador.
//
// Ley (lazo_velocidad.m, tipo 'pid'):
//   e = ref - rpm_medida
//   v = Kp e + I                     (PI posicional)
//   u = sat(v, 0..255)               (PWM)
//   I <- I + Ki e dt  solo si no empuja mas alla de la saturacion (anti-windup
//                     por integracion condicional)
//   ref < min_ref (50 RPM): u = 0 e I = 0 (lazo apagado, como el firmware)
//
// Diseno de las ganancias con el modelo de cada rueda K/(tau s + 1):
//   planta discreta vista desde el encoder (promedio de la ventana de Ts):
//     a = e^(-Ts/tau),  b = K(1 - a),  c = (tau/Ts)(1 - a)
//     n1 = (1 - c) K,   n0 = c b - (1 - c) K a
//   polo deseado pd = e^(-4 Ts/ts)  (5 % en ts, sin sobreimpulso)
//   Kp = pd(1 - pd)/(n1 pd + n0),   Ki = Kp (1 - a)/Ts   (el cero del PI cancela a)
// =============================================================================

#include <algorithm>

namespace pi_velocidad {

// PWM maximo de la ESP32 (8 bits)
inline constexpr float PWM_MAX = 255.0f;

// Modelo PROVISIONAL de las ruedas (lazo_velocidad.m). Firmware M1 = izquierda,
// M2 = derecha; en las simulaciones el indice 1 es la derecha.
inline constexpr float RIGHT_K = 0.835f, RIGHT_TAU = 0.302f;
inline constexpr float LEFT_K  = 0.765f, LEFT_TAU  = 0.259f;

struct Diseno {
    float plant_gain_rpm_per_pwm;
    float plant_tau_s;
    float kp;   // PWM/RPM
    float ki;   // PWM/(RPM s)
};

// Ganancias del PI para la planta K/(tau s + 1), periodo Ts y tiempo de
// establecimiento ts_settle.
Diseno disenar(float K, float tau, float Ts = 0.020f, float ts_settle = 0.5f);

// >>> SALIDA DEL PI: un paso del PI de una rueda. Devuelve el PWM (0..255) y
// actualiza la integral I. dt: tiempo real entre muestras del hub [s].
inline float paso(float kp, float ki, float ref, float measured, float dt,
                  float min_ref, float& I) {
    if (ref < min_ref) { I = 0.0f; return 0.0f; }   // lazo apagado
    const float e = ref - measured;
    const float v = kp * e + I;
    const float u = std::clamp(v, 0.0f, PWM_MAX);   // saturacion 0..255
    // Solo integrar si no empuja mas alla de la saturacion (anti-windup)
    if (!((v > PWM_MAX && e > 0.0f) || (v < 0.0f && e < 0.0f)))
        I += ki * dt * e;
    return u;
}

} // namespace pi_velocidad
