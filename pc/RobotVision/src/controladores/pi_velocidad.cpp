// =============================================================================
// controladores/pi_velocidad.cpp  —  Diseno del PI de velocidad de cada rueda
// =============================================================================
// Formulas explicadas en pi_velocidad.h (traduccion de lazo_velocidad.m).
#include "controladores/pi_velocidad.h"
#include <cmath>

namespace pi_velocidad {

Diseno disenar(float K, float tau, float Ts, float ts_settle) {
    const double a = std::exp(-static_cast<double>(Ts) / tau);
    const double b = K * (1.0 - a);
    const double c = tau / Ts * (1.0 - a);
    const double n1 = (1.0 - c) * K;
    const double n0 = c * b - (1.0 - c) * K * a;
    const double pd = std::exp(-4.0 * Ts / ts_settle);
    const double kp = pd * (1.0 - pd) / (n1 * pd + n0);
    const double ki = kp * (1.0 - a) / Ts;
    return {K, tau, static_cast<float>(kp), static_cast<float>(ki)};
}

} // namespace pi_velocidad
