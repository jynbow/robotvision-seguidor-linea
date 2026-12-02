#pragma once
// =============================================================================
// controladores/feedforward.h  —  FEEDFORWARD de curvatura (todas las leyes)
// =============================================================================
// El controlador solo corrige lo que el FF no anticipa:  u = u_ctrl + Δ_FF.
//
// Cinematica del diferencial: para seguir una curva de curvatura κ a la
// velocidad v, cada rueda debe ir a
//     izquierda = v (1 + κ D/2),   derecha = v (1 - κ D/2)
// por lo tanto el diferencial ideal (en RPM, con la base de la ley) es
//     Δ_FF = K_ff · base · κ · D/2          (K_ff = 1 nominal)
//
// κ [1/m] (+ = curva a la DERECHA) se mide con la camara:
//   fuente 0: arco que sale del eje y llega al punto LEJANO (v2):
//             κ = 2·x2 / (x2² + y2²)                     (persecucion pura)
//   fuente 1: curvatura de la propia cinta con 3 puntos del tramo visto
//             (inicio, medio, final): κ = 4·Area / (|ab|·|bc|·|ca|)
// κ se limita a ±40 1/m (radio minimo 2.5 cm) y pasa por un pasa-bajos α = 0.5.
// Sin linea valida o con el FF apagado: κ = 0 y Δ_FF = 0.
//
// Pagina: grupo "Feedforward (todas las leyes)": FF ACTIVO, K_ff, fuente.
// La ley 4 (LQR de pose) tiene su propio feedforward ω_r = v·κ; el interruptor
// FF ACTIVO lo prende/apaga desde main.cpp (kappa_ff = 0).
// =============================================================================

#include "config.h"
#include <algorithm>
#include <cmath>

namespace position_laws {
namespace ff {

class Curvature {
public:
    void reset() { kappa_ = 0.0f; }

    // Una vez por foto, antes de calcular la ley.
    void update(const LineResult& line, const PositionControlSettings& s,
                bool real_line_valid) {
        active_ = s.ff_on >= 0.5f && real_line_valid;
        k_ff_ = std::clamp(s.ff_gain, 0.0f, 5.0f);
        half_track_ = 0.5f * std::clamp(s.lqr_pose.track_m, 0.05f, 0.30f);
        if (!(active_ && k_ff_ > 0.0f)) { kappa_ = 0.0f; return; }

        float kappa = 0.0f;
        bool kappa_ok = false;
        if (s.ff_source < 0.5f) {
            kappa_ok = from_far_point(line, kappa);
        } else {
            kappa_ok = from_tape(line, kappa);
        }
        if (kappa_ok) {
            kappa = std::clamp(kappa, -40.0f, 40.0f);   // radio minimo 2.5 cm
            kappa_ += 0.5f * (kappa - kappa_);          // pasa-bajos (alfa 0.5)
        }
    }

    // >>> SALIDA DEL FF: Δ_FF en RPM para una base dada (0 si esta apagado).
    float delta(float base_rpm) const {
        return (active_ && k_ff_ > 0.0f) ? k_ff_ * base_rpm * kappa_ * half_track_ : 0.0f;
    }

    float kappa() const { return kappa_; }   // curvatura filtrada [1/m]

private:
    // Fuente 0: persecucion pura hacia el punto lejano v2 (cm -> m).
    static bool from_far_point(const LineResult& line, float& kappa) {
        if (!line.vec_valid) return false;
        const float x2 = line.vec_far_x_cm * 0.01f;
        const float y2 = line.vec_far_y_cm * 0.01f;
        const float d2 = x2 * x2 + y2 * y2;
        if (!(d2 > 1e-4f)) return false;
        kappa = 2.0f * x2 / d2;
        return true;
    }

    // Fuente 1: circulo por 3 puntos de la cinta (formula de Menger).
    static bool from_tape(const LineResult& line, float& kappa) {
        const auto& gp = line.ground_path;
        if (gp.size() < 3) return false;
        const auto& a = gp.front();
        const auto& b = gp[gp.size() / 2];
        const auto& c = gp.back();
        const double abx = b.x - a.x, aby = b.y - a.y;
        const double acx = c.x - a.x, acy = c.y - a.y;
        const double cross = abx * acy - aby * acx;   // 2·Area con signo
        const double lab = std::hypot(abx, aby);
        const double lbc = std::hypot(c.x - b.x, c.y - b.y);
        const double lca = std::hypot(acx, acy);
        if (!(lab * lbc * lca > 1e-6)) return false;
        // ground_path en cm -> 1/cm; x100 = 1/m. Signo: giro hacia +x
        // (derecha) da cross < 0 -> κ > 0.
        kappa = static_cast<float>(-2.0 * cross / (lab * lbc * lca) * 100.0);
        return true;
    }

    float kappa_ = 0.0f;
    bool active_ = false;
    float k_ff_ = 0.0f;
    float half_track_ = 0.06f;
};

} // namespace ff
} // namespace position_laws
