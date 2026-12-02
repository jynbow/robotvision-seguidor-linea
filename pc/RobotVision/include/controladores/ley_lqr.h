#pragma once
// =============================================================================
// controladores/ley_lqr.h  —  LEY 3: LQR por CAMARA (3 estados)
// =============================================================================
// Traduccion de 04_lqr (config_lqr.m, ley_lqr.m, disenar_lqr_camara.m).
//
// Estado: p [m]   posicion lateral de la linea en el eje de las ruedas (+ derecha)
//         phi [rad] angulo de la linea respecto al carro (+ se va a la derecha)
//         u_{k-1} [rad/s] orden anterior (la orden llega ~1 muestra tarde)
// Modelo discreto (ZOH, Ts = 0.040 s, cinematica con angulo pequeno):
//   Ad = [1 v·Ts -v·Ts²/2; 0 1 -Ts; 0 0 0],  Bd = [0; 0; 1]
// Pesos de Bryson: Q = diag(1/p_max², 1/phi_max², 0), R = 1/u_max²
// Riccati por iteracion hasta variacion relativa < 1e-10 (max. 10 000 iteraciones)
// Ley: u = -K [p; phi; u_prev], saturada a ±u_sat
// Ruedas: delta = u · (D/2)/(2·pi·r/60) = 47.746 u [RPM]
//         base_ef = base · (1 - kv_vel · min(|u|/u_max, 1))
// Sin integrador ni precompensador de referencia (la referencia es p = phi = 0);
// el estado u_prev lo vuelve un compensador dinamico de primer orden.
// Sin tope de giro, filtro ni rampa (seccion B4 del diseno).
//
// Quien lo llama: CoordinadorPosicion (coordinador_posicion.h), con phi[k-1]
// (PhiAnterior, abajo).
// =============================================================================

#include "comun.h"
#include <array>
#include <cmath>

namespace position_laws {
namespace lqr {

// Parámetros editables desde la página (valores por defecto = config_lqr.m y
// disenar_lqr_camara.m). Al cambiar cualquiera de los de diseño, K se recalcula.
struct Params {
    float ts_s = 0.040f;          // periodo del modelo discreto (diseño)
    float p_max_m = 0.02f;
    float phi_max_rad = 0.30f;
    float u_max_rad_s = 4.0f;
    float p_sat_m = 0.10f;        // saturación de p medido
    float phi_sat_rad = 0.80f;    // saturación de phi medido
    float u_sat_rad_s = 6.0f;     // saturación de la orden
    float kv_vel = 0.20f;         // base_ef = base (1 - kv_vel min(|u|/u_max, 1))
    float semi_m = 0.024f;        // e = 1 equivale a esta distancia lateral
    float row_m = 0.12f;          // distancia de la fila de control al eje

    bool same_design(const Params& o) const {
        return ts_s == o.ts_s && p_max_m == o.p_max_m &&
               phi_max_rad == o.phi_max_rad && u_max_rad_s == o.u_max_rad_s;
    }
};

// RPM de diferencia por cada rad/s de giro: (D/2) / (2·pi·r/60)
inline float rpm_per_rad_s() {
    return (SIM_TRACK_M * 0.5f) / (2.0f * PI_F * SIM_WHEEL_RADIUS_M / 60.0f);  // 47.746
}

// Ganancia K = [k_p, k_phi, k_u] para la velocidad v [m/s].
// Traducción directa de disenar_lqr_camara.m, en double para no perder
// precisión en la iteración de Riccati.
inline std::array<double, 3> design_gain(double v, const Params& prm = Params{}) {
    const double Ts = prm.ts_s;
    using M3 = std::array<std::array<double, 3>, 3>;
    const M3 A = {{{1.0, v * Ts, -v * Ts * Ts / 2.0},
                   {0.0, 1.0, -Ts},
                   {0.0, 0.0, 0.0}}};
    // B = [0; 0; 1]: B'·X selecciona la fila 3 de X y X·B la columna 3.
    const double pm = prm.p_max_m, fm = prm.phi_max_rad, um = prm.u_max_rad_s;
    const M3 Q = {{{1.0 / (pm * pm), 0.0, 0.0},
                   {0.0, 1.0 / (fm * fm), 0.0},
                   {0.0, 0.0, 0.0}}};
    const double R = 1.0 / (um * um);

    auto mul = [](const M3& X, const M3& Y) {
        M3 Z{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                for (int k = 0; k < 3; ++k) Z[i][j] += X[i][k] * Y[k][j];
        return Z;
    };
    auto transpose = [](const M3& X) {
        M3 Z{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) Z[i][j] = X[j][i];
        return Z;
    };
    auto frob = [](const M3& X) {
        double s = 0.0;
        for (const auto& row : X) for (double x : row) s += x * x;
        return std::sqrt(s);
    };

    const M3 At = transpose(A);
    M3 P = Q;
    for (int it = 0; it < 10000; ++it) {
        const M3 PA = mul(P, A);
        const M3 AtPA = mul(At, PA);
        // B'P B = P[2][2];  B'P A = fila 3 de PA;  A'P B = columna 3 de A'P
        const double S = R + P[2][2];
        const M3 AtP = mul(At, P);
        M3 Pn{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                Pn[i][j] = Q[i][j] + AtPA[i][j] - AtP[i][2] * PA[2][j] / S;
        // simetría (evita deriva numérica): Pn = (Pn + Pn')/2
        for (int i = 0; i < 3; ++i)
            for (int j = i + 1; j < 3; ++j)
                Pn[i][j] = Pn[j][i] = 0.5 * (Pn[i][j] + Pn[j][i]);
        M3 diff{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) diff[i][j] = Pn[i][j] - P[i][j];
        const bool converged = frob(diff) <= 1e-10 * std::max(1.0, frob(P));
        P = Pn;
        if (converged) break;
    }
    // K = (R + B'PB)^-1 B'P A  ->  fila 3 de P·A dividida por (R + P[2][2])
    const M3 PA = mul(P, A);
    const double S = R + P[2][2];
    return {PA[2][0] / S, PA[2][1] / S, PA[2][2] / S};
}

class Controller {
public:
    void reset() { u_prev_ = 0.0f; designed_rpm_ = -1.0f; }
    void mark_line_lost() { u_prev_ = 0.0f; }   // B5: u_prev = 0 al volver de la búsqueda

    struct Output { float delta_rpm = 0.0f; float u = 0.0f; float base_factor = 1.0f;
                    float p_m = 0.0f; float phi_rad = 0.0f; };

    // y_m: posición lateral de la línea [m] en la fila de control, a d_m metros
    //      delante del eje; phi_rad: ángulo de la línea; base_rpm: base de ruedas.
    Output step(float y_m, float d_m, float phi_rad, float base_rpm,
                const Params& prm = Params{}) {
        // K depende de v y de los pesos: se recalcula solo si la base cambió
        // más de 1 RPM o si se editó algún parámetro de diseño en la página.
        if (std::fabs(base_rpm - designed_rpm_) > 1.0f || !prm.same_design(designed_prm_)) {
            gain_ = design_gain(rpm_to_mps(base_rpm), prm);
            designed_rpm_ = base_rpm;
            designed_prm_ = prm;
        }
        Output out;
        out.phi_rad = sat(phi_rad, prm.phi_sat_rad);
        // Línea llevada al eje de las ruedas: p = y - d·tan(phi)
        out.p_m = sat(y_m - d_m * std::tan(out.phi_rad), prm.p_sat_m);
        const double u = -(gain_[0] * out.p_m + gain_[1] * out.phi_rad +
                           gain_[2] * u_prev_);
        out.u = sat(static_cast<float>(u), prm.u_sat_rad_s);
        u_prev_ = out.u;
        // >>> SALIDA DEL LQR: u = -K[p, phi, u_prev] en rad/s (giro deseado) ->
        //     delta_rpm = u * 47.746 (RPM de diferencia por rueda) + base_factor.
        out.delta_rpm = out.u * rpm_per_rad_s();
        out.base_factor = 1.0f - prm.kv_vel *
            std::min(std::fabs(out.u) / std::max(prm.u_max_rad_s, 0.1f), 1.0f);
        return out;
    }

    std::array<double, 3> gain() const { return gain_; }

private:
    std::array<double, 3> gain_{0.0, 0.0, 0.0};
    float u_prev_ = 0.0f;
    float designed_rpm_ = -1.0f;
    Params designed_prm_{};
};

// phi[k-1] (pedido del ingeniero): el LQR usa el angulo de la foto ANTERIOR en
// vez del de la foto actual. En el primer paso (o al volver de perder la linea)
// no hay muestra previa y se usa phi[k].
class PhiAnterior {
public:
    void reset() { prev_rad_ = 0.0f; valid_ = false; }
    void mark_line_lost() { valid_ = false; }
    // Recibe phi[k] y devuelve phi[k-1]; guarda phi[k] para el paso k+1.
    float next(float phi_rad) {
        const float out = valid_ ? prev_rad_ : phi_rad;
        prev_rad_ = phi_rad;
        valid_ = true;
        return out;
    }
private:
    float prev_rad_ = 0.0f;
    bool valid_ = false;
};

} // namespace lqr
} // namespace position_laws
