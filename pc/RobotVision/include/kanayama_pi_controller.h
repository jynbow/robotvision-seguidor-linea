#pragma once
#include "config.h"
#include <algorithm>
#include <cmath>

struct KanayamaTrackingCommand {
    float left_rpm = 0, right_rpm = 0, base_rpm = 0, delta_rpm = 0;
};

// Lazo exterior de posicion. Implementa la parte transversal de Kanayama y
// agrega accion integral sobre el error lateral. El PC entrega referencias de
// RPM; los dos RST de la ESP32 conservan el cierre de velocidad por rueda.
// Convencion del proyecto: error/omega positivos significan giro a la derecha.
class KanayamaPIController {
public:
    void reset() {
        filtered_delta_ = 0.0f;
        lateral_integral_m_s_ = 0.0f;
        last_left_rpm_ = last_right_rpm_ = 0.0f;
        startup_elapsed_s_ = recovery_elapsed_s_ = 0.0f;
        output_initialized_ = had_valid_line_ = searching_ = false;
        last_search_direction_ = 1;
    }

    KanayamaTrackingCommand step(
        const LineResult& line, bool camera_ok,
        float dt_s = VISION_TEST_PERIOD_MS / 1000.0f,
        const PositionControlSettings& settings = {}) {
        float left = 0.0f, right = 0.0f, base = 0.0f, delta = 0.0f;
        const float speed_limit = std::clamp(
            settings.speed_limit_rpm, VISION_SPEED_MIN_RPM,
            VISION_SPEED_MAX_RPM);
        const float speed_scale = speed_limit / VISION_TEST_BASE_RPM;
        const auto usable = [speed_limit](float rpm, bool allow_stop = false) {
            rpm = std::clamp(rpm, VISION_TEST_MIN_RPM, speed_limit);
            if (rpm <= 0.0f) return 0.0f;
            if (allow_stop && rpm < VISION_TEST_MIN_ACTIVE_RPM) return 0.0f;
            return std::max(rpm, VISION_TEST_MIN_ACTIVE_RPM);
        };
        const auto approach = [](float current, float target, float change) {
            return current + std::clamp(target - current, -change, change);
        };
        const auto deadband = [](float value, float band) {
            const float magnitude = std::fabs(value);
            return magnitude <= band ? 0.0f
                : std::copysign(magnitude - band, value);
        };

        dt_s = std::clamp(dt_s, 0.001f, 0.25f);
        if (camera_ok && line.detected && !line.scene_obscured &&
            line_values_finite(line)) {
            if (searching_) {
                filtered_delta_ = 0.0f;
                lateral_integral_m_s_ = 0.0f;
            }
            searching_ = false;
            recovery_elapsed_s_ = 0.0f;
            had_valid_line_ = true;

            // La vista ya esta rectificada. El ancho calibrado permite llevar
            // el error normalizado de la imagen a metros en el plano del piso.
            const float lateral_norm = deadband(
                line.lateral_error_norm, VISION_LATERAL_DEADBAND);
            const float e_y_m = lateral_norm *
                (PERSPECTIVE_GROUND_WIDTH_CM * 0.005f);
            const float angle_deg = deadband(
                line.angle_ref, VISION_ANGLE_DEADBAND_DEG);
            constexpr float pi = 3.14159265358979323846f;
            const float e_theta = angle_deg * (pi / 180.0f);

            const float wn = std::clamp(settings.kanayama_wn, 0.1f, 12.0f);
            const float zeta = std::clamp(settings.kanayama_zeta, 0.1f, 3.0f);
            const float ki = std::clamp(settings.integral_gain, 0.0f, 100.0f);
            const float curvature_gain = std::clamp(
                settings.curvature_gain, 0.0f, 5.0f);
            const float max_delta = std::clamp(
                settings.max_delta_rpm, 0.0f, speed_limit);

            float corner_proximity = 0.0f;
            if (line.corner_detected && line.corner_distance_px < 140.0f) {
                corner_proximity = std::clamp(
                    1.0f - line.corner_distance_px / 140.0f, 0.0f, 1.0f);
            }
            const float angle_severity = std::clamp(
                std::fabs(angle_deg) / VISION_FULL_SLOWDOWN_ANGLE,
                0.0f, 1.0f);
            const float curve_severity = std::max(
                angle_severity, corner_proximity);

            const float curve_base = std::min(
                speed_limit, VISION_TEST_CURVE_BASE_RPM);
            const float requested_base = speed_limit -
                (speed_limit - curve_base) * curve_severity;
            startup_elapsed_s_ = std::min(
                startup_elapsed_s_ + dt_s, VISION_START_RAMP_SECONDS);
            const float startup_fraction = std::clamp(
                startup_elapsed_s_ / VISION_START_RAMP_SECONDS, 0.0f, 1.0f);
            base = VISION_TEST_MIN_ACTIVE_RPM +
                (requested_base - VISION_TEST_MIN_ACTIVE_RPM) * startup_fraction;

            // Geometria de los motores actuales: rueda de 2.0 cm y trocha
            // de 10.1 cm. Las 140 cuentas/vuelta se usan dentro de la ESP32
            // para medir RPM y no deben intervenir nuevamente en esta conversion.
            const float wheel_radius_m = WHEEL_DIAMETER_CM * 0.005f;
            const float wheel_track_m = WHEEL_TRACK_CM * 0.01f;
            const float rpm_to_mps = 2.0f * pi * wheel_radius_m / 60.0f;
            const float v_d = std::max(base * rpm_to_mps, 0.01f);

            // Kanayama transversal con PI:
            // w = wd + vd*(Ky*ey + Ktheta*sin(etheta)) + Ki*integral(ey).
            // Kx no se usa porque la camara no observa posicion longitudinal absoluta.
            const float ky = (wn * wn) / (v_d * v_d);
            const float ktheta = (2.0f * zeta * wn) / v_d;
            const float candidate_integral = std::clamp(
                lateral_integral_m_s_ + e_y_m * dt_s,
                -KANAYAMA_INTEGRAL_LIMIT_M_S,
                KANAYAMA_INTEGRAL_LIMIT_M_S);
            const float turn_rad = line.turn_angle_deg * (pi / 180.0f);
            const float omega_ff = curvature_gain * corner_proximity * turn_rad;
            const auto omega_for = [&](float integral) {
                return omega_ff + v_d *
                    (ky * e_y_m + ktheta * std::sin(e_theta)) + ki * integral;
            };
            const float delta_per_omega =
                (wheel_track_m * 0.5f) / rpm_to_mps;
            float raw_delta = omega_for(candidate_integral) * delta_per_omega;

            const float straight_limit = std::min(
                max_delta, VISION_TEST_MAX_DELTA_RPM);
            const float delta_limit = straight_limit +
                (max_delta - straight_limit) * curve_severity;
            const bool saturated = std::fabs(raw_delta) > delta_limit;
            if (!saturated || raw_delta * e_y_m <= 0.0f)
                lateral_integral_m_s_ = candidate_integral;
            raw_delta = omega_for(lateral_integral_m_s_) * delta_per_omega;
            raw_delta = std::clamp(raw_delta, -delta_limit, delta_limit);

            const float alpha = curve_severity > 0.25f
                ? VISION_CORNER_FILTER_ALPHA : VISION_DELTA_FILTER_ALPHA;
            filtered_delta_ = (1.0f - alpha) * filtered_delta_ +
                alpha * raw_delta;
            delta = filtered_delta_;

            float hint = line.lateral_error_px;
            if (std::fabs(hint) < 1.0f &&
                std::fabs(line.lateral_error_norm) >= 0.01f)
                hint = 100.0f * line.lateral_error_norm;
            if (std::fabs(hint) < 1.0f) hint = line.angle_ref;
            if (std::fabs(hint) < 1.0f) hint = line.turn_angle_deg;
            if (std::fabs(hint) >= 1.0f)
                last_search_direction_ = hint > 0.0f ? 1 : -1;

            const bool allow_inner_stop = curve_severity >= 0.55f;
            const float target_left = usable(base + delta, allow_inner_stop);
            const float target_right = usable(
                (base - delta) * VISION_RIGHT_MOTOR_TRIM, allow_inner_stop);
            if (!output_initialized_) {
                last_left_rpm_ = last_right_rpm_ = VISION_TEST_MIN_ACTIVE_RPM;
                output_initialized_ = true;
            }
            const float change = VISION_REFERENCE_SLEW_RPM_S *
                speed_scale * dt_s;
            left = approach(last_left_rpm_, target_left, change);
            right = approach(last_right_rpm_, target_right, change);
            last_left_rpm_ = left;
            last_right_rpm_ = right;
            base = 0.5f * (left + right);
            delta = 0.5f * (left - right);
        } else if (camera_ok && !line.scene_obscured && had_valid_line_) {
            // La recuperacion queda separada del PI: busca hacia el ultimo lado
            // visto y no conserva una integral calculada antes de perder la linea.
            lateral_integral_m_s_ = 0.0f;
            if (searching_) recovery_elapsed_s_ += dt_s;
            else recovery_elapsed_s_ = 0.0f;
            const float recovery_max = std::clamp(
                settings.max_delta_rpm, 0.0f, speed_limit);
            const float initial = std::min(
                recovery_max, VISION_TEST_MAX_DELTA_RPM);
            const float fraction = std::clamp(
                recovery_elapsed_s_ / VISION_RECOVERY_RAMP_SECONDS,
                0.0f, 1.0f);
            const float recovery_delta =
                (initial + (recovery_max - initial) * fraction) *
                static_cast<float>(last_search_direction_);
            const float recovery_base = std::min(
                VISION_RECOVERY_BASE_RPM, speed_limit);
            const float target_left = usable(
                recovery_base + recovery_delta, true);
            const float target_right = usable(
                (recovery_base - recovery_delta) * VISION_RIGHT_MOTOR_TRIM,
                true);
            const float change = VISION_REFERENCE_SLEW_RPM_S *
                speed_scale * dt_s;
            left = approach(last_left_rpm_, target_left, change);
            right = approach(last_right_rpm_, target_right, change);
            base = 0.5f * (left + right);
            delta = 0.5f * (left - right);
            filtered_delta_ = recovery_delta;
            last_left_rpm_ = left;
            last_right_rpm_ = right;
            output_initialized_ = true;
            searching_ = true;
        } else {
            reset();
        }

        return {left, right, base, delta};
    }

private:
    float filtered_delta_ = 0.0f;
    float lateral_integral_m_s_ = 0.0f;
    float last_left_rpm_ = 0.0f, last_right_rpm_ = 0.0f;
    float startup_elapsed_s_ = 0.0f, recovery_elapsed_s_ = 0.0f;
    bool output_initialized_ = false, had_valid_line_ = false;
    int last_search_direction_ = 1;
    bool searching_ = false;
};
