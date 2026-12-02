#pragma once
// =============================================================================
// controladores/coordinador_posicion.h  —  COORDINADOR del lazo de POSICION
// =============================================================================
// Este archivo NO es un controlador: decide que ley calcula el giro y aplica
// todo lo que es comun a las leyes 0-3:
//
//   1. Validar la foto (linea vista, confirmacion al reencontrarla).
//   2. Si se pierde la linea: prediccion con el historial + odometria, y luego
//      busqueda con arco de radio fijo (fases arco / costa / impulso).
//   3. Zona muerta de la medida (PID y TS), velocidad base segun la curva,
//      rampa de arranque.
//   4. Llamar a la ley elegida en la pagina:
//        ley 0 PID      -> ley_pid.h
//        ley 1 TS       -> ley_ts.h
//        ley 2 Mamdani  -> ley_mamdani.h
//        ley 3 LQR      -> ley_lqr.h
//      y sumarle el feedforward de curvatura (feedforward.h).
//      (La ley 4, LQR de pose, la llama main.cpp directamente.)
//   5. Tope de giro, filtro y rampa (solo PID y TS) y saturacion de cada rueda.
//
// >>> SALIDA FINAL: PIDTrackingCommand.left_rpm / right_rpm = referencias de
//     velocidad de cada rueda. main.cpp las envia con speed.set_references().
// =============================================================================
#include "config.h"
#include "position_laws.h"
#include "ley_pid.h"
#include "feedforward.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

struct PIDTrackingCommand {
    float left_rpm = 0.0f;
    float right_rpm = 0.0f;
    float base_rpm = 0.0f;
    float delta_rpm = 0.0f;
    float control_error_norm = 0.0f;
    bool lost_turn_boost = false;
    int recovery_direction = 0; // -1 izquierda, +1 derecha, 0 seguimiento normal
    int recovery_phase = 0;     // 0 normal, 1 prediccion, 2 arco, 3 costa, 4 impulso, 5 confirmacion
    float recovery_yaw_deg = 0.0f;
};

class CoordinadorPosicion {
public:
    void reset() {
        filtered_delta_ = 0.0f;
        pid_.reset();
        last_left_rpm_ = last_right_rpm_ = 0.0f;
        startup_elapsed_s_ = recovery_elapsed_s_ = 0.0f;
        output_initialized_ = had_valid_line_ = searching_ = false;
        last_search_direction_ = 1;
        last_commanded_delta_ = 0.0f;
        last_control_error_ = 0.0f;
        controller_time_s_ = prediction_elapsed_s_ = 0.0f;
        history_count_ = 0;
        prediction_active_ = false;
        odometry_origin_valid_ = false;
        reacquire_blend_remaining_ = 0;
        last_virtual_error_ = last_virtual_angle_ = 0.0f;
        recovery_phase_ = RecoveryPhase::Arc;
        recovery_phase_elapsed_s_ = recovery_stall_elapsed_s_ = 0.0f;
        recovery_exit_remaining_s_ = 0.0f;
        lost_turn_boost_active_ = false;
        recovery_direction_ = 1;
        recovery_initial_sweep_ = true;
        recovery_sweep_elapsed_s_ = 0.0f;
        recovery_yaw_origin_valid_ = false;
        reacquire_confirm_count_ = 0;
        mamdani_.reset();
        lqr_.reset();
        phi_prev_.reset();
        ff_.reset();
        pid_ff_rpm_ = 0.0f;
    }

    PIDTrackingCommand step(
        const LineResult& line, bool camera_ok,
        float dt_s = VISION_TEST_PERIOD_MS / 1000.0f,
        const PositionControlSettings& settings = {},
        const MotorTelemetry* telemetry = nullptr) {
        float left = 0.0f, right = 0.0f, base = 0.0f, delta = 0.0f;
        float control_error = 0.0f;
        bool lost_turn_boost = false;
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
        controller_time_s_ += dt_s;

        const bool raw_line_valid = camera_ok && line.detected &&
            !line.scene_obscured && line_values_finite(line);
        const bool recovery_was_active = prediction_active_ || searching_ ||
            lost_turn_boost_active_;
        if (raw_line_valid) {
            if (recovery_was_active) {
                reacquire_confirm_count_ = std::min(
                    reacquire_confirm_count_ + 1,
                    VISION_RECOVERY_CONFIRM_FRAMES);
            } else {
                reacquire_confirm_count_ = VISION_RECOVERY_CONFIRM_FRAMES;
            }
        } else {
            reacquire_confirm_count_ = 0;
        }
        const bool real_line_valid = raw_line_valid &&
            (!recovery_was_active ||
             reacquire_confirm_count_ >= VISION_RECOVERY_CONFIRM_FRAMES);
        LineResult effective_line = line;
        // Mientras la confirmacion no termine, no permitir que el indicador
        // crudo detected=true saque al controlador de la busqueda.
        if (!real_line_valid) effective_line.detected = false;
        bool using_prediction = false;

        if (!real_line_valid && had_valid_line_ &&
            !prediction_active_ && !searching_) {
            // Toda pérdida posterior a una línea válida conserva una referencia
            // grande. Antes se condicionaba al tamaño del delta y podía quedar
            // en cero justo al entrar a una curva suave.
            // La direccion se toma del error lateral compensado en el eje del
            // carro. No usar primero el diferencial final de las ruedas: ese
            // valor incluye el trim permanente del motor derecho y puede tener
            // signo positivo aunque el controlador esté corrigiendo a la
            // izquierda.
            if (std::fabs(last_control_error_) >= 0.01f) {
                last_search_direction_ = last_control_error_ > 0.0f ? 1 : -1;
            } else if (std::fabs(last_commanded_delta_) >=
                       VISION_LOST_TURN_MIN_DELTA_RPM) {
                last_search_direction_ =
                    last_commanded_delta_ > 0.0f ? 1 : -1;
            } else if (std::fabs(last_valid_line_.lateral_error_norm) >= 0.01f) {
                last_search_direction_ =
                    last_valid_line_.lateral_error_norm > 0.0f ? 1 : -1;
            }
            lost_turn_boost_active_ = true;
        }

        if (real_line_valid) {
            prediction_elapsed_s_ = 0.0f;
            odometry_origin_valid_ = false;
            if (prediction_active_) {
                reacquire_blend_remaining_ = VISION_REACQUIRE_BLEND_FRAMES;
                blend_start_error_ = last_virtual_error_;
                blend_start_angle_ = last_virtual_angle_;
            }
            prediction_active_ = false;
            lost_turn_boost_active_ = false;
            recovery_yaw_origin_valid_ = false;
            recovery_sweep_elapsed_s_ = 0.0f;
            if (reacquire_blend_remaining_ > 0) {
                const int completed = VISION_REACQUIRE_BLEND_FRAMES -
                    reacquire_blend_remaining_ + 1;
                const float alpha = std::clamp(
                    static_cast<float>(completed) /
                    static_cast<float>(VISION_REACQUIRE_BLEND_FRAMES),
                    0.0f, 1.0f);
                effective_line.lateral_error_norm =
                    (1.0f-alpha)*blend_start_error_ +
                    alpha*line.lateral_error_norm;
                effective_line.angle_ref =
                    (1.0f-alpha)*blend_start_angle_ + alpha*line.angle_ref;
                --reacquire_blend_remaining_;
            }
        } else if (had_valid_line_ &&
                   history_count_ >= VISION_HISTORY_MIN_SAMPLES &&
                   prediction_elapsed_s_ < VISION_PREDICTION_MAX_SECONDS) {
            prediction_elapsed_s_ += dt_s;
            using_prediction = true;
            prediction_active_ = true;
            effective_line = last_valid_line_;
            effective_line.detected = true;
            effective_line.scene_obscured = false;

            float predicted_error = 0.0f, predicted_angle = 0.0f;
            predictFromHistory(controller_time_s_, predicted_error,
                               predicted_angle);
            compensateWithOdometry(telemetry, predicted_error,
                                   predicted_angle);
            if (lost_turn_boost_active_) {
                const float direction = last_search_direction_ > 0 ? 1.0f : -1.0f;
                predicted_error = direction * std::max(
                    std::fabs(predicted_error),
                    VISION_LOST_TURN_VIRTUAL_ERROR);
                predicted_angle = direction * std::max(
                    std::fabs(predicted_angle),
                    VISION_LOST_TURN_VIRTUAL_ANGLE_DEG);
                lost_turn_boost = true;
            }
            effective_line.lateral_error_norm = std::clamp(
                predicted_error, -1.5f, 1.5f);
            effective_line.angle_ref = std::clamp(
                predicted_angle, -60.0f, 60.0f);
            last_virtual_error_ = effective_line.lateral_error_norm;
            last_virtual_angle_ = effective_line.angle_ref;
        }

        if (effective_line.detected &&
            !effective_line.scene_obscured && line_values_finite(effective_line)) {
            if (searching_) {
                // Al reencontrar la cinta no conservar integral ni derivada
                // ni el gran delta calculado durante la busqueda. Mantenerlo
                // hacia que el carro cruzara toda la imagen y perdiera la
                // cinta por el lado contrario.
                filtered_delta_ = 0.0f;
                pid_.clear_dynamics();
                recovery_exit_remaining_s_ = VISION_RECOVERY_EXIT_SECONDS;
                recovery_phase_ = RecoveryPhase::Arc;
                recovery_phase_elapsed_s_ = recovery_stall_elapsed_s_ = 0.0f;
            }
            searching_ = false;
            recovery_elapsed_s_ = 0.0f;
            had_valid_line_ = true;

            // PID SIN LIMITES (pagina, 1 = activo): solo afecta la ley 0 (PID).
            // Quita zona muerta, recortes del error y de la integral, anti-windup,
            // tope de delta en recta, filtro y rampa. Solo queda la saturacion
            // fisica de cada rueda (0..Vmax). Sirve para ver oscilar al PID.
            const bool sin_limites = settings.pid_sin_limites >= 0.5f &&
                settings.position_law == 0;
            const float image_error = sin_limites ? effective_line.lateral_error_norm
                : deadband(effective_line.lateral_error_norm, VISION_LATERAL_DEADBAND);
            const float angle_deg = sin_limites ? effective_line.angle_ref
                : deadband(effective_line.angle_ref, VISION_ANGLE_DEADBAND_DEG);
            // e = r - y (y con la camara llevada al eje). ley_pid.h
            const float error = pid_.error(image_error, angle_deg, settings, sin_limites);
            pid_r_ = pid_.r();           // para ver r, y, e en la telemetria
            pid_y_ = pid_.y();
            control_error = error;
            if (real_line_valid) last_control_error_ = error;

            const float configured_delta = std::clamp(
                settings.max_delta_rpm, 0.0f, speed_limit);

            float corner_proximity = 0.0f;
            if (effective_line.corner_detected &&
                effective_line.corner_distance_px < 140.0f) {
                corner_proximity = std::clamp(
                    1.0f - effective_line.corner_distance_px / 140.0f,
                    0.0f, 1.0f);
            }
            const float angle_severity = std::clamp(
                std::fabs(angle_deg) / VISION_FULL_SLOWDOWN_ANGLE,
                0.0f, 1.0f);
            const float curve_severity = std::max(
                angle_severity, corner_proximity);

            const float curve_base = std::min(
                speed_limit, VISION_TEST_CURVE_BASE_RPM);
            float requested_base = speed_limit -
                (speed_limit - curve_base) * curve_severity;
            if (using_prediction) {
                const float progress = std::clamp(
                    prediction_elapsed_s_ / VISION_PREDICTION_MAX_SECONDS,
                    0.0f, 1.0f);
                const float ratio = 1.0f - progress *
                    (1.0f - VISION_PREDICTION_MIN_SPEED_RATIO);
                requested_base = std::max(
                    VISION_TEST_MIN_ACTIVE_RPM, requested_base * ratio);
            }
            startup_elapsed_s_ = std::min(
                startup_elapsed_s_ + dt_s, VISION_START_RAMP_SECONDS);
            const float startup_fraction = std::clamp(
                startup_elapsed_s_ / VISION_START_RAMP_SECONDS, 0.0f, 1.0f);
            base = VISION_TEST_MIN_ACTIVE_RPM +
                (requested_base - VISION_TEST_MIN_ACTIVE_RPM) * startup_fraction;

            pid_.update_derivative(error, dt_s);
            const float candidate_integral =
                pid_.candidate_integral(error, dt_s, sin_limites);
            // Feedforward de curvatura, comun a todas las leyes (feedforward.h).
            // PID y TS usan la base de aqui; Mamdani y LQR la recalculan abajo.
            ff_.update(effective_line, settings, real_line_valid);
            const float ff_delta = ff_.delta(base);
            pid_ff_rpm_ = ff_delta;

            const float straight_limit = std::min(
                configured_delta, VISION_TEST_MAX_DELTA_RPM);
            // En recta se conserva el limite pequeno que elimina el zigzag.
            // En una curva confirmada no se aplica el antiguo max_delta: el
            // unico techo es el diferencial fisicamente realizable con la
            // Vmax seleccionada. La saturacion final de cada rueda sigue
            // protegiendo las referencias dentro de 0..speed_limit.
            const float delta_limit = sin_limites ? speed_limit
                : straight_limit + (speed_limit - straight_limit) * curve_severity;

            // ── Ley de posicion elegida en la pagina ─────────────────────
            // PID y TS usan el camino de salida de siempre (tope en recta,
            // filtro y rampa). Mamdani y LQR se disenaron SIN tope de giro,
            // filtro ni rampa, con la base reducida segun |u| (secciones A4 y
            // B4 del diseno; simulacion 'directo'), y asi se aplican aqui.
            using position_laws::Law;
            const Law law = static_cast<Law>(
                std::clamp(settings.position_law, 0, 3));
            bool direct_path = false;
            float base_factor = 1.0f;
            float raw_delta = 0.0f;
            if (law == Law::FuzzyTS) {
                // Entradas con la misma zona muerta del PID (0.04 y 2 grados),
                // medidas en la camara como en ley_fuzzy_ts.m.
                // >>> SALIDA DEL TS (ley 1) + FF
                raw_delta = std::clamp(
                    position_laws::ts::delta_rpm(image_error, angle_deg, settings.ts) +
                        ff_delta,
                    -delta_limit, delta_limit);
            } else if (law == Law::Mamdani) {
                // e_raw = error normalizado de la camara (e = 1 a 2.4 cm), sin
                // zona muerta, como ley_fuzzy_mamdani.m en el escenario real.
                const auto out = mamdani_.step(
                    effective_line.lateral_error_norm, dt_s, speed_limit,
                    settings.mamdani);
                raw_delta = std::clamp(out.delta_rpm, -speed_limit, speed_limit);
                base_factor = out.base_factor;
                direct_path = true;
            } else if (law == Law::Lqr) {
                // Esta version mide UNA linea ajustada: y = e*semi en la fila de
                // control (por defecto d = 12 cm, semi = 2.4 cm, parametros_posicion.m,
                // escenario real) y phi = angulo de esa linea. Es la rama de
                // ley_lqr.m que usa la fila de control (yv = lat_e, dv = d_e).
                const float phi_rad = std::clamp(
                    effective_line.angle_ref, -60.0f, 60.0f) * (position_laws::PI_F / 180.0f);
                // phi[k-1] (pedido del ingeniero): ley_lqr.h, PhiAnterior.
                const float phi_rad_1 = phi_prev_.next(phi_rad);
                const auto out = lqr_.step(
                    effective_line.lateral_error_norm * settings.lqr.semi_m,
                    settings.lqr.row_m, phi_rad_1, speed_limit, settings.lqr);
                // >>> SALIDA DEL LQR (ley 3): out.u [rad/s] -> out.delta_rpm = u*47.746
                //     y out.base_factor. Se convierte en left/right mas abajo (SALIDA FINAL).
                raw_delta = std::clamp(out.delta_rpm, -speed_limit, speed_limit);
                base_factor = out.base_factor;
                direct_path = true;
            } else {
                // >>> SALIDA DEL PID (ley 0), con anti-windup: ley_pid.h
                raw_delta = pid_.output(error, angle_deg, ff_delta, candidate_integral,
                                        delta_limit, sin_limites,
                                        position_laws::pid::gains_from(settings));
            }
            if (direct_path) {
                // base_ef = base (1 - kv_vel |u|), con la misma rampa de
                // arranque y la misma reduccion durante la prediccion.
                float direct_base = speed_limit * base_factor;
                if (using_prediction) {
                    const float progress = std::clamp(
                        prediction_elapsed_s_ / VISION_PREDICTION_MAX_SECONDS,
                        0.0f, 1.0f);
                    direct_base = std::max(VISION_TEST_MIN_ACTIVE_RPM,
                        direct_base * (1.0f - progress *
                            (1.0f - VISION_PREDICTION_MIN_SPEED_RATIO)));
                }
                base = VISION_TEST_MIN_ACTIVE_RPM +
                    (direct_base - VISION_TEST_MIN_ACTIVE_RPM) * startup_fraction;
                // Mamdani (ley 2) y LQR (ley 3) + FF, con la base final ya calculada
                const float ff_direct = ff_.delta(base);
                raw_delta = std::clamp(raw_delta + ff_direct, -speed_limit, speed_limit);
                pid_ff_rpm_ = ff_direct;
            }
            if (lost_turn_boost) {
                // Al desaparecer la cinta en plena curva, el mismo PID conserva
                // el signo del giro, pero no se permite que ganancias pequenas
                // conviertan el volantazo en una correccion imperceptible.
                const float boost_delta = std::clamp(
                    speed_limit * VISION_LOST_TURN_MIN_DELTA_RATIO,
                    VISION_LOST_TURN_MIN_COMMAND_RPM,
                    VISION_LOST_TURN_MAX_COMMAND_RPM);
                const float direction = last_search_direction_ > 0 ? 1.0f : -1.0f;
                raw_delta = direction * std::max(
                    std::fabs(raw_delta), std::min(boost_delta, delta_limit));
            }

            const float alpha = (direct_path || sin_limites) ? 1.0f
                : curve_severity > 0.25f
                ? VISION_CORNER_FILTER_ALPHA : VISION_DELTA_FILTER_ALPHA;
            filtered_delta_ = (1.0f - alpha) * filtered_delta_ +
                alpha * raw_delta;
            delta = filtered_delta_;

            const bool allow_inner_stop = curve_severity >= 0.55f;
            const float target_left = usable(base + delta, allow_inner_stop);
            const float target_right = usable(
                (base - delta) * VISION_RIGHT_MOTOR_TRIM, allow_inner_stop);
            if (!output_initialized_) {
                last_left_rpm_ = last_right_rpm_ = VISION_TEST_MIN_ACTIVE_RPM;
                output_initialized_ = true;
            }
            const bool fast_recovery_exit = recovery_exit_remaining_s_ > 0.0f;
            const bool fast_turn_response = fast_recovery_exit || lost_turn_boost;
            const float slew = fast_turn_response
                ? VISION_RECOVERY_FAST_SLEW_RPM_S
                : VISION_REFERENCE_SLEW_RPM_S;
            const float change = slew *
                speed_scale * dt_s;
            if (direct_path || sin_limites) {
                left = target_left;     // sin rampa (diseno A4/B4 o PID sin limites)
                right = target_right;
            } else {
                left = approach(last_left_rpm_, target_left, change);
                right = approach(last_right_rpm_, target_right, change);
            }
            // >>> SALIDA FINAL A MOTORES (leyes 0-3): left / right [RPM] =
            //     referencias de velocidad de cada rueda. Rueda izq = base + delta,
            //     der = (base - delta)*trim. main.cpp las envia con set_references().
            last_left_rpm_ = left;
            last_right_rpm_ = right;
            base = 0.5f * (left + right);
            delta = 0.5f * (left - right);
            // Guardar el diferencial final enviado a los RST, después del
            // trim, los límites y la rampa. Esta es la dirección física que
            // debe continuar la recuperación si la cámara pierde la cinta.
            if (real_line_valid) {
                last_commanded_delta_ = delta;
                if (std::fabs(delta) >= VISION_LOST_TURN_MIN_DELTA_RPM)
                    last_search_direction_ = delta > 0.0f ? 1 : -1;
            }
            if (fast_recovery_exit) {
                recovery_exit_remaining_s_ = std::max(
                    0.0f, recovery_exit_remaining_s_-dt_s);
            }
            if (real_line_valid) {
                last_valid_line_ = line;
                recordHistory(line.lateral_error_norm, line.angle_ref);
            }
        } else if (had_valid_line_) {
            // (control_error y lost_turn_boost se fijan mas abajo segun la
            //  direccion de busqueda; aqui habia una asignacion que nunca se leia)
            pid_.clear_dynamics();       // integral y derivada desde cero
            mamdani_.mark_line_lost();   // de_n = 0 en la primera foto al volver
            lqr_.mark_line_lost();       // u_prev = 0 al volver de la busqueda
            phi_prev_.mark_line_lost();  // phi[k-1] no vale tras perder la linea
            if (searching_) {
                recovery_elapsed_s_ += dt_s;
            } else {
                recovery_elapsed_s_ = 0.0f;
                recovery_phase_ = RecoveryPhase::Arc;
                recovery_phase_elapsed_s_ = recovery_stall_elapsed_s_ = 0.0f;
                recovery_exit_remaining_s_ = 0.0f;
                recovery_direction_ = last_search_direction_;
                recovery_initial_sweep_ = true;
                recovery_sweep_elapsed_s_ = 0.0f;
                setRecoveryYawOrigin(telemetry);
            }

            recovery_sweep_elapsed_s_ += dt_s;
            float swept_yaw_deg = 0.0f;
            const bool yaw_available = recoveryYawDegrees(
                telemetry, swept_yaw_deg);
            const float yaw_limit = recovery_initial_sweep_
                ? VISION_RECOVERY_INITIAL_YAW_DEG
                : VISION_RECOVERY_SWEEP_YAW_DEG;
            const float time_limit = recovery_initial_sweep_
                ? VISION_RECOVERY_INITIAL_MAX_S
                : VISION_RECOVERY_SWEEP_MAX_S;
            if ((yaw_available && swept_yaw_deg >= yaw_limit) ||
                (!yaw_available && recovery_sweep_elapsed_s_ >= time_limit)) {
                // Abrir la busqueda: nunca completar vueltas consecutivas
                // hacia el centro de la pista.
                recovery_direction_ = -recovery_direction_;
                recovery_initial_sweep_ = false;
                recovery_sweep_elapsed_s_ = 0.0f;
                setRecoveryYawOrigin(telemetry);
            }
            control_error = (recovery_direction_ > 0 ? 1.0f : -1.0f) *
                VISION_LOST_TURN_VIRTUAL_ERROR;
            lost_turn_boost = true;

            if (recovery_phase_ == RecoveryPhase::Arc) {
                const bool stalled = telemetry && telemetry->valid &&
                    std::fabs(telemetry->left_measured_rpm) <
                        VISION_RECOVERY_STALL_RPM &&
                    std::fabs(telemetry->right_measured_rpm) <
                        VISION_RECOVERY_STALL_RPM &&
                    std::max(std::fabs(telemetry->left_pwm),
                             std::fabs(telemetry->right_pwm)) >=
                        VISION_RECOVERY_STALL_PWM;
                recovery_stall_elapsed_s_ = stalled
                    ? recovery_stall_elapsed_s_+dt_s : 0.0f;
                if (recovery_stall_elapsed_s_ >=
                    VISION_RECOVERY_STALL_SECONDS) {
                    recovery_phase_ = RecoveryPhase::Coast;
                    recovery_phase_elapsed_s_ = 0.0f;
                    recovery_stall_elapsed_s_ = 0.0f;
                }
            } else {
                recovery_phase_elapsed_s_ += dt_s;
                if (recovery_phase_ == RecoveryPhase::Coast &&
                    recovery_phase_elapsed_s_ >=
                        VISION_RECOVERY_COAST_SECONDS) {
                    recovery_phase_ = RecoveryPhase::Kick;
                    recovery_phase_elapsed_s_ = 0.0f;
                } else if (recovery_phase_ == RecoveryPhase::Kick &&
                    recovery_phase_elapsed_s_ >=
                        VISION_RECOVERY_KICK_SECONDS) {
                    recovery_phase_ = RecoveryPhase::Arc;
                    recovery_phase_elapsed_s_ = 0.0f;
                    recovery_stall_elapsed_s_ = 0.0f;
                }
            }

            // Busqueda con arco de RADIO FIJO (VISION_RECOVERY_ARC_RADIUS_CM):
            // la rueda interna se interpola con la Vmax (50 RPM a Vmax=80,
            // 40 RPM a Vmax=300) y la externa se calcula para que el radio
            // de giro no dependa de la velocidad:
            //   R = (D/2)(ext + int)/(ext - int)  ->  ext = int (2R + D)/(2R - D)
            const float recovery_scale = std::clamp(
                (speed_limit - VISION_SPEED_MIN_RPM) /
                (VISION_SPEED_MAX_RPM - VISION_SPEED_MIN_RPM),
                0.0f, 1.0f);
            const float inner =
                VISION_RECOVERY_INNER_RPM_AT_MIN_SPEED + recovery_scale *
                (VISION_RECOVERY_INNER_RPM_AT_MAX_SPEED -
                 VISION_RECOVERY_INNER_RPM_AT_MIN_SPEED);
            const float arc_2r = 2.0f * VISION_RECOVERY_ARC_RADIUS_CM;
            const float outer = std::min(
                inner * (arc_2r + WHEEL_TRACK_CM) /
                        (arc_2r - WHEEL_TRACK_CM),
                VISION_SPEED_MAX_RPM);
            if (recovery_phase_ == RecoveryPhase::Coast) {
                left = right = 0.0f;
            } else if (recovery_phase_ == RecoveryPhase::Kick) {
                const float kick = std::min(
                    VISION_RECOVERY_KICK_RPM, VISION_SPEED_MAX_RPM);
                left = right = kick;
            } else {
                // delta positivo: giro a la derecha (M1 exterior).
                // delta negativo: giro a la izquierda (M2 exterior).
                const float target_left =
                    recovery_direction_ > 0 ? outer : inner;
                const float target_right =
                    recovery_direction_ > 0 ? inner : outer;
                const float change = VISION_RECOVERY_FAST_SLEW_RPM_S *
                    speed_scale * dt_s;
                left = approach(last_left_rpm_,target_left,change);
                right = approach(last_right_rpm_,target_right,change);
            }
            base = 0.5f * (left + right);
            delta = 0.5f * (left - right);
            filtered_delta_ = delta;
            last_left_rpm_ = left;
            last_right_rpm_ = right;
            output_initialized_ = true;
            searching_ = true;
            prediction_active_ = false;
        } else {
            reset();
        }

        float diagnostic_recovery_yaw = 0.0f;
        if (searching_) recoveryYawDegrees(telemetry, diagnostic_recovery_yaw);
        int diagnostic_phase = 0;
        if (recovery_was_active && raw_line_valid && !real_line_valid)
            diagnostic_phase = 5;
        else if (searching_)
            diagnostic_phase = recovery_phase_ == RecoveryPhase::Arc ? 2
                : recovery_phase_ == RecoveryPhase::Coast ? 3 : 4;
        else if (prediction_active_)
            diagnostic_phase = 1;
        const int diagnostic_direction = diagnostic_phase == 0 ? 0
            : (searching_ ? recovery_direction_ : last_search_direction_);
        return {left, right, base, delta, control_error, lost_turn_boost,
                diagnostic_direction, diagnostic_phase,
                diagnostic_recovery_yaw};
    }

    // Telemetria (main.cpp la lee despues de cada step)
    float pid_r_ = 0.0f, pid_y_ = 0.0f;   // ultima r(t) y y(t) del PID (normalizadas)
    float pid_ff_rpm_ = 0.0f;             // ultimo feedforward aplicado [RPM]

private:
    // ── Las leyes (cada una en su archivo) ──
    position_laws::pid::Controller pid_;          // ley 0
    position_laws::mamdani::Controller mamdani_;  // ley 2 (la 1, TS, no tiene estado)
    position_laws::lqr::Controller lqr_;          // ley 3
    position_laws::lqr::PhiAnterior phi_prev_;    // phi[k-1] para la ley 3
    position_laws::ff::Curvature ff_;             // feedforward de curvatura

    enum class RecoveryPhase { Arc, Coast, Kick };

    struct HistorySample {
        float time_s = 0.0f;
        float error = 0.0f;
        float angle = 0.0f;
    };

    void recordHistory(float error, float angle) {
        HistorySample sample{controller_time_s_, error, angle};
        if (history_count_ < VISION_HISTORY_SAMPLES) {
            history_[history_count_++] = sample;
        } else {
            for (int i=1; i<VISION_HISTORY_SAMPLES; ++i)
                history_[i-1] = history_[i];
            history_[VISION_HISTORY_SAMPLES-1] = sample;
        }
    }

    void predictFromHistory(float prediction_time, float& error,
                            float& angle) const {
        const HistorySample& latest = history_[history_count_-1];
        error = latest.error;
        angle = latest.angle;
        if (history_count_ < 2) return;

        // Regresion lineal ponderada: los cuadros recientes tienen mas peso,
        // pero una sola deteccion ruidosa no define toda la trayectoria.
        float weight_sum=0.0f, mean_t=0.0f;
        float mean_error=0.0f, mean_angle=0.0f;
        for (int i=0; i<history_count_; ++i) {
            const float w = static_cast<float>(i+1);
            weight_sum += w;
            mean_t += w*history_[i].time_s;
            mean_error += w*history_[i].error;
            mean_angle += w*history_[i].angle;
        }
        mean_t /= weight_sum;
        mean_error /= weight_sum;
        mean_angle /= weight_sum;
        float denominator=0.0f, numerator_error=0.0f, numerator_angle=0.0f;
        for (int i=0; i<history_count_; ++i) {
            const float w = static_cast<float>(i+1);
            const float dt = history_[i].time_s-mean_t;
            denominator += w*dt*dt;
            numerator_error += w*dt*(history_[i].error-mean_error);
            numerator_angle += w*dt*(history_[i].angle-mean_angle);
        }
        if (denominator < 1.0e-5f) return;
        const float error_slope = std::clamp(
            numerator_error/denominator, -2.0f, 2.0f);
        const float angle_slope = std::clamp(
            numerator_angle/denominator, -120.0f, 120.0f);
        const float horizon = std::clamp(
            prediction_time-latest.time_s, 0.0f,
            VISION_PREDICTION_MAX_SECONDS);
        error = latest.error + error_slope*horizon;
        angle = latest.angle + angle_slope*horizon;
    }

    void compensateWithOdometry(const MotorTelemetry* telemetry,
                                float& error, float& angle) {
        if (!telemetry || !telemetry->valid || telemetry->cpr <= 0) return;
        if (!odometry_origin_valid_ ||
            telemetry->boot_id != odometry_boot_id_ ||
            telemetry->reset_epoch != odometry_reset_epoch_) {
            odometry_origin_valid_ = true;
            odometry_left_origin_ = telemetry->left_count;
            odometry_right_origin_ = telemetry->right_count;
            odometry_boot_id_ = telemetry->boot_id;
            odometry_reset_epoch_ = telemetry->reset_epoch;
            odometry_cpr_ = telemetry->cpr;
            return;
        }
        constexpr float pi = position_laws::PI_F;
        const float cm_per_count = pi*WHEEL_DIAMETER_CM /
            static_cast<float>(std::max(1,odometry_cpr_));
        const float left_cm = static_cast<float>(
            telemetry->left_count-odometry_left_origin_)*cm_per_count;
        const float right_cm = static_cast<float>(
            telemetry->right_count-odometry_right_origin_)*cm_per_count;
        const float forward_cm = std::clamp(
            0.5f*(left_cm+right_cm),
            -VISION_ODOMETRY_MAX_TRAVEL_CM,
            VISION_ODOMETRY_MAX_TRAVEL_CM);
        const float yaw_rad = (right_cm-left_cm)/WHEEL_TRACK_CM;
        const float yaw_deg = std::clamp(
            yaw_rad*180.0f/pi, -VISION_ODOMETRY_MAX_YAW_DEG,
            VISION_ODOMETRY_MAX_YAW_DEG);

        // La referencia virtual se expresa en el sistema del carro: cuando el
        // chasis gira, la orientacion aparente de la linea cambia en sentido
        // opuesto. El avance desplaza lateralmente el punto extrapolado.
        angle -= yaw_deg;
        const float half_width_cm = std::max(
            0.5f*PERSPECTIVE_GROUND_WIDTH_CM, 0.1f);
        error += forward_cm*std::sin(angle*pi/180.0f)/half_width_cm;
    }

    void setRecoveryYawOrigin(const MotorTelemetry* telemetry) {
        recovery_yaw_origin_valid_ = telemetry && telemetry->valid &&
            telemetry->cpr > 0;
        if (!recovery_yaw_origin_valid_) return;
        recovery_left_origin_ = telemetry->left_count;
        recovery_right_origin_ = telemetry->right_count;
        recovery_boot_id_ = telemetry->boot_id;
        recovery_reset_epoch_ = telemetry->reset_epoch;
        recovery_cpr_ = telemetry->cpr;
    }

    bool recoveryYawDegrees(const MotorTelemetry* telemetry,
                            float& yaw_deg) {
        yaw_deg = 0.0f;
        if (!telemetry || !telemetry->valid || telemetry->cpr <= 0) return false;
        if (!recovery_yaw_origin_valid_ ||
            telemetry->boot_id != recovery_boot_id_ ||
            telemetry->reset_epoch != recovery_reset_epoch_ ||
            telemetry->cpr != recovery_cpr_) {
            setRecoveryYawOrigin(telemetry);
            return false;
        }
        constexpr float pi = position_laws::PI_F;
        const float cm_per_count = pi*WHEEL_DIAMETER_CM /
            static_cast<float>(std::max(1,recovery_cpr_));
        const float left_cm = static_cast<float>(
            telemetry->left_count-recovery_left_origin_)*cm_per_count;
        const float right_cm = static_cast<float>(
            telemetry->right_count-recovery_right_origin_)*cm_per_count;
        yaw_deg = std::fabs((left_cm-right_cm)/WHEEL_TRACK_CM) *
            180.0f/pi;
        return std::isfinite(yaw_deg);
    }

    float filtered_delta_ = 0.0f;
    float last_left_rpm_ = 0.0f, last_right_rpm_ = 0.0f;
    float startup_elapsed_s_ = 0.0f, recovery_elapsed_s_ = 0.0f;
    bool output_initialized_ = false, had_valid_line_ = false;
    bool searching_ = false;
    int last_search_direction_ = 1;
    float last_commanded_delta_ = 0.0f;
    float last_control_error_ = 0.0f;
    RecoveryPhase recovery_phase_ = RecoveryPhase::Arc;
    float recovery_phase_elapsed_s_ = 0.0f;
    float recovery_stall_elapsed_s_ = 0.0f;
    float recovery_exit_remaining_s_ = 0.0f;
    bool lost_turn_boost_active_ = false;
    int recovery_direction_ = 1;
    bool recovery_initial_sweep_ = true;
    float recovery_sweep_elapsed_s_ = 0.0f;
    bool recovery_yaw_origin_valid_ = false;
    int64_t recovery_left_origin_ = 0, recovery_right_origin_ = 0;
    uint32_t recovery_boot_id_ = 0, recovery_reset_epoch_ = 0;
    int recovery_cpr_ = 0;
    int reacquire_confirm_count_ = 0;
    std::array<HistorySample,VISION_HISTORY_SAMPLES> history_{};
    int history_count_ = 0;
    float controller_time_s_ = 0.0f;
    float prediction_elapsed_s_ = 0.0f;
    bool prediction_active_ = false;
    float last_virtual_error_ = 0.0f, last_virtual_angle_ = 0.0f;
    int reacquire_blend_remaining_ = 0;
    float blend_start_error_ = 0.0f, blend_start_angle_ = 0.0f;
    LineResult last_valid_line_{};
    bool odometry_origin_valid_ = false;
    int64_t odometry_left_origin_ = 0, odometry_right_origin_ = 0;
    uint32_t odometry_boot_id_ = 0, odometry_reset_epoch_ = 0;
    int odometry_cpr_ = 0;
};

// Nombre anterior de la clase (main.cpp y las pruebas lo siguen usando).
using ClassicPositionPIDController = CoordinadorPosicion;
