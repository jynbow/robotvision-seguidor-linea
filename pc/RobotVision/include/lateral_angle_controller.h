#pragma once
#include "classic_position_pid_controller.h"

// Alias de compatibilidad para codigo y pruebas que aun incluyen el nombre
// anterior. El controlador activo es ClassicPositionPIDController.
using TrackingCommand = PIDTrackingCommand;
using LateralAngleController = ClassicPositionPIDController;

#if 0
#include "config.h"
#include <algorithm>
#include <cmath>

struct TrackingCommand {
    float left_rpm = 0, right_rpm = 0, base_rpm = 0, delta_rpm = 0;
};

// Ley anterior a Pure Pursuit, sin retocar ganancias ni saturaciones.
// Compartida por el carro y los videos guardados.
class LateralAngleController {
public:
    void reset() {
        filtered_delta = 0.0f;
        last_left_rpm = last_right_rpm = 0.0f;
        startup_elapsed_s = 0.0f;
        output_initialized = false;
        had_valid_line = false;
        last_search_direction = 1;
        searching = false;
        recovery_elapsed_s = 0.0f;
    }
    TrackingCommand step(const LineResult& line, bool camera_ok,
                         float dt_s = VISION_TEST_PERIOD_MS / 1000.0f,
                         const PositionControlSettings& settings = {}) {
        float ref_m1 = 0, ref_m2 = 0, base_rpm = 0, delta = 0;
        const float speed_limit = std::clamp(
            settings.speed_limit_rpm,VISION_SPEED_MIN_RPM,VISION_SPEED_MAX_RPM);
        // Vmax solo aumenta la velocidad disponible en recta. Las ganancias y
        // los deltas se mantienen en RPM absolutas para no amplificar el ruido
        // visual ni producir zigzag. La rampa de las referencias sí conserva
        // aproximadamente el mismo tiempo al cambiar Vmax.
        const float speed_scale = speed_limit / VISION_TEST_BASE_RPM;
        const auto usable_reference=[speed_limit](float rpm,
                                                   bool allow_stop=false) {
            rpm=std::clamp(rpm,VISION_TEST_MIN_RPM,speed_limit);
            if(rpm<=0.0f) return 0.0f;
            // En una curva cerrada la rueda interior sí puede detenerse. El
            // hub interpreta una referencia menor de 50 RPM como cero.
            if(allow_stop && rpm<VISION_TEST_MIN_ACTIVE_RPM) return 0.0f;
            // Durante seguimiento no cruzar repetidamente el umbral de la
            // ESP: una referencia positiva siempre queda en la zona estable.
            return std::max(rpm,VISION_TEST_MIN_ACTIVE_RPM);
        };
        const auto approach=[](float current,float target,float maximum_change) {
            return current + std::clamp(target-current,-maximum_change,maximum_change);
        };
        dt_s=std::clamp(dt_s,0.001f,0.25f);
        if (camera_ok && line.detected && !line.scene_obscured && line_values_finite(line)) {
            if(searching) filtered_delta=0.0f;
            searching=false;
            recovery_elapsed_s=0.0f;
            had_valid_line = true;
            // Una zona muerta pequeña evita que el ruido de uno o dos pixeles
            // produzca correcciones opuestas cuando el carro ya está centrado.
            const auto remove_deadband = [](float value, float deadband) {
                const float magnitude = std::fabs(value);
                if (magnitude <= deadband) return 0.0f;
                return std::copysign(magnitude - deadband, value);
            };
            const float lateral_error = remove_deadband(
                line.lateral_error_norm, VISION_LATERAL_DEADBAND);
            const float angle_error = remove_deadband(
                line.angle_ref, VISION_ANGLE_DEADBAND_DEG);

            const float k_lateral = std::clamp(settings.k_lateral, 0.0f, 1000.0f);
            const float k_angle = std::clamp(settings.k_angle, 0.0f, 100.0f);
            const float k_corner = std::clamp(settings.k_corner, 0.0f, 100.0f);
            const float max_delta = std::clamp(
                settings.max_delta_rpm,0.0f,speed_limit);
            const float straight_limit=std::min(
                max_delta,VISION_TEST_MAX_DELTA_RPM);
            const float straight_delta=std::clamp(
                k_lateral*lateral_error+k_angle*angle_error,
                -straight_limit,straight_limit);
            float raw_delta=straight_delta;

            // La anticipación del camino refuerza suavemente un giro próximo.
            float corner_proximity = 0.0f;
            if (line.corner_detected && line.corner_distance_px < 140.0f) {
                corner_proximity = std::clamp(
                    1.0f - line.corner_distance_px / 140.0f, 0.0f, 1.0f);
                raw_delta += k_corner*line.turn_angle_deg*
                    corner_proximity;
            }

            raw_delta = std::clamp(raw_delta,
                                   -max_delta, max_delta);
            const float filter_alpha=corner_proximity>0.0f
                ? VISION_CORNER_FILTER_ALPHA:VISION_DELTA_FILTER_ALPHA;
            filtered_delta =
                (1.0f-filter_alpha)*filtered_delta+filter_alpha*raw_delta;
            delta = filtered_delta;

            // Recordar el lado real de la línea aunque el filtro todavía esté
            // cerca de cero. Positivo=derecha, negativo=izquierda.
            float search_hint=line.lateral_error_px;
            if(std::abs(search_hint)<1.0f &&
               std::abs(line.lateral_error_norm)>=0.01f)
                search_hint=100.0f*line.lateral_error_norm;
            if(std::abs(search_hint)<1.0f) search_hint=line.angle_ref;
            if(std::abs(search_hint)<1.0f) search_hint=line.turn_angle_deg;
            if(std::abs(search_hint)>=1.0f)
                last_search_direction=search_hint>0.0f ? 1:-1;

            // Vmax se usa en recta. Al aproximarse una curva fuerte, la base
            // converge a un valor absoluto seguro independiente de Vmax.
            const float angle_severity = std::clamp(
                std::fabs(angle_error) / VISION_FULL_SLOWDOWN_ANGLE,
                0.0f, 1.0f);
            const float curve_severity = std::max(
                angle_severity, corner_proximity);
            // El valor de la pagina es el maximo permitido por rueda. Se deja
            // espacio para delta, de modo que una correccion no lo sobrepase.
            const float straight_base = std::max(
                VISION_TEST_MIN_ACTIVE_RPM,speed_limit-std::fabs(delta));
            const float curve_base = std::min(straight_base,
                std::max(VISION_TEST_MIN_ACTIVE_RPM,VISION_TEST_CURVE_BASE_RPM));
            const float requested_base = straight_base -
                (straight_base-curve_base)*curve_severity;

            // La ESP solo regula de forma estable desde 50 RPM. Por eso la
            // rampa empieza en ese minimo y tarda 1.5 s en llegar a la base.
            startup_elapsed_s=std::min(
                startup_elapsed_s+dt_s,VISION_START_RAMP_SECONDS);
            const float startup_fraction=std::clamp(
                startup_elapsed_s/VISION_START_RAMP_SECONDS,0.0f,1.0f);
            base_rpm=VISION_TEST_MIN_ACTIVE_RPM+
                (requested_base-VISION_TEST_MIN_ACTIVE_RPM)*startup_fraction;

            // Convención comprobada: M1 izquierda, M2 derecha y delta positivo
            // significa que la línea pide girar hacia la derecha.
            const bool allow_inner_stop=corner_proximity>=0.25f;
            const float target_m1=usable_reference(
                base_rpm+delta,allow_inner_stop);
            const float target_m2=usable_reference(
                (base_rpm-delta)*VISION_RIGHT_MOTOR_TRIM,allow_inner_stop);
            if(!output_initialized) {
                last_left_rpm=last_right_rpm=VISION_TEST_MIN_ACTIVE_RPM;
                output_initialized=true;
            }
            const float maximum_change=
                VISION_REFERENCE_SLEW_RPM_S*speed_scale*dt_s;
            ref_m1=approach(last_left_rpm,target_m1,maximum_change);
            ref_m2=approach(last_right_rpm,target_m2,maximum_change);
            last_left_rpm=ref_m1;
            last_right_rpm=ref_m2;
            base_rpm=0.5f*(ref_m1+ref_m2);
            delta=0.5f*(ref_m1-ref_m2);
        } else if (camera_ok && !line.scene_obscured && had_valid_line) {
            // Al perder la cinta se mantiene el ultimo lado visto hasta
            // encontrarla. El giro empieza con el delta suave de recta y
            // aumenta en rampa hasta el maximo elegido en la pagina. Esto
            // permite completar una U sin aplicar un pivote instantaneo.
            if(searching) recovery_elapsed_s+=dt_s;
            else recovery_elapsed_s=0.0f;
            const float recovery_max=std::clamp(
                settings.max_delta_rpm,0.0f,speed_limit);
            const float recovery_initial=std::min(
                recovery_max,VISION_TEST_MAX_DELTA_RPM);
            const float recovery_fraction=std::clamp(
                recovery_elapsed_s/VISION_RECOVERY_RAMP_SECONDS,0.0f,1.0f);
            const float recovery_amplitude=recovery_initial+
                (recovery_max-recovery_initial)*recovery_fraction;
            const float recovery_delta=recovery_amplitude*
                static_cast<float>(last_search_direction);
            const float recovery_base=std::min(
                VISION_RECOVERY_BASE_RPM,speed_limit);
            const float target_m1=usable_reference(
                recovery_base+recovery_delta,true);
            const float target_m2=usable_reference(
                (recovery_base-recovery_delta)*VISION_RIGHT_MOTOR_TRIM,true);
            const float maximum_change=
                VISION_REFERENCE_SLEW_RPM_S*speed_scale*dt_s;
            ref_m1=approach(last_left_rpm,target_m1,maximum_change);
            ref_m2=approach(last_right_rpm,target_m2,maximum_change);
            base_rpm=0.5f*(ref_m1+ref_m2);
            delta=0.5f*(ref_m1-ref_m2);
            filtered_delta=recovery_delta;
            last_left_rpm=ref_m1;
            last_right_rpm=ref_m2;
            output_initialized=true;
            searching=true;
        } else {
            // Cámara atrasada o lente tapada: STOP.
            filtered_delta = 0.0f;
            had_valid_line = false;
            searching=false;
            last_left_rpm=last_right_rpm=0.0f;
            startup_elapsed_s=0.0f;
            recovery_elapsed_s=0.0f;
            output_initialized=false;
        }

        return {ref_m1, ref_m2, base_rpm, delta};
    }
private:
    float filtered_delta = 0.0f;
    float last_left_rpm = 0.0f;
    float last_right_rpm = 0.0f;
    float startup_elapsed_s = 0.0f;
    float recovery_elapsed_s = 0.0f;
    bool output_initialized = false;
    bool had_valid_line = false;
    int last_search_direction = 1;
    bool searching = false;
};
#endif
