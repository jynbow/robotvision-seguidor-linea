#include "classic_position_pid_controller.h"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

static void check(bool ok,const char* message) {
    if(!ok) throw std::runtime_error(message);
}
static void stopped(const PIDTrackingCommand& c) {
    check(c.left_rpm==0 && c.right_rpm==0,"STOP no es inmediato");
}

int main() {
    try {
        check(VISION_TEST_BASE_RPM==80 && VISION_TEST_CURVE_BASE_RPM==73,
              "Bases suaves");
        check(VISION_SPEED_MIN_RPM==80 && VISION_SPEED_MAX_RPM==300 &&
              VISION_TEST_MAX_DELTA_RPM==6 &&
              VISION_CORNER_MAX_DELTA_RPM==30,"Limites recta/curva");
        check(MANUAL_SPEED_MIN_RPM==180 && MANUAL_SPEED_MAX_RPM==600,
              "Limites ajustables del mando manual");
        check(VISION_DELTA_FILTER_ALPHA==0.35f,"Filtro sin atraso excesivo");
        check(VISION_START_RAMP_SECONDS==1.5f,"Rampa de arranque");
        PositionControlSettings defaults;
        check(defaults.pid_kp==8.0f && defaults.pid_ki==0.50f &&
              defaults.pid_kd==0.25f && defaults.heading_gain==0.10f &&
              defaults.camera_axle_offset_cm==2.0f &&
              defaults.max_delta_rpm==30.0f,
              "Valores iniciales del PID");
        check(defaults.speed_limit_rpm==80.0f,"Limite inicial de velocidad");

        ClassicPositionPIDController controller;
        LineResult line; line.detected=true;
        auto c=controller.step(line,true,0.1f);
        check(c.left_rpm>=50 && c.left_rpm<80,"Inicio M1 desde minimo estable");
        check(c.right_rpm>=50 && c.right_rpm<80,"Inicio M2 desde minimo estable");
        for(int i=0;i<20;++i)c=controller.step(line,true,0.1f);
        check(std::fabs(c.left_rpm-80.0f)<0.01f,"Fin rampa M1");
        check(std::fabs(c.right_rpm-76.8f)<0.01f,"Fin rampa M2 con trim");

        line.lateral_error_norm=1.0f;
        for(int i=0;i<20;++i)c=controller.step(line,true,0.1f);
        check(c.left_rpm>c.right_rpm,"Giro a la derecha");
        check(c.right_rpm>=50,"Rueda interior no salta a cero");

        // Una curva confirmada sí debe superar el delta suave de recta.
        line.corner_detected=true;
        line.turn_angle_deg=90.0f;
        line.angle_ref=35.0f;
        line.corner_distance_px=20.0f;
        for(int i=0;i<20;++i)c=controller.step(line,true,0.1f);
        check(c.delta_rpm>VISION_TEST_MAX_DELTA_RPM,
              "Curva cerrada usa delta ampliado");

        // El ajuste max_delta ya no recorta una curva confirmada. La recta
        // conserva su limite pequeno y las ruedas siguen limitadas por Vmax.
        PositionControlSettings curve_unlimited;
        curve_unlimited.max_delta_rpm=1.0f;
        curve_unlimited.pid_kp=100.0f;
        curve_unlimited.heading_gain=5.0f;
        controller.reset();
        line=LineResult{}; line.detected=true;
        line.lateral_error_norm=1.0f;
        line.angle_ref=45.0f;
        line.corner_detected=true;
        line.corner_distance_px=0.0f;
        for(int i=0;i<20;++i)
            c=controller.step(line,true,0.1f,curve_unlimited);
        check(std::fabs(c.delta_rpm)>30.0f,
              "Curva puede usar todo el diferencial disponible");
        check(c.left_rpm<=curve_unlimited.speed_limit_rpm &&
              c.right_rpm<=curve_unlimited.speed_limit_rpm,
              "Curva ilimitada respeta Vmax de las ruedas");

        controller.reset();
        line.corner_detected=false;
        line.turn_angle_deg=0.0f;
        line.angle_ref=0.0f;
        line.corner_distance_px=0.0f;
        line.lateral_error_norm=-1.0f;
        for(int i=0;i<20;++i)c=controller.step(line,true,0.1f);
        check(c.left_rpm<c.right_rpm,"Giro a la izquierda");
        check(c.left_rpm>=50,"Rueda interior izquierda no salta a cero");
        const float last_commanded_turn=c.delta_rpm;

        line.detected=false;
        c=controller.step(line,true,0.1f);
        check(c.lost_turn_boost,
              "Perdida durante giro activa el volantazo");
        check(std::fabs(c.control_error_norm)>=0.9f,
              "PID recibe error virtual grande al perder la curva");
        check(c.delta_rpm*last_commanded_turn>0.0f &&
              std::fabs(c.delta_rpm)>std::fabs(last_commanded_turn),
              "Volantazo aumenta el giro en el mismo sentido");
        check(c.left_rpm>=0 && c.right_rpm>=0,
              "Prediccion inicial conserva avance");
        bool forward_arc_seen=false;
        for(int i=0;i<30;++i) {
            c=controller.step(line,true,0.1f);
            check(c.left_rpm>=0.0f && c.right_rpm>=0.0f &&
                  c.left_rpm<=VISION_SPEED_MAX_RPM &&
                  c.right_rpm<=VISION_SPEED_MAX_RPM,
                  "Recuperacion en arco nunca invierte ruedas");
            if(i>8) check(c.delta_rpm*last_commanded_turn>0.0f,
                          "Recuperacion conserva el giro realmente ordenado");
            // Arco de radio fijo (config.h, cambio 2026-11-19): interna 50 RPM
            // a Vmax baja y externa = int (2R + D)/(2R - D). Antes era 50/80.
            const float arc_2r = 2.0f * VISION_RECOVERY_ARC_RADIUS_CM;
            const float arc_outer = 50.0f * (arc_2r + WHEEL_TRACK_CM) /
                                    (arc_2r - WHEEL_TRACK_CM);
            if(std::fabs(c.left_rpm-50.0f)<0.1f &&
               std::fabs(c.right_rpm-arc_outer)<0.1f)
                forward_arc_seen=true;
        }
        check(forward_arc_seen,
              "Busqueda izquierda usa ambas ruedas hacia delante");

        // Regresión de la prueba real: la línea estaba a la derecha y el
        // diferencial finalmente ordenado era positivo, pero angle_ref tenía
        // signo negativo. Al perder la cinta no debe invertirse la búsqueda.
        PositionControlSettings opposite_angle=defaults;
        opposite_angle.pid_kp=0.1f;
        opposite_angle.pid_ki=0.0f;
        opposite_angle.pid_kd=0.0f;
        opposite_angle.heading_gain=0.0f;
        controller.reset();
        line=LineResult{};
        line.detected=true;
        line.lateral_error_norm=0.72f;
        line.angle_ref=-100.0f;
        for(int i=0;i<20;++i)
            c=controller.step(line,true,0.1f,opposite_angle);
        const float positive_command_before_loss=c.delta_rpm;
        check(positive_command_before_loss>VISION_LOST_TURN_MIN_DELTA_RPM,
              "Precondicion: orden fisica positiva con angulo opuesto");
        line.detected=false;
        c=controller.step(line,true,0.1f,opposite_angle);
        check(c.lost_turn_boost && c.control_error_norm>0.0f &&
              c.delta_rpm>0.0f,
              "Perdida conserva orden fisica y no el signo opuesto del angulo");

        // El trim del motor derecho puede dejar un diferencial final positivo
        // aunque el error lateral pida corregir a la izquierda. La recuperacion
        // debe recordar el error de posicion y no ese sesgo de calibracion.
        PositionControlSettings trim_conflict=defaults;
        trim_conflict.pid_kp=0.1f;
        trim_conflict.pid_ki=0.0f;
        trim_conflict.pid_kd=0.0f;
        trim_conflict.heading_gain=0.0f;
        controller.reset();
        line=LineResult{};
        line.detected=true;
        line.lateral_error_norm=-0.70f;
        for(int i=0;i<20;++i)
            c=controller.step(line,true,0.1f,trim_conflict);
        check(c.delta_rpm>0.0f && c.control_error_norm<0.0f,
              "Precondicion: trim y error tienen signos opuestos");
        line.detected=false;
        c=controller.step(line,true,0.1f,trim_conflict);
        check(c.lost_turn_boost && c.control_error_norm<0.0f &&
              c.delta_rpm<0.0f,
              "Recuperacion sigue el error y no el signo producido por el trim");

        // La busqueda no puede completar vueltas indefinidas hacia el centro.
        // Tras 75 grados medidos por encoder debe abrir el barrido al lado
        // contrario, y una deteccion aislada no debe cancelar la maniobra.
        MotorTelemetry sweep_telemetry;
        sweep_telemetry.valid=true;
        sweep_telemetry.cpr=140;
        sweep_telemetry.boot_id=7;
        sweep_telemetry.reset_epoch=3;
        sweep_telemetry.left_count=0;
        sweep_telemetry.right_count=0;
        controller.reset();
        line=LineResult{};
        line.detected=true;
        line.lateral_error_norm=0.8f;
        for(int i=0;i<20;++i)
            c=controller.step(line,true,0.1f,defaults,&sweep_telemetry);
        line.detected=false;
        for(int i=0;i<9;++i)
            c=controller.step(line,true,0.1f,defaults,&sweep_telemetry);
        check(c.control_error_norm>0.0f,
              "Busqueda inicia en el ultimo sentido correcto");
        sweep_telemetry.left_count=360;
        c=controller.step(line,true,0.1f,defaults,&sweep_telemetry);
        check(c.control_error_norm<0.0f && c.delta_rpm<0.0f,
              "Barrido abre al superar el limite angular");

        line.detected=true;
        c=controller.step(line,true,0.05f,defaults,&sweep_telemetry);
        check(c.lost_turn_boost,
              "Un solo cuadro no confirma la recuperacion");
        c=controller.step(line,true,0.05f,defaults,&sweep_telemetry);
        check(c.lost_turn_boost,
              "Dos cuadros aun mantienen la busqueda");
        c=controller.step(line,true,0.05f,defaults,&sweep_telemetry);
        check(!c.lost_turn_boost,
              "Tres cuadros consecutivos confirman la linea");

        // La recuperacion hibrida conserva una tendencia de varios cuadros,
        // no solamente el signo de la ultima deteccion.
        controller.reset();
        line=LineResult{}; line.detected=true;
        for(int i=0;i<VISION_HISTORY_SAMPLES;++i) {
            line.lateral_error_norm=0.04f*static_cast<float>(i);
            line.angle_ref=2.0f*static_cast<float>(i);
            c=controller.step(line,true,0.05f,defaults);
        }
        const float turn_before_loss=c.delta_rpm;
        line.detected=false;
        for(int i=0;i<4;++i) {
            c=controller.step(line,true,0.05f,defaults);
            check(c.delta_rpm*turn_before_loss>0.0f,
                  "Prediccion conserva la trayectoria reciente");
            check(std::isfinite(c.left_rpm)&&std::isfinite(c.right_rpm),
                  "Prediccion produce referencias finitas");
        }

        // Las cuentas de encoder pueden corregir la referencia virtual sin
        // romper los limites ni depender de PWM abierto.
        MotorTelemetry odometry;
        odometry.valid=true; odometry.cpr=140;
        odometry.boot_id=1; odometry.reset_epoch=1;
        c=controller.step(line,true,0.05f,defaults,&odometry);
        odometry.left_count+=20;
        odometry.right_count+=45;
        c=controller.step(line,true,0.05f,defaults,&odometry);
        check(std::isfinite(c.left_rpm)&&std::isfinite(c.right_rpm),
              "Compensacion por encoder es finita");
        check(c.left_rpm>=0&&c.left_rpm<=VISION_SPEED_MAX_RPM &&
              c.right_rpm>=0&&c.right_rpm<=VISION_SPEED_MAX_RPM,
              "Compensacion por encoder respeta limites");

        // Al agotar la prediccion entra a la busqueda fuerte conservando el
        // ultimo sentido realmente mandado.
        for(int i=0;i<20;++i)c=controller.step(line,true,0.05f,defaults);
        check(c.delta_rpm*turn_before_loss>0.0f,
              "Busqueda fuerte conserva el sentido previsto");
        // Arco de radio fijo (config.h 2026-11-19): ext = int (2R + D)/(2R - D)
        const auto arc_outer_for = [](float inner) {
            const float arc_2r = 2.0f * VISION_RECOVERY_ARC_RADIUS_CM;
            return std::min(inner * (arc_2r + WHEEL_TRACK_CM) /
                            (arc_2r - WHEEL_TRACK_CM), VISION_SPEED_MAX_RPM);
        };
        check(std::fabs(c.left_rpm-arc_outer_for(50.0f))<0.1f &&
              std::fabs(c.right_rpm-50.0f)<0.1f,
              "Busqueda derecha usa arco de radio fijo con Vmax minima");

        // La rueda interna llega a 40 RPM cuando Vmax es 300 RPM.
        PositionControlSettings maximum_speed=defaults;
        maximum_speed.speed_limit_rpm=VISION_SPEED_MAX_RPM;
        controller.reset();
        line=LineResult{}; line.detected=true;
        line.lateral_error_norm=0.8f; line.angle_ref=20.0f;
        for(int i=0;i<20;++i)c=controller.step(line,true,0.05f,maximum_speed);
        line.detected=false;
        for(int i=0;i<30;++i)c=controller.step(line,true,0.05f,maximum_speed);
        const float outer_max = arc_outer_for(40.0f);
        check((std::fabs(c.left_rpm-outer_max)<0.1f &&
               std::fabs(c.right_rpm-40.0f)<0.1f) ||
              (std::fabs(c.left_rpm-40.0f)<0.1f &&
               std::fabs(c.right_rpm-outer_max)<0.1f),
              "Busqueda usa arco de radio fijo con Vmax maxima");

        // Un atasco real (RPM casi cero y PWM saturado) debe producir primero
        // una pausa corta y luego un impulso recto en las dos ruedas.
        odometry.left_measured_rpm=odometry.right_measured_rpm=0.0f;
        odometry.left_pwm=odometry.right_pwm=255.0f;
        bool saw_coast=false, saw_kick=false;
        for(int i=0;i<30;++i) {
            c=controller.step(line,true,0.05f,defaults,&odometry);
            if(c.left_rpm==0.0f && c.right_rpm==0.0f) saw_coast=true;
            if(c.left_rpm>=VISION_RECOVERY_KICK_RPM &&
               c.right_rpm>=VISION_RECOVERY_KICK_RPM) saw_kick=true;
        }
        check(saw_coast,"Atasco libera brevemente el puente");
        check(saw_kick,"Atasco aplica impulso recto");

        // La primera medicion al reencontrar la cinta se mezcla durante unos
        // cuadros para evitar un salto instantaneo de lado.
        line.detected=true;
        line.lateral_error_norm=-0.8f;
        line.angle_ref=-25.0f;
        const auto first_reacquired=controller.step(line,true,0.05f,defaults);
        check(first_reacquired.left_rpm>=0.0f &&
              first_reacquired.right_rpm>=0.0f,
              "Reencuentro cancela cualquier maniobra especial");

        PositionControlSettings limited=defaults;
        limited.speed_limit_rpm=120.0f;
        controller.reset(); line=LineResult{}; line.detected=true;
        line.lateral_error_norm=1.0f;
        for(int i=0;i<30;++i)c=controller.step(line,true,0.1f,limited);
        check(c.left_rpm<=120.0f && c.right_rpm<=120.0f,
              "Limite de velocidad configurable");

        // A mayor Vmax aumenta la velocidad de recta, no la sensibilidad del
        // control visual. Esto evita amplificar el zigzag por latencia.
        controller.reset(); line=LineResult{}; line.detected=true;
        line.lateral_error_norm=1.0f;
        for(int i=0;i<30;++i)c=controller.step(line,true,0.1f,defaults);
        const float delta_at_80=c.delta_rpm;
        PositionControlSettings faster=defaults;
        faster.speed_limit_rpm=160.0f;
        controller.reset(); line=LineResult{}; line.detected=true;
        line.lateral_error_norm=1.0f;
        for(int i=0;i<30;++i)c=controller.step(line,true,0.1f,faster);
        check(c.base_rpm>130.0f,"Vmax aumenta la velocidad de recta");
        check(std::fabs(c.delta_rpm-delta_at_80)<3.0f,
              "Vmax no multiplica la correccion de recta");
        check(c.left_rpm<=160.0f && c.right_rpm<=160.0f,
              "Vmax limita ambas ruedas");

        // La misma Vmax alta debe frenar al confirmar una curva y conservar
        // un delta mayor que el permitido durante una recta.
        line.corner_detected=true;
        line.turn_angle_deg=90.0f;
        line.angle_ref=35.0f;
        line.corner_distance_px=20.0f;
        for(int i=0;i<30;++i)c=controller.step(line,true,0.1f,faster);
        check(c.base_rpm<110.0f,"Curva reduce la velocidad aunque Vmax sea alta");
        check(std::fabs(c.delta_rpm)>VISION_TEST_MAX_DELTA_RPM,
              "Curva conserva autoridad de giro independiente");

        PositionControlSettings aggressive=defaults;
        aggressive.pid_kp=500.0f;
        aggressive.pid_ki=200.0f;
        aggressive.pid_kd=50.0f;
        aggressive.heading_gain=10.0f;
        aggressive.camera_axle_offset_cm=10.0f;
        aggressive.max_delta_rpm=120.0f;
        controller.reset(); line=LineResult{}; line.detected=true;
        line.lateral_error_norm=1.0f; line.angle_ref=45.0f;
        for(int i=0;i<30;++i)c=controller.step(line,true,0.1f,aggressive);
        check(std::isfinite(c.left_rpm) && std::isfinite(c.right_rpm),
              "Ganancias grandes producen una salida finita");
        check(c.left_rpm<=80.0f && c.right_rpm<=80.0f,
              "Ganancias grandes respetan la velocidad maxima");

        const auto camera_loss=controller.step(line,false,0.1f);
        check(camera_loss.lost_turn_boost &&
              std::fabs(camera_loss.control_error_norm)>=0.9f,
              "Caida de camara conserva error virtual tras ver la linea");
        check(camera_loss.left_rpm>0.0f || camera_loss.right_rpm>0.0f,
              "Caida de camara no borra la referencia de recuperacion");
        controller.reset();
        stopped(controller.step(LineResult{},false,0.1f));
        line=LineResult{}; line.detected=true; line.scene_obscured=true;
        stopped(controller.step(line,true,0.1f));
        line.scene_obscured=false;
        line.angle_ref=std::numeric_limits<float>::quiet_NaN();
        stopped(controller.step(line,true,0.1f));

        controller.reset();
        for(int i=0;i<1000;++i) {
            line=LineResult{}; line.detected=true;
            line.lateral_error_norm=(i%31-15)*0.1f;
            line.angle_ref=(i%181)-90.0f;
            line.corner_detected=(i%2)==0;
            line.turn_angle_deg=(i%3?90.0f:-90.0f);
            line.corner_distance_px=static_cast<float>(i%200);
            c=controller.step(line,true,0.04f);
            check(std::isfinite(c.left_rpm)&&std::isfinite(c.right_rpm),"Salida finita");
            check(c.left_rpm>=0&&c.left_rpm<=VISION_SPEED_MAX_RPM,"Limite M1");
            check(c.right_rpm>=0&&c.right_rpm<=VISION_SPEED_MAX_RPM,"Limite M2");
        }
        std::cout<<"OK: rampa, seguimiento suave, recuperacion y STOP\n";
        return 0;
    } catch(const std::exception& ex) {
        std::cerr<<ex.what()<<"\n";
        return 1;
    }
}
