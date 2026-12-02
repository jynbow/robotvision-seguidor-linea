#pragma once
// =============================================================================
// config.h  —  Constantes globales y estructuras del sistema Robot Vision
// =============================================================================

#include "position_laws.h"
#include "controladores/lqr_pose_params.h"
#include <string>
#include <atomic>
#include <mutex>
#include <vector>
#include <cstdint>
#include <cmath>
#include <initializer_list>

// ─── RED ──────────────────────────────────────────────────────────────────────
inline constexpr const char* CAM_IP          = "192.168.4.50";  // IP fija ESP32-S3 CAM
inline constexpr const char* CAM_STREAM_URL  = "http://192.168.4.50:81/stream";
inline constexpr const char* MOTOR_ESP_IP    = "192.168.4.1";   // IP ESP32 Motor (AP)
inline constexpr uint16_t    MOTOR_UDP_PORT  = 4210;            // Puerto UDP en ESP32 Motor
inline constexpr uint16_t    MOTOR_TELEMETRY_UDP_PORT = 4211;  // Muestras encoder/RPM/PWM a 50 Hz
inline constexpr uint16_t    WEB_SERVER_PORT = 8081;            // Puerto del servidor HTTP local

// ─── VISIÓN ───────────────────────────────────────────────────────────────────
inline constexpr int   PROC_WIDTH          = 320;   // Igual al ancho QVGA recibido de la ESP32-CAM
inline constexpr int   PROC_HEIGHT         = 240;   // Igual al alto QVGA recibido de la ESP32-CAM
inline constexpr int   CAMERA_EFFECTIVE_FPS = 33;   // Medición real estable: 33-34 FPS
inline constexpr int   CAMERA_FRAME_PERIOD_MS = 1000 / CAMERA_EFFECTIVE_FPS; // 30 ms
inline constexpr int   UI_BROADCAST_PERIOD_MS = 20; // también transporta telemetría de motor a 50 Hz
inline constexpr bool  ROTATE_FRAME_180    = false; // La orientación ya se corrige en la ESP32-CAM
inline constexpr int   ROI_TOP_PERCENT     = 30;    // ROI usada antes de rectificar la perspectiva
inline constexpr int   BINARY_THRESH       = 75;    // Umbral de binarización inversa
inline constexpr int   LOCAL_CONTRAST      = 0;     // CLAHE: 0 desactiva; 1..30 aumenta contraste local
inline constexpr int   OPENING_SIZE        = 0;     // Limpieza de puntos aislados
inline constexpr int   CLOSING_SIZE        = 0;     // Relleno de huecos, reescalado para 320x240
inline constexpr int   BLUR_KERNEL_SIZE    = 5;     // Suavizado antes de binarizar (impar)
inline constexpr int   MIN_LINE_AREA_PX    = 500;   // 800 px a 400x300, reescalados por área a QVGA
inline constexpr int   MIN_LINE_THICKNESS_PX = 10; // 12 px a 400x300, reescalados a QVGA
inline constexpr float LOOKAHEAD_Y_RATIO   = 0.82f; // Fila azul conservada como referencia visual
inline constexpr float PATH_LOOKAHEAD_CM   = 25.0f; // Distancia radial desde el eje, no desde la imagen
// La distancia elegida en la pagina se conserva completa en recta. Al detectar
// una curva cercana se reduce gradualmente para que el objetivo permanezca
// sobre la cinta en vez de cortar la esquina con una diagonal larga.
inline constexpr float DYNAMIC_LOOKAHEAD_MIN_RATIO = 0.45f;
inline constexpr float DYNAMIC_LOOKAHEAD_TURN_START_DEG = 15.0f;
inline constexpr float DYNAMIC_LOOKAHEAD_FULL_TURN_DEG = 75.0f;
inline constexpr float LOCAL_HEADING_HALF_WINDOW_PX = 12.0f;
// Seleccion de contorno: combina tamano, continuidad entre cuadros y cercania
// al carro. No modifica el umbral ni la morfologia de la imagen.
inline constexpr float CONTOUR_SCORE_AREA_WEIGHT = 0.50f;
inline constexpr float CONTOUR_SCORE_TEMPORAL_WEIGHT = 0.35f;
inline constexpr float CONTOUR_SCORE_NEAR_WEIGHT = 0.15f;
inline constexpr float CONTOUR_TEMPORAL_DISTANCE_PX = 80.0f;
inline constexpr int   CONTOUR_MEMORY_MAX_MISSES = 8;
inline constexpr float MIN_PATH_LENGTH_PX  = 28.0f; // 35 px a 400x300, reescalados a QVGA
inline constexpr float CORNER_THRESHOLD_DEG = 35.0f; // Cambio de rumbo que se considera giro
inline constexpr float REFERENCE_ANGLE     = 90.0f; // Línea vertical = alineada con el carro
inline constexpr int   JPEG_QUALITY        = 70;    // Calidad JPEG para envío WebSocket

// Perspectiva de piso calibrada con la imagen QVGA del carro. El trapecio
// encierra la zona útil de pista y se convierte en una vista cenital 320x240.
// Si cambia físicamente la inclinación/altura de la cámara hay que recalibrar.
inline constexpr bool  ENABLE_PERSPECTIVE  = true;
inline constexpr float PERSPECTIVE_TOP_Y   = 130.0f;
inline constexpr float PERSPECTIVE_TOP_LEFT_X  = 74.0f;
inline constexpr float PERSPECTIVE_TOP_RIGHT_X = 220.0f;
inline constexpr float PERSPECTIVE_BOTTOM_LEFT_X  = 0.0f;
inline constexpr float PERSPECTIVE_BOTTOM_RIGHT_X = 319.0f;

// Hough se calcula por separado en la mitad cercana y lejana. El solapamiento
// permite unir ambos tramos en una esquina sin ajustar una diagonal global.
inline constexpr float HOUGH_SPLIT_RATIO   = 0.55f;
inline constexpr float HOUGH_OVERLAP_RATIO = 0.12f;
inline constexpr int   HOUGH_THRESHOLD     = 10;
inline constexpr int   HOUGH_MIN_LENGTH_PX = 16;
inline constexpr int   HOUGH_MAX_GAP_PX    = 14;

// Calibracion aproximada del suelo, medida en los bordes de la vista procesada
// actual (incluye ROI_TOP_PERCENT). Suelo plano, lente centrada y sin giro lateral.
inline constexpr float CAMERA_HEIGHT_CM = 5.0f;
// El centro de control del carro (eje de las ruedas) está 2 cm detrás de la
// cámara. El PID extrapola lateralmente la línea hasta ese punto.
inline constexpr float CAMERA_AXLE_OFFSET_CM = 2.0f;
inline constexpr float GROUND_NEAR_CM = 18.5f;
inline constexpr float GROUND_FAR_CM = 34.5f;
inline constexpr float GROUND_NEAR_WIDTH_CM = 8.0f; // 4 cm a cada lado, abajo
inline constexpr float WHEEL_TRACK_CM = 10.1f; // centro a centro
inline constexpr float WHEEL_DIAMETER_CM = 2.0f;
inline constexpr int MIN_LOOKAHEAD_CM = 19;
inline constexpr int MAX_LOOKAHEAD_CM = 34;
inline constexpr float MAX_LINE_MASK_FRACTION = 0.95f; // Sin fondo no hay pista localizable

// ─── CONTROL UDP ──────────────────────────────────────────────────────────────
// Formatos enviados a la ESP32 Motor:
//   SPD:<RPM_M1>:<RPM_M2>           visión y control manual con RST
//   CMD:STOP:0:0                     parada inmediata y liberación de fallas
// La pagina puede aumentar la velocidad manual, pero el minimo reproduce
// exactamente el mando anterior: 180 RPM en recta y 100/180 RPM al girar.
inline constexpr float MANUAL_STRAIGHT_RPM = 180.0f;
inline constexpr float MANUAL_INNER_RPM    = 100.0f;
inline constexpr float MANUAL_OUTER_RPM    = 180.0f;
inline constexpr float MANUAL_SPEED_MIN_RPM = MANUAL_STRAIGHT_RPM;
inline constexpr float MANUAL_SPEED_MAX_RPM = 600.0f;
inline constexpr float MANUAL_TURN_INNER_RATIO =
    MANUAL_INNER_RPM / MANUAL_OUTER_RPM;
inline constexpr const char* CMD_FORWARD  = "SPD:180:180";
inline constexpr const char* CMD_BACKWARD = "SPD:-180:-180";
inline constexpr const char* CMD_LEFT     = "SPD:100:180";
inline constexpr const char* CMD_RIGHT    = "SPD:180:100";
inline constexpr const char* CMD_STOP     = "CMD:STOP:0:0";

// ─── PRIMERA PRUEBA DE LAZO CERRADO ─────────────────────────────────────────
// La visión no envía PWM. Envía referencias de velocidad independientes:
//   M1 (rueda izquierda) = V_TEST + deltaV
//   M2 (rueda derecha)   = V_TEST - deltaV
// Son valores deliberadamente conservadores para verificar el cierre del lazo
// con las ruedas levantadas antes de identificar los motores.
inline constexpr int   VISION_TEST_PERIOD_MS        = CAMERA_FRAME_PERIOD_MS;
inline constexpr int   VISION_TEST_MAX_DURATION_S   = 0; // 0: activo hasta STOP
inline constexpr float VISION_TEST_BASE_RPM         = 80.0f;
inline constexpr float VISION_TEST_CURVE_BASE_RPM   = 73.0f;
inline constexpr float VISION_TEST_MIN_RPM          = 0.0f;
inline constexpr float VISION_TEST_MIN_ACTIVE_RPM   = 50.0f;
// 80 RPM es el minimo seleccionable y conserva el comportamiento probado.
// Al aumentarlo solo sube la velocidad en recta: el control visual conserva
// ganancias y deltas absolutos, y frena de nuevo al confirmar una curva.
inline constexpr float VISION_SPEED_MIN_RPM         = VISION_TEST_BASE_RPM;
inline constexpr float VISION_SPEED_MAX_RPM         = 300.0f;
inline constexpr float VISION_TEST_MAX_RPM          = VISION_SPEED_MAX_RPM;
// En recta se conserva una correccion pequena para no reintroducir zigzag.
// Las curvas confirmadas y la recuperacion pueden usar un delta mayor.
inline constexpr float VISION_TEST_MAX_DELTA_RPM    = 6.0f;
inline constexpr float VISION_CORNER_MAX_DELTA_RPM = 30.0f;
inline constexpr float VISION_TEST_K_LATERAL        = 8.0f;  // RPM por error normalizado
inline constexpr float VISION_TEST_K_ANGLE          = 0.10f; // RPM por grado
inline constexpr float VISION_RECOVERY_OUTER_RPM    = 73.0f; // busqueda proporcional al perder la linea
// Compensacion inicial para el motor derecho nuevo. Ajustar con
//  referencia_deseada / RPM_derecha_promedio si la desviacion persiste.
inline constexpr float VISION_RIGHT_MOTOR_TRIM      = 0.96f;
inline constexpr float VISION_LATERAL_DEADBAND      = 0.04f; // evita corregir ruido cerca del centro
inline constexpr float VISION_ANGLE_DEADBAND_DEG    = 2.0f;
inline constexpr float VISION_FULL_SLOWDOWN_ANGLE   = 35.0f;
// Filtrado fuerte para evitar correcciones alternadas cuando el video llega
// con latencia o con una tasa de cuadros menor que la nominal.
inline constexpr float VISION_DELTA_FILTER_ALPHA    = 0.35f;
inline constexpr float VISION_CORNER_FILTER_ALPHA   = 0.60f;
// Arranque desde la velocidad minima estable hasta la base solicitada.
inline constexpr float VISION_START_RAMP_SECONDS    = 1.5f;
// Limita el cambio entre referencias sin agregar el gran atraso de un filtro fuerte.
inline constexpr float VISION_REFERENCE_SLEW_RPM_S  = 80.0f;
inline constexpr float VISION_RECOVERY_BASE_RPM     = 60.0f;
inline constexpr float VISION_RECOVERY_RAMP_SECONDS = 1.20f;
// Busqueda fuerte sin invertir ruedas: ambas avanzan formando un arco. Si los
// encoders confirman un atasco con PWM alto, se libera el puente brevemente y
// se aplica un impulso recto para vencer la friccion del pivote.
// Arco de busqueda de RADIO FIJO (cambio 2026-11-19). Antes el arco era
// 80/50 RPM a Vmax=80 y 90/40 RPM a Vmax=300: con la trocha de 10.1 cm eso da
// R = (D/2)(ext+int)/(ext-int) = 21.9 cm a baja velocidad, mas abierto que los
// arcos de 20 cm de la pista, y el carro pasaba por fuera sin encontrar la
// cinta. Ahora la rueda interna sigue interpolandose entre 50 y 40 RPM (no
// puede bajar del minimo con el que el hub regula) y la externa se calcula
// para que el radio sea siempre VISION_RECOVERY_ARC_RADIUS_CM:
//     ext = int (2R + D)/(2R - D)     ->  con R = 12 cm: ext = 2.45 int
//     int = 50 -> ext = 123 RPM ;  int = 40 -> ext = 98 RPM
// (simulacion: carpeta control\lazo de posicion, guia 00, ecuacion R2).
inline constexpr float VISION_RECOVERY_INNER_RPM_AT_MIN_SPEED = 50.0f;
inline constexpr float VISION_RECOVERY_INNER_RPM_AT_MAX_SPEED = 40.0f;
inline constexpr float VISION_RECOVERY_ARC_RADIUS_CM          = 12.0f;
inline constexpr float VISION_RECOVERY_FAST_SLEW_RPM_S = 400.0f;
inline constexpr float VISION_RECOVERY_STALL_RPM = 5.0f;
inline constexpr float VISION_RECOVERY_STALL_PWM = 230.0f;
inline constexpr float VISION_RECOVERY_STALL_SECONDS = 0.35f;
inline constexpr float VISION_RECOVERY_COAST_SECONDS = 0.10f;
inline constexpr float VISION_RECOVERY_KICK_RPM = 120.0f;
inline constexpr float VISION_RECOVERY_KICK_SECONDS = 0.25f;
inline constexpr float VISION_RECOVERY_EXIT_SECONDS = 0.35f;
// Recuperacion hibrida: durante una perdida corta se extrapolan las ultimas
// detecciones y el mismo PID sigue guiando el carro. Si la cinta no reaparece,
// se pasa a la busqueda fuerte hacia el ultimo giro realmente ordenado.
inline constexpr int   VISION_HISTORY_SAMPLES           = 10;
inline constexpr int   VISION_HISTORY_MIN_SAMPLES       = 4;
inline constexpr float VISION_PREDICTION_MAX_SECONDS    = 0.70f;
inline constexpr float VISION_PREDICTION_MIN_SPEED_RATIO= 0.72f;
inline constexpr int   VISION_REACQUIRE_BLEND_FRAMES    = 4;
// Una deteccion aislada durante la busqueda puede ser un reflejo. La cinta se
// considera recuperada solo cuando aparece en varios cuadros consecutivos.
inline constexpr int   VISION_RECOVERY_CONFIRM_FRAMES   = 3;
// Limites angulares del barrido medidos con los encoders. Primero se conserva
// el ultimo giro; si la cinta no aparece se abre hacia el lado contrario. Los
// barridos siguientes alternan sin permitir una vuelta completa hacia dentro.
inline constexpr float VISION_RECOVERY_INITIAL_YAW_DEG  = 75.0f;
inline constexpr float VISION_RECOVERY_SWEEP_YAW_DEG    = 150.0f;
inline constexpr float VISION_RECOVERY_INITIAL_MAX_S    = 5.0f;
inline constexpr float VISION_RECOVERY_SWEEP_MAX_S      = 9.0f;
// Si la línea desaparece mientras ya se estaba ordenando un giro, el PID no
// recibe error cero: usa temporalmente un error virtual grande con el mismo
// signo para cerrar la curva y volver a meter la cinta en el campo de visión.
inline constexpr float VISION_LOST_TURN_MIN_DELTA_RPM   = 0.5f;
inline constexpr float VISION_LOST_TURN_MIN_ANGLE_DEG   = 2.0f;
inline constexpr float VISION_LOST_TURN_VIRTUAL_ERROR   = 1.5f;
inline constexpr float VISION_LOST_TURN_VIRTUAL_ANGLE_DEG = 45.0f;
// El error virtual sigue pasando por el PID, pero durante la perdida se exige
// una orden diferencial perceptible: 40 RPM a Vmax=80, creciendo hasta un
// maximo de 90 RPM. Esto evita que ganancias pequenas anulen la recuperacion.
inline constexpr float VISION_LOST_TURN_MIN_DELTA_RATIO = 0.50f;
inline constexpr float VISION_LOST_TURN_MIN_COMMAND_RPM = 40.0f;
inline constexpr float VISION_LOST_TURN_MAX_COMMAND_RPM = 90.0f;
inline constexpr float VISION_ODOMETRY_MAX_TRAVEL_CM    = 20.0f;
inline constexpr float VISION_ODOMETRY_MAX_YAW_DEG      = 90.0f;

// PID clásico del lazo exterior. Su salida es delta RPM; los RST de la ESP32
// siguen cerrando el lazo de velocidad independiente de cada rueda.
inline constexpr float POSITION_PID_KP_DEFAULT       = 8.0f;
inline constexpr float POSITION_PID_KI_DEFAULT       = 0.50f;
inline constexpr float POSITION_PID_KD_DEFAULT       = 0.25f;
inline constexpr float POSITION_HEADING_K_DEFAULT    = 0.10f; // RPM/grado
inline constexpr float POSITION_PID_INTEGRAL_LIMIT   = 2.0f;  // error_norm*s
inline constexpr float POSITION_PID_D_FILTER_ALPHA   = 0.20f;
inline constexpr float PERSPECTIVE_GROUND_WIDTH_CM   = GROUND_NEAR_WIDTH_CM;

// Conservado para validar la geometria del detector, no para calcular el giro.
inline constexpr float MIN_PATH_LENGTH_CM = 1.0f;

// Memoria SOLO de curvas cerradas confirmadas. Limites no ajustables desde web.
inline constexpr int MOTOR_TELEMETRY_PERIOD_MS = 100;
inline constexpr int MOTOR_TELEMETRY_TIMEOUT_MS = 180;
inline constexpr int MOTOR_TELEMETRY_FRESH_MS = 350;
inline constexpr int VISION_FRESH_MS = 250;
inline constexpr int CURVE_CONFIRM_FRAMES = 3;
inline constexpr int CURVE_REACQUIRE_FRAMES = 3;
inline constexpr float CURVE_MIN_ANGLE_DEG = 55.0f;
inline constexpr int CURVE_MEMORY_ARM_TTL_MS = 3500;
inline constexpr int CURVE_MEMORY_MAX_BLIND_MS = 5000;
inline constexpr float CURVE_MEMORY_MAX_TRAVEL_CM = 30.0f;
inline constexpr float CURVE_MEMORY_MAX_YAW_DEG = 130.0f;
inline constexpr float CURVE_MEMORY_MAX_RPM = 100.0f; // rueda exterior como maximo
inline constexpr float CURVE_MEMORY_LOOKAHEAD_CM = 8.0f;
inline constexpr int CURVE_MEMORY_STALL_MS = 800;

// ─── ESTRUCTURAS ──────────────────────────────────────────────────────────────

struct GroundPoint {
    double x = 0.0; // derecha
    double y = 0.0; // adelante
};

// Telemetria v2: cuentas reales, no velocidades ordenadas. Reloj local en ms.
struct MotorTelemetry {
    bool valid = false;
    bool driver_enabled = false;
    bool fault = false;
    bool manual_active = false;
    int64_t left_count = 0, right_count = 0;
    uint32_t sample_ms = 0, boot_id = 0, reset_epoch = 0;
    int cpr = 0;
    float left_setpoint_rpm = 0.0f, right_setpoint_rpm = 0.0f;
    float left_measured_rpm = 0.0f, right_measured_rpm = 0.0f;
    float left_pwm = 0.0f, right_pwm = 0.0f;
    uint64_t received_ms = 0;
    uint64_t sequence = 0;
};

// Contadores monotónicos para diagnosticar la red sin confundir una ausencia
// de paquetes con valores físicos iguales a cero.
struct NetworkTelemetry {
    uint64_t command_tx_packets = 0;
    uint64_t command_tx_failures = 0;
    uint64_t command_last_tx_ms = 0;
    bool command_last_ok = false;
    uint64_t telemetry_rx_packets = 0;
    uint64_t telemetry_rx_invalid = 0;
    uint64_t telemetry_rx_lost = 0;
    uint64_t telemetry_subscription_tx = 0;
    uint64_t telemetry_last_rx_ms = 0;
};

struct PathPoint {
    int x = 0;
    int y = 0;
};

/**
 * Resultado del análisis del contorno principal de la línea.
 * Si detected=false, el resto de campos no es válido.
 */
struct LineResult {
    bool  detected   = false;
    bool scene_obscured = false; // mascara casi completa: NO autoriza memoria
    std::vector<GroundPoint> ground_path; // tramo visto, con su geometria metrica
    float lookahead_setting_cm = 0.0f; // Inactivo en el estudio en pixeles.
    float lookahead_setting_px = 80.0f;
    float lookahead_used_px    = 80.0f; // Valor dinamico realmente usado
    float target_lateral_cm = 0.0f; // + derecha, origen en el eje
    float target_forward_cm = 0.0f; // + adelante, incluye la zona ciega
    float path_length_cm = 0.0f; // Solo tramo visible, no zona ciega
    float corner_distance_cm = 0.0f; // Distancia radial eje -> inicio del giro
    float line_a     = 0.0f;   // Coeficiente en x = a*y + c
    float line_c     = 0.0f;   // Intersección x cuando y = 0
    float angle_deg  = 90.0f;  // Orientación: 90° significa línea vertical
    float angle_ref  = 0.0f;   // Error angular: + derecha, - izquierda
    float lateral_error_px   = 0.0f; // Error lateral en el punto de mirada
    float lateral_error_norm = 0.0f; // Error normalizado aproximadamente a [-1, 1]
    float lookahead_x        = 0.0f; // Posición x de la línea en el punto de mirada
    float lookahead_y        = 0.0f; // Posición y del punto de mirada sobre el camino
    float contour_area       = 0.0f; // Área usada para validar la detección
    float line_thickness_px  = 0.0f; // Grosor máximo del contorno seleccionado
    float path_length_px     = 0.0f; // Longitud visible del centro de la pista
    bool  corner_detected    = false;
    bool  hough_two_part     = false; // ambos ajustes Hough fueron válidos
    int   hough_join_x       = 0;     // unión de los dos tramos
    int   hough_join_y       = 0;
    // Dos vectores (two_vector.h): v1 al inicio de la linea vista, v2 al final,
    // v3 = v2 - v1. En cm, marco del carro (X derecha, Y adelante, origen en el eje).
    bool  vec_valid          = false;
    float vec_near_x_cm = 0.0f, vec_near_y_cm = 0.0f;   // v1
    float vec_far_x_cm  = 0.0f, vec_far_y_cm  = 0.0f;   // v2
    float vec_angle_deg      = 0.0f;  // angulo de v3 (+ derecha)
    float vec_axle_error_cm  = 0.0f;  // distancia perpendicular eje -> recta de v3
    int   vec_near_px_x = 0, vec_near_px_y = 0;         // en la imagen rectificada (dibujo)
    int   vec_far_px_x  = 0, vec_far_px_y  = 0;
    float turn_angle_deg     = 0.0f; // + derecha, - izquierda
    float corner_distance_px = 0.0f; // Distancia sobre el camino hasta que comienza el giro
    float curve_severity      = 0.0f; // 0 recta, 1 curva fuerte/cercana
    float contour_score       = 0.0f; // Puntaje temporal del contorno elegido
    std::vector<PathPoint> path_points; // Centro ordenado: desde el carro hacia adelante
    int   pt1x = 0, pt1y = 0;  // Punto 1 para dibujar la línea
    int   pt2x = 0, pt2y = 0;  // Punto 2 para dibujar la línea
};

// No permitir que una medicion degenerada alcance el control ni el JSON.
inline bool line_values_finite(const LineResult& line) {
    for (float value : {line.line_a, line.line_c, line.angle_deg, line.angle_ref,
         line.lateral_error_px, line.lateral_error_norm, line.lookahead_x,
         line.lookahead_y, line.contour_area, line.line_thickness_px,
         line.path_length_px, line.turn_angle_deg, line.corner_distance_px,
         line.target_lateral_cm, line.target_forward_cm, line.path_length_cm,
         line.corner_distance_cm, line.lookahead_setting_cm,
         line.lookahead_used_px, line.curve_severity, line.contour_score,
         line.vec_near_x_cm, line.vec_near_y_cm, line.vec_far_x_cm, line.vec_far_y_cm,
         line.vec_angle_deg, line.vec_axle_error_cm}) {
        if (!std::isfinite(value)) return false;
    }
    for (const auto& p : line.ground_path) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) return false;
    }
    return true;
}

// Tiempos promedio del pipeline del PC. La recepción incluye la espera de red
// y la decodificación JPEG realizada por VideoCapture/FFmpeg.
struct VisionTiming {
    float receive_decode_ms = 0.0f;
    float preprocess_ms     = 0.0f;
    float detection_ms      = 0.0f;
    float overlay_ms        = 0.0f;
    float web_encode_ms     = 0.0f;
    float compute_ms        = 0.0f;
    float cycle_ms          = 0.0f;
    float cycle_max_ms      = 0.0f;
    float frame_period_ms   = 0.0f;
    float web_payload_kb    = 0.0f;
    uint64_t frames_total   = 0;
    uint64_t read_failures  = 0;
    uint32_t reconnects     = 0;
};

// Ajustes del controlador de posicion ejecutado en RobotVision (PC).
// No pertenecen al RST de velocidad que se ejecuta dentro de la ESP32.
struct PositionControlSettings {
    float pid_kp = POSITION_PID_KP_DEFAULT;
    float pid_ki = POSITION_PID_KI_DEFAULT;
    float pid_kd = POSITION_PID_KD_DEFAULT;
    float heading_gain = POSITION_HEADING_K_DEFAULT;
    float camera_axle_offset_cm = CAMERA_AXLE_OFFSET_CM;
    float max_delta_rpm = VISION_CORNER_MAX_DELTA_RPM;
    float speed_limit_rpm = VISION_TEST_BASE_RPM;
    // Ley de posicion elegida en la pagina (position_laws.h):
    // 0 PID clasico, 1 difuso TS, 2 difuso Mamdani, 3 LQR, 4 LQR de pose (x, y, theta)
    int position_law = 0;
    // Constantes de cada ley (editables en vivo desde la pagina)
    position_laws::ts::Params ts;
    position_laws::mamdani::Params mamdani;
    position_laws::lqr::Params lqr;
    pose_lqr::Params lqr_pose;   // LQR de pose con camara + encoders (pose_lqr.h)
    // Fuente del error para las leyes 0-3: 0 = un punto (como antes), 1 = dos vectores
    float error_source = 0.0f;
    // Con dos vectores: el error lateral se mide donde la recta de v3 cruza
    // esta distancia delante del eje (cm). El angulo es el de v3.
    float vec_point_cm = 20.0f;
    float pid_sin_limites = 1.0f;  // 1 = PID sin zona muerta/recortes/filtro/rampa (oscila)
    float pid_delay_samples = 0.0f; // retardo extra del PID en muestras (~40 ms c/u)
    // FEEDFORWARD de curvatura, comun a TODAS las leyes (0 PID, 1 TS, 2 Mamdani,
    // 3 LQR, 4 LQR de pose). ff_on es el interruptor para las pruebas con/sin FF.
    float ff_on = 0.0f;            // 0 = sin FF, 1 = con FF
    float ff_gain = 1.0f;          // K_ff (1 = nominal: delta = base*k*D/2)
    float ff_source = 0.0f;        // 0 = punto lejano v2, 1 = curvatura de la cinta (3 puntos)
    float pid_ref_cm = 0.0f;       // r(t) del PID: posicion deseada del carro respecto a la cinta [cm]
};

// PI de velocidad en el PC (pc_speed_loop). Los valores por defecto son los
// del diseno con el modelo provisional (lazo_velocidad.m, ts = 0.5 s); se
// pueden cambiar en vivo desde la pagina.
struct VelocityPiSettings {
    float kp_left = 2.396f;      // PWM/RPM, rueda izquierda (firmware M1)
    float ki_left = 8.902f;      // PWM/(RPM s)
    float kp_right = 2.545f;     // rueda derecha (firmware M2)
    float ki_right = 8.154f;
    float min_reference_rpm = 50.0f;  // por debajo: PWM 0 e integral en 0
};

/**
 * Estado compartido entre todos los módulos (protegido por mutex).
 * El hilo de visión escribe; el servidor web lee para emitir por WebSocket.
 */
struct SharedState {
    explicit SharedState(bool file_mode = false) : offline(file_mode) {}
    const bool offline; // Inmutable: nunca conectar hardware desde una prueba de archivo.
    struct PlaybackStatus {
        std::string status = "ABRIENDO";
        bool paused = true, ended = false, loop = false, fps_estimated = false;
        double position_ms = 0, duration_ms = 0, source_fps = 0;
        uint64_t frame_index = 0, epoch = 0;
        int width = 0, height = 0;
    } playback;
    std::mutex mtx;
    std::mutex command_mtx; // serializa STOP/manual frente al control automatico

    // Frames JPEG codificados en Base64 para enviar al navegador
    std::string frame_original_b64;   // Frame con overlay de línea
    std::string frame_processed_b64;  // Frame binario con overlay

    // Estudio solicitado por /api/analysis: imagenes PNG e histogramas coherentes.
    std::atomic<uint64_t> analysis_requested_until_ms{0};
    // Si no hay navegador conectado, visión omite overlay y compresión web.
    std::atomic<uint32_t> ui_client_count{0};
    uint64_t analysis_frame_sequence=0;
    std::string analysis_json; // Solo se codifica mientras la pagina lo solicita.

    // Datos de la línea
    LineResult  line;

    // FPS medidos en el hilo de visión
    float fps = 0.0f;
    VisionTiming timing;
    uint64_t frame_received_ms = 0;
    MotorTelemetry motor_telemetry;
    NetworkTelemetry network;
    bool curve_memory_enabled = false; // Inactiva sin Pure Pursuit.
    std::string curve_memory_status = "SIN CURVA";
    float curve_memory_elapsed_s = 0.0f;
    float curve_memory_yaw_deg = 0.0f;
    uint64_t frame_sequence = 0; // aumenta solo al terminar un cuadro nuevo

    // Flags de conexión
    bool cam_connected   = false;
    bool motor_connected = false;

    // Último comando enviado
    std::string last_command = "STOP";

    // Estado del modo temporal de seguimiento con visión
    bool  vision_test_enabled = false;
    float vision_base_rpm     = 0.0f;
    float vision_delta_rpm    = 0.0f;
    float pid_r_norm = 0.0f, pid_y_norm = 0.0f;
    float pid_ff_rpm = 0.0f;   // feedforward aplicado [RPM] (cualquier ley)   // r(t), y(t) del PID (e = r - y)
    float vision_control_error_norm = 0.0f;
    bool  vision_lost_turn_boost = false;
    int   vision_recovery_direction = 0; // -1 izquierda, +1 derecha, 0 inactivo
    int   vision_recovery_phase = 0;     // 0 normal, 1 prediccion, 2 arco, 3 costa, 4 impulso, 5 confirmacion
    float vision_recovery_yaw_deg = 0.0f;
    float speed_ref_m1_rpm    = 0.0f;
    float speed_ref_m2_rpm    = 0.0f;
    float manual_speed_rpm    = MANUAL_STRAIGHT_RPM;
    PositionControlSettings position_control;

    // Lazo de velocidad elegido en la pagina (pc_speed_loop.h):
    // 0 = RST de la ESP32, 1 = PI en el PC. hub_in_pi indica el modo real del hub.
    int velocity_loop = 0;
    bool hub_in_pi = false;
    VelocityPiSettings velocity_pi;
    std::string speed_loop_status = "RST EN ESP32";

};
