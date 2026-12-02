// =============================================================================
// tests/controladores_golden.cpp  —  Huella exacta de TODOS los controladores
// =============================================================================
// Pone a cada controlador frente a miles de entradas (lineas con ruido, perdidas
// de linea, busqueda, carro atascado, telemetria a veces ausente, las 4 leyes x
// 32 combinaciones de opciones de la pagina, mallas del TS y del FIS con los 6
// metodos de desdifusion, ganancias LQR y el PI de velocidad) y escribe cada
// salida en hexadecimal exacto (%a). Al final imprime una huella (FNV-1a de 64
// bits) de todo el archivo.
//
// Uso: ANTES de tocar un controlador, correrlo y guardar la huella; DESPUES,
// correrlo otra vez. Si la huella es la misma, el cambio no altero ni un bit de
// ninguna salida (sirve para optimizar sin invalidar las pruebas del paper).
//
//   ControladoresGolden [archivo_salida.txt]
//
// Huella de referencia (separacion del 28/11/2026, GCC 13 x86-64 Linux):
//   ca78a45c1cea4ed5
// Con MSVC la huella puede ser otra (exp/tan de otra biblioteca): en Windows
// comparar SIEMPRE antes/despues en el mismo PC.
// =============================================================================
#include "classic_position_pid_controller.h"
#include "position_laws.h"
#include "fis_engine.h"
#include "pc_speed_loop.h"
#include <cstdio>
#include <cstdint>
#include <vector>
#include "controladores/pi_velocidad.h"
#include <cstdarg>
#include <cstring>

static FILE* out;
static uint64_t g_hash = 1469598103934665603ULL;   // FNV-1a 64
static void emit(const char* fmt, ...) {
    char buf[256];
    va_list ap; va_start(ap, fmt);
    const int n = std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    for (int i = 0; i < n && i < static_cast<int>(sizeof(buf)) - 1; ++i) {
        g_hash ^= static_cast<unsigned char>(buf[i]);
        g_hash *= 1099511628211ULL;
    }
    if (out) std::fputs(buf, out);
}
static void H(float v) { emit(" %a", static_cast<double>(v)); }
static void Hd(double v) { emit(" %a", v); }

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed * 2654435761ULL + 1) {}
    uint32_t u() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(s >> 33); }
    float f(float a, float b) { return a + (b - a) * (u() / 2147483648.0f); }
    bool p(float prob) { return f(0, 1) < prob; }
};

static void run_coordinator(int law, int variant, uint64_t seed) {
    Rng r(seed);
    PositionControlSettings st;
    st.position_law = law;
    st.speed_limit_rpm = r.f(60, 220);
    st.pid_kp = r.f(0, 60); st.pid_ki = r.f(0, 20); st.pid_kd = r.f(0, 1.5f);
    st.heading_gain = r.f(0, 1); st.camera_axle_offset_cm = r.f(0, 4);
    st.max_delta_rpm = r.f(5, 80);
    st.pid_sin_limites = (variant & 1) ? 1.0f : 0.0f;
    st.pid_delay_samples = (variant & 2) ? 3.0f : 0.0f;
    st.ff_on = (variant & 4) ? 1.0f : 0.0f;
    st.ff_source = (variant & 8) ? 1.0f : 0.0f;
    st.ff_gain = r.f(0.5f, 2.0f);
    st.pid_ref_cm = (variant & 16) ? r.f(-2, 2) : 0.0f;
    st.ts.g_u_rpm = r.f(10, 50); st.ts.theta_max_deg = r.f(15, 45);
    st.mamdani.defuzz = static_cast<float>(variant % 6);
    st.mamdani.k_e = r.f(0.6f, 1.6f); st.mamdani.de_max = r.f(0.1f, 0.3f);
    st.mamdani.g_fija_rpm = r.f(20, 50);
    st.lqr.p_max_m = r.f(0.01f, 0.04f); st.lqr.semi_m = r.f(0.02f, 0.04f);
    st.lqr.row_m = r.f(0.10f, 0.20f); st.lqr.kv_vel = r.f(0, 0.3f);

    ClassicPositionPIDController c;
    c.reset();
    MotorTelemetry tel; tel.valid = true; tel.cpr = 140; tel.boot_id = 7;
    float t = 0;
    int lost_left = 0;
    for (int k = 0; k < 900; ++k) {
        const float dt = r.p(0.05f) ? r.f(0.01f, 0.2f) : 0.040f;
        t += dt;
        LineResult L;
        if (lost_left > 0) { --lost_left; }
        else if (r.p(0.02f)) lost_left = 1 + static_cast<int>(r.u() % 90);
        L.detected = lost_left == 0;
        L.scene_obscured = r.p(0.01f);
        L.lateral_error_norm = 0.8f * std::sin(0.7f * t + seed) + r.f(-0.15f, 0.15f);
        L.angle_ref = 25.0f * std::sin(0.4f * t) + r.f(-4, 4);
        L.corner_detected = r.p(0.2f);
        L.corner_distance_px = r.f(0, 200);
        L.vec_valid = r.p(0.9f);
        L.vec_near_x_cm = r.f(-3, 3); L.vec_near_y_cm = r.f(18, 20);
        L.vec_far_x_cm = r.f(-4, 4);  L.vec_far_y_cm = r.f(21, 24);
        const int np = static_cast<int>(r.u() % 7);
        for (int i = 0; i < np; ++i)
            L.ground_path.push_back({r.f(-3, 3) + 0.3f * i * std::sin(t), 18.5f + 0.8f * i});
        if (r.p(0.003f)) L.angle_ref = NAN;
        // Telemetria: cuentas que avanzan segun la ultima salida
        tel.sample_ms += 20;
        tel.left_count += static_cast<int64_t>(r.f(0, 12));
        tel.right_count += static_cast<int64_t>(r.f(0, 12));
        tel.left_measured_rpm = r.f(0, 150); tel.right_measured_rpm = r.f(0, 150);
        tel.left_pwm = r.f(0, 255); tel.right_pwm = r.f(0, 255);
        if (lost_left > 0 && (seed & 1)) {   // carro atascado durante la busqueda
            tel.left_measured_rpm = r.f(0, 3); tel.right_measured_rpm = r.f(0, 3);
            tel.left_pwm = tel.right_pwm = 250.0f;
        }
        if (r.p(0.002f)) ++tel.reset_epoch;
        const MotorTelemetry* tp = r.p(0.9f) ? &tel : nullptr;
        const bool cam_ok = !r.p(0.01f);
        const auto o = c.step(L, cam_ok, dt, st, tp);
        emit("C %d %d %d", law, variant, k);
        H(o.left_rpm); H(o.right_rpm); H(o.base_rpm); H(o.delta_rpm);
        H(o.control_error_norm); emit(" %d %d %d", o.lost_turn_boost,
            o.recovery_direction, o.recovery_phase);
        H(o.recovery_yaw_deg); H(c.pid_r_); H(c.pid_y_); H(c.pid_ff_rpm_);
        emit("\n");
    }
}

// Copia literal de la lambda pi_step del hilo del PI (pc_speed_loop.cpp original)
static float pi_step_ref(float dt, float min_ref, float kp, float ki, float ref,
                         float measured, float& I) {
    constexpr float PI_PWM_MAX = 255.0f;
    if (ref < min_ref) { I = 0.0f; return 0.0f; }
    const float e = ref - measured;
    const float v = kp * e + I;
    const float u = std::clamp(v, 0.0f, PI_PWM_MAX);
    if (!((v > PI_PWM_MAX && e > 0.0f) || (v < 0.0f && e < 0.0f)))
        I += ki * dt * e;
    return u;
}

int main(int argc, char** argv) {
    out = argc > 1 ? std::fopen(argv[1], "w") : nullptr;
    // 1) Coordinador con las 4 leyes y 32 variantes de opciones
    for (int law = 0; law < 4; ++law)
        for (int variant = 0; variant < 32; ++variant)
            run_coordinator(law, variant, 1000u * law + variant);
    // 2) TS en una malla
    for (int i = -60; i <= 60; ++i)
        for (int j = -60; j <= 60; j += 3) {
            position_laws::ts::Params p;
            emit("T");
            H(position_laws::ts::delta_rpm(i / 50.0f, j * 1.0f, p));
            emit("\n");
        }
    // 3) FIS (Mamdani) en una malla, con los 6 metodos de desdifusion
    for (int m = 0; m < 6; ++m)
        for (int i = -55; i <= 55; i += 2)
            for (int j = -55; j <= 55; j += 5) {
                emit("F %d", m);
                H(position_laws::mamdani::evaluate(i / 50.0f, j / 50.0f, m));
                emit("\n");
            }
    // 4) Ganancia LQR para varias velocidades y pesos
    for (int i = 0; i < 40; ++i) {
        position_laws::lqr::Params p;
        p.p_max_m = 0.01f + 0.001f * i; p.u_max_rad_s = 2.0f + 0.1f * i;
        const auto K = position_laws::lqr::design_gain(0.03 + 0.01 * i, p);
        emit("K"); Hd(K[0]); Hd(K[1]); Hd(K[2]); emit("\n");
    }
    // 5) PI de velocidad: diseno y paso
    for (int i = 0; i < 30; ++i) {
        const auto d = design_wheel_pi(0.6f + 0.02f * i, 0.2f + 0.01f * i);
        emit("D"); H(d.kp); H(d.ki); emit("\n");
    }
    Rng r(99);
    float I1 = 0, I2 = 0;
    for (int k = 0; k < 4000; ++k) {
        const float dt = r.f(0.005f, 0.2f), mr = r.f(0, 80), kp = r.f(0, 5), ki = r.f(0, 20);
        const float ref = r.f(0, 300), meas = r.f(0, 300);
        if (r.p(0.01f)) I1 = I2 = r.f(-50, 300);
        const float a = pi_step_ref(dt, mr, kp, ki, ref, meas, I1);
        const float b = pi_velocidad::paso(kp, ki, ref, meas, dt, mr, I2);
        emit("P"); H(a); H(b); H(I1); H(I2); emit("\n");
    }
    if (out) std::fclose(out);
    std::printf("huella de los controladores: %016llx\n",
                static_cast<unsigned long long>(g_hash));
    return 0;
}
