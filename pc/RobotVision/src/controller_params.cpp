// =============================================================================
// controller_params.cpp  —  Tabla de constantes editables y archivo de guardado
// =============================================================================
#include "controller_params.h"
#include "controladores/ley_lqr_pose.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>

namespace {

// Formato fijo con punto decimal (independiente de la configuración regional)
std::string num(float v) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.6g", static_cast<double>(v));
    return buf;
}

} // namespace

const std::vector<TunableParam>& tunable_params() {
    // Cada entrada: clave, grupo, etiqueta, unidad, min, max, paso, en el
    // formulario nuevo, acceso al valor. Los valores por defecto están en
    // config.h / position_laws.h (son los de las simulaciones de MATLAB).
    static const std::vector<TunableParam> table = {
        // ── PID clásico y velocidades (ya tienen controles propios en la página)
        {"pid_kp", "pid", "Kp lateral", "", 0.0f, 500.0f, 0.1f, false,
         [](SharedState& s) -> float& { return s.position_control.pid_kp; }},
        {"pid_ki", "pid", "Ki lateral", "", 0.0f, 200.0f, 0.01f, false,
         [](SharedState& s) -> float& { return s.position_control.pid_ki; }},
        {"pid_kd", "pid", "Kd lateral", "", 0.0f, 50.0f, 0.01f, false,
         [](SharedState& s) -> float& { return s.position_control.pid_kd; }},
        {"heading_gain", "pid", "K ángulo", "", 0.0f, 10.0f, 0.01f, false,
         [](SharedState& s) -> float& { return s.position_control.heading_gain; }},
        {"camera_axle_offset_cm", "pid", "Cámara a eje", "cm", 0.0f, 10.0f, 0.1f, false,
         [](SharedState& s) -> float& { return s.position_control.camera_axle_offset_cm; }},
        {"pid_sin_limites", "vector", "PID sin límites (1 = sí)", "", 0.0f, 1.0f, 1.0f, true,
         [](SharedState& s) -> float& { return s.position_control.pid_sin_limites; }},
        {"pid_delay_samples", "vector", "PID retardo extra", "muestras", 0.0f, 31.0f, 1.0f, true,
         [](SharedState& s) -> float& { return s.position_control.pid_delay_samples; }},
        // ── Feedforward de curvatura: TODAS las leyes
        {"ff_on", "ff", "FF ACTIVO (0 = sin FF, 1 = con FF)", "", 0.0f, 1.0f, 1.0f, true,
         [](SharedState& s) -> float& { return s.position_control.ff_on; }},
        {"ff_gain", "ff", "K_ff (1 = nominal)", "", 0.0f, 5.0f, 0.05f, true,
         [](SharedState& s) -> float& { return s.position_control.ff_gain; }},
        {"ff_source", "ff", "Fuente de curvatura (0 = v2 lejano, 1 = cinta 3 puntos)", "", 0.0f, 1.0f, 1.0f, true,
         [](SharedState& s) -> float& { return s.position_control.ff_source; }},
        {"pid_ref_cm", "vector", "PID: referencia r", "cm", -3.0f, 3.0f, 0.1f, true,
         [](SharedState& s) -> float& { return s.position_control.pid_ref_cm; }},
        {"max_delta_rpm", "pid", "Delta máx.", "RPM", 0.0f, VISION_TEST_MAX_RPM, 0.5f, false,
         [](SharedState& s) -> float& { return s.position_control.max_delta_rpm; }},
        {"speed_limit_rpm", "pid", "Vmax visión", "RPM", VISION_SPEED_MIN_RPM, VISION_SPEED_MAX_RPM, 1.0f, false,
         [](SharedState& s) -> float& { return s.position_control.speed_limit_rpm; }},
        {"manual_speed_rpm", "pid", "Vmax flechas", "RPM", MANUAL_SPEED_MIN_RPM, MANUAL_SPEED_MAX_RPM, 1.0f, false,
         [](SharedState& s) -> float& { return s.manual_speed_rpm; }},

        // ── Difuso TS (02_fuzzy_ts)
        {"ts_g_u", "ts", "G_u (giro con u = 1)", "RPM", 0.0f, 150.0f, 0.5f, true,
         [](SharedState& s) -> float& { return s.position_control.ts.g_u_rpm; }},
        {"ts_theta_max", "ts", "Ángulo que satura x2", "°", 5.0f, 90.0f, 0.5f, true,
         [](SharedState& s) -> float& { return s.position_control.ts.theta_max_deg; }},

        // ── Difuso Mamdani (03_fuzzy_mamdani)
        {"mam_k_e", "mamdani", "k_e (ganancia del error)", "", 0.1f, 5.0f, 0.05f, true,
         [](SharedState& s) -> float& { return s.position_control.mamdani.k_e; }},
        {"mam_de_max", "mamdani", "de_max (satura de_n)", "", 0.01f, 1.0f, 0.005f, true,
         [](SharedState& s) -> float& { return s.position_control.mamdani.de_max; }},
        {"mam_t_nom", "mamdani", "T_nom (escala de de_n)", "s", 0.01f, 0.2f, 0.005f, true,
         [](SharedState& s) -> float& { return s.position_control.mamdani.t_nom_s; }},
        {"mam_g_rpm", "mamdani", "G salida (delta = u·G)", "RPM", 0.0f, 200.0f, 0.5f, true,
         [](SharedState& s) -> float& { return s.position_control.mamdani.g_fija_rpm; }},
        {"mam_g_u", "mamdani", "g_u (G_u = g_u·v)", "RPM/(m/s)", 0.0f, 1500.0f, 5.0f, false,
         [](SharedState& s) -> float& { return s.position_control.mamdani.g_u_rpm_per_mps; }},
        {"mam_kv_vel", "mamdani", "kv_vel (baja la base)", "", 0.0f, 0.9f, 0.01f, false,
         [](SharedState& s) -> float& { return s.position_control.mamdani.kv_vel; }},
        {"mam_defuzz", "mamdani", "Defuzz: 0 .fis, 1 centroid, 2 lom, 3 mom, 4 som, 5 bisector", "", 0.0f, 5.0f, 1.0f, true,
         [](SharedState& s) -> float& { return s.position_control.mamdani.defuzz; }},

        // ── LQR (04_lqr)
        {"lqr_p_max", "lqr", "p_max (Q11 = 1/p_max²)", "m", 0.002f, 0.2f, 0.001f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr.p_max_m; }},
        {"lqr_phi_max", "lqr", "phi_max (Q22 = 1/phi_max²)", "rad", 0.02f, 2.0f, 0.01f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr.phi_max_rad; }},
        {"lqr_u_max", "lqr", "u_max (R = 1/u_max²)", "rad/s", 0.2f, 20.0f, 0.1f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr.u_max_rad_s; }},
        {"lqr_ts", "lqr", "Ts del modelo", "s", 0.01f, 0.2f, 0.005f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr.ts_s; }},
        {"lqr_u_sat", "lqr", "Saturación de u", "rad/s", 0.2f, 20.0f, 0.1f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr.u_sat_rad_s; }},
        {"lqr_p_sat", "lqr", "Saturación de p", "m", 0.01f, 0.5f, 0.005f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr.p_sat_m; }},
        {"lqr_phi_sat", "lqr", "Saturación de phi", "rad", 0.1f, 1.5f, 0.01f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr.phi_sat_rad; }},
        {"lqr_kv_vel", "lqr", "kv_vel (baja la base)", "", 0.0f, 0.9f, 0.01f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr.kv_vel; }},
        {"lqr_semi", "lqr", "Distancia de e = 1", "m", 0.005f, 0.1f, 0.001f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr.semi_m; }},
        {"lqr_row", "lqr", "Fila de control al eje", "m", 0.0f, 0.4f, 0.005f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr.row_m; }},

        // ── LQR de pose (x, y, theta) con cámara + encoders (pose_lqr.h)
        {"lp_ex_max", "lqr_pose", "ex_max (Q11 = 1/ex²)", "m", 0.005f, 0.5f, 0.005f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.ex_max_m; }},
        {"lp_ey_max", "lqr_pose", "ey_max (Q22 = 1/ey²)", "m", 0.002f, 0.1f, 0.001f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.ey_max_m; }},
        {"lp_eth_max", "lqr_pose", "eth_max (Q33 = 1/eth²)", "rad", 0.02f, 1.5f, 0.01f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.eth_max_rad; }},
        {"lp_dv_max", "lqr_pose", "dv_max (R11 = 1/dv²)", "m/s", 0.01f, 1.0f, 0.01f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.dv_max_mps; }},
        {"lp_dw_max", "lqr_pose", "dw_max (R22 = 1/dw²)", "rad/s", 0.1f, 10.0f, 0.1f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.dw_max_rad_s; }},
        {"lp_tau", "lqr_pose", "tau lazo de rueda (0 = 3 estados)", "s", 0.0f, 0.5f, 0.005f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.tau_act_s; }},
        {"lp_cam_lat", "lqr_pose", "Latencia de la cámara", "ms", 0.0f, 300.0f, 5.0f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.cam_latency_ms; }},
        {"lp_alpha", "lqr_pose", "Peso de la foto nueva", "", 0.05f, 1.0f, 0.05f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.fusion_alpha; }},
        {"lp_lead", "lqr_pose", "Adelanto máx. de la referencia", "m", 0.0f, 0.2f, 0.005f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.lead_max_m; }},
        {"lp_r", "lqr_pose", "Radio de rueda (odometría)", "m", 0.005f, 0.03f, 0.0001f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.wheel_radius_m; }},
        {"lp_d", "lqr_pose", "Distancia entre ruedas D (odometría)", "m", 0.05f, 0.25f, 0.0005f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.track_m; }},
        {"lp_cpr", "lqr_pose", "CPR odometría (0 = el del hub)", "", 0.0f, 5000.0f, 1.0f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.cpr_override; }},
        {"lp_blind", "lqr_pose", "Distancia máx. sin ver la línea", "m", 0.1f, 3.0f, 0.05f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.blind_max_m; }},
        {"lp_vblind", "lqr_pose", "Factor de velocidad sin línea", "", 0.2f, 1.0f, 0.05f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.v_blind_ratio; }},
        {"lp_ktau", "lqr_pose", "Filtro de la curvatura", "s", 0.0f, 1.0f, 0.01f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.kappa_tau_s; }},
        {"lp_ey_sat", "lqr_pose", "Anti-volantazo: tope de ey", "m", 0.005f, 1.0f, 0.005f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.ey_sat_m; }},
        {"lp_eth_sat", "lqr_pose", "Anti-volantazo: tope de eth", "rad", 0.05f, 3.2f, 0.05f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.eth_sat_rad; }},
        {"lp_slew", "lqr_pose", "Anti-volantazo: aceleración de giro máx. (0 = sin límite)", "rad/s²", 0.0f, 100.0f, 1.0f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.w_slew_rad_s2; }},
        {"lp_search", "lqr_pose", "RPM de la búsqueda (giro)", "RPM", 0.0f, 200.0f, 5.0f, true,
         [](SharedState& s) -> float& { return s.position_control.lqr_pose.search_rpm; }},

        // ── Fuente del error: un punto (como antes) o dos vectores (two_vector.h)
        {"vec_source", "vector", "Fuente (0 = 1 punto, 1 = 2 vectores)", "", 0.0f, 1.0f, 1.0f, true,
         [](SharedState& s) -> float& { return s.position_control.error_source; }},
        {"vec_point", "vector", "Error medido a (delante del eje)", "cm", 0.0f, 35.0f, 0.5f, true,
         [](SharedState& s) -> float& { return s.position_control.vec_point_cm; }},

        // ── PI de velocidad en el PC (pc_speed_loop)
        {"pi_kp_left", "pi", "Kp rueda izquierda", "PWM/RPM", 0.0f, 50.0f, 0.01f, true,
         [](SharedState& s) -> float& { return s.velocity_pi.kp_left; }},
        {"pi_ki_left", "pi", "Ki rueda izquierda", "PWM/(RPM·s)", 0.0f, 200.0f, 0.05f, true,
         [](SharedState& s) -> float& { return s.velocity_pi.ki_left; }},
        {"pi_kp_right", "pi", "Kp rueda derecha", "PWM/RPM", 0.0f, 50.0f, 0.01f, true,
         [](SharedState& s) -> float& { return s.velocity_pi.kp_right; }},
        {"pi_ki_right", "pi", "Ki rueda derecha", "PWM/(RPM·s)", 0.0f, 200.0f, 0.05f, true,
         [](SharedState& s) -> float& { return s.velocity_pi.ki_right; }},
        {"pi_min_ref", "pi", "Referencia mínima (debajo: PWM 0)", "RPM", 0.0f, 150.0f, 1.0f, true,
         [](SharedState& s) -> float& { return s.velocity_pi.min_reference_rpm; }},
    };
    return table;
}

const char* tunable_group_name(const std::string& group) {
    if (group == "ff") return "Feedforward de curvatura (todas las leyes)";
    if (group == "ts") return "Difuso TS";
    if (group == "mamdani") return "Difuso Mamdani";
    if (group == "lqr") return "LQR";
    if (group == "lqr_pose") return "LQR de pose";
    if (group == "vector") return "Error del lazo: r del PID, 1 punto / 2 vectores";
    if (group == "pi") return "PI de velocidad (PC)";
    return "PID clásico";
}

float json_number(const std::string& text, const std::string& key) {
    const std::string search = "\"" + key + "\":";
    const auto pos = text.find(search);
    if (pos == std::string::npos) return std::numeric_limits<float>::quiet_NaN();
    // strtod con "C": el archivo siempre usa punto decimal
    std::istringstream in(text.substr(pos + search.size(), 40));
    in.imbue(std::locale::classic());
    double value = 0.0;
    in >> std::ws >> value;
    if (in.fail()) return std::numeric_limits<float>::quiet_NaN();
    return static_cast<float>(value);
}

std::string params_schema_json(SharedState& state) {
    std::ostringstream o;
    o << "{\"type\":\"param_schema\",\"groups\":[";
    const char* groups[] = {"ff", "ts", "mamdani", "lqr", "lqr_pose", "vector", "pi"};
    for (int g = 0; g < 7; ++g) {
        if (g) o << ',';
        o << "{\"id\":\"" << groups[g] << "\",\"name\":\"" << tunable_group_name(groups[g])
          << "\",\"params\":[";
        bool first = true;
        for (const auto& p : tunable_params()) {
            if (!p.in_form || std::string(p.group) != groups[g]) continue;
            if (!first) o << ',';
            first = false;
            o << "{\"key\":\"" << p.key << "\",\"label\":\"" << p.label
              << "\",\"unit\":\"" << p.unit << "\",\"min\":" << num(p.min)
              << ",\"max\":" << num(p.max) << ",\"step\":" << num(p.step)
              << ",\"value\":" << num(p.ref(state)) << '}';
        }
        o << "]}";
    }
    const auto& f = fis::active();
    o << "],\"lqr_k\":\"" << lqr_gain_text(state) << "\",\"lqr_pose_k\":\"" << lqr_pose_gain_text(state)
      << "\",\"fis\":\"" << f.name
      << " (" << f.rules.size() << " reglas, defuzz del archivo: " << f.defuzz_method << ")\"}";
    return o.str();
}

std::string group_values_json(SharedState& state, const std::string& group) {
    std::ostringstream o;
    o << '{';
    bool first = true;
    for (const auto& p : tunable_params()) {
        if (group != p.group) continue;
        if (!first) o << ',';
        first = false;
        o << '"' << p.key << "\":" << num(p.ref(state));
    }
    o << '}';
    return o.str();
}

std::string lqr_gain_text(SharedState& state) {
    const float rpm = state.position_control.speed_limit_rpm;
    const auto K = position_laws::lqr::design_gain(
        position_laws::rpm_to_mps(rpm), state.position_control.lqr);
    char buf[128];
    std::snprintf(buf, sizeof(buf), "K a %.0f RPM = [%.3f, %.3f, %.4f]",
                  static_cast<double>(rpm), K[0], K[1], K[2]);
    return buf;
}

std::string lqr_pose_gain_text(SharedState& state) {
    // Diseno del LQR de pose a la Vmax actual, en recta (kappa = 0): K de 2 x 5
    const float rpm = std::clamp(state.position_control.speed_limit_rpm,
                                 VISION_SPEED_MIN_RPM, VISION_SPEED_MAX_RPM);
    const auto d = pose_lqr::design(position_laws::rpm_to_mps(rpm),
                                    VISION_TEST_PERIOD_MS / 1000.0, state.position_control.lqr_pose);
    const auto K = pose_lqr::gain_at(d, 0.0);
    char buf[320];
    std::snprintf(buf, sizeof(buf),
                  "K(v=%.2f m/s, recta) = [%.3f %.3f %.3f %.3f %.3f; %.3f %.3f %.3f %.3f %.3f], "
                  "%d estados, Riccati en %d iteraciones, |z|max = %.3f",
                  position_laws::rpm_to_mps(rpm), K[0], K[1], K[2], K[3], K[4], K[5], K[6], K[7], K[8], K[9],
                  d.nx, d.iter_nominal, d.rho_max);
    return buf;
}

std::string serialize_controller_settings(SharedState& state) {
    std::ostringstream o;
    o << "{\n  \"version\": 1,\n"
      << "  \"position_law\": " << state.position_control.position_law << ",\n"
      << "  \"velocity_loop\": " << state.velocity_loop << ",\n";
    const auto& table = tunable_params();
    for (std::size_t i = 0; i < table.size(); ++i) {
        o << "  \"" << table[i].key << "\": " << num(table[i].ref(state))
          << (i + 1 < table.size() ? ",\n" : "\n");
    }
    o << "}\n";
    return o.str();
}

bool write_controller_settings(const std::string& json, std::string* error) {
    const std::string tmp = std::string(CONTROLLER_SETTINGS_FILE) + ".tmp";
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out) { if (error) *error = "no se pudo crear " + tmp; return false; }
        out << json;
        if (!out) { if (error) *error = "no se pudo escribir " + tmp; return false; }
    }
    std::remove(CONTROLLER_SETTINGS_FILE);           // rename no reemplaza en Windows
    if (std::rename(tmp.c_str(), CONTROLLER_SETTINGS_FILE) != 0) {
        if (error) *error = "no se pudo renombrar " + tmp;
        return false;
    }
    return true;
}

int load_controller_settings(SharedState& state, std::string* report) {
    std::ifstream in(CONTROLLER_SETTINGS_FILE, std::ios::binary);
    if (!in) { if (report) *report = "sin archivo de ajustes (se usan los de fábrica)"; return 0; }
    std::stringstream buffer;
    buffer << in.rdbuf();
    const std::string text = buffer.str();
    if (text.size() > 65536) { if (report) *report = "archivo de ajustes demasiado grande"; return 0; }

    int applied = 0, rejected = 0;
    std::lock_guard<std::mutex> lk(state.mtx);
    for (const auto& p : tunable_params()) {
        const float v = json_number(text, p.key);
        if (std::isnan(v)) continue;                     // no estaba: queda el de fábrica
        if (!std::isfinite(v) || v < p.min || v > p.max) { ++rejected; continue; }
        p.ref(state) = v;
        ++applied;
    }
    const float law = json_number(text, "position_law");
    if (std::isfinite(law) && law >= 0.0f && law <= 4.0f)
        state.position_control.position_law = static_cast<int>(law);
    const float vel = json_number(text, "velocity_loop");
    if (std::isfinite(vel) && (vel == 0.0f || vel == 1.0f) && !state.offline)
        state.velocity_loop = static_cast<int>(vel);
    if (report) {
        *report = std::to_string(applied) + " constantes cargadas de " + CONTROLLER_SETTINGS_FILE;
        if (rejected) *report += " (" + std::to_string(rejected) + " fuera de rango, ignoradas)";
    }
    return applied;
}

bool load_mamdani_fis(std::string* report) {
    std::ifstream in(MAMDANI_FIS_FILE, std::ios::binary);
    if (!in) {
        if (report) *report = std::string("sin ") + MAMDANI_FIS_FILE +
                              ": se usa el espcar_mamdani.fis embebido";
        return false;
    }
    std::stringstream buffer;
    buffer << in.rdbuf();
    fis::Fis f;
    std::string error;
    if (!fis::parse(buffer.str(), f, error)) {
        if (report) *report = std::string(MAMDANI_FIS_FILE) + " no se pudo usar (" + error +
                              "): se usa el embebido";
        return false;
    }
    fis::set_active(f);
    if (report) *report = std::string("Mamdani cargado de ") + MAMDANI_FIS_FILE + ": " + f.name +
                          ", " + std::to_string(f.rules.size()) + " reglas, defuzz " + f.defuzz_method;
    return true;
}
