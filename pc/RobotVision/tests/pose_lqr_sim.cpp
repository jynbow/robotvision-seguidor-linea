// =============================================================================
// pose_lqr_sim.cpp  —  Prueba del LQR de pose (pose_lqr.h) en la pista ECIBOT
// =============================================================================
// Simula el carro real alrededor del MISMO codigo que corre en RobotVision:
//   - carro con radios y trocha distintos a los nominales, cada rueda con su lazo
//     RST como 1er orden (tau_w) y la orden SPD llega td_cmd tarde;
//   - hub: encoders CPR 271, una muestra de telemetria cada 20 ms;
//   - camara de RobotVision: ve la linea de 18.5 a 34.5 cm delante del eje dentro del
//     trapecio (+-4 cm abajo, +-13 cm arriba), ~30 fps, ruido 2 mm, llega cam_lat tarde;
//   - lazo de control cada VISION_TEST_PERIOD_MS como vision_control_loop.
// Uso: pose_lqr_sim [v_mps] [vueltas] [semilla] [camara: 0 real, 1 cercana]
// Imprime RMS y maximo del error lateral por vuelta contra la pista verdadera.
// =============================================================================
#include "pose_lqr.h"
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>

namespace {
struct Track { std::vector<double> s, x, y, th; double L = 0; };

Track make_track(double ds = 0.002) {
    struct Seg { char t; double v; };
    const Seg tab[] = {{'R',0.077},{'B',-90},{'R',0.965},{'A',-90},{'A',90},{'A',-180},{'R',0.20},
        {'A',180},{'R',0.20},{'A',-90},{'R',0.40},{'A',-90},{'R',0.80},{'A',-90},{'A',180},{'A',-180},
        {'R',0.35},{'A',-90},{'A',180},{'A',-90},{'R',0.138}};
    Track T; double x = 0, y = 0, th = 0, s0 = 0;
    T.s.push_back(0); T.x.push_back(0); T.y.push_back(0); T.th.push_back(0);
    for (const auto& g : tab) {
        double k = 0, l = g.v;
        if (g.t == 'A') { k = (g.v > 0 ? 1 : -1) / 0.20; l = std::fabs(g.v) * pose_lqr::kPi / 180 * 0.20; }
        if (g.t == 'B') { k = (g.v > 0 ? 1 : -1) / 0.435; l = std::fabs(g.v) * pose_lqr::kPi / 180 * 0.435; }
        const int n = std::max(1, (int)std::ceil(l / ds));
        for (int i = 1; i <= n; ++i) {
            const double ss = l * i / n;
            double xx, yy;
            if (k == 0) { xx = x + ss * std::cos(th); yy = y + ss * std::sin(th); }
            else { xx = x + (std::sin(th + k * ss) - std::sin(th)) / k; yy = y - (std::cos(th + k * ss) - std::cos(th)) / k; }
            T.s.push_back(s0 + ss); T.x.push_back(xx); T.y.push_back(yy); T.th.push_back(th + k * ss);
        }
        x = T.x.back(); y = T.y.back(); th = T.th.back(); s0 += l;
    }
    T.s.pop_back(); T.x.pop_back(); T.y.pop_back(); T.th.pop_back();
    T.L = s0;
    return T;
}

// Distancia con signo a la pista (+ izquierda) con busqueda local
double lateral(const Track& T, double x, double y, size_t& idx) {
    const size_t N = T.s.size();
    double best = 1e18; size_t bj = idx;
    for (int d = -60; d <= 300; ++d) {
        const size_t i = (idx + N + d) % N;
        const double d2 = (T.x[i] - x) * (T.x[i] - x) + (T.y[i] - y) * (T.y[i] - y);
        if (d2 < best) { best = d2; bj = i; }
    }
    idx = bj;
    return -std::sin(T.th[bj]) * (x - T.x[bj]) + std::cos(T.th[bj]) * (y - T.y[bj]);
}
} // namespace

int main(int argc, char** argv) {
    const double v_ref = argc > 1 ? std::atof(argv[1]) : 0.30;
    const int laps = argc > 2 ? std::atoi(argv[2]) : 2;
    const int seed = argc > 3 ? std::atoi(argv[3]) : 1;
    const bool near_cam = argc > 4 && std::atoi(argv[4]) == 1;
    const double tau_w = argc > 5 ? std::atof(argv[5]) : 0.10;
    const double td_cmd = argc > 6 ? std::atof(argv[6]) : 0.030;
    const bool verbose = std::getenv("POSE_VERBOSE") != nullptr;

    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, 0.002);
    const Track T = make_track();
    pose_lqr::Params P;
    auto envf = [](const char* k, float& v) { if (const char* e = std::getenv(k)) v = (float)std::atof(e); };
    envf("POSE_EX", P.ex_max_m); envf("POSE_EY", P.ey_max_m); envf("POSE_ETH", P.eth_max_rad);
    envf("POSE_DV", P.dv_max_mps); envf("POSE_DW", P.dw_max_rad_s); envf("POSE_TAU", P.tau_act_s);
    envf("POSE_ALPHA", P.fusion_alpha); envf("POSE_LAT", P.cam_latency_ms); envf("POSE_VBLIND", P.v_blind_ratio);
    envf("POSE_EYSAT", P.ey_sat_m); envf("POSE_ETHSAT", P.eth_sat_rad); envf("POSE_SLEW", P.w_slew_rad_s2);
    envf("POSE_KTAU", P.kappa_tau_s); envf("POSE_KFF", P.kappa_ff);
    pose_lqr::Controller ctl; ctl.reset();

    // Carro real (distinto al nominal)
    float eps_r = 0.01f, eps_D = 0.03f, cam_noise = 0.002f, tel_delay = 0.005f;
    envf("SIM_EPS_R", eps_r); envf("SIM_EPS_D", eps_D); envf("SIM_NOISE", cam_noise); envf("SIM_TEL_DELAY", tel_delay);
    noise = std::normal_distribution<double>(0.0, cam_noise);
    const double rR = P.wheel_radius_m * (1 - eps_r), rL = P.wheel_radius_m * (1 + eps_r), Dr = P.track_m * (1 + eps_D);
    const int cpr = 271;
    float cpr_report_f = 271; envf("SIM_CPR_REPORT", cpr_report_f); const int cpr_report = (int)cpr_report_f;
    double xt = 0, yt = 0, tht = 0, wR = 0, wL = 0, aR = 0, aL = 0, cmdR = 0, cmdL = 0;
    struct Cmd { double t, l, r; }; std::deque<Cmd> pend;
    // Camara
    const double cam_lat = 0.060, cam_T = 1.0 / 30.0;
    // camara REAL de esta version: la ROI rectificada va de 18.5 a ~23.4 cm (GroundGeometry
    // en la fila 130 del trapecio de perspectiva), +-4 cm abajo y ~+-2.35 cm arriba.
    float cxn = near_cam ? 0.06f : 0.185f, cxf = near_cam ? 0.20f : 0.234f;
    float cwn = near_cam ? 0.06f : 0.04f, cwf = near_cam ? 0.10f : 0.0235f;
    envf("SIM_CAM_XN", cxn); envf("SIM_CAM_XF", cxf); envf("SIM_CAM_WN", cwn); envf("SIM_CAM_WF", cwf);
    struct Frame { double t_arrive; LineResult line; }; std::deque<Frame> frames;
    double t_cam = -1;
    // Hub
    MotorTelemetry tel; uint32_t seq = 0; double t_tel = 0; std::deque<std::pair<double, MotorTelemetry>> tel_q;
    MotorTelemetry tel_pc; bool tel_pc_valid = false;

    const double dt = 0.001, Tctl = VISION_TEST_PERIOD_MS / 1000.0;
    double t = 0, t_ctl = 0;
    size_t idx = 0, idx_cam = 0; int lap = 0; double s_prev = 0;
    std::vector<double> sum2(laps, 0), mx(laps, 0); std::vector<int> n(laps, 0);
    int extrap_steps = 0, search_steps = 0, steps = 0;
    const double t_end = 1.6 * laps * T.L / v_ref + 10;
    bool done = false;
    while (t < t_end && !done) {
        // ── carro real (1 ms)
        while (!pend.empty() && pend.front().t <= t) { cmdL = pend.front().l; cmdR = pend.front().r; pend.pop_front(); }
        const double wl_ref = cmdL * 2 * pose_lqr::kPi / 60, wr_ref = cmdR * 2 * pose_lqr::kPi / 60;
        wL += (wl_ref - wL) * dt / tau_w; wR += (wr_ref - wR) * dt / tau_w;
        aL += wL * dt; aR += wR * dt;
        const double vt = 0.5 * (rR * wR + rL * wL), wt = (rR * wR - rL * wL) / Dr;
        xt += vt * std::cos(tht + 0.5 * wt * dt) * dt; yt += vt * std::sin(tht + 0.5 * wt * dt) * dt; tht += wt * dt;
        t += dt;

        // ── hub: muestra cada 20 ms, llega al PC 5 ms despues
        if (t - t_tel >= 0.020 - 1e-9) {
            t_tel = t;
            MotorTelemetry m;
            m.valid = true; m.cpr = cpr_report; m.boot_id = 7; m.reset_epoch = 1;
            m.left_count = (int64_t)std::floor(aL * cpr / (2 * pose_lqr::kPi));
            m.right_count = (int64_t)std::floor(aR * cpr / (2 * pose_lqr::kPi));
            m.sample_ms = (uint32_t)std::lround(t * 1000) + 1000;
            m.sequence = ++seq;
            m.left_measured_rpm = (float)(wL * 60 / (2 * pose_lqr::kPi));
            m.right_measured_rpm = (float)(wR * 60 / (2 * pose_lqr::kPi));
            m.received_ms = (uint64_t)std::lround((t + tel_delay) * 1000);
            tel_q.push_back({t + tel_delay, m});
        }
        while (!tel_q.empty() && tel_q.front().first <= t) { tel_pc = tel_q.front().second; tel_pc_valid = true; tel_q.pop_front(); }

        // ── camara: captura con la pose VERDADERA
        if (t - t_cam >= cam_T - 1e-9) {
            t_cam = t;
            lateral(T, xt, yt, idx_cam);
            LineResult L; L.detected = false;
            const size_t N = T.s.size();
            const double c = std::cos(tht), s = std::sin(tht);
            bool in = false; int cnt = 0;
            for (size_t k = 0; k < 350; ++k) {
                const size_t i = (idx_cam + k) % N;
                const double dx = T.x[i] - xt, dy = T.y[i] - yt;
                const double X = c * dx + s * dy, Y = -s * dx + c * dy;
                const double wv = cwn + (X - cxn) * (cwf - cwn) / (cxf - cxn);
                const bool vis = X >= cxn && X <= cxf && std::fabs(Y) <= wv;
                if (vis) { in = true; GroundPoint g; g.x = -(Y + noise(rng)) * 100; g.y = (X + noise(rng)) * 100; L.ground_path.push_back(g); ++cnt; }
                else if (in) break;
            }
            if (cnt >= 5) L.detected = true; else L.ground_path.clear();
            frames.push_back({t + cam_lat, L});
        }

        // ── lazo de control (como vision_control_loop)
        if (t - t_ctl >= Tctl - 1e-9) {
            const double dctl = t - t_ctl; t_ctl = t;
            const LineResult* lp = nullptr; LineResult cur; uint64_t fms = 0;
            while (!frames.empty() && frames.front().t_arrive <= t) { cur = frames.front().line; fms = (uint64_t)std::lround(frames.front().t_arrive * 1000); lp = &cur; frames.pop_front(); }
            const auto o = ctl.step((uint64_t)std::lround(t * 1000), tel_pc_valid ? &tel_pc : nullptr, lp, fms,
                                    v_ref, Tctl, dctl, P);
            pend.push_back({t + td_cmd, o.left_rpm, o.right_rpm});
            if (std::getenv("POSE_DBG") && t > std::atof(std::getenv("POSE_DBG")) && t < std::atof(std::getenv("POSE_DBG")) + 0.5)
                std::printf("DBG t=%.3f frame=%d npts=%zu det=%d mem=%d sref=%.3f send=%.3f bl=%.3f kap=%.2f ex=%d\n", t, lp != nullptr,
                            lp ? lp->ground_path.size() : 0, lp ? lp->detected : 0, o.mem_points, o.s_ref, o.s_end, o.blind_m, o.kappa, o.extrap);
            const double el = lateral(T, xt, yt, idx);
            const double sx = T.s[idx];
            if (sx < s_prev - T.L / 2) { ++lap; if (lap >= laps) done = true; }
            s_prev = sx;
            if (!done && t > 0.5) {
                sum2[lap] += el * el; ++n[lap]; mx[lap] = std::max(mx[lap], std::fabs(el));
                extrap_steps += o.extrap; search_steps += o.searching; ++steps;
            }
            if (verbose && steps % 10 == 0) {
                // error geometrico de la linea guardada (en el marco verdadero) cerca del carro
                const auto& od = ctl.odometry(); const auto& M = ctl.memory();
                const double dth = tht - od.th();
                const double cc = std::cos(dth), ss = std::sin(dth);
                double em = 0; int ne = 0; size_t ii = idx;
                for (size_t q = 0; q < M.xs().size(); q += 4) {
                    const double rx = M.xs()[q] - od.x(), ry = M.ys()[q] - od.y();
                    const double fx = std::cos(od.th()) * rx + std::sin(od.th()) * ry;
                    if (fx < 0.0 || fx > 0.35) continue;
                    const double tx = xt + cc * rx - ss * ry, ty = yt + ss * rx + cc * ry;
                    em = std::max(em, std::fabs(lateral(T, tx, ty, ii))); ++ne;
                }
                std::printf("   mem_err_max=%5.1fmm n=%d ", em * 1e3, ne);
            }
            if (verbose && steps % 10 == 0) {
                std::printf("mem=%d lead=%.3f sref=%.3f send=%.3f bl=%.2f ", o.mem_points, o.lead_m, o.s_ref, o.s_end, o.blind_m);
                std::printf("t=%6.2f s=%5.2f el=%7.1fmm ey=%6.1f eth=%6.1f kap=%5.2f L=%5.0f R=%5.0f %s\n", t, sx, el * 1e3,
                            o.ey * 1e3, o.eth * 57.3, o.kappa, o.left_rpm, o.right_rpm, o.status);
            }
            if (std::fabs(el) > 0.25) { std::printf("FUERA DE PISTA en t=%.2f s=%.2f (lap %d)\n", t, sx, lap + 1); break; }
        }
    }
    const auto& D = ctl.design_info();
    std::printf("v=%.2f m/s camara=%s nx=%d rho_max=%.4f iter=%d tau_w=%.2f td=%.3f\n", v_ref, near_cam ? "cercana" : "real",
                D.nx, D.rho_max, D.iter_nominal, tau_w, td_cmd);
    int ok = 0;
    for (int k = 0; k < laps; ++k) {
        const double rms = n[k] ? std::sqrt(sum2[k] / n[k]) : 0;
        std::printf("  vuelta %d: RMS %6.1f mm  max %6.1f mm  (%d muestras)\n", k + 1, rms * 1e3, mx[k] * 1e3, n[k]);
        ok += n[k] > 100;
    }
    std::printf("  completo=%d  prolongacion %.1f%%  busqueda %.1f%%\n", done ? 1 : 0, 100.0 * extrap_steps / std::max(1, steps),
                100.0 * search_steps / std::max(1, steps));
    return done ? 0 : 1;
}
