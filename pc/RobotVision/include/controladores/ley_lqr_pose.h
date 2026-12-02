#pragma once
// =============================================================================
// controladores/ley_lqr_pose.h  —  LEY 4: LQR de POSE (x, y, theta) con camara + encoders, SIN Kalman
// =============================================================================
//
// Diseno completo: claude/DISENO_LQR_POSE_ODOMETRIA.md  (lqr_odo_diseno.m,
// lqr_odo_simular.m). Resumen de lo que hace esta clase en cada periodo:
//
//  1) ODOMETRIA (encoders, telemetria UDP del hub cada 20 ms):
//       dsL = 2*pi*r*dN_L/CPR, dsR = 2*pi*r*dN_R/CPR, ds = (dsR + dsL)/2
//       dth = (dsR - dsL)/D      <- el angulo sale SOLO de la diferencia de las ruedas
//       x += ds cos(th + dth/2), y += ds sin(th + dth/2), th += dth
//     Se guarda un historial de poses con la hora del PC.
//
//  2) LINEA GUARDADA (camara): cada cuadro trae ground_path (cm, x derecha,
//     y adelante, origen en el eje). Se ajusta con una curva cuadratica, se pasa
//     al marco odometrico con la pose del instante de la CAPTURA (hora de llegada
//     menos cam_latency_ms) y se promedia con lo ya guardado (fusion_alpha).
//     Carro y linea quedan en el mismo marco: la deriva de la odometria se cancela.
//
//  3) REFERENCIA: punto que avanza a v_r sobre la linea guardada, con rumbo y
//     curvatura de un ajuste local de +-4 cm. Si la camara no ve la linea (la
//     zona ciega llega a 18.5 cm y en las U de R = 0.20 m la linea sale del campo
//     visual) se sigue un arco con la ultima curvatura; si se recorren mas de
//     blind_max_m sin verla, el carro gira en el sitio buscandola.
//
//  4) LQR (Kanayama linealizado, ZOH, Riccati) con 5 estados:
//       x = [ex; ey; eth; zv; zw],  zv = v_r cos(eth) - v_med,  zw = w_r - w_med
//       (v_med, w_med de los MISMOS encoders; no se estima nada)
//       u = -K(kappa) x,   v = v_r cos(eth) - u1,   w = v_r kappa - u2
//       izquierda (M1) = (v - w D/2)/(r 2pi/60),  derecha (M2) = (v + w D/2)/(r 2pi/60)
//     K se calcula aqui mismo (Riccati) para kappa = -6..6 1/m y se interpola.
// =============================================================================

#include "config.h"
#include "lqr_pose_params.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <vector>

namespace pose_lqr {

constexpr double kPi = 3.14159265358979323846;

// ───────────────────────── Algebra densa pequena ─────────────────────────────
struct Mat {
    int r = 0, c = 0;
    std::vector<double> a;
    Mat() = default;
    Mat(int rows, int cols, double v = 0.0) : r(rows), c(cols), a(rows * cols, v) {}
    double& operator()(int i, int j) { return a[i * c + j]; }
    double operator()(int i, int j) const { return a[i * c + j]; }
    static Mat eye(int n) { Mat m(n, n); for (int i = 0; i < n; ++i) m(i, i) = 1.0; return m; }
};
inline Mat mul(const Mat& A, const Mat& B) {
    Mat C(A.r, B.c);
    for (int i = 0; i < A.r; ++i)
        for (int k = 0; k < A.c; ++k) {
            const double v = A(i, k);
            if (v == 0.0) continue;
            for (int j = 0; j < B.c; ++j) C(i, j) += v * B(k, j);
        }
    return C;
}
inline Mat tr(const Mat& A) {
    Mat T(A.c, A.r);
    for (int i = 0; i < A.r; ++i) for (int j = 0; j < A.c; ++j) T(j, i) = A(i, j);
    return T;
}
inline Mat add(const Mat& A, const Mat& B, double s = 1.0) {
    Mat C = A;
    for (size_t i = 0; i < C.a.size(); ++i) C.a[i] += s * B.a[i];
    return C;
}
inline Mat scale(const Mat& A, double s) { Mat C = A; for (auto& v : C.a) v *= s; return C; }
inline double max_abs(const Mat& A) { double m = 0; for (double v : A.a) m = std::max(m, std::fabs(v)); return m; }

// exp(A) por escalado y cuadrado con serie de Taylor (matrices de 5x5 a 7x7)
inline Mat expm(const Mat& A) {
    const double nrm = max_abs(A) * A.r;
    int s = 0;
    while (nrm / std::pow(2.0, s) > 0.5 && s < 30) ++s;
    const Mat As = scale(A, 1.0 / std::pow(2.0, s));
    Mat E = Mat::eye(A.r), term = Mat::eye(A.r);
    for (int k = 1; k <= 18; ++k) {
        term = scale(mul(term, As), 1.0 / k);
        E = add(E, term);
    }
    for (int i = 0; i < s; ++i) E = mul(E, E);
    return E;
}

// ───────────────────────── Diseno (Riccati) ──────────────────────────────────
struct Design {
    bool valid = false;
    double v_r = -1.0, Ts = 0.0;
    Params p{};
    int nx = 3;
    std::vector<double> kap;                 // malla de curvaturas
    std::vector<std::array<double, 10>> K;   // 2 x 5 (fila mayor), ceros si nx = 3
    double rho_max = 0.0;                    // radio espectral maximo de lazo cerrado
    int iter_nominal = 0;
};

// Modelo discreto (ZOH) del error de Kanayama, con o sin el lazo de las ruedas.
inline void discrete_model(double v_r, double w_r, double Ts, double tau, Mat& Ad, Mat& Bd) {
    const int n = tau > 0.0 ? 5 : 3;
    Mat M(n + 2, n + 2);
    // A del error: [0 w_r 0; -w_r 0 v_r; 0 0 0]
    M(0, 1) = w_r; M(1, 0) = -w_r; M(1, 2) = v_r;
    if (tau > 0.0) {
        // e' = A e + B z,  z' = (u - z)/tau
        M(0, 3) = 1.0; M(2, 4) = 1.0;
        M(3, 3) = -1.0 / tau; M(4, 4) = -1.0 / tau;
        M(3, n + 0) = 1.0 / tau; M(4, n + 1) = 1.0 / tau;
    } else {
        // e' = A e + B u,  B = [1 0; 0 0; 0 1]
        M(0, n + 0) = 1.0; M(2, n + 1) = 1.0;
    }
    const Mat E = expm(scale(M, Ts));
    Ad = Mat(n, n); Bd = Mat(n, 2);
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) Ad(i, j) = E(i, j);
        for (int j = 0; j < 2; ++j) Bd(i, j) = E(i, n + j);
    }
}

// Iteracion de Riccati discreta: P <- Q + A'PA - A'PB (R + B'PB)^-1 B'PA
inline Mat riccati_gain(const Mat& Ad, const Mat& Bd, const Mat& Q, const Mat& R, int* iters = nullptr) {
    Mat P = Q, K(2, Ad.r);
    const Mat At = tr(Ad), Bt = tr(Bd);
    int it = 0;
    for (it = 1; it <= 20000; ++it) {
        const Mat PB = mul(P, Bd), PA = mul(P, Ad);
        Mat S = add(R, mul(Bt, PB));
        const double det = S(0, 0) * S(1, 1) - S(0, 1) * S(1, 0);
        Mat Si(2, 2);
        Si(0, 0) = S(1, 1) / det; Si(1, 1) = S(0, 0) / det;
        Si(0, 1) = -S(0, 1) / det; Si(1, 0) = -S(1, 0) / det;
        K = mul(Si, mul(Bt, PA));
        Mat Pn = add(add(Q, mul(At, PA)), mul(mul(At, PB), K), -1.0);
        for (int i = 0; i < Pn.r; ++i)
            for (int j = i + 1; j < Pn.c; ++j) { const double m = 0.5 * (Pn(i, j) + Pn(j, i)); Pn(i, j) = Pn(j, i) = m; }
        const double change = max_abs(add(Pn, P, -1.0)) / std::max(max_abs(Pn), 1e-12);
        P = Pn;
        if (change < 1e-10) break;
    }
    if (iters) *iters = it;
    return K;
}

// Radio espectral aproximado (potencias) de Ad - Bd K: solo para el informe.
inline double spectral_radius(const Mat& A) {
    Mat M = A;
    // ||A^(2^k)||^(1/2^k) -> rho(A); se normaliza en cada cuadrado para no desbordar
    double log_scale = 0.0;
    for (int i = 0; i < 10; ++i) {                // A^1024
        M = mul(M, M);
        const double m = std::max(max_abs(M), 1e-300);
        M = scale(M, 1.0 / m);
        log_scale = 2.0 * log_scale + std::log(m);
    }
    return std::exp(log_scale / 1024.0);
}

inline Design design(double v_r, double Ts, const Params& p) {
    Design d;
    d.v_r = v_r; d.Ts = Ts; d.p = p;
    const double tau = p.tau_act_s > 0.005f ? p.tau_act_s : 0.0;
    d.nx = tau > 0.0 ? 5 : 3;
    Mat Q(d.nx, d.nx), R(2, 2);
    Q(0, 0) = 1.0 / (double(p.ex_max_m) * p.ex_max_m);
    Q(1, 1) = 1.0 / (double(p.ey_max_m) * p.ey_max_m);
    Q(2, 2) = 1.0 / (double(p.eth_max_rad) * p.eth_max_rad);
    R(0, 0) = 1.0 / (double(p.dv_max_mps) * p.dv_max_mps);
    R(1, 1) = 1.0 / (double(p.dw_max_rad_s) * p.dw_max_rad_s);
    const double vr = std::max(v_r, 0.02);
    for (double k = -6.0; k <= 6.0001; k += 0.25) {
        Mat Ad, Bd;
        discrete_model(vr, vr * k, Ts, tau, Ad, Bd);
        int it = 0;
        const Mat K = riccati_gain(Ad, Bd, Q, R, &it);
        if (std::fabs(k) < 1e-9) d.iter_nominal = it;
        std::array<double, 10> row{};
        for (int i = 0; i < 2; ++i) for (int j = 0; j < d.nx; ++j) row[i * 5 + j] = K(i, j);
        d.kap.push_back(k);
        d.K.push_back(row);
        d.rho_max = std::max(d.rho_max, spectral_radius(add(Ad, mul(Bd, K), -1.0)));
    }
    d.valid = true;
    return d;
}

inline std::array<double, 10> gain_at(const Design& d, double kap) {
    kap = std::clamp(kap, d.kap.front(), d.kap.back());
    const double f = (kap - d.kap.front()) / 0.25;
    const int i = std::clamp(static_cast<int>(std::floor(f)), 0, static_cast<int>(d.kap.size()) - 2);
    const double a = f - i;
    std::array<double, 10> K{};
    for (int j = 0; j < 10; ++j) K[j] = (1.0 - a) * d.K[i][j] + a * d.K[i + 1][j];
    return K;
}

// ───────────────────────── Utilidades geometricas ────────────────────────────
inline double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// Minimos cuadrados de [1 t t^2] (ecuaciones normales 3x3)
inline bool quad_fit(const std::vector<double>& t, const std::vector<double>& v, double c[3]) {
    double S[3][3] = {}, b[3] = {};
    for (size_t i = 0; i < t.size(); ++i) {
        const double p[3] = {1.0, t[i], t[i] * t[i]};
        for (int r = 0; r < 3; ++r) { b[r] += p[r] * v[i]; for (int k = 0; k < 3; ++k) S[r][k] += p[r] * p[k]; }
    }
    // Gauss con pivoteo parcial
    int idx[3] = {0, 1, 2};
    for (int col = 0; col < 3; ++col) {
        int piv = col;
        for (int r = col + 1; r < 3; ++r) if (std::fabs(S[r][col]) > std::fabs(S[piv][col])) piv = r;
        if (std::fabs(S[piv][col]) < 1e-14) return false;
        if (piv != col) { for (int k = 0; k < 3; ++k) std::swap(S[piv][k], S[col][k]); std::swap(b[piv], b[col]); }
        for (int r = col + 1; r < 3; ++r) {
            const double f = S[r][col] / S[col][col];
            for (int k = col; k < 3; ++k) S[r][k] -= f * S[col][k];
            b[r] -= f * b[col];
        }
    }
    (void)idx;
    for (int r = 2; r >= 0; --r) {
        double s = b[r];
        for (int k = r + 1; k < 3; ++k) s -= S[r][k] * c[k];
        c[r] = s / S[r][r];
    }
    return std::isfinite(c[0]) && std::isfinite(c[1]) && std::isfinite(c[2]);
}

struct RefPoint { double x = 0, y = 0, th = 0, kap = 0; };

// ───────────────────────── Linea guardada (marco odometrico) ─────────────────
class PathMemory {
public:
    double fit_half_ = 0.04;   // medio ancho de la ventana del ajuste local [m]
    void clear() { X.clear(); Y.clear(); }
    bool empty() const { return X.size() < 2; }
    size_t size() const { return X.size(); }

    // pts: puntos de la linea en el marco del carro (X adelante, Y izquierda) [m]
    // pc : pose odometrica en la captura [x y th]
    // Devuelve false si la foto no trae suficiente linea.
    bool ingest(const std::vector<std::array<double, 2>>& pts, const double pc[3], double alpha,
                double min_len = 0.02) {
        if (pts.size() < 4) return false;
        // 1) Ajuste parametrico x(t), y(t) cuadratico. t = proyeccion sobre la cuerda
        //    primer->ultimo punto (la cuerda acumulada se infla con el ruido de los
        //    pixeles y deforma el ajuste). El tramo visible gira < 90 grados.
        std::vector<double> t(pts.size()), px(pts.size()), py(pts.size());
        const double ux0 = pts.back()[0] - pts.front()[0], uy0 = pts.back()[1] - pts.front()[1];
        const double ul = std::hypot(ux0, uy0);
        if (ul < min_len) return false;
        for (size_t i = 0; i < pts.size(); ++i) {
            px[i] = pts[i][0]; py[i] = pts[i][1];
            t[i] = ((px[i] - pts.front()[0]) * ux0 + (py[i] - pts.front()[1]) * uy0) / ul;
        }
        double tmin = t[0], tmax = t[0];
        for (double v : t) { tmin = std::min(tmin, v); tmax = std::max(tmax, v); }
        double cx[3], cy[3];
        if (!quad_fit(t, px, cx) || !quad_fit(t, py, cy)) return false;
        std::vector<double> Qx, Qy;
        const double c = std::cos(pc[2]), s = std::sin(pc[2]);
        // paso de ~5 mm medido sobre la curva ajustada
        for (double tq = std::max(0.0, tmin); tq <= tmax + 1e-9;) {
            const double lx = cx[0] + cx[1] * tq + cx[2] * tq * tq;
            const double ly = cy[0] + cy[1] * tq + cy[2] * tq * tq;
            Qx.push_back(pc[0] + c * lx - s * ly);
            Qy.push_back(pc[1] + s * lx + c * ly);
            const double dxt = cx[1] + 2 * cx[2] * tq, dyt = cy[1] + 2 * cy[2] * tq;
            tq += 0.005 / std::max(std::hypot(dxt, dyt), 0.2);
        }
        if (Qx.size() < 3) return false;

        if (empty()) {
            // Carro sobre la linea: se une el eje con el primer punto visto (Hermite)
            hermite(pc[0], pc[1], pc[2], Qx[0], Qy[0], std::atan2(Qy[1] - Qy[0], Qx[1] - Qx[0]), X, Y);
            if (!X.empty()) { X.pop_back(); Y.pop_back(); }
            X.insert(X.end(), Qx.begin(), Qx.end());
            Y.insert(Y.end(), Qy.begin(), Qy.end());
            return true;
        }
        // 2) Solo se busca DELANTE de la proyeccion del carro (en la U y en el cuello
        //    de la pista hay tramos viejos a pocos cm).
        const size_t jp = nearest(pc[0], pc[1], 0);
        size_t j = jp; double best = 1e18;
        for (size_t i = jp; i < X.size(); ++i) {
            const double d2 = (X[i] - Qx[0]) * (X[i] - Qx[0]) + (Y[i] - Qy[0]) * (Y[i] - Qy[0]);
            if (d2 < best) { best = d2; j = i; }
        }
        if (j + 1 < X.size()) {
            // Zona ya vista: promedio exponencial (cada tramo se ve ~10 veces)
            std::vector<double> so(X.size() - j, 0.0);
            for (size_t i = j + 1; i < X.size(); ++i)
                so[i - j] = so[i - j - 1] + std::hypot(X[i] - X[i - 1], Y[i] - Y[i - 1]);
            std::vector<double> nx = Qx, ny = Qy;
            double sn = 0.0; size_t k = 0;
            for (size_t i = 0; i < Qx.size(); ++i) {
                if (i) sn += std::hypot(Qx[i] - Qx[i - 1], Qy[i] - Qy[i - 1]);
                if (sn > so.back()) break;
                while (k + 1 < so.size() && so[k + 1] < sn) ++k;
                const double seg = std::max(so[k + 1 < so.size() ? k + 1 : k] - so[k], 1e-9);
                const double a = k + 1 < so.size() ? (sn - so[k]) / seg : 0.0;
                const size_t i0 = j + k, i1 = std::min(j + k + 1, X.size() - 1);
                const double ox = X[i0] + a * (X[i1] - X[i0]);
                const double oy = Y[i0] + a * (Y[i1] - Y[i0]);
                nx[i] = alpha * Qx[i] + (1.0 - alpha) * ox;
                ny[i] = alpha * Qy[i] + (1.0 - alpha) * oy;
            }
            X.resize(j); Y.resize(j);
            X.insert(X.end(), nx.begin(), nx.end());
            Y.insert(Y.end(), ny.begin(), ny.end());
        } else {
            // Hueco (la linea no se veia): union de Hermite respetando ambos rumbos
            const size_t n = X.size();
            const double th1 = std::atan2(Y[n - 1] - Y[n - 2], X[n - 1] - X[n - 2]);
            const double th2 = std::atan2(Qy[1] - Qy[0], Qx[1] - Qx[0]);
            std::vector<double> hx, hy;
            hermite(X[n - 1], Y[n - 1], th1, Qx[0], Qy[0], th2, hx, hy);
            for (size_t i = 1; i + 1 < hx.size(); ++i) { X.push_back(hx[i]); Y.push_back(hy[i]); }
            X.insert(X.end(), Qx.begin(), Qx.end());
            Y.insert(Y.end(), Qy.begin(), Qy.end());
        }
        prune(2.5);
        return true;
    }

    // Reemplaza la memoria por el camino X/Y dado (para guardar la prolongacion)
    void assign(std::vector<double> x, std::vector<double> y) { X = std::move(x); Y = std::move(y); }
    const std::vector<double>& xs() const { return X; }
    const std::vector<double>& ys() const { return Y; }

    // Referencia a 'lead' m delante de la proyeccion del carro. Si no hay linea vista
    // tan adelante, se prolonga con un arco de la curvatura del final (0.5 m).
    // ext_x/ext_y devuelven el camino prolongado y s_ref su abscisa.
    RefPoint reference(double xo, double yo, double lead, bool& extrap,
                       std::vector<double>& ext_x, std::vector<double>& ext_y,
                       double& s_ref, double& s_end_real) const {
        std::vector<double> sacum(X.size(), 0.0);
        for (size_t i = 1; i < X.size(); ++i) sacum[i] = sacum[i - 1] + std::hypot(X[i] - X[i - 1], Y[i] - Y[i - 1]);
        const double se = std::max(sacum.back() - 0.02, 0.0);
        RefPoint e0 = local_fit(sacum, se);
        ext_x.clear(); ext_y.clear();
        for (size_t i = 0; i < X.size() && sacum[i] <= se; ++i) { ext_x.push_back(X[i]); ext_y.push_back(Y[i]); }
        for (double dl = 0.005; dl <= 0.5; dl += 0.005) {
            const RefPoint q = arc(e0, dl);
            ext_x.push_back(q.x); ext_y.push_back(q.y);
        }
        std::vector<double> sext(ext_x.size(), 0.0);
        for (size_t i = 1; i < ext_x.size(); ++i) sext[i] = sext[i - 1] + std::hypot(ext_x[i] - ext_x[i - 1], ext_y[i] - ext_y[i - 1]);
        size_t jbest = 0; double best = 1e18;
        for (size_t i = 0; i < ext_x.size(); ++i) {
            const double d2 = (ext_x[i] - xo) * (ext_x[i] - xo) + (ext_y[i] - yo) * (ext_y[i] - yo);
            if (d2 < best) { best = d2; jbest = i; }
        }
        const double sp = sext[jbest];
        s_ref = sp + lead;
        s_end_real = se;
        extrap = s_ref > se;
        if (!extrap) return local_fit(sacum, s_ref);
        return arc(e0, s_ref - se);
    }

    // Rumbo y curvatura al final de lo visto (para prolongar con un arco)
    RefPoint end_state() const {
        std::vector<double> sacum(X.size(), 0.0);
        for (size_t i = 1; i < X.size(); ++i) sacum[i] = sacum[i - 1] + std::hypot(X[i] - X[i - 1], Y[i] - Y[i - 1]);
        return local_fit(sacum, std::max(sacum.back() - 0.02, 0.0));
    }
    static RefPoint arc_point(const RefPoint& e, double dl) { return arc(e, dl); }

    // Abscisas del camino prolongado (para guardar hasta s)
    static void cut(std::vector<double>& x, std::vector<double>& y, double s) {
        double acc = 0.0; size_t n = 1;
        for (; n < x.size(); ++n) {
            acc += std::hypot(x[n] - x[n - 1], y[n] - y[n - 1]);
            if (acc > s) break;
        }
        x.resize(std::min(n, x.size())); y.resize(std::min(n, y.size()));
    }

private:
    std::vector<double> X, Y;

    size_t nearest(double x, double y, size_t from) const {
        size_t j = from; double best = 1e18;
        for (size_t i = from; i < X.size(); ++i) {
            const double d2 = (X[i] - x) * (X[i] - x) + (Y[i] - y) * (Y[i] - y);
            if (d2 < best) { best = d2; j = i; }
        }
        return j;
    }

    void prune(double keep_m) {
        double acc = 0.0; size_t i = X.size() - 1;
        while (i > 0 && acc < keep_m) { acc += std::hypot(X[i] - X[i - 1], Y[i] - Y[i - 1]); --i; }
        if (i > 0) { X.erase(X.begin(), X.begin() + i); Y.erase(Y.begin(), Y.begin() + i); }
    }

    static void hermite(double x0, double y0, double t0, double x1, double y1, double t1,
                        std::vector<double>& hx, std::vector<double>& hy) {
        const double L = std::hypot(x1 - x0, y1 - y0);
        const int n = std::max(static_cast<int>(std::ceil(L / 0.005)), 2);
        hx.clear(); hy.clear();
        for (int i = 0; i <= n; ++i) {
            const double u = static_cast<double>(i) / n;
            const double h00 = 2 * u * u * u - 3 * u * u + 1, h10 = u * u * u - 2 * u * u + u;
            const double h01 = -2 * u * u * u + 3 * u * u, h11 = u * u * u - u * u;
            hx.push_back(h00 * x0 + h10 * L * std::cos(t0) + h01 * x1 + h11 * L * std::cos(t1));
            hy.push_back(h00 * y0 + h10 * L * std::sin(t0) + h01 * y1 + h11 * L * std::sin(t1));
        }
    }

    // Ajuste cuadratico local x(s), y(s) en +-4 cm: posicion, rumbo y curvatura
    RefPoint local_fit(const std::vector<double>& sacum, double s0) const {
        double a = s0 - fit_half_, b = s0 + fit_half_;
        if (a < sacum.front()) { b += sacum.front() - a; a = sacum.front(); }
        if (b > sacum.back()) { a = std::max(a - (b - sacum.back()), sacum.front()); b = sacum.back(); }
        std::vector<double> d, vx, vy;
        for (size_t i = 0; i < X.size(); ++i)
            if (sacum[i] >= a && sacum[i] <= b) { d.push_back(sacum[i] - s0); vx.push_back(X[i]); vy.push_back(Y[i]); }
        RefPoint r;
        double ca[3], cb[3];
        if (d.size() < 4 || !quad_fit(d, vx, ca) || !quad_fit(d, vy, cb)) {
            size_t i = 0;
            while (i + 2 < X.size() && sacum[i + 1] < s0) ++i;
            r.x = X[i]; r.y = Y[i];
            r.th = std::atan2(Y[i + 1] - Y[i], X[i + 1] - X[i]);
            return r;
        }
        r.x = ca[0]; r.y = cb[0];
        r.th = std::atan2(cb[1], ca[1]);
        const double den = std::pow(ca[1] * ca[1] + cb[1] * cb[1], 1.5);
        r.kap = den > 1e-9 ? 2.0 * (ca[1] * cb[2] - cb[1] * ca[2]) / den : 0.0;
        r.kap = std::clamp(r.kap, -6.0, 6.0);
        return r;
    }

    static RefPoint arc(const RefPoint& e, double dl) {
        RefPoint q = e;
        if (std::fabs(e.kap) < 1e-6) {
            q.x = e.x + dl * std::cos(e.th); q.y = e.y + dl * std::sin(e.th);
        } else {
            q.x = e.x + (std::sin(e.th + e.kap * dl) - std::sin(e.th)) / e.kap;
            q.y = e.y - (std::cos(e.th + e.kap * dl) - std::cos(e.th)) / e.kap;
        }
        q.th = e.th + e.kap * dl;
        return q;
    }
};

// ───────────────────────── Odometria ─────────────────────────────────────────
class Odometry {
public:
    struct Pose { uint64_t t_ms = 0; double x = 0, y = 0, th = 0; };

    void reset() { have_ = false; hist_.clear(); x_ = y_ = th_ = 0; v_ = w_ = 0; sign_l_ = sign_r_ = 1; bad_l_ = bad_r_ = 0; samples_ = 0; }
    bool valid() const { return have_ && samples_ >= 2; }
    double x() const { return x_; }
    double y() const { return y_; }
    double th() const { return th_; }
    double v() const { return v_; }
    double w() const { return w_; }

    // Devuelve true si entro una muestra nueva del hub
    bool update(const MotorTelemetry& m, const Params& p) {
        if (!m.valid || m.cpr <= 0) return false;
        if (have_ && m.sequence == seq_ && m.boot_id == boot_) return false;
        const bool rebase = !have_ || m.boot_id != boot_ || m.reset_epoch != epoch_ ||
            m.sample_ms <= sample_ms_ || m.sample_ms - sample_ms_ > 500;
        if (rebase) {
            have_ = true; seq_ = m.sequence; boot_ = m.boot_id; epoch_ = m.reset_epoch;
            sample_ms_ = m.sample_ms; cl_ = m.left_count; cr_ = m.right_count;
            v_ = w_ = 0.0;
            push(m.received_ms);
            return true;
        }
        const double dt = (m.sample_ms - sample_ms_) / 1000.0;
        const double cpr = p.cpr_override > 1.0f ? p.cpr_override : static_cast<double>(m.cpr);
        const double k = 2.0 * kPi * p.wheel_radius_m / cpr;
        const int64_t dl = m.left_count - cl_, dr = m.right_count - cr_;
        // Signo de cada encoder: si la rueda gira hacia delante (RPM medida > 20) y la
        // cuenta baja de forma repetida, se invierte el signo de ese encoder.
        learn_sign(dl, m.left_measured_rpm, sign_l_, bad_l_);
        learn_sign(dr, m.right_measured_rpm, sign_r_, bad_r_);
        const double dsl = k * sign_l_ * static_cast<double>(dl);
        const double dsr = k * sign_r_ * static_cast<double>(dr);
        const double ds = 0.5 * (dsr + dsl);
        const double dth = (dsr - dsl) / p.track_m;
        x_ += ds * std::cos(th_ + 0.5 * dth);
        y_ += ds * std::sin(th_ + 0.5 * dth);
        th_ += dth;
        // v y w medidas: promedio de las dos ultimas muestras (baja la cuantizacion)
        const double vn = ds / dt, wn = dth / dt;
        v_ = samples_ >= 1 ? 0.5 * (vn + vprev_) : vn;
        w_ = samples_ >= 1 ? 0.5 * (wn + wprev_) : wn;
        vprev_ = vn; wprev_ = wn;
        seq_ = m.sequence; sample_ms_ = m.sample_ms; cl_ = m.left_count; cr_ = m.right_count;
        ++samples_;
        push(m.received_ms);
        return true;
    }

    // Pose odometrica en la hora del PC t_ms (interpolada en el historial)
    void pose_at(uint64_t t_ms, double out[3]) const {
        out[0] = x_; out[1] = y_; out[2] = th_;
        if (hist_.empty()) return;
        if (t_ms <= hist_.front().t_ms) { out[0] = hist_.front().x; out[1] = hist_.front().y; out[2] = hist_.front().th; return; }
        for (size_t i = hist_.size() - 1; i > 0; --i) {
            if (hist_[i - 1].t_ms <= t_ms) {
                const Pose& a = hist_[i - 1]; const Pose& b = hist_[i];
                if (t_ms >= b.t_ms) { out[0] = b.x; out[1] = b.y; out[2] = b.th; return; }
                const double f = double(t_ms - a.t_ms) / std::max<double>(1.0, double(b.t_ms - a.t_ms));
                out[0] = a.x + f * (b.x - a.x); out[1] = a.y + f * (b.y - a.y); out[2] = a.th + f * (b.th - a.th);
                return;
            }
        }
    }

private:
    void push(uint64_t t) {
        hist_.push_back({t, x_, y_, th_});
        while (hist_.size() > 150) hist_.pop_front();     // ~3 s
    }
    static void learn_sign(int64_t dcount, float rpm, int& sign, int& bad) {
        if (std::fabs(rpm) < 20.0f || dcount == 0) return;
        const bool against = (dcount * sign > 0) != (rpm > 0.0f);
        bad = against ? bad + 1 : 0;
        if (bad >= 5) { sign = -sign; bad = 0; }
    }
    bool have_ = false;
    uint64_t seq_ = 0; uint32_t boot_ = 0, epoch_ = 0, sample_ms_ = 0;
    int64_t cl_ = 0, cr_ = 0;
    double x_ = 0, y_ = 0, th_ = 0, v_ = 0, w_ = 0, vprev_ = 0, wprev_ = 0;
    int sign_l_ = 1, sign_r_ = 1, bad_l_ = 0, bad_r_ = 0;
    int samples_ = 0;
    std::deque<Pose> hist_;
};

// ───────────────────────── Controlador ───────────────────────────────────────
struct Output {
    bool active = false;          // false: sin encoders o sin linea (ruedas en 0)
    float left_rpm = 0, right_rpm = 0;
    float v_mps = 0, w_rad_s = 0;
    float ex = 0, ey = 0, eth = 0, kappa = 0;
    bool extrap = false, searching = false;
 float blind_m = 0;
    int mem_points = 0; float lead_m = 0, s_ref = 0, s_end = 0;
    int phase = 0;                // 0 normal, 1 prolongacion (sin linea a la vista), 2 busqueda
    const char* status = "";
};

class Controller {
public:
    void reset() {
        odo_.reset(); mem_.clear(); lead_ = 0; blind_ = 0; searching_ = false; search_turn_ = 0;
        started_ms_ = 0; u_prev_ = {0, 0}; last_kap_ = 0; last_ey_ = 0; kap_f_ = 0; w_prev_ = 0;
        blind_arc_ = false; arc0_ = RefPoint{};
    }

    const Design& design_info() const { return des_; }
    const Odometry& odometry() const { return odo_; }
    const PathMemory& memory() const { return mem_; }

    // now_ms: hora del PC (steady_clock). tel: ultima telemetria fresca (o nullptr).
    // line: cuadro NUEVO (o nullptr si no hay cuadro nuevo). frame_ms: hora de llegada.
    // v_ref: velocidad de referencia [m/s]. Ts: periodo nominal del lazo [s].
    Output step(uint64_t now_ms, const MotorTelemetry* tel, const LineResult* line,
                uint64_t frame_ms, double v_ref, double Ts, double dt, const Params& p) {
        Output o;
        ensure_design(v_ref, Ts, p);
        if (tel) odo_.update(*tel, p);
        if (!odo_.valid()) { o.status = "LQR pose: esperando encoders"; return o; }
        if (started_ms_ == 0) started_ms_ = now_ms;

        // 1) Cuadro nuevo -> linea guardada
        if (line && line->detected && !line->scene_obscured && line->ground_path.size() >= 4) {
            std::vector<std::array<double, 2>> pts;
            pts.reserve(line->ground_path.size());
            for (const auto& g : line->ground_path) {
                if (!std::isfinite(g.x) || !std::isfinite(g.y)) continue;
                pts.push_back({g.y / 100.0, -g.x / 100.0});   // X adelante, Y izquierda [m]
            }
            const uint64_t lat = static_cast<uint64_t>(std::max(0.0f, p.cam_latency_ms));
            double pc[3];
            odo_.pose_at(frame_ms > lat ? frame_ms - lat : frame_ms, pc);
            // Al reaparecer la linea despues de un tramo ciego (o de la busqueda), lo
            // guardado delante del carro era una prolongacion: se descarta y se une el
            // carro (pose de la captura) con lo que se ve ahora con una curva de Hermite.
            const double alpha = std::clamp<double>(p.fusion_alpha, 0.05, 1.0);
            if (searching_ || blind_arc_) {
                // Se exige un tramo de al menos 3 cm: lo primero que entra por el borde
                // del campo visual es corto y su rumbo es poco confiable.
                PathMemory fresh;
                fresh.fit_half_ = mem_.fit_half_;
                if (fresh.ingest(pts, pc, alpha, 0.03)) {
                    mem_ = fresh; lead_ = 0; blind_ = 0; searching_ = false; blind_arc_ = false;
                }
            } else if (mem_.ingest(pts, pc, alpha)) {
                blind_ = 0;
            }
        }
        if (mem_.empty()) { o.status = "LQR pose: esperando la linea"; return o; }

        // 2) Busqueda: giro en el sitio hacia el ultimo lado (sin retroceso)
        const double k_rpm = p.wheel_radius_m * 2.0 * kPi / 60.0;
        if (searching_) {
            const int dir = search_dir_;
            o.searching = true; o.phase = 2; o.active = true;
            o.left_rpm = dir > 0 ? 0.0f : p.search_rpm;
            o.right_rpm = dir > 0 ? p.search_rpm : 0.0f;
            search_turn_ += std::fabs(odo_.w()) * dt;
            if (search_turn_ > 2.0 * kPi) { o.left_rpm = o.right_rpm = 0; o.active = false; o.status = "LQR pose: linea perdida (STOP)"; }
            else o.status = "LQR pose: buscando la linea";
            return o;
        }

        // 3) Referencia
        bool extrap = false; double s_ref = 0, s_end = 0;
        RefPoint ref;
        if (!blind_arc_) {
            std::vector<double> ex_x, ex_y;
            ref = mem_.reference(odo_.x(), odo_.y(), lead_, extrap, ex_x, ex_y, s_ref, s_end);
            if (extrap) {
                // La camara ya no ve mas linea: se CONGELA un arco con el rumbo y la
                // curvatura del final de lo visto y se sigue ese arco hasta que la linea
                // reaparezca (no se reajusta en cada periodo, eso la deformaba).
                blind_arc_ = true;
                arc0_ = mem_.end_state();
                arc0_.kap = std::clamp(arc0_.kap, -5.5, 5.5);   // la pista no baja de R = 0.20 m
                blind_ = 0.0; arc_sp_ = 0.0;
            }
        }
        if (blind_arc_) {
            extrap = true;
            // proyeccion del carro sobre el arco congelado (muestreado cada 5 mm)
            // (busqueda local alrededor de la proyeccion anterior: en una circunferencia
            //  el punto mas cercano podria saltar a otra vuelta del arco)
            double best = 1e18, sp = arc_sp_;
            for (double dl = arc_sp_ - 0.05; dl <= arc_sp_ + 0.10; dl += 0.0025) {
                const RefPoint q = PathMemory::arc_point(arc0_, dl);
                const double d2 = (q.x - odo_.x()) * (q.x - odo_.x()) + (q.y - odo_.y()) * (q.y - odo_.y());
                if (d2 < best) { best = d2; sp = dl; }
            }
            arc_sp_ = sp;
            s_ref = sp + lead_; s_end = 0.0;
            ref = PathMemory::arc_point(arc0_, s_ref);
            blind_ = std::max(0.0, sp);
            if (blind_ > p.blind_max_m) {
                searching_ = true; blind_arc_ = false; search_turn_ = 0;
                search_dir_ = std::fabs(arc0_.kap) > 0.5 ? (arc0_.kap > 0 ? 1 : -1) : (last_ey_ >= 0 ? 1 : -1);
                o.status = "LQR pose: buscando la linea"; o.phase = 2; o.searching = true; o.active = true;
                return o;
            }
        }
        const double ramp = std::clamp(static_cast<double>(now_ms - started_ms_) / 300.0, 0.0, 1.0);
        const double vr = v_ref * ramp * (extrap ? std::clamp<double>(p.v_blind_ratio, 0.2, 1.0) : 1.0);
        lead_ = std::clamp(lead_ + (vr - odo_.v()) * dt, -0.02, static_cast<double>(p.lead_max_m));

        // 4) Error en el marco del carro y LQR
        const double c = std::cos(odo_.th()), s = std::sin(odo_.th());
        const double dx = ref.x - odo_.x(), dy = ref.y - odo_.y();
        const double ex = c * dx + s * dy, ey = -s * dx + c * dy;
        const double eth = wrap(ref.th - odo_.th());
        // Curvatura filtrada (la de un ajuste local es ruidosa) y prealimentacion
        const double a_k = p.kappa_tau_s > 0.001f ? std::clamp(dt / (p.kappa_tau_s + dt), 0.0, 1.0) : 1.0;
        kap_f_ += a_k * (ref.kap - kap_f_);
        const double kap = kap_f_ * std::clamp<double>(p.kappa_ff, 0.0, 1.0);
        const auto K = gain_at(des_, kap);
        // Saturacion de los errores que entran al LQR: un salto de la referencia
        // (reenganche despues de una curva ciega) no debe pedir un volantazo.
        const double ey_c = std::clamp(ey, -double(p.ey_sat_m), double(p.ey_sat_m));
        const double eth_c = std::clamp(eth, -double(p.eth_sat_rad), double(p.eth_sat_rad));
        double xs[5] = {std::clamp(ex, -0.05, 0.05), ey_c, eth_c, 0, 0};
        if (des_.nx == 5) {
            xs[3] = vr * std::cos(eth) - odo_.v();
            xs[4] = vr * kap - odo_.w();
        }
        double u[2] = {0, 0};
        for (int i = 0; i < 2; ++i) for (int j = 0; j < des_.nx; ++j) u[i] -= K[i * 5 + j] * xs[j];
        double v = vr * std::cos(eth) - u[0];
        double w = vr * kap - u[1];
        // Limite de la aceleracion angular (rad/s^2): suaviza los cambios bruscos de giro
        if (p.w_slew_rad_s2 > 0.0f) {
            const double dw_max = double(p.w_slew_rad_s2) * dt;
            w = std::clamp(w, w_prev_ - dw_max, w_prev_ + dw_max);
        }
        w_prev_ = w;
        v = std::clamp(v, 0.0, 1.6 * std::max(v_ref, 0.05));
        const double rpm_max = std::max(1.6 * v_ref / k_rpm, 150.0);
        o.left_rpm = static_cast<float>(std::clamp((v - w * p.track_m / 2.0) / k_rpm, 0.0, rpm_max));
        o.right_rpm = static_cast<float>(std::clamp((v + w * p.track_m / 2.0) / k_rpm, 0.0, rpm_max));
        o.active = true; o.v_mps = float(v); o.w_rad_s = float(w);
        o.ex = float(ex); o.ey = float(ey); o.eth = float(eth); o.kappa = float(kap);
        o.extrap = extrap; o.blind_m = float(blind_); o.phase = extrap ? 1 : 0;
        o.mem_points = int(mem_.size()); o.lead_m = float(lead_); o.s_ref = float(s_ref); o.s_end = float(s_end);
        o.status = extrap ? "LQR pose: sin linea, siguiendo el arco" : "LQR pose: siguiendo";
        last_kap_ = kap_f_; last_ey_ = ey;
        return o;
    }

private:
    void ensure_design(double v_r, double Ts, const Params& p) {
        const bool same = des_.valid && std::fabs(des_.v_r - v_r) < 0.005 && std::fabs(des_.Ts - Ts) < 1e-6 &&
            des_.p.ex_max_m == p.ex_max_m && des_.p.ey_max_m == p.ey_max_m && des_.p.eth_max_rad == p.eth_max_rad &&
            des_.p.dv_max_mps == p.dv_max_mps && des_.p.dw_max_rad_s == p.dw_max_rad_s && des_.p.tau_act_s == p.tau_act_s;
        if (!same) des_ = design(v_r, Ts, p);
    }
    Design des_;
    Odometry odo_;
    PathMemory mem_;
    double kap_f_ = 0, w_prev_ = 0;
    bool blind_arc_ = false;
    RefPoint arc0_{};
    double arc_sp_ = 0.0;
    double lead_ = 0, blind_ = 0, search_turn_ = 0, last_kap_ = 0, last_ey_ = 0;
    bool searching_ = false; int search_dir_ = 1;
    uint64_t started_ms_ = 0;
    std::array<double, 2> u_prev_{};
};

} // namespace pose_lqr
