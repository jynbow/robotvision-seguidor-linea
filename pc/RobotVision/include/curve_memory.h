#pragma once
#include "ground_geometry.h"
#include <algorithm>
#include <cmath>

inline constexpr double MEMORY_PI = 3.14159265358979323846;
inline double wrap_radians(double a) { return std::remainder(a, 2.0 * MEMORY_PI); }

struct OdomPose {
    double x = 0, y = 0, yaw = 0; // +yaw derecha
    double wheel_travel = 0, yaw_travel = 0;
};

inline GroundPoint to_world(const GroundPoint& p, const OdomPose& pose) {
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    return {pose.x + c*p.x + s*p.y, pose.y - s*p.x + c*p.y};
}
inline GroundPoint to_robot(const GroundPoint& p, const OdomPose& pose) {
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    return {c*(p.x-pose.x) - s*(p.y-pose.y),
            s*(p.x-pose.x) + c*(p.y-pose.y)};
}

// Integra incrementos de cuentas, NO el PWM ni las RPM solicitadas.
class WheelOdometry {
public:
    OdomPose pose;
    unsigned generation = 0;
    bool ready = false;

    bool update(const MotorTelemetry& t, uint64_t now) {
        if (!t.valid || now < t.received_ms ||
            now-t.received_ms > MOTOR_TELEMETRY_FRESH_MS ||
            !t.driver_enabled || t.fault || t.manual_active || t.cpr < 10) {
            invalidate();
            return false;
        }
        if (!baseline_ || t.boot_id != last_.boot_id ||
            t.reset_epoch != last_.reset_epoch || t.cpr != last_.cpr) {
            ++generation;
            pose = {};
            last_ = t;
            baseline_ = true;
            ready = false;
            return false; // dos muestras antes de habilitar memoria
        }
        if (t.sample_ms == last_.sample_ms) return ready;
        const uint32_t dt_ms = t.sample_ms - last_.sample_ms; // admite wrap de millis
        auto count_delta = [](int64_t a, int64_t b) {
            int64_t delta = a-b; // contadores firmados de 32 bits de la ESP
            if (delta > INT32_MAX) delta -= INT64_C(4294967296);
            if (delta < INT32_MIN) delta += INT64_C(4294967296);
            return delta;
        };
        const double dl_counts = static_cast<double>(count_delta(t.left_count,last_.left_count));
        const double dr_counts = static_cast<double>(count_delta(t.right_count,last_.right_count));
        const double max_counts = t.cpr * 800.0 / 60000.0 * dt_ms + 4.0;
        if (dt_ms == 0 || dt_ms > 500 || std::abs(dl_counts) > max_counts ||
            std::abs(dr_counts) > max_counts) {
            invalidate();
            return false;
        }
        const double cm_per_count = MEMORY_PI * WHEEL_DIAMETER_CM / t.cpr;
        const double dl = dl_counts * cm_per_count, dr = dr_counts * cm_per_count;
        const double ds = (dl+dr)*0.5, angle = (dl-dr)/WHEEL_TRACK_CM;
        const double half = angle*0.5;
        const double sinc = std::abs(half) < 1e-8 ? 1.0 : std::sin(half)/half;
        pose.x += ds*sinc*std::sin(pose.yaw+half);
        pose.y += ds*sinc*std::cos(pose.yaw+half);
        pose.yaw += angle;
        pose.wheel_travel += (std::abs(dl)+std::abs(dr))*0.5;
        pose.yaw_travel += std::abs(angle);
        last_ = t;
        ready = true;
        return true;
    }
private:
    bool baseline_ = false;
    MotorTelemetry last_;
    void invalidate() {
        if (baseline_) ++generation;
        baseline_ = false;
        ready = false;
    }
};

struct CurveMemoryDecision {
    bool use_memory = false;
    bool stop = false;
    GroundPoint target;
    double curvature = 0.0; // cm^-1, limite geometrico para pivotar sin reversa
    float elapsed_s = 0.0f, yaw_deg = 0.0f;
    const char* status = "SIN CURVA";
};

class CurveMemory {
public:
    void reset() { *this = CurveMemory{}; }
    bool active() const { return recovering_; }

    CurveMemoryDecision step(const LineResult& line, bool new_frame, bool camera_fresh,
                             const WheelOdometry& odom, uint64_t now) {
        CurveMemoryDecision out;
        if (blocked_) { out.stop=true; out.status=blocked_reason_; return out; }
        if (!camera_fresh || line.scene_obscured) {
            if (recovering_) return fail(line.scene_obscured ?
                "PARADA: CAMARA TAPADA" : "PARADA: VIDEO ATRASADO");
            reset(); out.status="SIN VISION UTIL"; return out;
        }
        if (!odom.ready || (armed_ && odom.generation != generation_)) {
            if (recovering_) return fail("PARADA: ODOMETRIA INVALIDA");
            reset(); out.status="SIN ODOMETRIA"; return out;
        }
        const auto& pose = odom.pose;
        const bool seen = line.detected && line_values_finite(line);

        if (!recovering_) {
            if (armed_ && (now-seen_curve_ms_ > CURVE_MEMORY_ARM_TTL_MS ||
                          pose.wheel_travel-stored_travel_ > GROUND_FAR_CM)) {
                reset();
            }
            if (new_frame) {
                if (seen && is_closed_curve(line)) {
                    const int side = line.turn_angle_deg > 0 ? 1 : -1;
                    if (side != candidate_side_) { confirm_=0; candidate_side_=side; }
                    ++confirm_;
                    if (confirm_ >= CURVE_CONFIRM_FRAMES) {
                        path_.clear();
                        for (const auto& p : line.ground_path) path_.push_back(to_world(p,pose));
                        const double heading = tail_heading(line.ground_path);
                        goal_yaw_ = pose.yaw + heading;
                        side_ = side;
                        armed_ = true;
                        generation_ = odom.generation;
                        seen_curve_ms_ = now;
                        stored_travel_ = pose.wheel_travel;
                    }
                } else confirm_=0;
            }
            if (!armed_) { out.status=confirm_ ? "CONFIRMANDO CURVA" : "SIN CURVA"; return out; }
            out.status=side_ > 0 ? "CURVA DERECHA GUARDADA" : "CURVA IZQUIERDA GUARDADA";
            // Se conserva el seguimiento visual mientras la linea siga presente.
            if (seen || !new_frame) return out;
            recovering_=true;
            blind_start_ms_=now;
            blind_start_travel_=progress_travel_=pose.wheel_travel;
            blind_start_yaw_=pose.yaw_travel;
            progress_ms_=now;
            reacquire_=0;
            yaw_budget_=std::min<double>(CURVE_MEMORY_MAX_YAW_DEG,
                std::abs(wrap_radians(goal_yaw_-pose.yaw))*180.0/MEMORY_PI + 20.0);
        }

        out.elapsed_s=static_cast<float>((now-blind_start_ms_)*0.001);
        out.yaw_deg=static_cast<float>((pose.yaw_travel-blind_start_yaw_)*180.0/MEMORY_PI);
        if (now-blind_start_ms_ >= CURVE_MEMORY_MAX_BLIND_MS ||
            pose.wheel_travel-blind_start_travel_ >= CURVE_MEMORY_MAX_TRAVEL_CM ||
            out.yaw_deg >= yaw_budget_) return fail("PARADA: LIMITE DE MEMORIA");
        if (pose.wheel_travel-progress_travel_ >= 0.15) {
            progress_ms_=now; progress_travel_=pose.wheel_travel;
        }
        if (now-progress_ms_ >= CURVE_MEMORY_STALL_MS) return fail("PARADA: SIN AVANCE ENCODERS");

        std::vector<GroundPoint> local;
        local.reserve(path_.size());
        for (const auto& p : path_) local.push_back(to_robot(p,pose));
        if (new_frame) {
            const bool consistent = seen && matches_exit(line, local,
                                       wrap_radians(goal_yaw_-pose.yaw));
            reacquire_ = consistent ? reacquire_+1 : 0;
            if (reacquire_ >= CURVE_REACQUIRE_FRAMES) {
                reset(); out.status="VISION RECUPERADA"; return out;
            }
        }
        if (local.size()<2 || ground_distance(local.back())<2.5)
            return fail("PARADA: TRAMO RECORDADO AGOTADO");
        // Buscar progreso sobre la polilinea; no perseguir puntos ya rebasados.
        size_t nearest=0;
        GroundPoint closest=local.front();
        double nearest_distance=ground_distance(closest);
        for (size_t i=1; i<local.size(); ++i) {
            const auto a=local[i-1], b=local[i];
            const double dx=b.x-a.x, dy=b.y-a.y, l2=dx*dx+dy*dy;
            const double t=l2<1e-9 ? 0.0 : std::clamp(-(a.x*dx+a.y*dy)/l2,0.0,1.0);
            GroundPoint p{a.x+t*dx,a.y+t*dy};
            if (ground_distance(p)<nearest_distance) {
                nearest_distance=ground_distance(p); closest=p; nearest=i-1;
            }
        }
        std::vector<GroundPoint> remaining{closest};
        remaining.insert(remaining.end(),local.begin()+nearest+1,local.end());
        out.target=ground_lookahead(remaining,CURVE_MEMORY_LOOKAHEAD_CM);
        const double l2=out.target.x*out.target.x+out.target.y*out.target.y;
        if (l2<4 || !std::isfinite(l2)) return fail("PARADA: OBJETIVO INVALIDO");
        const double remaining_yaw=wrap_radians(goal_yaw_-pose.yaw);
        if (out.target.y <= 0.5) {
            if (side_*remaining_yaw <= 0.0 || std::abs(remaining_yaw)<0.20)
                return fail("PARADA: GIRO ESTIMADO COMPLETO");
            // Pivotar sobre una rueda: nunca invertir ambas ni dar vueltas libres.
            out.curvature=side_*2.0/WHEEL_TRACK_CM;
        } else {
            out.curvature=std::clamp(2.0*out.target.x/l2,
                                   -2.0/WHEEL_TRACK_CM,2.0/WHEEL_TRACK_CM);
        }
        out.use_memory=true;
        out.status=reacquire_ ? "CONFIRMANDO RECUPERACION" : "SIGUIENDO CURVA RECORDADA";
        return out;
    }

private:
    std::vector<GroundPoint> path_;
    bool armed_=false, recovering_=false, blocked_=false;
    const char* blocked_reason_="PARADA";
    int confirm_=0, reacquire_=0, candidate_side_=0, side_=0;
    unsigned generation_=0;
    uint64_t seen_curve_ms_=0, blind_start_ms_=0, progress_ms_=0;
    double goal_yaw_=0, stored_travel_=0, blind_start_travel_=0;
    double blind_start_yaw_=0, progress_travel_=0, yaw_budget_=0;

    CurveMemoryDecision fail(const char* reason) {
        blocked_=true; blocked_reason_=reason;
        CurveMemoryDecision result; result.stop=true; result.status=reason; return result;
    }
    static double tail_heading(const std::vector<GroundPoint>& p) {
        if (p.size()<2) return 0;
        size_t i=p.size()-2;
        while (i>0 && ground_distance(p.back(),p[i])<2.0) --i;
        return std::atan2(p.back().x-p[i].x,p.back().y-p[i].y);
    }
    static bool is_closed_curve(const LineResult& line) {
        const double angle=std::abs(line.turn_angle_deg);
        const double exit_angle=std::abs(tail_heading(line.ground_path))*180.0/MEMORY_PI;
        return line.corner_detected && angle>=CURVE_MIN_ANGLE_DEG && angle<=130.0 &&
               line.turn_angle_deg * tail_heading(line.ground_path)>0.0 &&
               line.ground_path.size()>=4 && line.path_length_cm>=5.0 &&
               exit_angle>=25.0 && exit_angle<=150.0;
    }
    static bool matches_exit(const LineResult& line,
                             const std::vector<GroundPoint>& expected, double exit_yaw) {
        if (line.ground_path.size()<3 || expected.empty()) return false;
        if (std::abs(wrap_radians(tail_heading(line.ground_path)-exit_yaw)) >
            35.0*MEMORY_PI/180.0) return false;
        // La camara adelantada puede recuperar una parte situada MAS ALLA
        // del extremo recordado. Validar contra la prolongacion de la salida,
        // solo para reconocerla, nunca para conducir sin imagen por ese tramo.
        const auto end=expected.back();
        const double heading=tail_heading(expected);
        const double tx=std::sin(heading), ty=std::cos(heading);
        size_t matching=0;
        for (const auto& p : line.ground_path) {
            const double dx=p.x-end.x, dy=p.y-end.y;
            const double lateral=std::abs(dx*ty-dy*tx);
            const double along=dx*tx+dy*ty;
            if (lateral<=2.5 && along>=-3.0) ++matching;
        }
        return matching*10 >= line.ground_path.size()*7;
    }
};
