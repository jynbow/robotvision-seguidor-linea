#pragma once
#include "config.h"
#include <algorithm>
#include <cmath>

// X a la derecha; Y hacia delante. Origen: centro del eje motriz.
// Modelo pinhole del plano del suelo, sin distorsion ni yaw/roll de montaje.
// Los extremos medidos pertenecen a la vista DESPUES del recorte superior.
// Se resuelve la apertura vertical usando altura, offset y extremos visibles.
// No se interpola linealmente entre centimetros y filas.
class GroundGeometry {
public:
    GroundGeometry() {
        const double near_angle = std::atan2(
            CAMERA_HEIGHT_CM, GROUND_NEAR_CM - CAMERA_AXLE_OFFSET_CM);
        const double far_angle = std::atan2(
            CAMERA_HEIGHT_CM, GROUND_FAR_CM - CAMERA_AXLE_OFFSET_CM);
        // Coordenada vertical normalizada respecto al centro optico del sensor.
        // La ROI mueve el borde superior pero no el centro optico.
        top_ray_ = 2.0 * ROI_TOP_PERCENT / 100.0 - 1.0;
        double lo = 0.0, hi = 10.0;
        for (int i = 0; i < 60; ++i) {
            const double mid = (lo + hi) * 0.5;
            const double span = std::atan(mid) - std::atan(top_ray_ * mid);
            if (span < near_angle - far_angle) lo = mid;
            else hi = mid;
        }
        half_fov_tan_ = (lo + hi) * 0.5;
        const double pitch = near_angle - std::atan(half_fov_tan_);
        sin_pitch_ = std::sin(pitch);
        cos_pitch_ = std::cos(pitch);
        near_denominator_ = sin_pitch_ + half_fov_tan_ * cos_pitch_;
    }

    GroundPoint project(double u, double v,
                        int width = PROC_WIDTH, int height = PROC_HEIGHT) const {
        const double ray = top_ray_ + (1.0 - top_ray_) * v / (height - 1);
        const double denominator = sin_pitch_ + ray * half_fov_tan_ * cos_pitch_;
        return {
            (u / (width - 1) - 0.5) * GROUND_NEAR_WIDTH_CM *
                near_denominator_ / denominator,
            CAMERA_AXLE_OFFSET_CM + CAMERA_HEIGHT_CM *
                (cos_pitch_ - ray * half_fov_tan_ * sin_pitch_) / denominator
        };
    }

    // Proyeccion inversa para dibujar el objetivo interpolado en el suelo.
    GroundPoint image(const GroundPoint& p,
                      int width = PROC_WIDTH, int height = PROC_HEIGHT) const {
        const double z = p.y - CAMERA_AXLE_OFFSET_CM;
        const double ray = (CAMERA_HEIGHT_CM * cos_pitch_ - z * sin_pitch_) /
            (half_fov_tan_ * (z * cos_pitch_ + CAMERA_HEIGHT_CM * sin_pitch_));
        const double denominator = sin_pitch_ + ray * half_fov_tan_ * cos_pitch_;
        return {
            (0.5 + p.x * denominator /
                (GROUND_NEAR_WIDTH_CM * near_denominator_)) * (width - 1),
            (ray - top_ray_) / (1.0 - top_ray_) * (height - 1)
        };
    }

private:
    double top_ray_ = 0.0, half_fov_tan_ = 0.0;
    double sin_pitch_ = 0.0, cos_pitch_ = 1.0, near_denominator_ = 1.0;
};

inline double ground_distance(const GroundPoint& a, const GroundPoint& b = {}) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

// Primer cruce hacia fuera de la circunferencia de anticipacion. La trayectoria
// empieza a 18.5 cm aproximadamente, no en el eje (zona ciega, no inventar pista).
inline GroundPoint ground_lookahead(const std::vector<GroundPoint>& path,
                                   double radius_cm) {
    if (path.empty()) return {};
    if (ground_distance(path.front()) >= radius_cm) return path.front();
    for (size_t i = 1; i < path.size(); ++i) {
        if (ground_distance(path[i]) < radius_cm) continue;
        const GroundPoint a = path[i - 1];
        const GroundPoint delta{path[i].x - a.x, path[i].y - a.y};
        const double aa = delta.x * delta.x + delta.y * delta.y;
        if (aa < 1e-12) continue;
        const double bb = 2.0 * (a.x * delta.x + a.y * delta.y);
        const double cc = a.x * a.x + a.y * a.y - radius_cm * radius_cm;
        const double t = std::clamp(
            (-bb + std::sqrt(std::max(0.0, bb * bb - 4.0 * aa * cc))) /
                (2.0 * aa), 0.0, 1.0);
        return {a.x + t * delta.x, a.y + t * delta.y};
    }
    return path.back(); // No extrapolar mas alla de lo que se ve.
}
