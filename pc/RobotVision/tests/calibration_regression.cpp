// Standalone: compile with C++17 and the project's include directory.
// Does not connect to the camera, network or motors.
#include "ground_geometry.h"
#include <cassert>
#include <limits>

static bool close(double a, double b) { return std::abs(a - b) < 1e-4; }

int main() {
    GroundGeometry g;
    assert(close(g.project(159.5, 239).y, 18.5));
    assert(close(g.project(159.5, 0).y, 34.5));
    assert(close(g.project(0, 239).x, -4));
    assert(close(g.project(319, 239).x, 4));
    for (int y = 0; y < 240; y += 3) {
        for (int x = 0; x < 320; x += 4) {
            auto p = g.project(x, y);
            auto q = g.image(p);
            assert(std::isfinite(p.x) && std::isfinite(p.y));
            assert(close(q.x, x) && close(q.y, y));
            auto scaled = g.project(x * 2.0, y * 2.0, 639, 479);
            assert(close(p.x, scaled.x) && close(p.y, scaled.y));
        }
    }
    const auto straight = ground_lookahead({{0,18.5}, {0,34.5}}, 25);
    assert(close(straight.x, 0) && close(straight.y, 25));
    const auto right = ground_lookahead({{2,18.5}, {2,34.5}}, 25);
    const auto left = ground_lookahead({{-2,18.5}, {-2,34.5}}, 25);
    assert(close(ground_distance(right), 25));
    assert(close(right.x, -left.x) && close(right.y, left.y));
    const auto turn = ground_lookahead({{0,18.5}, {0,23}, {12,23}}, 25);
    assert(close(ground_distance(turn), 25) && close(turn.y, 23));
    const auto short_path = ground_lookahead({{0,18.5}, {0,20}}, 25);
    assert(close(short_path.y, 20)); // No extrapolation into invisible area.
    const auto near_goal = ground_lookahead({{0,22}, {0,30}}, 19);
    assert(close(near_goal.y, 22)); // Cannot invent a point behind visible path.
    LineResult line;
    assert(line_values_finite(line));
    line.line_thickness_px = std::numeric_limits<float>::infinity();
    assert(!line_values_finite(line)); // Never send inf through JSON or control.
}
