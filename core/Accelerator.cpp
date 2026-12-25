#include "Accelerator.h"
#include <algorithm>
#include <cmath>

namespace rt {
void AABB::expand(const AABB& b) {
    low = {std::min(low.x,b.low.x), std::min(low.y,b.low.y), std::min(low.z,b.low.z)};
    high = {std::max(high.x,b.high.x), std::max(high.y,b.high.y), std::max(high.z,b.high.z)};
}

AABB bounds(const Primitive& object) {
    if (auto s = std::get_if<Sphere>(&object)) {
        Vec3 r{s->radius, s->radius, s->radius};
        return {s->center - r, s->center + r};
    }
    const auto& t = std::get<Triangle>(object);
    AABB box{t.a, t.a};
    box.expand({t.b, t.b});
    box.expand({t.c, t.c});
    return box;
}

std::optional<Interval> AABB::clip(const Ray& ray, Interval range, Statistics& stats) const {
    ++stats.boxTests;
    if (range.min > range.max) return std::nullopt;
    for (int i = 0; i < 3; ++i) {
        double o = ray.origin[i], d = ray.direction[i];
        if (d == 0) {
            if (o < low[i] || o > high[i]) return std::nullopt;
            continue;
        }
        double enter = (low[i] - o) / d, exit = (high[i] - o) / d;
        if (enter > exit) std::swap(enter, exit);
        range.min = std::max(range.min, enter);
        range.max = std::min(range.max, exit);
        if (range.min > range.max) return std::nullopt;
    }
    return range;
}

void testObject(const Scene& scene, std::size_t id, const Ray& ray, Interval& range,
                std::optional<Hit>& best, Statistics& stats) {
    ++stats.primitiveTests;
    double t;
    Vec3 normal;
    if (auto s = std::get_if<Sphere>(&scene[id])) {
        Vec3 offset = ray.origin - s->center;
        double a = dot(ray.direction, ray.direction);
        double halfB = dot(offset, ray.direction);
        double c = dot(offset, offset) - s->radius * s->radius;
        double disc = halfB * halfB - a * c;
        if (disc < 0) return;
        double root = std::sqrt(disc);
        t = (-halfB - root) / a;
        if (!range.contains(t)) t = (-halfB + root) / a;
        if (!range.contains(t)) return;
        normal = (ray.at(t) - s->center) * (1.0 / s->radius);
    } else {
        const auto& tri = std::get<Triangle>(scene[id]);
        Vec3 e1 = tri.b - tri.a, e2 = tri.c - tri.a;
        Vec3 p = cross(ray.direction, e2);
        double det = dot(e1, p);
        if (det == 0) return;
        Vec3 offset = ray.origin - tri.a;
        double u = dot(offset, p) / det;
        if (u < 0 || u > 1) return;
        Vec3 q = cross(offset, e1);
        double v = dot(ray.direction, q) / det;
        if (v < 0 || u + v > 1) return;
        t = dot(e2, q) / det;
        if (!range.contains(t)) return;
        Vec3 n = cross(e1, e2);
        double length = std::sqrt(dot(n, n));
        if (length == 0) return;
        normal = n * (1.0 / length);
    }
    if (best && (t > best->t || (t == best->t && id >= best->objectId))) return;
    best = Hit{t, id, normal};
    range.max = t;
}

std::optional<Hit> BruteForce::intersect(const Ray& ray, Interval range, Statistics& stats) const {
    std::optional<Hit> best;
    for (std::size_t id = 0; id < scene_->size(); ++id)
        testObject(*scene_, id, ray, range, best, stats);
    return best;
}
} // namespace rt
