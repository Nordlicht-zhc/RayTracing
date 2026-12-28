#include "Accelerator.h"
#include <algorithm>
#include <cmath>
#include <limits>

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

std::optional<BoxRay> BoxRay::prepare(const Ray& ray) {
    const Vec3 d = ray.direction;
    auto safe = [](double x) {
        constexpr double smallest = std::numeric_limits<double>::min();
        return std::abs(x) >= smallest && std::abs(x) <= 1.0 / smallest;
    };
    if (!safe(d.x) || !safe(d.y) || !safe(d.z)) return std::nullopt;
    const Vec3 o = ray.origin;
    auto scale = [](double x) { return std::max(1.0, std::abs(x)); };
    return BoxRay{o, {1.0 / d.x, 1.0 / d.y, 1.0 / d.z},
                  {scale(o.x), scale(o.y), scale(o.z)}};
}

std::optional<Interval> AABB::clip(const Ray& ray, Interval range, Statistics& stats) const {
    ++stats.boxTests;
    if (range.min > range.max) return std::nullopt;
    // 只放宽包围盒的面，避免舍入误差提前剪枝。物体求交仍使用原闭区间。
    constexpr double tolerance = 8 * std::numeric_limits<double>::epsilon();
    for (int i = 0; i < 3; ++i) {
        double o = ray.origin[i], d = ray.direction[i];
        const double scale = std::max(1.0, std::abs(o));
        const double lo = low[i] - tolerance * std::max(scale, std::abs(low[i]));
        const double hi = high[i] + tolerance * std::max(scale, std::abs(high[i]));
        if (d == 0) {
            if (o < lo || o > hi) return std::nullopt;
            continue;
        }
        double enter = (lo - o) / d, exit = (hi - o) / d;
        if (enter > exit) std::swap(enter, exit);
        range.min = std::max(range.min, enter);
        range.max = std::min(range.max, exit);
        if (range.min > range.max) return std::nullopt;
    }
    return range;
}

std::optional<Interval> AABB::clipPrepared(const BoxRay& ray, Interval range, Statistics& stats) const {
    ++stats.boxTests;
    // 与 clip 使用相同的容差。显式访问三个分量，避免循环中的轴索引判断。
    auto slab = [&](double a, double b, double o, double inv, double scale) {
        constexpr double tolerance = 8 * std::numeric_limits<double>::epsilon();
        const double t0 = (a - tolerance * std::max(scale, std::abs(a)) - o) * inv;
        const double t1 = (b + tolerance * std::max(scale, std::abs(b)) - o) * inv;
        range.min = std::max(range.min, std::min(t0, t1));
        range.max = std::min(range.max, std::max(t0, t1));
        return range.min <= range.max;
    };
    if (!slab(low.x, high.x, ray.origin.x, ray.inverse.x, ray.scale.x) ||
        !slab(low.y, high.y, ray.origin.y, ray.inverse.y, ray.scale.y) ||
        !slab(low.z, high.z, ray.origin.z, ray.inverse.z, ray.scale.z))
        return std::nullopt;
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
