#include "../scene/SceneGenerator.h"
#include "../bvh/BVH.h"
#include <cassert>
#include <iostream>

using namespace rt;

bool same(Vec3 a, Vec3 b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

void checkScene(SceneType type, std::size_t count) {
    auto scene = generateScene(type, count, 42);
    auto copy = generateScene(type, count, 42);
    assert(scene && copy && scene->size() == count && copy->size() == count);
    int clusterTypes[4]{};
    for (std::size_t i = 0; i < count; ++i) {
        const auto& object = (*scene)[i];
        const auto& other = (*copy)[i];
        if (i % 2 == 0) {
            auto a = std::get<Sphere>(object), b = std::get<Sphere>(other);
            assert(same(a.center, b.center) && a.radius == b.radius && a.radius > 0);
        } else {
            auto a = std::get<Triangle>(object), b = std::get<Triangle>(other);
            assert(same(a.a, b.a) && same(a.b, b.b) && same(a.c, b.c));
            Vec3 normal = cross(a.b - a.a, a.c - a.a);
            assert(dot(normal, normal) > 0);
        }
        auto box = bounds(object);
        for (int axis = 0; axis < 3; ++axis) {
            assert(box.low[axis] >= -50 && box.high[axis] <= 50);
            if (type == SceneType::Overlapping)
                assert(box.low[axis] <= 0 && box.high[axis] >= 0);
        }
        Vec3 p = (box.low + box.high) * 0.5;
        if (type == SceneType::Clustered)
            clusterTypes[(p.x > 0) + 2 * (p.y > 0)] |= (i % 2 ? 2 : 1);
        if (type == SceneType::Grid && count == 8)
            assert(same(p, {(i & 1) ? 25.0 : -25.0, (i & 2) ? 25.0 : -25.0,
                            (i & 4) ? 25.0 : -25.0}));
    }
    if (type == SceneType::Clustered && count >= 8)
        for (int mask : clusterTypes) assert(mask == 3);
}

int main() {
    for (auto type : {SceneType::Uniform, SceneType::Clustered,
                      SceneType::Grid, SceneType::Overlapping}) {
        for (int count : {0, 1, 8, 100, 1000, 10000, 100000})
            checkScene(type, count);

        auto scene = generateScene(type, 1000, 123);
        BVH tree;
        BruteForce reference;
        tree.build(scene);
        reference.build(scene);
        Vec3 eye{0, 0, -100};
        for (const auto& object : *scene) {
            auto box = bounds(object);
            Ray ray{eye, (box.low + box.high) * 0.5 - eye};
            Statistics a, b;
            auto hit = tree.intersect(ray, {}, a);
            auto expected = reference.intersect(ray, {}, b);
            assert(hit && expected && hit->objectId == expected->objectId);
            assert(hit->t == expected->t && same(hit->normal, expected->normal));
        }
    }
    std::cout << "28 scene checks and 4000 ray comparisons passed\n";
}
