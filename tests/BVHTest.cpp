#include "../bvh/BVH.h"
#include <cassert>
#include <cmath>
#include <iostream>
#include <random>

using namespace rt;

int main() {
    BVH tree;
    BruteForce reference;
    auto build = [&](const Scene& objects) {
        auto scene = std::make_shared<const Scene>(objects);
        tree.build(scene);
        reference.build(scene);
    };

    int checks = 0;
    auto check = [&](Ray ray, Interval range = {}) {
        Statistics a, b;
        auto hit = tree.intersect(ray, range, a);
        auto expected = reference.intersect(ray, range, b);
        assert(bool(hit) == bool(expected));
        if (expected) {
            assert(hit->objectId == expected->objectId && hit->t == expected->t);
            assert(hit->normal.x == expected->normal.x && hit->normal.y == expected->normal.y
                   && hit->normal.z == expected->normal.z);
        }
        ++checks;
        return a;
    };

    // 从两端发射光线，两种方向都应只检测较近的一个叶节点。
    Scene line;
    for (int i = 1; i <= 8; ++i) line.push_back(Sphere{{0, 0, i * 3.0}, 1});
    build(line);
    Ray forward{{0, 0, 0}, {0, 0, 1}};
    auto front = check(forward);
    auto back = check({{0, 0, 27}, {0, 0, -1}});
    assert(front.primitiveTests == 4 && back.primitiveTests == 4);
    assert(front.boxTests == 3 && back.boxTests == 3);
    check(forward, {2, 2});
    check(forward, {0, 1});
    check({{0, 0, 3}, {0, 0, 2}});

    // 两个叶节点的最近交点都在 t=3，后访问的叶节点有更小的 ID。
    Scene overlap(4, Sphere{{0, 0, 6}, 3});
    overlap.resize(8, Sphere{{0, 0, 4}, 1});
    build(overlap);
    check(forward);

    // 三角形求交的 t 可能比零厚度包围盒的出口大一个浮点间隔。
    build({Triangle{{0, 0, 0.1}, {3, 0, 0.1}, {0, 1, 0.1}}});
    Ray boundary{{0.5, 0.25, 0}, {0, 0, 1}};
    Statistics stats;
    const double t = reference.intersect(boundary, {}, stats).value().t;
    check(boundary, {t, t});
    check(boundary, {0, std::nextafter(t, 0.0)});
    check(boundary, {std::nextafter(t, 1.0), 1});

    std::mt19937 rng(42);
    std::uniform_real_distribution<double> coord(-10, 10);
    auto point = [&]() { return Vec3{coord(rng), coord(rng), coord(rng)}; };
    Scene mixed;
    for (int i = 0; i < 100; ++i) {
        mixed.push_back(Sphere{point(), 1});
        mixed.push_back(Triangle{point(), point(), point()});
    }
    build(mixed);
    for (int i = 0; i < 10000; ++i)
        check({point(), point()}, i % 2 ? Interval{} : Interval{0.1, 0.8});

    build({});
    check(forward);
    std::cout << checks << " BVH checks passed\n";
}
