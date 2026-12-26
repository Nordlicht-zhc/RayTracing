#include "../bvh/BVH.h"
#include <stdexcept>
#include <cmath>
#include <iostream>
#include <random>

using namespace rt;

void require(bool ok) {
    if (!ok) throw std::runtime_error("BVH regression check failed");
}

int runChecks(SplitMethod method, BVHLayout layout = BVHLayout::Pointer) {
    BVH tree(method, layout);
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
        require(bool(hit) == bool(expected));
        if (expected) {
            require(hit->objectId == expected->objectId && hit->t == expected->t);
            require(hit->normal.x == expected->normal.x && hit->normal.y == expected->normal.y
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
    require(front.primitiveTests == 4 && back.primitiveTests == 4);
    require(front.boxTests == 3 && back.boxTests == 3);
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

    // 离群球单独成组时，穿过两组之间空隙的光线无需检测物体。
    Scene isolated;
    for (int i = 1; i <= 7; ++i) isolated.push_back(Sphere{{double(i), 0, 0}, 0.5});
    isolated.push_back(Sphere{{100, 0, 0}, 0.5});
    build(isolated);
    auto levels = tree.boxesByDepth();
    require(levels.size() >= 2 && levels[1].size() == 2);
    auto gap = check({{50, 0, -2}, {0, 0, 1}});
    if (method != SplitMethod::Median) {
        require(levels[1][0].high.x == 7.5 && levels[1][1].low.x == 99.5);
        require(gap.primitiveTests == 0);
    } else {
        require(gap.primitiveTests == 4);
    }
    build(Scene(8, Sphere{{0, 0, 3}, 1}));
    if (method != SplitMethod::Median) require(tree.boxesByDepth().size() == 1);
    check(forward);
    build(Scene(32, Sphere{{0, 0, 3}, 1}));
    require(tree.boxesByDepth().size() > 1);
    check(forward);
    // 61 和 66 落在同一个桶。20 个物体时使用精确枚举，21 个时改用分桶。
    Scene boundaryCase;
    for (double x : {0, 48, 59, 61, 61, 66, 66, 76, 82, 120})
        boundaryCase.insert(boundaryCase.end(), 2, Sphere{{x, 0, 0}, 0.5});
    build(boundaryCase);
    if (method != SplitMethod::Median)
        require((tree.boxesByDepth().at(1).at(0).high.x == 61.5) ==
                (method == SplitMethod::Hybrid));
    check({{66, 0, -2}, {0, 0, 1}});
    boundaryCase.push_back(Sphere{{120, 0, 0}, 0.5});
    build(boundaryCase);
    if (method == SplitMethod::Hybrid)
        require(tree.boxesByDepth().at(1).at(0).high.x != 61.5);
    check({{61, 0, -2}, {0, 0, 1}});
    build({});
    check(forward);
    return checks;
}

int main() {
    for (auto method : {SplitMethod::Median, SplitMethod::SAH, SplitMethod::Hybrid})
        std::cout << runChecks(method, BVHLayout::Linear) << " linear checks passed\n";
    std::cout << runChecks(SplitMethod::Median) << " Median checks passed\n";
    std::cout << runChecks(SplitMethod::SAH) << " SAH checks passed\n";
    std::cout << runChecks(SplitMethod::Hybrid) << " Hybrid checks passed\n";
}
