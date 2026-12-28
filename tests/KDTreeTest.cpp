#include "../kdtree/KDTree.h"
#include "../bvh/BVH.h"
#include "../scene/SceneGenerator.h"
#include <atomic>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>

using namespace rt;

static bool same(const std::optional<Hit>& a, const std::optional<Hit>& b) {
    return bool(a) == bool(b) && (!a ||
        (a->objectId == b->objectId && a->t == b->t &&
         a->normal.x == b->normal.x && a->normal.y == b->normal.y &&
         a->normal.z == b->normal.z));
}

int main() {
    KDTree tree;
    BruteForce ref;
    BVH bvh;
    std::size_t checks = 0;
    auto build = [&](std::shared_ptr<const Scene> scene) {
        tree.build(scene);
        ref.build(scene);
        bvh.build(scene);
    };
    auto check = [&](Ray ray, Interval interval = {}) {
        Statistics s, r, b;
        auto actual = tree.intersect(ray, interval, s);
        auto expected = ref.intersect(ray, interval, r);
        if (!same(actual, expected)) {
            std::cerr << "KDTree mismatch at check " << checks
                      << " expected " << (expected ? std::to_string(expected->objectId) : "miss")
                      << " actual " << (actual ? std::to_string(actual->objectId) : "miss") << '\n';
            throw std::runtime_error("intersection mismatch");
        }
        if (!same(bvh.intersect(ray, interval, b), expected))
            throw std::runtime_error("BVH mismatch");
        ++checks;
        return s;
    };
    build(std::make_shared<Scene>());
    check({{0,0,0},{1,0,0}});
    Scene line;
    for (int i = 1; i <= 64; ++i) line.push_back(Sphere{{0,0,i*3.0},1});
    build(std::make_shared<Scene>(line));
    auto s = check({{0,0,0},{0,0,1}});
    if (s.primitiveTests >= line.size() || s.splitTests == 0)
        throw std::runtime_error("expected spatial pruning");
    check({{0,0,200},{0,0,-1}});
    check({{0,0,0},{0,0,1}}, {2,2});
    check({{0,0,0},{0,0,1}}, {0,1});
    check({{0,0,3},{0,0,2}});
    check({{1,0,0},{0,0,1}}); // tangent
    check({{3,0,0},{0,0,1}}); // parallel outside box
    Scene overlap(16, Sphere{{0,0,6},3});
    overlap.resize(32, Sphere{{0,0,4},1}); // same hit, smallest ID wins
    build(std::make_shared<Scene>(overlap));
    check({{0,0,0},{0,0,1}});
    Scene planar;
    for (int i = -20; i <= 20; ++i)
        planar.push_back(Triangle{{i*2.0,-1,0},{i*2.0+1,1,0},{i*2.0+2,-1,0}});
    build(std::make_shared<Scene>(planar));
    for (int i = -42; i <= 42; ++i) {
        check({{double(i),0,-5},{0,0,1}});
        check({{double(i),0,5},{0,0,-1}});
    }
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> coordinate(-60,60);
    auto point = [&]() { return Vec3{coordinate(rng),coordinate(rng),coordinate(rng)}; };
    for (auto type : {SceneType::Uniform, SceneType::Clustered, SceneType::Grid, SceneType::Overlapping}) {
        build(generateScene(type, 600, 42));
        for (int i = 0; i < 5000; ++i) {
            Vec3 origin = point(), target = point();
            check({origin, target-origin}, i%3==0 ? Interval{0.1,0.8} : Interval{});
            if (i%20 == 0) check({origin, {0,0,1}});
        }
    }
    build(generateScene(SceneType::Uniform, 1200, 42));
    std::vector<Ray> rays;
    std::vector<std::optional<Hit>> expected;
    for (int i=0; i<4000; ++i) {
        Vec3 origin = point(), target = point();
        rays.push_back({origin,target-origin});
        Statistics r;
        expected.push_back(ref.intersect(rays.back(), {}, r));
    }
    std::atomic<std::size_t> failures{0};
    std::vector<std::thread> workers;
    for (std::size_t t=0; t<4; ++t) {
        workers.emplace_back([&,t] {
            for (std::size_t i=t; i<rays.size(); i+=4) {
                Statistics stats;
                if (!same(tree.intersect(rays[i], {}, stats), expected[i])) ++failures;
            }
        });
    }
    for (auto& worker : workers) worker.join();
    if (failures != 0) throw std::runtime_error("concurrent mismatch");
    checks += rays.size();
    build(std::make_shared<Scene>());
    check({{0,0,0},{1,0,0}});
    std::cout << checks << " sequential/concurrent intersection checks passed\n";
}
