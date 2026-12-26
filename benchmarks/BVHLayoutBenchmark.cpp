#include "../bvh/BVH.h"
#include "../scene/SceneGenerator.h"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>

using namespace rt;
using Clock = std::chrono::steady_clock;

static bool same(const std::optional<Hit>& a, const std::optional<Hit>& b) {
    return bool(a) == bool(b) && (!a || (a->objectId == b->objectId && a->t == b->t &&
           a->normal.x == b->normal.x && a->normal.y == b->normal.y && a->normal.z == b->normal.z));
}

static void measure(SceneType type, const char* name, unsigned n, unsigned seed, bool focused) {
    auto scene = generateScene(type, n, seed);
    std::mt19937 rng(seed + 1192);
    std::uniform_real_distribution<double> u(-50, 50);
    std::vector<Ray> rays(focused ? (n == 100000 ? 256 : 2048) : 16384);
    for (auto& ray : rays) {
        Vec3 from{u(rng) * 0.25, u(rng) * 0.25, -150};
        Vec3 target{u(rng), u(rng), u(rng)};
        if (focused) target = target * 0.01;
        ray = {from, target - from};
    }
    std::vector<std::optional<Hit>> expected(rays.size()), result(rays.size());
    Statistics reference;
    std::size_t nodeCount = 0;
    // 第 0 轮预热并建立指针版参考结果。每轮新建两棵树，交替先后顺序。
    for (int round = 0; round <= 8; ++round) {
        for (int slot = 0; slot < 2; ++slot) {
            bool linear = (round + slot) % 2;
            BVH tree(SplitMethod::Hybrid, linear ? BVHLayout::Linear : BVHLayout::Pointer);
            Statistics stats;
            auto start = Clock::now();
            tree.build(scene);
            auto built = Clock::now();
            for (std::size_t i = 0; i < rays.size(); ++i)
                result[i] = tree.intersect(rays[i], {}, stats);
            auto end = Clock::now();
            auto storage = tree.storage();
            if (!round && !linear) {
                expected = result;
                nodeCount = storage.nodes;
                reference = stats;
            }
            if (storage.nodes != nodeCount || stats.nodeVisits != reference.nodeVisits ||
                stats.boxTests != reference.boxTests || stats.primitiveTests != reference.primitiveTests)
                throw std::runtime_error("Traversal mismatch");
            for (std::size_t i = 0; i < rays.size(); ++i)
                if (!same(result[i], expected[i])) throw std::runtime_error("Hit mismatch");
            if (!round) continue;
            using Millis = std::chrono::duration<double, std::milli>;
            std::cout << name << ',' << n << ',' << seed << ',' << rays.size() << ',' << round
                      << ',' << (linear ? "linear" : "pointer") << ',' << Millis(built-start).count()
                      << ',' << Millis(end-built).count() << ',' << storage.nodes << ',' << storage.nodeBytes
                      << ',' << storage.allocatedBytes << ',' << stats.nodeVisits << ',' << stats.boxTests
                      << ',' << stats.primitiveTests << '\n';
        }
    }
    std::cout.flush();
}

int main() {
    std::cout << "scene,objects,seed,rays,round,layout,build_ms,query_ms,nodes,node_bytes,storage_bytes,node_visits,box_tests,primitive_tests\n"
              << std::fixed << std::setprecision(6);
    for (auto n : {1000u, 10000u, 100000u}) {
        for (auto seed : {42u, 137u, 2026u}) {
            measure(SceneType::Uniform, "uniform", n, seed, false);
            measure(SceneType::Clustered, "clustered", n, seed, false);
            measure(SceneType::Grid, "grid", n, seed, false);
            measure(SceneType::Overlapping, "overlapping", n, seed, false);
            measure(SceneType::Overlapping, "focused", n, seed, true);
        }
    }
}
