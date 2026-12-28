#include "DirectBVH.h"
#include "../renderer/RayTracer.h"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>

using namespace rt;
using Clock = std::chrono::steady_clock;
using Ms = std::chrono::duration<double, std::milli>;

static bool same(const std::optional<Hit>& a, const std::optional<Hit>& b) {
    return bool(a) == bool(b) && (!a || (a->objectId == b->objectId && a->t == b->t &&
           a->normal.x == b->normal.x && a->normal.y == b->normal.y && a->normal.z == b->normal.z));
}

static void measure(SceneType type, const char* name, unsigned n, unsigned seed, bool render,
                    SplitMethod method = SplitMethod::Hybrid) {
    auto scene = buildBenchmarkScene(type, n, seed);
    RenderConfig cfg;
    cfg.width = 480;
    cfg.height = 360;
    cfg.threads = 4;
    cfg.maxDepth = 3;
    auto camera = Camera::fromOrbit(scene.target, scene.cameraDistance, scene.defaultYawDeg,
                                    scene.defaultPitchDeg, scene.defaultVfov, 4.0 / 3.0);
    std::mt19937 rng(seed + 1192);
    std::uniform_real_distribution<double> u(-50, 50);
    const bool focused = type == SceneType::Overlapping;
    std::vector<Ray> rays(render ? 0 : (focused ? (n == 100000 ? 256 : 2048) : 16384));
    for (auto& ray : rays) {
        Vec3 from{u(rng) * 0.25, u(rng) * 0.25, -150};
        Vec3 target{u(rng), u(rng), u(rng)};
        if (focused) target = target * 0.01;
        ray = {from, target - from};
    }
    std::vector<std::optional<Hit>> expected, hits(rays.size());
    std::vector<std::uint8_t> pixels;
    Statistics reference;
    const char* label = method == SplitMethod::Median ? "median" : method == SplitMethod::SAH ? "sah" : "hybrid";
    for (int round = 0; round <= 6; ++round) {
        for (int slot = 0; slot < 2; ++slot) {
            const bool fast = (round + slot) % 2;
            DirectBVH baseline(method);
            BVH candidate(method);
            Accelerator* tree = fast ? static_cast<Accelerator*>(&candidate) : &baseline;
            RenderResult result;
            if (render) {
                result = renderScene(scene, camera, *tree, cfg);
                if (!round && !fast) pixels = result.rgb;
                if (result.rgb != pixels) throw std::runtime_error("RGB mismatch");
            } else {
                auto start = Clock::now();
                tree->build(scene.geometry);
                auto built = Clock::now();
                for (std::size_t i = 0; i < rays.size(); ++i)
                    hits[i] = tree->intersect(rays[i], {}, result.stats);
                auto end = Clock::now();
                result.buildMs = Ms(built - start).count();
                result.renderMs = Ms(end - built).count();
                result.totalRays = rays.size();
                if (!round && !fast) expected = hits;
                for (std::size_t i = 0; i < rays.size(); ++i)
                    if (!same(hits[i], expected[i])) throw std::runtime_error("Hit mismatch");
            }
            const auto& s = result.stats;
            if (!round && !fast) reference = s;
            if (!round) continue;
            std::cout << (render ? "render" : "query") << ',' << label << ',' << name << ',' << n
                      << ',' << seed << ',' << round << ',' << (fast ? "inverse" : "direct")
                      << ',' << result.buildMs << ',' << result.renderMs << ',' << result.totalRays
                      << ',' << s.nodeVisits << ',' << s.boxTests << ',' << s.primitiveTests
                      << ',' << (s.nodeVisits != reference.nodeVisits || s.boxTests != reference.boxTests ||
                                 s.primitiveTests != reference.primitiveTests) << '\n';
        }
    }
    std::cout.flush();
}

int main() {
    std::cout << "task,method,scene,objects,seed,round,version,build_ms,task_ms,rays,visits,boxes,primitives,counts_changed\n"
              << std::fixed << std::setprecision(6);
    for (bool render : {false, true}) {
        for (auto n : {10000u, 100000u}) {
            if (render && n == 100000) continue;
            for (auto seed : {42u, 137u, 2026u}) {
                measure(SceneType::Uniform, "uniform", n, seed, render);
                measure(SceneType::Clustered, "clustered", n, seed, render);
                measure(SceneType::Grid, "grid", n, seed, render);
                measure(SceneType::Overlapping, "overlapping", n, seed, render);
                if (n == 10000) {
                    measure(SceneType::Uniform, "uniform", n, seed, render, SplitMethod::SAH);
                    measure(SceneType::Uniform, "uniform", n, seed, render, SplitMethod::Median);
                }
            }
        }
    }
}
