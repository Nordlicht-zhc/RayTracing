#include "SceneGenerator.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <random>
#include <stdexcept>

namespace rt {
namespace {
constexpr double halfWidth = 50.0;

// 在以原点为中心、半边长为 extent 的立方体中选点。
Vec3 randomPoint(std::mt19937& rng, double extent) {
    std::uniform_real_distribution<double> coord(-extent, extent);
    return {coord(rng), coord(rng), coord(rng)};
}

// 三个顶点的偏移量之和为零，保证重心落在指定位置。
Triangle makeTriangle(Vec3 center, double size, std::mt19937& rng) {
    double x = (rng() & 1) ? size : -size;
    double y = (rng() & 1) ? size : -size;
    double z = (rng() & 1) ? size : -size;
    return {center + Vec3{x, -y, 0},
            center + Vec3{0, y, -z},
            center + Vec3{-x, 0, z}};
}
} // namespace

std::shared_ptr<const Scene> generateScene(
    SceneType type, std::size_t count, unsigned int seed) {
    auto scene = std::make_shared<Scene>();
    if (count == 0) return scene;
    scene->reserve(count);
    std::mt19937 rng(seed);

    // 求能容纳 count 个物体的最小立方网格，修正立方根的舍入误差。
    auto side = static_cast<std::size_t>(std::round(std::cbrt(count)));
    if (side * side * side < count) ++side;
    const double step = 2 * halfWidth / side;
    const double size = std::min(1.0, step * 0.3);

    std::array<Vec3, 4> clusters{};
    if (type == SceneType::Clustered) {
        // 四个中心分别位于不同象限，避免随机生成的几簇挤在一起。
        for (std::size_t i = 0; i < clusters.size(); ++i) {
            Vec3 base{(i & 1) ? 25.0 : -25.0, (i & 2) ? 25.0 : -25.0, 0};
            clusters[i] = base + randomPoint(rng, 12);
        }
    }

    for (std::size_t i = 0; i < count; ++i) {
        Vec3 center;
        switch (type) {
        case SceneType::Uniform:
            center = randomPoint(rng, halfWidth - size);
            break;
        case SceneType::Clustered: {
            // 每轮错开一个位置，让每个簇都能分到球体和三角形。
            auto cluster = (i + i / clusters.size()) % clusters.size();
            center = clusters[cluster] + randomPoint(rng, 8);
            break;
        }
        case SceneType::Grid:
            center = {(i % side + 0.5) * step - halfWidth,
                      (i / side % side + 0.5) * step - halfWidth,
                      (i / side / side + 0.5) * step - halfWidth};
            break;
        case SceneType::Overlapping:
            center = randomPoint(rng, size * 0.5);
            break;
        default:
            throw std::invalid_argument("Unknown scene type");
        }

        if (i % 2 == 0)
            scene->push_back(Sphere{center, size});
        else
            scene->push_back(makeTriangle(center, size, rng));
    }
    return scene;
}
} // namespace rt
