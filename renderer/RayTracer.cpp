#include "RayTracer.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>

namespace rt {
namespace {
using Clock = std::chrono::steady_clock;

double elapsedMs(Clock::time_point start, Clock::time_point end) {
    return std::chrono::duration<double, std::milli>(end - start).count();
}

// 防止阴影/反射光线因为浮点误差自相交产生“黑斑”（shadow acne）
constexpr double kRayMinT = 1e-4;

Color skyColor(const RenderScene& scene, Vec3 unitDir) {
    double t = clampVal(0.5 * (unitDir.y + 1.0), 0.0, 1.0);
    return lerp(scene.skyBottom, scene.skyTop, t);
}

Color sampleAlbedo(const Material& mat, Vec3 hitPoint) {
    if (!mat.checkerFloor) return mat.albedo;
    int ix = static_cast<int>(std::floor(hitPoint.x * 0.65));
    int iz = static_cast<int>(std::floor(hitPoint.z * 0.65));
    bool even = ((ix + iz) & 1) == 0;
    return even ? Color{0.86, 0.88, 0.90} : Color{0.24, 0.29, 0.36};
}

// 递归追踪一条光线，计算该方向的线性 RGB 颜色
Color traceRay(const RenderScene& scene, const Accelerator& accel,
               const Ray& ray, int depth,
               Statistics& stats, std::uint64_t& rayCount) {
    ++rayCount;
    if (depth <= 0) return {0.0, 0.0, 0.0};

    auto hit = accel.intersect(ray, Interval{kRayMinT, std::numeric_limits<double>::infinity()}, stats);
    if (!hit) return skyColor(scene, ray.direction);

    const Material& mat = scene.materials[hit->objectId];
    Vec3 hitPoint = ray.at(hit->t);
    Vec3 rawNormal = normalize(hit->normal);
    bool frontFace = dot(ray.direction, rawNormal) < 0.0;
    Vec3 normal = frontFace ? rawNormal : rawNormal * -1.0;
    Vec3 viewDir = ray.direction * -1.0;
    Color baseColor = sampleAlbedo(mat, hitPoint);

    // 1. 玻璃折射材质：结合菲涅尔反射和斯涅尔折射
    if (mat.type == MaterialType::Glass) {
        double ratio = frontFace ? (1.0 / mat.ior) : mat.ior;
        double cosTheta = std::min(dot(viewDir, normal), 1.0);
        double sinTheta = std::sqrt(std::max(0.0, 1.0 - cosTheta * cosTheta));
        bool cannotRefract = ratio * sinTheta > 1.0;

        Vec3 reflDir = normalize(reflect(ray.direction, normal));
        Vec3 reflOrigin = hitPoint + normal * kRayMinT;
        Color reflCol = traceRay(scene, accel, {reflOrigin, reflDir}, depth - 1, stats, rayCount);

        if (cannotRefract) {
            return hadamard(mat.albedo, reflCol);
        }

        double fresnel = clampVal(schlick(cosTheta, ratio), 0.06, 0.92);
        Vec3 refrDir = normalize(refract(ray.direction, normal, ratio));
        Vec3 refrOrigin = hitPoint - normal * kRayMinT;
        Color refrCol = traceRay(scene, accel, {refrOrigin, refrDir}, depth - 1, stats, rayCount);

        Color combined = reflCol * fresnel + refrCol * (1.0 - fresnel);
        return hadamard(mat.albedo, combined);
    }

    // 2. 漫反射 & 金属：先算 Blinn-Phong 局部光照 + 硬阴影射线
    Color local = baseColor * 0.16; // 基础环境光，避免背光面死黑
    for (const auto& light : scene.lights) {
        Vec3 toLight = light.position - hitPoint;
        double dist = length(toLight);
        Vec3 lightDir = normalize(toLight);
        double ndotl = dot(normal, lightDir);
        if (ndotl <= 0.0) continue;

        // 发射阴影射线检测光源是否被遮挡
        ++rayCount;
        Ray shadowRay{hitPoint + normal * kRayMinT, lightDir};
        auto occluder = accel.intersect(shadowRay, Interval{kRayMinT, dist - kRayMinT}, stats);
        if (occluder) {
            // 玻璃球会透一部分光，阴影更自然
            if (scene.materials[occluder->objectId].type != MaterialType::Glass)
                continue;
        }

        double shadowFactor = occluder ? 0.55 : 1.0;
        Color lightCol = light.color * (light.intensity * shadowFactor);
        local = local + hadamard(baseColor, lightCol) * ndotl;

        Vec3 halfVec = normalize(lightDir + viewDir);
        double spec = std::pow(std::max(dot(normal, halfVec), 0.0), mat.shininess);
        local = local + lightCol * (mat.specular * spec);
    }

    // 3. 若材质有镜面反射，继续递归追踪反射光线
    if (mat.reflectivity > 0.0 && depth > 1) {
        Vec3 reflDir = normalize(reflect(ray.direction, normal));
        Ray reflRay{hitPoint + normal * kRayMinT, reflDir};
        Color reflCol = traceRay(scene, accel, reflRay, depth - 1, stats, rayCount);
        if (mat.type == MaterialType::Metal) {
            reflCol = hadamard(mat.albedo, reflCol);
        }
        local = lerp(local, reflCol, clampVal(mat.reflectivity, 0.0, 1.0));
    }

    return local;
}

std::uint8_t toByte(double linear) {
    // 简单 Gamma 2.0 校正：让中间调亮度更贴近人眼视觉
    double corrected = std::sqrt(clampVal(linear, 0.0, 1.0));
    return static_cast<std::uint8_t>(std::round(corrected * 255.0));
}

std::uint8_t toByteLinear(double val) {
    return static_cast<std::uint8_t>(std::round(clampVal(val, 0.0, 1.0) * 255.0));
}

void addStats(Statistics& dst, const Statistics& src) {
    dst.nodeVisits += src.nodeVisits;
    dst.boxTests += src.boxTests;
    dst.primitiveTests += src.primitiveTests;
    dst.splitTests += src.splitTests;
}
} // namespace

RenderResult renderScene(const RenderScene& scene, const Camera& camera,
                         Accelerator& accel, const RenderConfig& config) {
    RenderResult result;
    result.width = config.width;
    result.height = config.height;
    result.rgb.resize(static_cast<std::size_t>(config.width) * config.height * 3, 0);

    // 1. 单独测量建树时间
    auto t0 = Clock::now();
    accel.build(scene.geometry);
    auto t1 = Clock::now();
    result.buildMs = elapsedMs(t0, t1);

    // 2. 确定性子像素偏移：保证暴力法与 BVH/KD-Tree 发射完全相同的光线，方便像素级对比
    const int spp = (config.samplesPerPixel >= 4) ? 4 : 1;
    const double offsets1[1][2] = {{0.5, 0.5}};
    const double offsets4[4][2] = {{0.25, 0.25}, {0.75, 0.25}, {0.25, 0.75}, {0.75, 0.75}};

    // 热力图模式先存每个像素的开销，全部算完再统一归一化着色
    const bool isHeatmap = (config.mode == RenderMode::HeatmapNodes ||
                            config.mode == RenderMode::HeatmapTests);
    std::vector<std::uint64_t> heatCosts;
    if (isHeatmap) heatCosts.resize(static_cast<std::size_t>(config.width) * config.height, 0);

    // 3. 配置多线程（按行动态领取任务，负载均衡更好）
    int hwThreads = static_cast<int>(std::thread::hardware_concurrency());
    if (hwThreads <= 0) hwThreads = 4;
    int numThreads = (config.threads <= 0) ? hwThreads : config.threads;
    numThreads = std::max(1, std::min(numThreads, config.height));
    result.threadsUsed = numThreads;

    std::atomic<int> nextRow{0};
    std::mutex mergeMutex;
    std::uint64_t maxCost = 0;

    auto renderStart = Clock::now();
    auto worker = [&]() {
        Statistics localStats{};
        std::uint64_t localRays = 0;
        std::uint64_t localMaxCost = 0;

        while (true) {
            int y = nextRow.fetch_add(1);
            if (y >= config.height) break;

            for (int x = 0; x < config.width; ++x) {
                std::size_t pixelIdx = static_cast<std::size_t>(y) * config.width + x;

                if (config.mode == RenderMode::Shaded) {
                    Color accum{0.0, 0.0, 0.0};
                    for (int s = 0; s < spp; ++s) {
                        double ox = (spp == 4) ? offsets4[s][0] : offsets1[0][0];
                        double oy = (spp == 4) ? offsets4[s][1] : offsets1[0][1];
                        double u = (x + ox) / config.width;
                        double v = 1.0 - (y + oy) / config.height;
                        Ray ray = camera.generateRay(u, v);
                        accum = accum + traceRay(scene, accel, ray, config.maxDepth, localStats, localRays);
                    }
                    accum = accum * (1.0 / spp);
                    result.rgb[pixelIdx * 3 + 0] = toByte(accum.x);
                    result.rgb[pixelIdx * 3 + 1] = toByte(accum.y);
                    result.rgb[pixelIdx * 3 + 2] = toByte(accum.z);
                } else {
                    double u = (x + 0.5) / config.width;
                    double v = 1.0 - (y + 0.5) / config.height;
                    Ray ray = camera.generateRay(u, v);
                    Statistics pixelStats{};
                    ++localRays;
                    auto hit = accel.intersect(ray, Interval{kRayMinT, std::numeric_limits<double>::infinity()}, pixelStats);
                    addStats(localStats, pixelStats);

                    if (isHeatmap) {
                        std::uint64_t cost = (config.mode == RenderMode::HeatmapNodes)
                            ? pixelStats.nodeVisits
                            : (pixelStats.boxTests + pixelStats.splitTests + pixelStats.primitiveTests);
                        heatCosts[pixelIdx] = cost;
                        if (cost > localMaxCost) localMaxCost = cost;
                    } else {
                        // Normal 法线可视化模式
                        Color c{0.08, 0.12, 0.20};
                        if (hit) {
                            Vec3 n = normalize(hit->normal);
                            if (dot(ray.direction, n) > 0.0) n = n * -1.0;
                            c = {(n.x + 1.0) * 0.5, (n.y + 1.0) * 0.5, (n.z + 1.0) * 0.5};
                        }
                        result.rgb[pixelIdx * 3 + 0] = toByteLinear(c.x);
                        result.rgb[pixelIdx * 3 + 1] = toByteLinear(c.y);
                        result.rgb[pixelIdx * 3 + 2] = toByteLinear(c.z);
                    }
                }
            }
        }

        std::lock_guard<std::mutex> lock(mergeMutex);
        addStats(result.stats, localStats);
        result.totalRays += localRays;
        if (localMaxCost > maxCost) maxCost = localMaxCost;
    };

    if (numThreads == 1) {
        worker();
    } else {
        std::vector<std::thread> pool;
        pool.reserve(numThreads);
        for (int i = 0; i < numThreads; ++i) pool.emplace_back(worker);
        for (auto& th : pool) th.join();
    }
    auto renderEnd = Clock::now();
    result.renderMs = elapsedMs(renderStart, renderEnd);
    result.maxPixelCost = maxCost;

    // 使用对数归一化绘制热力图，让低开销和高开销区域都有清晰的层次
    if (isHeatmap) {
        double denom = (maxCost > 0) ? std::log1p(static_cast<double>(maxCost)) : 1.0;
        for (std::size_t i = 0; i < heatCosts.size(); ++i) {
            double norm = std::log1p(static_cast<double>(heatCosts[i])) / denom;
            Color c = heatmapColor(norm);
            result.rgb[i * 3 + 0] = toByteLinear(c.x);
            result.rgb[i * 3 + 1] = toByteLinear(c.y);
            result.rgb[i * 3 + 2] = toByteLinear(c.z);
        }
    }

    return result;
}

PixelProbeResult probePixel(const RenderScene& scene, const Camera& camera,
                            const Accelerator& accel, int x, int y,
                            int width, int height, int maxDepth) {
    PixelProbeResult probe;
    x = std::max(0, std::min(x, width - 1));
    y = std::max(0, std::min(y, height - 1));

    double u = (x + 0.5) / width;
    double v = 1.0 - (y + 0.5) / height;
    Ray ray = camera.generateRay(u, v);

    for (int step = 0; step < maxDepth; ++step) {
        Statistics stepStats{};
        auto hit = accel.intersect(ray, Interval{kRayMinT, std::numeric_limits<double>::infinity()}, stepStats);
        if (step == 0) probe.primaryStats = stepStats;

        if (!hit) {
            probe.bounces.push_back({ray.origin, ray.at(50.0), false, 0, 0.0});
            break;
        }

        Vec3 hitPoint = ray.at(hit->t);
        Vec3 rawNormal = normalize(hit->normal);
        bool frontFace = dot(ray.direction, rawNormal) < 0.0;
        Vec3 normal = frontFace ? rawNormal : rawNormal * -1.0;

        if (step == 0) {
            probe.hit = true;
            probe.objectId = hit->objectId;
            probe.distance = hit->t;
            probe.hitPoint = hitPoint;
            probe.normal = normal;
            probe.primitiveType = std::holds_alternative<Sphere>((*scene.geometry)[hit->objectId])
                ? "Sphere" : "Triangle";
        }

        probe.bounces.push_back({ray.origin, hitPoint, true, hit->objectId, hit->t});

        const Material& mat = scene.materials[hit->objectId];
        if (mat.type == MaterialType::Glass) {
            double ratio = frontFace ? (1.0 / mat.ior) : mat.ior;
            Vec3 refrDir = normalize(refract(ray.direction, normal, ratio));
            ray = {hitPoint - normal * kRayMinT, refrDir};
        } else if (mat.reflectivity > 0.0) {
            Vec3 reflDir = normalize(reflect(ray.direction, normal));
            ray = {hitPoint + normal * kRayMinT, reflDir};
        } else {
            break;
        }
    }

    return probe;
}
} // namespace rt
