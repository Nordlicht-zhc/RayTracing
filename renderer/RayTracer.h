#pragma once
#include "Camera.h"
#include "ShowcaseScene.h"
#include <cstdint>
#include <string>
#include <vector>

namespace rt {
enum class RenderMode {
    Shaded,       // 正常 Whitted 递归光线追踪着色
    HeatmapNodes, // 热力图：按每像素主光线的节点访问次数着色
    HeatmapTests, // 热力图：按每像素主光线的包围盒+图元求交次数着色
    Normal        // 法线可视化
};

struct RenderConfig {
    int width = 640;
    int height = 480;
    int samplesPerPixel = 1; // 1 或 4（确定性子像素网格，保证加速对比完全一致）
    int maxDepth = 4;        // 最大反射/折射递归深度
    int threads = 0;         // 0 表示自动使用 CPU 硬件线程数
    RenderMode mode = RenderMode::Shaded;
};

struct RenderResult {
    int width = 0;
    int height = 0;
    std::vector<std::uint8_t> rgb; // 行从上到下，每像素 3 字节 RGB
    double buildMs = 0.0;
    double renderMs = 0.0;
    std::uint64_t totalRays = 0;
    Statistics stats{};
    int threadsUsed = 1;
    std::uint64_t maxPixelCost = 0; // 热力图模式下记录的最大单像素开销
};

// 记录单条光线反弹线段，供 UI “点击像素查看光线路径”展示
struct RayBounce {
    Vec3 origin{};
    Vec3 target{};
    bool hit = false;
    std::size_t objectId = 0;
    double t = 0.0;
};

struct PixelProbeResult {
    bool hit = false;
    std::size_t objectId = 0;
    std::string primitiveType;
    double distance = 0.0;
    Vec3 hitPoint{};
    Vec3 normal{};
    Statistics primaryStats{};
    std::vector<RayBounce> bounces;
};

// 构建加速结构并渲染整张图像（多线程按行领取任务，要求 accel.intersect 只读且线程安全）
RenderResult renderScene(const RenderScene& scene, const Camera& camera,
                         Accelerator& accel, const RenderConfig& config);

// 单像素光线探针：返回主光线的加速结构统计量及反射/折射反弹链
PixelProbeResult probePixel(const RenderScene& scene, const Camera& camera,
                            const Accelerator& accel, int x, int y,
                            int width, int height, int maxDepth);
} // namespace rt
