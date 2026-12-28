#include "../bvh/BVH.h"
#include "../kdtree/KDTree.h"
#include <vector>
#include <utility>

#include "ImageWriter.h"
#include "RayTracer.h"
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>

using namespace rt;

namespace {
std::unique_ptr<Accelerator> createAccelerator(const std::string& name) {
    if (name == "bvh") return std::make_unique<BVH>();
    if (name == "sah") return std::make_unique<BVH>(SplitMethod::SAH);
    if (name == "hybrid") return std::make_unique<BVH>(SplitMethod::Hybrid);
    if (name == "brute") return std::make_unique<BruteForce>();
    if (name == "kdtree") return std::make_unique<KDTree>();
    return nullptr;
}

SceneType parseSceneType(const std::string& name) {
    if (name == "uniform") return SceneType::Uniform;
    if (name == "clustered") return SceneType::Clustered;
    if (name == "grid") return SceneType::Grid;
    if (name == "overlapping") return SceneType::Overlapping;
    return SceneType::Clustered;
}

RenderMode parseMode(const std::string& name) {
    if (name == "heatmap_nodes") return RenderMode::HeatmapNodes;
    if (name == "heatmap_tests") return RenderMode::HeatmapTests;
    if (name == "normal") return RenderMode::Normal;
    return RenderMode::Shaded;
}

std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        if (c == '\\') out += "\\\\";
        else if (c == '"') out += "\\\"";
        else if (c == '\n') out += "\\n";
        else out += c;
    }
    return out;
}

void writeStatsJson(std::ostream& os, const RenderResult& r) {
    double rays = r.totalRays > 0 ? static_cast<double>(r.totalRays) : 1.0;
    os << std::fixed << std::setprecision(3);
    os << "{"
       << "\"width\":" << r.width << ","
       << "\"height\":" << r.height << ","
       << "\"buildMs\":" << r.buildMs << ","
       << "\"renderMs\":" << r.renderMs << ","
       << "\"totalMs\":" << (r.buildMs + r.renderMs) << ","
       << "\"totalRays\":" << r.totalRays << ","
       << "\"threadsUsed\":" << r.threadsUsed << ","
       << "\"maxPixelCost\":" << r.maxPixelCost << ","
       << "\"stats\":{"
       << "\"nodeVisits\":" << r.stats.nodeVisits << ","
       << "\"boxTests\":" << r.stats.boxTests << ","
       << "\"primitiveTests\":" << r.stats.primitiveTests << ","
       << "\"splitTests\":" << r.stats.splitTests
       << "},"
       << "\"avgPerRay\":{"
       << "\"nodeVisits\":" << (r.stats.nodeVisits / rays) << ","
       << "\"boxTests\":" << (r.stats.boxTests / rays) << ","
       << "\"primitiveTests\":" << (r.stats.primitiveTests / rays) << ","
       << "\"splitTests\":" << (r.stats.splitTests / rays)
       << "}"
       << "}";
}

void writeProbeJson(std::ostream& os, const PixelProbeResult& p) {
    os << std::fixed << std::setprecision(4);
    os << "{"
       << "\"hit\":" << (p.hit ? "true" : "false") << ","
       << "\"objectId\":" << p.objectId << ","
       << "\"primitiveType\":\"" << jsonEscape(p.primitiveType) << "\","
       << "\"distance\":" << p.distance << ","
       << "\"hitPoint\":[" << p.hitPoint.x << "," << p.hitPoint.y << "," << p.hitPoint.z << "],"
       << "\"normal\":[" << p.normal.x << "," << p.normal.y << "," << p.normal.z << "],"
       << "\"primaryStats\":{"
       << "\"nodeVisits\":" << p.primaryStats.nodeVisits << ","
       << "\"boxTests\":" << p.primaryStats.boxTests << ","
       << "\"primitiveTests\":" << p.primaryStats.primitiveTests << ","
       << "\"splitTests\":" << p.primaryStats.splitTests
       << "},"
       << "\"bounces\":[";
    for (std::size_t i = 0; i < p.bounces.size(); ++i) {
        const auto& b = p.bounces[i];
        if (i > 0) os << ",";
        os << "{"
           << "\"hit\":" << (b.hit ? "true" : "false") << ","
           << "\"objectId\":" << b.objectId << ","
           << "\"t\":" << b.t << ","
           << "\"origin\":[" << b.origin.x << "," << b.origin.y << "," << b.origin.z << "],"
           << "\"target\":[" << b.target.x << "," << b.target.y << "," << b.target.z << "]"
           << "}";
    }
    os << "]}";
}

int maxChannelDiff(const std::vector<std::uint8_t>& a, const std::vector<std::uint8_t>& b) {
    if (a.size() != b.size()) return 255;
    int maxDiff = 0;
    for (std::size_t i = 0; i < a.size(); ++i) {
        int d = std::abs(static_cast<int>(a[i]) - static_cast<int>(b[i]));
        if (d > maxDiff) maxDiff = d;
    }
    return maxDiff;
}

void emitJson(const std::string& jsonPath, const std::string& content) {
    if (jsonPath.empty()) {
        std::cout << content << "\n";
        return;
    }
    std::ofstream out(jsonPath);
    out << content << "\n";
}
} // namespace

int main(int argc, char* argv[]) {
    // 默认参数（无参数直接双击运行时，渲染光追展厅并保存为 render_output.bmp）
    bool hasArgs = argc > 1;
    std::string accelName = "bvh";
    std::string sceneName = "showcase";
    std::size_t count = 512;
    unsigned int seed = 42;
    int width = hasArgs ? 640 : 800;
    int height = hasArgs ? 480 : 600;
    int spp = hasArgs ? 1 : 4;
    int maxDepth = 4;
    int threads = 0;
    std::string modeName = "shaded";
    std::string outPath = "render_output.bmp";
    std::string outBvhPath;
    std::string jsonPath;
    bool hasYaw = false, hasPitch = false;
    double yawDeg = 0.0, pitchDeg = 0.0, zoom = 1.0;
    bool doCompare = false, compareAll = false;
    std::string baselineName;
    bool doProbe = false;
    int probeX = 0, probeY = 0;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto nextStr = [&]() -> std::string {
            return (i + 1 < argc) ? argv[++i] : "";
        };
        if (arg == "--accel") accelName = nextStr();
        else if (arg == "--scene") sceneName = nextStr();
        else if (arg == "--count") count = static_cast<std::size_t>(std::stoull(nextStr()));
        else if (arg == "--seed") seed = static_cast<unsigned int>(std::stoul(nextStr()));
        else if (arg == "--width") width = std::stoi(nextStr());
        else if (arg == "--height") height = std::stoi(nextStr());
        else if (arg == "--spp") spp = std::stoi(nextStr());
        else if (arg == "--depth") maxDepth = std::stoi(nextStr());
        else if (arg == "--threads") threads = std::stoi(nextStr());
        else if (arg == "--mode") modeName = nextStr();
        else if (arg == "--out") outPath = nextStr();
        else if (arg == "--out-bvh") outBvhPath = nextStr();
        else if (arg == "--json") jsonPath = nextStr();
        else if (arg == "--yaw") { yawDeg = std::stod(nextStr()); hasYaw = true; }
        else if (arg == "--pitch") { pitchDeg = std::stod(nextStr()); hasPitch = true; }
        else if (arg == "--zoom") zoom = std::stod(nextStr());
        else if (arg == "--compare-all") compareAll = true;
        else if (arg == "--baseline") baselineName = nextStr();
        else if (arg == "--compare") doCompare = true;
        else if (arg == "--probe") {
            doProbe = true;
            probeX = std::stoi(nextStr());
            probeY = std::stoi(nextStr());
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "用法: raytracer [--accel bvh|sah|hybrid|kdtree|brute] [--scene showcase|uniform|clustered|grid|overlapping]\n"
                      << "                [--count N] [--width W] [--height H] [--spp 1|4] [--depth D] [--threads T]\n"
                      << "                [--mode shaded|heatmap_nodes|heatmap_tests|normal]\n"
                      << "                [--yaw DEG] [--pitch DEG] [--zoom Z] [--out FILE.bmp]\n"
                      << "                [--compare [--baseline NAME] | --compare-all] [--probe X Y] [--json FILE.json]\n";
            return 0;
        }
    }

    width = std::max(16, std::min(width, 2560));
    height = std::max(16, std::min(height, 1440));
    maxDepth = std::max(1, std::min(maxDepth, 8));
    zoom = std::max(0.25, std::min(zoom, 8.0));

    // 1. 构建场景
    RenderScene scene = (sceneName == "showcase")
        ? buildShowcaseScene()
        : buildBenchmarkScene(parseSceneType(sceneName), count, seed);

    double yaw = hasYaw ? yawDeg : scene.defaultYawDeg;
    double pitch = hasPitch ? pitchDeg : scene.defaultPitchDeg;
    double aspect = static_cast<double>(width) / height;
    Camera camera = Camera::fromOrbit(scene.target, scene.cameraDistance / zoom,
                                      yaw, pitch, scene.defaultVfov, aspect);

    // 2. 光线探针模式（供 UI 点击像素查看遍历开销和反弹路径）
    if (doProbe) {
        auto accel = createAccelerator(accelName);
        if (!accel) {
            std::cerr << "未知加速结构: " << accelName << "\n";
            return 1;
        }
        accel->build(scene.geometry);
        auto probe = probePixel(scene, camera, *accel, probeX, probeY, width, height, maxDepth);
        std::ostringstream ss;
        writeProbeJson(ss, probe);
        emitJson(jsonPath, ss.str());
        return 0;
    }

    RenderConfig cfg;
    cfg.width = width;
    cfg.height = height;
    cfg.samplesPerPixel = spp;
    cfg.maxDepth = maxDepth;
    cfg.threads = threads;
    cfg.mode = parseMode(modeName);

    // 共用场景、相机和线程配置，逐一渲染，避免多个算法争用 CPU。
    if (doCompare || compareAll) {
        std::vector<std::string> names;
        if (compareAll) {
            names = {"brute", "bvh", "sah", "hybrid", "kdtree"};
        } else {
            const std::string second = accelName == "brute" ? "bvh" : accelName;
            if (baselineName.empty())
                baselineName = second == "hybrid" ? "sah" : second == "sah" ? "bvh" : "brute";
            if (baselineName == second) return 1;
            names = {baselineName, second};
        }

        std::ostringstream ss;
        ss << std::fixed << std::setprecision(3);
        ss << "{\"scene\":\"" << jsonEscape(sceneName) << "\",\"objectCount\":" << scene.geometry->size();
        RenderResult baseline;
        int maxDiff = 0;
        for (std::size_t i = 0; i < names.size(); ++i) {
            auto accel = createAccelerator(names[i]);
            if (!accel) return 1;
            auto result = renderScene(scene, camera, *accel, cfg);
            // 五项对比时 --out 指定文件名前缀，双项模式沿用原有的两个路径。
            const auto path = compareAll ? outPath + names[i] + ".bmp" : (i ? outBvhPath : outPath);
            if (!path.empty() && !writeBMP(path, result.width, result.height, result.rgb)) {
                std::cerr << "保存图片失败: " << path;
                return 1;
            }
            ss << ",\"" << names[i] << "\":";
            writeStatsJson(ss, result);
            if (i == 0) {
                baseline = std::move(result);
                continue;
            }
            maxDiff = std::max(maxDiff, maxChannelDiff(baseline.rgb, result.rgb));
            if (!compareAll) {
                ss << ",\"renderSpeedup\":" << (result.renderMs > 0 ? baseline.renderMs / result.renderMs : 0)
                   << ",\"primitiveTestReduction\":" << (result.stats.primitiveTests ?
                       double(baseline.stats.primitiveTests) / result.stats.primitiveTests : 0);
            }
        }
        ss << ",\"maxChannelDiff\":" << maxDiff << "}";
        emitJson(jsonPath, ss.str());
        return 0;
    }

    // 4. 常规单次渲染模式
    auto accel = createAccelerator(accelName);
    if (!accel) {
        std::cerr << "未知加速结构: " << accelName << "\n";
        return 1;
    }
    auto res = renderScene(scene, camera, *accel, cfg);
    if (!outPath.empty() && !writeBMP(outPath, res.width, res.height, res.rgb)) {
        std::cerr << "保存图片失败: " << outPath << "\n";
        return 1;
    }

    if (!hasArgs) {
        std::cout << "=== 光线追踪渲染完成 ===\n"
                  << "输出图片: " << outPath << " (" << res.width << "x" << res.height << ", spp=" << spp << ")\n"
                  << "场景物体: " << scene.geometry->size() << " 个 | 线程数: " << res.threadsUsed << "\n"
                  << std::fixed << std::setprecision(2)
                  << "建树耗时: " << res.buildMs << " ms | 渲染耗时: " << res.renderMs << " ms\n"
                  << "总光线数: " << res.totalRays << " | 图元测试: " << res.stats.primitiveTests
                  << " | 包围盒测试: " << res.stats.boxTests << " | 节点访问: " << res.stats.nodeVisits << "\n";
    } else {
        std::ostringstream ss;
        ss << "{\"accel\":\"" << jsonEscape(accelName) << "\","
           << "\"scene\":\"" << jsonEscape(sceneName) << "\","
           << "\"objectCount\":" << scene.geometry->size() << ","
           << "\"mode\":\"" << jsonEscape(modeName) << "\","
           << "\"out\":\"" << jsonEscape(outPath) << "\","
           << "\"result\":";
        writeStatsJson(ss, res);
        ss << "}";
        emitJson(jsonPath, ss.str());
    }
    return 0;
}
