#pragma once
#include "../scene/SceneGenerator.h"
#include "Material.h"
#include <vector>

namespace rt {
// 打包几何数据（来自 core/scene）与渲染专属数据（材质、灯光、默认视角）
struct RenderScene {
    std::shared_ptr<const Scene> geometry;
    std::vector<Material> materials; // 下标与 geometry 中的 objectId 一一对应
    std::vector<PointLight> lights;
    Vec3 target{0.0, 0.0, 0.0};
    double cameraDistance = 165.0;
    double defaultYawDeg = 28.0;
    double defaultPitchDeg = 20.0;
    double defaultVfov = 45.0;
    Color skyTop{0.16, 0.34, 0.68};
    Color skyBottom{0.82, 0.90, 0.98};
};

// 精心布置的“光追展厅”场景：棋盘格地面 + 金属反射球 + 玻璃折射球 + 彩球 + 三角晶体
RenderScene buildShowcaseScene();

// 直接复用同学 B 的场景生成器，并自动匹配材质、灯光和相机距离
RenderScene buildBenchmarkScene(SceneType type, std::size_t count, unsigned int seed);
} // namespace rt
