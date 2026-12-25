#include "ShowcaseScene.h"
#include <algorithm>
#include <array>

namespace rt {
namespace {
void addObject(Scene& geo, std::vector<Material>& mats,
               const Primitive& prim, const Material& mat) {
    geo.push_back(prim);
    mats.push_back(mat);
}

// 用 4 个三角形搭一个四面体水晶，展示三角形与球体的混合光追效果
void addPyramid(Scene& geo, std::vector<Material>& mats,
                Vec3 center, double radius, double height, const Material& mat) {
    Vec3 p0{center.x + radius, center.y, center.z + radius * 0.6};
    Vec3 p1{center.x - radius, center.y, center.z + radius * 0.8};
    Vec3 p2{center.x + 0.0, center.y, center.z - radius * 1.1};
    Vec3 apex{center.x, center.y + height, center.z};

    addObject(geo, mats, Triangle{p0, apex, p1}, mat);
    addObject(geo, mats, Triangle{p1, apex, p2}, mat);
    addObject(geo, mats, Triangle{p2, apex, p0}, mat);
    addObject(geo, mats, Triangle{p0, p1, p2}, mat);
}
} // namespace

RenderScene buildShowcaseScene() {
    auto geo = std::make_shared<Scene>();
    RenderScene rs;
    rs.geometry = geo;
    rs.target = {0.0, 1.4, -0.3};
    rs.cameraDistance = 10.5;
    rs.defaultYawDeg = 18.0;
    rs.defaultPitchDeg = 16.0;
    rs.defaultVfov = 42.0;
    rs.skyTop = {0.14, 0.30, 0.64};
    rs.skyBottom = {0.84, 0.91, 0.99};

    // 1. 棋盘格微反光地面（由 2 个大三角形组成，y = 0）
    Material floorMat;
    floorMat.type = MaterialType::Diffuse;
    floorMat.albedo = {0.88, 0.90, 0.92};
    floorMat.reflectivity = 0.22;
    floorMat.specular = 0.2;
    floorMat.shininess = 48.0;
    floorMat.checkerFloor = true;
    const double s = 45.0;
    addObject(*geo, rs.materials, Triangle{{-s, 0.0, -s}, {-s, 0.0, s}, {s, 0.0, s}}, floorMat);
    addObject(*geo, rs.materials, Triangle{{-s, 0.0, -s}, {s, 0.0, s}, {s, 0.0, -s}}, floorMat);

    // 2. 中央镀铬镜面金属球
    Material chrome;
    chrome.type = MaterialType::Metal;
    chrome.albedo = {0.90, 0.93, 0.97};
    chrome.reflectivity = 0.88;
    chrome.specular = 0.9;
    chrome.shininess = 128.0;
    addObject(*geo, rs.materials, Sphere{{0.0, 1.55, -0.6}, 1.55}, chrome);

    // 3. 左侧通透玻璃折射球（折射率 1.5）
    Material glass;
    glass.type = MaterialType::Glass;
    glass.albedo = {0.96, 0.99, 1.0};
    glass.ior = 1.5;
    glass.specular = 0.9;
    glass.shininess = 160.0;
    addObject(*geo, rs.materials, Sphere{{-2.7, 1.25, 1.0}, 1.25}, glass);

    // 4. 右侧暖珊瑚红漫反射球
    Material coral;
    coral.type = MaterialType::Diffuse;
    coral.albedo = {0.90, 0.36, 0.28};
    coral.specular = 0.35;
    coral.shininess = 40.0;
    addObject(*geo, rs.materials, Sphere{{2.7, 1.15, 0.6}, 1.15}, coral);

    // 5. 后方金色金属球
    Material gold;
    gold.type = MaterialType::Metal;
    gold.albedo = {0.95, 0.76, 0.34};
    gold.reflectivity = 0.80;
    gold.specular = 0.9;
    gold.shininess = 128.0;
    addObject(*geo, rs.materials, Sphere{{1.8, 0.85, -3.2}, 0.85}, gold);

    // 6. 左后青绿色漫反射球（能从玻璃球和镜面球里折射/反射出来）
    Material teal;
    teal.type = MaterialType::Diffuse;
    teal.albedo = {0.18, 0.72, 0.70};
    teal.specular = 0.3;
    teal.shininess = 32.0;
    addObject(*geo, rs.materials, Sphere{{-2.1, 0.9, -2.9}, 0.9}, teal);

    // 7. 前景几个小彩球点缀
    Material indigo;
    indigo.type = MaterialType::Diffuse;
    indigo.albedo = {0.30, 0.42, 0.86};
    indigo.specular = 0.4;
    indigo.shininess = 50.0;
    addObject(*geo, rs.materials, Sphere{{-0.3, 0.48, 2.35}, 0.48}, indigo);

    Material mint;
    mint.type = MaterialType::Metal;
    mint.albedo = {0.58, 0.92, 0.78};
    mint.reflectivity = 0.72;
    mint.specular = 0.8;
    mint.shininess = 96.0;
    addObject(*geo, rs.materials, Sphere{{1.1, 0.42, 2.6}, 0.42}, mint);

    Material amber;
    amber.type = MaterialType::Diffuse;
    amber.albedo = {0.96, 0.66, 0.18};
    amber.specular = 0.35;
    amber.shininess = 36.0;
    addObject(*geo, rs.materials, Sphere{{-4.1, 0.55, -0.7}, 0.55}, amber);

    // 8. 两组三角形水晶棱锥（体现球体与三角形混合场景）
    Material crystalPurple;
    crystalPurple.type = MaterialType::Diffuse;
    crystalPurple.albedo = {0.62, 0.44, 0.92};
    crystalPurple.reflectivity = 0.25;
    crystalPurple.specular = 0.6;
    crystalPurple.shininess = 64.0;
    addPyramid(*geo, rs.materials, {-4.1, 0.02, 2.3}, 0.72, 1.55, crystalPurple);

    Material crystalWarm;
    crystalWarm.type = MaterialType::Metal;
    crystalWarm.albedo = {0.98, 0.58, 0.42};
    crystalWarm.reflectivity = 0.55;
    crystalWarm.specular = 0.7;
    crystalWarm.shininess = 80.0;
    addPyramid(*geo, rs.materials, {4.1, 0.02, -1.6}, 0.85, 1.85, crystalWarm);

    // 双光源：暖主光 + 冷补光
    rs.lights.push_back({{8.0, 12.0, 7.5}, {1.0, 0.96, 0.90}, 0.92});
    rs.lights.push_back({{-9.0, 7.0, 5.0}, {0.72, 0.84, 1.0}, 0.40});
    return rs;
}

RenderScene buildBenchmarkScene(SceneType type, std::size_t count, unsigned int seed) {
    RenderScene rs;
    rs.geometry = generateScene(type, count, seed);
    rs.materials.reserve(rs.geometry->size());

    // 与成员 B preview/index.html 呼应：球体偏青蓝/薄荷，三角形偏暖橙/琥珀
    const std::array<Color, 4> spherePalette = {{
        {0.26, 0.80, 0.88},
        {0.34, 0.64, 0.94},
        {0.22, 0.84, 0.68},
        {0.82, 0.90, 0.96}
    }};
    const std::array<Color, 4> triPalette = {{
        {0.98, 0.66, 0.30},
        {0.95, 0.46, 0.34},
        {0.96, 0.80, 0.32},
        {0.92, 0.54, 0.64}
    }};

    for (std::size_t i = 0; i < rs.geometry->size(); ++i) {
        Material m;
        if (i % 2 == 0) {
            m.albedo = spherePalette[(i / 2) % spherePalette.size()];
            // 每 5 个球体安排一个金属反射球，让加速场景也有漂亮光影
            if ((i / 2) % 5 == 0) {
                m.type = MaterialType::Metal;
                m.reflectivity = 0.65;
                m.specular = 0.8;
                m.shininess = 96.0;
            } else {
                m.type = MaterialType::Diffuse;
                m.specular = 0.35;
                m.shininess = 40.0;
            }
        } else {
            m.type = MaterialType::Diffuse;
            m.albedo = triPalette[(i / 2) % triPalette.size()];
            m.specular = 0.25;
            m.shininess = 28.0;
        }
        rs.materials.push_back(m);
    }

    // 根据场景总包围盒自动计算相机目标点、距离和光源位置（兼容 Overlapping 等紧凑场景）
    if (!rs.geometry->empty()) {
        AABB total = bounds((*rs.geometry)[0]);
        for (std::size_t i = 1; i < rs.geometry->size(); ++i)
            total.expand(bounds((*rs.geometry)[i]));
        rs.target = (total.low + total.high) * 0.5;
        double diag = length(total.high - total.low);
        rs.cameraDistance = std::max(2.5, diag * 1.15);
    } else {
        rs.target = {0.0, 0.0, 0.0};
        rs.cameraDistance = 120.0;
    }

    double lightScale = rs.cameraDistance * 0.85;
    rs.defaultYawDeg = 28.0;
    rs.defaultPitchDeg = 18.0;
    rs.defaultVfov = 45.0;
    rs.skyTop = {0.06, 0.14, 0.25};
    rs.skyBottom = {0.16, 0.28, 0.42};

    rs.lights.push_back({rs.target + Vec3{lightScale, lightScale * 1.1, lightScale * 0.8},
                         {1.0, 0.97, 0.92}, 0.95});
    rs.lights.push_back({rs.target + Vec3{-lightScale * 0.9, lightScale * 0.5, -lightScale * 0.6},
                         {0.68, 0.82, 1.0}, 0.42});
    return rs;
}
} // namespace rt
