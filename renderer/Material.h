#pragma once
#include "MathUtil.h"

namespace rt {
// 材质类型：漫反射、金属镜面、玻璃折射
enum class MaterialType {
    Diffuse,
    Metal,
    Glass
};

struct Material {
    MaterialType type = MaterialType::Diffuse;
    Color albedo{0.8, 0.8, 0.8};  // 物体固有色
    double reflectivity = 0.0;     // 镜面反射权重 [0, 1]
    double ior = 1.5;              // 玻璃折射率（常见玻璃约 1.5）
    double specular = 0.25;        // Blinn-Phong 高光强度
    double shininess = 32.0;       // 高光锐利度（越大亮点越小）
    bool checkerFloor = false;     // 是否启用棋盘格地面纹理
};

struct PointLight {
    Vec3 position;
    Color color{1.0, 1.0, 1.0};
    double intensity = 1.0;
};
} // namespace rt
