#pragma once
#include "../core/Accelerator.h"

namespace rt {
enum class SceneType {
    Uniform,      // 在整个空间内均匀随机分布
    Clustered,    // 分布在四个局部区域内
    Grid,         // 按 x、y、z 顺序填充规则网格
    Overlapping   // 所有物体的包围盒都包含原点
};

// 场景范围为 [-50, 50]^3，按编号交替生成球体和三角形，从球体开始。
// 相同参数可复现场景。count 为 0 时返回有效的空场景。
std::shared_ptr<const Scene> generateScene(
    SceneType type, std::size_t count, unsigned int seed);
} // namespace rt
