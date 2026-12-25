#pragma once
#include "../core/Accelerator.h"
#include <algorithm>
#include <cmath>

namespace rt {
// 用 Vec3 表示 RGB 颜色，每个分量通常在 [0, 1] 之间
using Color = Vec3;

constexpr double kPi = 3.14159265358979323846;

inline double degreesToRadians(double deg) { return deg * (kPi / 180.0); }

inline double clampVal(double x, double lo, double hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

inline double lengthSq(Vec3 v) { return dot(v, v); }

inline double length(Vec3 v) { return std::sqrt(lengthSq(v)); }

// 单位化向量；遇到零向量时安全返回 (0, 0, 0) 防止除零产生 NaN
inline Vec3 normalize(Vec3 v) {
    double len = length(v);
    if (len < 1e-12) return {0.0, 0.0, 0.0};
    return v * (1.0 / len);
}

// 分量逐项相乘，用于光照颜色与物体固有色混合
inline Vec3 hadamard(Vec3 a, Vec3 b) {
    return {a.x * b.x, a.y * b.y, a.z * b.z};
}

// 线性插值：(1 - t) * a + t * b
inline Vec3 lerp(Vec3 a, Vec3 b, double t) {
    return a * (1.0 - t) + b * t;
}

// 镜面反射方向：v 为入射方向，n 为单位法线
inline Vec3 reflect(Vec3 v, Vec3 n) {
    return v - n * (2.0 * dot(v, n));
}

// 斯涅尔定律折射方向：uv 为单位入射方向，n 为朝向入射侧的单位法线
inline Vec3 refract(Vec3 uv, Vec3 n, double etaiOverEtat) {
    double cosTheta = std::min(dot(uv * -1.0, n), 1.0);
    Vec3 rOutPerp = (uv + n * cosTheta) * etaiOverEtat;
    double k = 1.0 - lengthSq(rOutPerp);
    if (k < 0.0) return reflect(uv, n); // 发生全反射
    Vec3 rOutParallel = n * (-std::sqrt(k));
    return rOutPerp + rOutParallel;
}

// 菲涅尔反射率近似（Schlick 公式）：斜视玻璃时反射更强
inline double schlick(double cosine, double refIdx) {
    double r0 = (1.0 - refIdx) / (1.0 + refIdx);
    r0 = r0 * r0;
    return r0 + (1.0 - r0) * std::pow(1.0 - cosine, 5.0);
}

// 将归一化开销 [0, 1] 映射为热力图伪彩色：深蓝 -> 青 -> 绿 -> 黄 -> 红
inline Color heatmapColor(double t) {
    t = clampVal(t, 0.0, 1.0);
    const Color stops[5] = {
        {0.05, 0.12, 0.42}, // 极低开销：深蓝
        {0.07, 0.62, 0.80}, // 较低开销：青色
        {0.25, 0.82, 0.35}, // 中等开销：绿色
        {0.98, 0.80, 0.12}, // 较高开销：黄色
        {0.94, 0.18, 0.12}  // 极高开销：红色
    };
    double scaled = t * 4.0;
    int idx = static_cast<int>(scaled);
    if (idx >= 4) return stops[4];
    return lerp(stops[idx], stops[idx + 1], scaled - idx);
}
} // namespace rt
