#pragma once
#include "MathUtil.h"

namespace rt {
// 经典针孔相机：负责把像素坐标 (u, v) 转换成三维空间中的单位方向光线
class Camera {
public:
    Camera(Vec3 lookFrom, Vec3 lookAt, Vec3 vup, double vfovDeg, double aspect) {
        double theta = degreesToRadians(vfovDeg);
        double halfHeight = std::tan(theta * 0.5);
        double viewportHeight = 2.0 * halfHeight;
        double viewportWidth = aspect * viewportHeight;

        // 建立相机局部正交坐标系 (u_, v_, w_)
        Vec3 w = normalize(lookFrom - lookAt);
        Vec3 u = normalize(cross(vup, w));
        Vec3 v = cross(w, u);

        origin_ = lookFrom;
        horizontal_ = u * viewportWidth;
        vertical_ = v * viewportHeight;
        lowerLeftCorner_ = origin_ - horizontal_ * 0.5 - vertical_ * 0.5 - w;
    }

    // 环绕相机：用水平角 yaw、俯仰角 pitch 和距离 distance 控制视角，方便 UI 调节
    static Camera fromOrbit(Vec3 target, double distance,
                            double yawDeg, double pitchDeg,
                            double vfovDeg, double aspect) {
        double yaw = degreesToRadians(yawDeg);
        double pitch = degreesToRadians(clampVal(pitchDeg, -85.0, 85.0));
        double cosPitch = std::cos(pitch);
        Vec3 offset{
            distance * cosPitch * std::sin(yaw),
            distance * std::sin(pitch),
            distance * cosPitch * std::cos(yaw)
        };
        return Camera(target + offset, target, {0.0, 1.0, 0.0}, vfovDeg, aspect);
    }

    // u, v ∈ [0, 1]（u 向右增加，v 向上增加）
    Ray generateRay(double u, double v) const {
        Vec3 dir = lowerLeftCorner_ + horizontal_ * u + vertical_ * v - origin_;
        return {origin_, normalize(dir)};
    }

private:
    Vec3 origin_{};
    Vec3 lowerLeftCorner_{};
    Vec3 horizontal_{};
    Vec3 vertical_{};
};
} // namespace rt
