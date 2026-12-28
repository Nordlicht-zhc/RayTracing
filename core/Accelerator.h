#pragma once
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <variant>
#include <vector>

namespace rt {
struct Vec3 {
    double x, y, z;
    double operator[](int axis) const { return axis == 0 ? x : axis == 1 ? y : z; }
    Vec3 operator+(Vec3 v) const { return {x + v.x, y + v.y, z + v.z}; }
    Vec3 operator-(Vec3 v) const { return {x - v.x, y - v.y, z - v.z}; }
    Vec3 operator*(double k) const { return {x * k, y * k, z * k}; }
};

inline double dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}

struct Ray {
    Vec3 origin, direction; // 方向非零，单位方向下 t 表示距离
    Vec3 at(double t) const { return origin + direction * t; }
};

// 仅用于包围盒求交。平行轴或倒数超出正常浮点范围时使用原射线。
struct BoxRay {
    Vec3 origin, inverse, scale;
    static std::optional<BoxRay> prepare(const Ray&);
};

struct Interval {
    double min = 1e-6;
    double max = std::numeric_limits<double>::infinity();
    bool contains(double t) const { return min <= t && t <= max; }
};

struct Sphere { Vec3 center; double radius; }; // 半径为正
struct Triangle { Vec3 a, b, c; };
using Primitive = std::variant<Sphere, Triangle>;
using Scene = std::vector<Primitive>; // 原始下标就是物体 ID，建树时另存编号

struct Hit {
    double t;
    std::size_t objectId;
    Vec3 normal; // 球面朝外，三角形按顶点顺序取右手法向
};

struct Statistics {
    std::uint64_t nodeVisits = 0; // 进入遍历处理的节点数
    std::uint64_t boxTests = 0;
    std::uint64_t primitiveTests = 0;
    std::uint64_t splitTests = 0;
};

struct AABB {
    Vec3 low, high;
    void expand(const AABB& other);
    std::optional<Interval> clip(const Ray&, Interval, Statistics&) const;
    std::optional<Interval> clipPrepared(const BoxRay&, Interval, Statistics&) const;
};

AABB bounds(const Primitive&);

// 暴力遍历和两棵树的叶节点共用。内部计数，命中时缩短 range.max。
void testObject(const Scene&, std::size_t id, const Ray&, Interval& range,
                std::optional<Hit>& best, Statistics&);

class Accelerator {
public:
    virtual ~Accelerator() = default;
    // 每次 build 替换旧场景和索引。传入非空指针，场景允许零个物体。
    virtual void build(std::shared_ptr<const Scene> scene) = 0;
    // 返回闭区间内最近交点，等距取较小 ID。统计量累加，由调用方清零。
    virtual std::optional<Hit> intersect(const Ray&, Interval, Statistics&) const = 0;
};

class BruteForce final : public Accelerator {
    std::shared_ptr<const Scene> scene_;
public:
    void build(std::shared_ptr<const Scene> scene) override { scene_ = scene; }
    std::optional<Hit> intersect(const Ray&, Interval, Statistics&) const override;
};
} // namespace rt
