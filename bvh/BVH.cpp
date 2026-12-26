#include "BVH.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>

namespace rt {
namespace {
constexpr int bucketCount = 12;
constexpr std::size_t exactThreshold = 20;
constexpr std::size_t maxSAHLeaf = 16;

double area(const AABB& box) {
    Vec3 d = box.high - box.low;
    return 2 * (d.x * d.y + d.y * d.z + d.z * d.x);
}

struct Bucket {
    AABB box{};
    std::size_t count = 0;

    void add(const AABB& other, std::size_t n = 1) {
        if (!n) return;
        if (!count) box = other;
        else box.expand(other);
        count += n;
    }
};

struct AxisBins {
    int axis;
    double low, span;

    int index(Vec3 center) const {
        double fraction = (center[axis] - low) / span;
        return std::clamp(int(fraction * bucketCount), 0, bucketCount - 1);
    }
};
} // namespace

std::vector<std::vector<AABB>> BVH::boxesByDepth() const {
    std::vector<std::vector<AABB>> levels;
    auto visit = [&](auto& self, const Node& node, std::size_t depth) -> void {
        if (levels.size() == depth) levels.emplace_back();
        levels[depth].push_back(node.box);
        if (!node.isLeaf()) {
            self(self, *node.left, depth + 1);
            self(self, *node.right, depth + 1);
        }
    };
    if (root_) visit(visit, *root_, 0);
    return levels;
}

void BVH::build(std::shared_ptr<const Scene> scene) {
    scene_ = scene;
    ids_.resize(scene_->size());
    std::iota(ids_.begin(), ids_.end(), std::size_t{0});
    // 只在建树期间缓存包围盒，避免每次比较都重新计算三角形的边界。
    std::vector<AABB> boxes;
    boxes.reserve(scene_->size());
    for (const auto& object : *scene_) boxes.push_back(bounds(object));
    root_ = ids_.empty() ? nullptr : buildNode(0, ids_.size(), boxes, 0);
}

std::unique_ptr<BVH::Node> BVH::buildNode(std::size_t begin, std::size_t end,
                                          const std::vector<AABB>& boxes, int depth) {
    auto node = std::make_unique<Node>();
    node->begin = begin;
    node->end = end;
    node->box = boxes[ids_[begin]];
    for (std::size_t i = begin + 1; i < end; ++i)
        node->box.expand(boxes[ids_[i]]);

    if (end - begin <= 4 || depth >= 64) return node;

    std::size_t mid;
    if (method_ != SplitMethod::Median) {
        const bool exact = method_ == SplitMethod::Hybrid && end - begin <= exactThreshold;
        auto split = exact ? splitExactSAH(*node, boxes) : splitSAH(*node, boxes);
        if (!split) return node;
        mid = *split;
    } else {
        mid = splitMedian(*node, boxes);
    }
    node->left = buildNode(begin, mid, boxes, depth + 1);
    node->right = buildNode(mid, end, boxes, depth + 1);
    return node;
}

std::size_t BVH::splitMedian(const Node& node, const std::vector<AABB>& boxes) {
    const auto begin = node.begin, end = node.end;
    // 基础划分：沿包围盒最长轴，按物体包围盒中心的中位数分组。
    Vec3 extent = node.box.high - node.box.low;
    int axis = extent.y > extent.x ? 1 : 0;
    if (extent.z > extent[axis]) axis = 2;
    auto center = [&](std::size_t id) {
        const AABB& box = boxes[id];
        return (box.low[axis] + box.high[axis]) * 0.5;
    };
    std::size_t mid = begin + (end - begin) / 2;
    std::nth_element(ids_.begin() + begin, ids_.begin() + mid, ids_.begin() + end,
                     [&](std::size_t a, std::size_t b) { return center(a) < center(b); });
    return mid;
}

// 混合策略的小节点直接枚举不同中心坐标之间的所有切分点。
std::optional<std::size_t> BVH::splitExactSAH(const Node& node, const std::vector<AABB>& boxes) {
    struct Entry {
        std::size_t id;
        Vec3 center;
    };
    const auto count = node.end - node.begin;
    const double parentArea = area(node.box);
    std::array<Entry, exactThreshold> order;
    std::array<double, exactThreshold> suffixCost;
    for (std::size_t i = 0; i < count; ++i) {
        auto id = ids_[node.begin + i];
        order[i] = {id, boxes[id].low * 0.5 + boxes[id].high * 0.5};
    }

    double bestCost = std::numeric_limits<double>::infinity();
    int bestAxis = -1;
    double bestCut = 0;
    for (int axis = 0; axis < 3 && parentArea > 0; ++axis) {
        std::sort(order.begin(), order.begin() + count, [axis](const Entry& a, const Entry& b) {
            return a.center[axis] < b.center[axis];
        });
        if (order[0].center[axis] == order[count - 1].center[axis]) continue;

        // 右侧只需缓存表面积与物体数的乘积，左侧边扫描边合并。
        Bucket right;
        for (auto i = count - 1; i > 0; --i) {
            right.add(boxes[order[i].id]);
            suffixCost[i] = area(right.box) * right.count;
        }
        Bucket left;
        for (std::size_t i = 1; i < count; ++i) {
            left.add(boxes[order[i - 1].id]);
            if (order[i - 1].center[axis] == order[i].center[axis]) continue;
            double cost = 1 + (area(left.box) * left.count + suffixCost[i]) / parentArea;
            if (cost < bestCost) {
                bestCost = cost;
                bestAxis = axis;
                bestCut = order[i].center[axis];
            }
        }
    }
    if (bestCost >= count && count <= maxSAHLeaf) return std::nullopt;
    if (bestAxis < 0) return splitMedian(node, boxes);
    auto mid = std::partition(ids_.begin() + node.begin, ids_.begin() + node.end,
        [&](std::size_t id) {
            return boxes[id].low[bestAxis] * 0.5 + boxes[id].high[bestAxis] * 0.5 < bestCut;
        });
    return mid - ids_.begin();
}

std::optional<std::size_t> BVH::splitSAH(const Node& node, const std::vector<AABB>& boxes) {
    auto center = [&](std::size_t id) {
        return boxes[id].low * 0.5 + boxes[id].high * 0.5;
    };
    // 用中心坐标确定桶的范围，用完整包围盒计算代价。
    Vec3 first = center(ids_[node.begin]);
    AABB centers{first, first};
    for (auto i = node.begin + 1; i < node.end; ++i) {
        Vec3 p = center(ids_[i]);
        centers.expand({p, p});
    }

    const double parentArea = area(node.box);
    double bestCost = std::numeric_limits<double>::infinity();
    AxisBins bestBins{};
    int bestCut = -1;
    for (int axis = 0; axis < 3; ++axis) {
        double span = centers.high[axis] - centers.low[axis];
        if (!(span > 0) || !std::isfinite(span) || !(parentArea > 0)) continue;
        AxisBins bins{axis, centers.low[axis], span};
        std::array<Bucket, bucketCount> buckets{};
        for (auto i = node.begin; i < node.end; ++i) {
            auto id = ids_[i];
            buckets[bins.index(center(id))].add(boxes[id]);
        }

        // 预先合并右侧后缀，枚举切分点时逐步累加左侧前缀。
        auto suffix = buckets;
        for (int i = bucketCount - 2; i >= 0; --i)
            suffix[i].add(suffix[i + 1].box, suffix[i + 1].count);
        Bucket left;
        for (int i = 0; i < bucketCount - 1; ++i) {
            left.add(buckets[i].box, buckets[i].count);
            const Bucket& right = suffix[i + 1];
            if (!left.count || !right.count) continue;
            // 遍历一个内部节点和检测一个物体的相对成本均取 1。
            double cost = 1 + (area(left.box) * left.count +
                               area(right.box) * right.count) / parentArea;
            if (cost < bestCost) {
                bestCost = cost;
                bestBins = bins;
                bestCut = i;
            }
        }
    }

    // 不值得再分时可保留至多 16 个物体。更大的退化节点按中位数拆分。
    const auto count = node.end - node.begin;
    if (bestCost >= count && count <= maxSAHLeaf) return std::nullopt;
    if (bestCut < 0) return splitMedian(node, boxes);
    auto mid = std::partition(ids_.begin() + node.begin, ids_.begin() + node.end,
        [&](std::size_t id) { return bestBins.index(center(id)) <= bestCut; });
    return mid - ids_.begin();
}

std::optional<Hit> BVH::intersect(const Ray& ray, Interval range, Statistics& stats) const {
    std::optional<Hit> best;
    if (root_ && root_->box.clip(ray, range, stats))
        traverse(*root_, ray, range, best, stats);
    return best;
}

void BVH::traverse(const Node& node, const Ray& ray, Interval& range,
                   std::optional<Hit>& best, Statistics& stats) const {
    ++stats.nodeVisits;
    if (node.isLeaf()) {
        for (std::size_t i = node.begin; i < node.end; ++i)
            testObject(*scene_, ids_[i], ray, range, best, stats);
        return;
    }

    // 每个子节点只测一次包围盒，先访问射线较早进入的那一侧。
    const Node* first = node.left.get();
    const Node* second = node.right.get();
    auto firstRange = first->box.clip(ray, range, stats);
    auto secondRange = second->box.clip(ray, range, stats);
    if (secondRange && (!firstRange || secondRange->min < firstRange->min)) {
        std::swap(first, second);
        std::swap(firstRange, secondRange);
    }
    if (!firstRange) return;
    traverse(*first, ray, range, best, stats);

    // 前一棵子树可能已缩短 range.max。等距时仍要检查更小的物体 ID。
    if (secondRange && secondRange->min <= range.max)
        traverse(*second, ray, range, best, stats);
}
} // namespace rt
