#include "BVH.h"
#include <algorithm>
#include <numeric>

namespace rt {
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
    root_ = ids_.empty() ? nullptr : buildNode(0, ids_.size(), boxes);
}

std::unique_ptr<BVH::Node> BVH::buildNode(std::size_t begin, std::size_t end,
                                          const std::vector<AABB>& boxes) {
    auto node = std::make_unique<Node>();
    node->begin = begin;
    node->end = end;
    node->box = boxes[ids_[begin]];
    for (std::size_t i = begin + 1; i < end; ++i)
        node->box.expand(boxes[ids_[i]]);

    constexpr std::size_t leafSize = 4;
    if (end - begin <= leafSize) return node;

    // 基础划分：沿包围盒最长轴，按物体包围盒中心的中位数分组。
    Vec3 extent = node->box.high - node->box.low;
    int axis = extent.y > extent.x ? 1 : 0;
    if (extent.z > extent[axis]) axis = 2;
    auto center = [&](std::size_t id) {
        const AABB& box = boxes[id];
        return (box.low[axis] + box.high[axis]) * 0.5;
    };
    std::size_t mid = begin + (end - begin) / 2;
    std::nth_element(ids_.begin() + begin, ids_.begin() + mid, ids_.begin() + end,
                     [&](std::size_t a, std::size_t b) { return center(a) < center(b); });
    node->left = buildNode(begin, mid, boxes);
    node->right = buildNode(mid, end, boxes);
    return node;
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
