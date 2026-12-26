#pragma once
#include "../core/Accelerator.h"

namespace rt {
enum class SplitMethod { Median, SAH, Hybrid };

class BVH final : public Accelerator {
public:
    BVH() = default;
    explicit BVH(SplitMethod method) : method_(method) {}
    void build(std::shared_ptr<const Scene> scene) override;
    // 供可视化使用，根节点在第 0 层。
    std::vector<std::vector<AABB>> boxesByDepth() const;
    std::optional<Hit> intersect(const Ray&, Interval, Statistics&) const override;

private:
    struct Node {
        AABB box;
        std::size_t begin, end; // 对应 ids_ 中的左闭右开区间
        std::unique_ptr<Node> left, right;

        bool isLeaf() const { return !left && !right; }
    };

    SplitMethod method_ = SplitMethod::Median;
    std::shared_ptr<const Scene> scene_;
    std::vector<std::size_t> ids_;
    std::unique_ptr<Node> root_;

    std::unique_ptr<Node> buildNode(std::size_t begin, std::size_t end,
                                    const std::vector<AABB>& boxes, int depth);
    std::size_t splitMedian(const Node&, const std::vector<AABB>&);
    std::optional<std::size_t> splitSAH(const Node&, const std::vector<AABB>&);
    std::optional<std::size_t> splitExactSAH(const Node&, const std::vector<AABB>&);
    // 调用前已确认射线与当前节点的包围盒相交。
    void traverse(const Node&, const Ray&, Interval&, std::optional<Hit>&,
                  Statistics&) const;
};
} // namespace rt
