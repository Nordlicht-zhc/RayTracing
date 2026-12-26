#pragma once
#include "../core/Accelerator.h"

namespace rt {
enum class SplitMethod { Median, SAH, Hybrid };

enum class BVHLayout { Pointer, Linear };

class BVH final : public Accelerator {
public:
    BVH() = default;
    explicit BVH(SplitMethod method, BVHLayout layout = BVHLayout::Pointer)
        : method_(method), layout_(layout) {}
    struct Storage {
        std::size_t nodes, nodeBytes, allocatedBytes;
    };
    Storage storage() const;
    void build(std::shared_ptr<const Scene> scene) override;
    // 供可视化使用，根节点在第 0 层。
    std::vector<std::vector<AABB>> boxesByDepth() const;
    std::optional<Hit> intersect(const Ray&, Interval, Statistics&) const override;

private:
    struct BuildRange {
        AABB box;
        std::size_t begin, end; // 对应 ids_ 中的左闭右开区间
    };
    struct LinearNode {
        AABB box;
        // 叶节点保存物体起点和数量。内部节点的左孩子紧随其后，offset 指向右孩子。
        std::uint32_t offset, count;
        bool isLeaf() const { return count != 0; }
    };
    struct Node : BuildRange {
        std::unique_ptr<Node> left, right;

        bool isLeaf() const { return !left && !right; }
    };

    SplitMethod method_ = SplitMethod::Median;
    BVHLayout layout_ = BVHLayout::Pointer;
    std::vector<LinearNode> linear_;
    std::shared_ptr<const Scene> scene_;
    std::vector<std::size_t> ids_;
    std::unique_ptr<Node> root_;

    std::unique_ptr<Node> buildNode(std::size_t begin, std::size_t end,
                                    const std::vector<AABB>& boxes, int depth);
    void buildLinear(std::size_t, std::size_t, const std::vector<AABB>&, int);
    std::optional<std::size_t> split(BuildRange&, const std::vector<AABB>&, int);
    std::size_t splitMedian(const BuildRange&, const std::vector<AABB>&);
    std::optional<std::size_t> splitSAH(const BuildRange&, const std::vector<AABB>&);
    std::optional<std::size_t> splitExactSAH(const BuildRange&, const std::vector<AABB>&);
    // 调用前已确认射线与当前节点的包围盒相交。
    template<class T> void traverse(const T&, const Ray&, Interval&, std::optional<Hit>&,
                  Statistics&) const;
};
} // namespace rt
