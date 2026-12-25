#pragma once
#include "../core/Accelerator.h"

namespace rt {
class KDTree final : public Accelerator {
public:
    void build(std::shared_ptr<const Scene> scene) override;
    std::optional<Hit> intersect(const Ray&, Interval, Statistics&) const override;

private:
    static constexpr unsigned maxDepth = 32;
    static constexpr std::size_t leafSize = 4;
    struct Node {
        int axis = -1; // negative denotes a leaf
        double split = 0;
        std::size_t left = 0, right = 0;
        std::size_t begin = 0, end = 0;
    };
    std::shared_ptr<const Scene> scene_;
    AABB rootBox_{};
    std::vector<Node> nodes_;
    std::vector<std::size_t> leafIds_;
    std::size_t buildNode(const AABB&, const std::vector<std::size_t>&,
                          const std::vector<AABB>&, unsigned, std::size_t);
};
} // namespace rt

