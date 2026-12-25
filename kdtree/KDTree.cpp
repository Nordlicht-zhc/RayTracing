#include "KDTree.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <utility>

namespace rt {
namespace {
void setAxis(Vec3& v, int axis, double value) {
    if (axis == 0) v.x = value;
    else if (axis == 1) v.y = value;
    else v.z = value;
}
double surfaceArea(const AABB& box) {
    const Vec3 e = box.high - box.low;
    return 2.0 * (e.x * e.y + e.y * e.z + e.z * e.x);
}
} // namespace

void KDTree::build(std::shared_ptr<const Scene> scene) {
    scene_ = std::move(scene);
    nodes_.clear();
    leafIds_.clear();
    if (!scene_ || scene_->empty()) return;

    std::vector<AABB> boxes;
    boxes.reserve(scene_->size());
    for (const auto& object : *scene_) boxes.push_back(bounds(object));
    rootBox_ = boxes.front();
    for (const auto& box : boxes) rootBox_.expand(box);
    // Expand the outer box conservatively to retain boundary intersections.
    for (int axis = 0; axis < 3; ++axis) {
        setAxis(rootBox_.low, axis, std::nextafter(rootBox_.low[axis],
            -std::numeric_limits<double>::infinity()));
        setAxis(rootBox_.high, axis, std::nextafter(rootBox_.high[axis],
            std::numeric_limits<double>::infinity()));
    }
    std::vector<std::size_t> ids(scene_->size());
    std::iota(ids.begin(), ids.end(), std::size_t{0});
    const auto maxRefs = std::numeric_limits<std::size_t>::max();
    const auto budget = ids.size() > maxRefs / 8 ? maxRefs : ids.size() * 8;
    buildNode(rootBox_, ids, boxes, 0, budget);
}

std::size_t KDTree::buildNode(const AABB& cell, const std::vector<std::size_t>& ids,
                              const std::vector<AABB>& boxes, unsigned depth,
                              std::size_t budget) {
    const std::size_t index = nodes_.size();
    nodes_.emplace_back();
    auto makeLeaf = [&]() {
        nodes_[index].begin = leafIds_.size();
        leafIds_.insert(leafIds_.end(), ids.begin(), ids.end());
        nodes_[index].end = leafIds_.size();
        return index;
    };
    const double area = surfaceArea(cell);
    if (ids.size() <= leafSize || depth >= maxDepth || !(area > 0) ||
        !std::isfinite(area)) return makeLeaf();

    // Sample seven interior planes on each axis. Use a surface-area cost
    // estimate; the left/right counts include objects crossing the plane.
    int bestAxis = -1;
    double bestPlane = 0;
    double bestCost = static_cast<double>(ids.size());
    constexpr int bins = 8;
    for (int axis = 0; axis < 3; ++axis) {
        const double lo = cell.low[axis], hi = cell.high[axis];
        if (!(hi > lo)) continue;
        for (int i = 1; i < bins; ++i) {
            const double plane = lo + (hi - lo) * (static_cast<double>(i) / bins);
            if (!(plane > lo && plane < hi)) continue;
            std::size_t leftCount = 0, rightCount = 0;
            for (std::size_t id : ids) {
                leftCount += boxes[id].low[axis] <= plane;
                rightCount += boxes[id].high[axis] >= plane;
            }
            // Avoid non-progressing or heavily duplicating subdivisions.
            if (leftCount == 0 || rightCount == 0 ||
                (leftCount == ids.size() && rightCount == ids.size())) continue;
            if (leftCount > budget || rightCount > budget - leftCount) continue;
            if (static_cast<double>(leftCount) + rightCount > 1.5 * ids.size()) continue;
            AABB leftCell = cell, rightCell = cell;
            setAxis(leftCell.high, axis, plane);
            setAxis(rightCell.low, axis, plane);
            const double cost = 1.0 + (surfaceArea(leftCell) * leftCount +
                                      surfaceArea(rightCell) * rightCount) / area;
            if (cost < bestCost) {
                bestCost = cost;
                bestAxis = axis;
                bestPlane = plane;
            }
        }
    }
    if (bestAxis < 0) return makeLeaf();

    std::vector<std::size_t> leftIds, rightIds;
    leftIds.reserve(ids.size());
    rightIds.reserve(ids.size());
    for (std::size_t id : ids) {
        if (boxes[id].low[bestAxis] <= bestPlane) leftIds.push_back(id);
        if (boxes[id].high[bestAxis] >= bestPlane) rightIds.push_back(id);
    }
    AABB leftCell = cell, rightCell = cell;
    setAxis(leftCell.high, bestAxis, bestPlane);
    setAxis(rightCell.low, bestAxis, bestPlane);
    const std::size_t spare = budget - leftIds.size() - rightIds.size();
    const std::size_t leftBudget = leftIds.size() + static_cast<std::size_t>(
        static_cast<long double>(spare) * leftIds.size() / (leftIds.size() + rightIds.size()));
    const auto left = buildNode(leftCell, leftIds, boxes, depth + 1, leftBudget);
    const auto right = buildNode(rightCell, rightIds, boxes, depth + 1, budget - leftBudget);
    // Child construction may reallocate nodes_; use indices, not references.
    nodes_[index].axis = bestAxis;
    nodes_[index].split = bestPlane;
    nodes_[index].left = left;
    nodes_[index].right = right;
    return index;
}

std::optional<Hit> KDTree::intersect(const Ray& ray, Interval range, Statistics& stats) const {
    std::optional<Hit> best;
    if (nodes_.empty()) return best;
    const auto clipped = rootBox_.clip(ray, range, stats);
    if (!clipped) return best;

    struct Entry { std::size_t node; Interval cellRange; };
    std::array<Entry, maxDepth + 2> stack{};
    std::size_t size = 0;
    auto push = [&](std::size_t node, Interval interval) {
        if (interval.min <= interval.max) stack[size++] = {node, interval};
    };
    push(0, *clipped);
    while (size != 0) {
        const Entry entry = stack[--size];
        if (entry.cellRange.min > range.max) continue; // retain equal-distance ties
        const Node& node = nodes_[entry.node];
        ++stats.nodeVisits;
        if (node.axis < 0) {
            // Use the original query interval, not a cell interval: an object
            // can straddle a split, and the shared helper enforces exact ties.
            for (std::size_t i = node.begin; i < node.end; ++i)
                testObject(*scene_, leafIds_[i], ray, range, best, stats);
            continue;
        }
        ++stats.splitTests;
        const double o = ray.origin[node.axis], d = ray.direction[node.axis];
        const Interval t{entry.cellRange.min,
                         std::min(entry.cellRange.max, range.max)};
        if (d == 0.0) {
            if (o >= node.split) push(node.right, t);
            if (o <= node.split) push(node.left, t);
            continue;
        }
        const std::size_t nearChild = d > 0 ? node.left : node.right;
        const std::size_t farChild = d > 0 ? node.right : node.left;
        const double plane = (node.split - o) / d;
        // Inclusive endpoints and a one-ULP guard for split-plane roundoff.
        const double before = std::nextafter(plane, -std::numeric_limits<double>::infinity());
        const double after = std::nextafter(plane, std::numeric_limits<double>::infinity());
        // Push far first, so LIFO traversal visits the near cell first.
        push(farChild, {std::max(t.min, before), t.max});
        push(nearChild, {t.min, std::min(t.max, after)});
    }
    return best;
}
} // namespace rt


