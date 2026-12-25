#include "../bvh/BVH.h"
#include "../scene/SceneGenerator.h"
#include <fstream>

// 在项目根目录运行，将实际场景和各层包围盒写入离线页面的数据文件。
int main() {
    using namespace rt;
    std::ofstream out("preview/data.js");
    out.precision(12);
    auto point = [&](Vec3 p) {
        out << '[' << p.x << ',' << p.y << ',' << p.z << "],";
    };
    out << "const scenes=[\n";
    for (auto type : {SceneType::Uniform, SceneType::Clustered,
                      SceneType::Grid, SceneType::Overlapping}) {
        auto scene = generateScene(type, 512, 42);
        BVH tree;
        tree.build(scene);
        out << "{objects:[\n";
        for (const auto& object : *scene) {
            out << '[';
            if (auto s = std::get_if<Sphere>(&object)) {
                point(s->center);
                out << s->radius;
            } else {
                auto t = std::get<Triangle>(object);
                point(t.a);
                point(t.b);
                point(t.c);
            }
            out << "],\n";
        }
        out << "],levels:[\n";
        for (const auto& level : tree.boxesByDepth()) {
            out << '[';
            for (auto box : level) {
                out << '[';
                point(box.low);
                point(box.high);
                out << "],";
            }
            out << "],\n";
        }
        out << "]},\n";
    }
    out << "];\n";
    out.close();
    return !out;
}
