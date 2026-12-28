"""Run from the repository root in an x64 MSVC developer terminal."""
import re
import sys
import subprocess as sp
from pathlib import Path

out = Path("build/reciprocal")
out.mkdir(parents=True, exist_ok=True)

def original(name):
    return sp.check_output(["git", "show", "94f35e8:" + name]).decode("utf8")

# Rename the old tree and extract its original slab test for an in-process comparison.
header = (Path("bvh/BVH.h").read_text(encoding="utf8") if "--control" in sys.argv
          else original("bvh/BVH.h")).replace("BVH", "DirectBVH")
header = re.sub(r'enum class SplitMethod.*?;', '', header)
header = header.replace('../core/Accelerator.h', 'bvh/BVH.h')
(out / "DirectBVH.h").write_text(header, encoding="utf8")
core = original("core/Accelerator.cpp")
clip = core[core.index("std::optional<Interval> AABB::clip"):core.index("void testObject")]
clip = clip.replace("AABB::clip(", "directClip(const AABB& box, ").replace(") const {", ") {")
clip = clip.replace("low[i]", "box.low[i]").replace("high[i]", "box.high[i]")
(out / "DirectClip.cpp").write_text('#include "core/Accelerator.h"\n#include <algorithm>\n#include <cmath>\nnamespace rt {\n' + clip + '}\n', encoding="utf8")
source = original("bvh/BVH.cpp").replace("BVH", "DirectBVH")
source = source.replace("namespace rt {", "namespace rt {\nstd::optional<Interval> directClip(const AABB&, const Ray&, Interval, Statistics&);")
source = re.sub(r'(linear_(?:\.front\(\)|\[\w+\])\.box)\.clip\(', r'directClip(\1, ', source)
assert source.count('directClip(') == 4
suffix = ""
if "--control" in sys.argv:
    # Same traversal, scale cache and unrolled slabs, but store d and divide by it.
    suffix = "Control"
    source = Path("bvh/BVH.cpp").read_text(encoding="utf8").replace("BVH", "DirectBVH")
    source = source.replace("BoxRay::prepare(ray)", "prepareDirect(ray)")
    source = source.replace("box.clipPrepared(", "directClip(box, ")
    source = source.replace("namespace rt {", """namespace rt {
std::optional<BoxRay> prepareDirect(const Ray&);
std::optional<Interval> directClip(const AABB&, const BoxRay&, Interval, Statistics&);""")
    core = Path("core/Accelerator.cpp").read_text(encoding="utf8")
    prep = core[core.index("std::optional<BoxRay>"):core.index("std::optional<Interval> AABB::clip(")]
    prep = prep.replace("BoxRay::prepare", "prepareDirect").replace("{1.0 / d.x, 1.0 / d.y, 1.0 / d.z}", "d")
    clip = core[core.index("std::optional<Interval> AABB::clipPrepared"):core.index("void testObject")]
    clip = clip.replace("AABB::clipPrepared(", "directClip(const AABB& box, ").replace(") const {", ") {")
    clip = clip.replace("low.", "box.low.").replace("high.", "box.high.").replace("* inv;", "/ inv;")
    assert clip.count("/ inv;") == 2 and "1.0 / d.x" not in prep
    (out / "DirectClip.cpp").write_text('#include "core/Accelerator.h"\n#include <algorithm>\n#include <cmath>\nnamespace rt {\n' + prep + clip + '}\n', encoding="utf8")
(out / "DirectBVH.cpp").write_text(source, encoding="utf8")
sp.run(["cl", "/nologo", "/std:c++17", "/O2", "/EHsc", "/utf-8", "/W3", "/I.", "/I" + str(out),
        "/Fo:" + str(out) + "/", "/Fe:" + str(out / "bench.exe"), out / "DirectBVH.cpp",
        out / "DirectClip.cpp", "core/Accelerator.cpp", "bvh/BVH.cpp", "scene/SceneGenerator.cpp",
        "renderer/ShowcaseScene.cpp", "renderer/RayTracer.cpp", "benchmarks/ReciprocalBenchmark.cpp"], check=True)
with (out / "runs.csv").open("w") as f:
    sp.run([out / "bench.exe"], stdout=f, check=True)
Path(f"benchmarks/Reciprocal{suffix}Runs.csv").write_bytes((out / "runs.csv").read_bytes())
