"""Run from the repository root after build.bat."""
import csv
import json
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

exe = Path("build/bin/Release/raytracer.exe")
with TemporaryDirectory(dir="build") as temp, open("benchmarks/BVHLayoutRender.csv", "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["scene", "objects", "seed", "round", "layout", "build_ms", "render_ms"])
    image = Path(temp) / "out.bmp"
    for n in (10000, 100000):
        for scene in ("uniform", "clustered", "grid", "overlapping"):
            for i in range(9):
                order = ["hybrid", "linear"]
                if i % 2:
                    order.reverse()
                for layout in order:
                    args = [exe, "--scene", scene, "--count", str(n), "--seed", "42",
                            "--width", "640", "--height", "480", "--threads", "4",
                            "--spp", "1", "--depth", "3", "--mode", "shaded",
                            "--accel", layout, "--out", image.relative_to(Path.cwd()).as_posix()]
                    result = json.loads(subprocess.check_output(args))["result"]
                    if i == 0 and layout == "hybrid":
                        reference = image.read_bytes()
                    elif image.read_bytes() != reference:
                        raise RuntimeError(f"Image mismatch: {scene} {n} {layout}")
                    if i:
                        writer.writerow([scene, n, 42, i, "pointer" if layout == "hybrid" else layout,
                                         result["buildMs"], result["renderMs"]])
            f.flush()
