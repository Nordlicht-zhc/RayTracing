"""光追渲染引擎本地交互服务（仅使用 Python 3 标准库，零第三方依赖）。"""

from __future__ import annotations

import json
import mimetypes
import os
import subprocess
import sys
import threading
import time
import urllib.parse
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
UI_DIR = ROOT_DIR / "ui"
CACHE_DIR = UI_DIR / ".cache"
CACHE_DIR.mkdir(parents=True, exist_ok=True)
_render_lock = threading.Lock()
ALGORITHMS = ("brute", "bvh", "sah", "hybrid", "kdtree")
COMPARISONS = {
    "all": ALGORITHMS,
    "bvh": ("brute", "bvh"),
    "sah": ("bvh", "sah"),
    "hybrid": ("sah", "hybrid"),
    "kdtree": ("brute", "kdtree"),
    "median-kd": ("bvh", "kdtree"),
    "sah-kd": ("sah", "kdtree"),
    "hybrid-kd": ("hybrid", "kdtree"),
}


def find_raytracer_exe() -> Path | None:
    """自动查找编译好的 raytracer 可执行文件。"""
    exe_name = "raytracer.exe" if os.name == "nt" else "raytracer"
    candidates = [
        ROOT_DIR / "build" / "bin" / "Release" / exe_name,
        ROOT_DIR / "build" / "bin" / exe_name,
        ROOT_DIR / "build" / "bin" / "Debug" / exe_name,
        ROOT_DIR / "build" / "Release" / exe_name,
        ROOT_DIR / "build" / exe_name,
    ]
    for path in candidates:
        if path.is_file():
            return path
    return None


def safe_int(val, default: int, lo: int, hi: int) -> int:
    try:
        num = int(val)
    except (TypeError, ValueError):
        return default
    return max(lo, min(hi, num))


def safe_float(val, default: float, lo: float, hi: float) -> float:
    try:
        num = float(val)
    except (TypeError, ValueError):
        return default
    return max(lo, min(hi, num))


def safe_choice(val, allowed: set[str] | tuple[str, ...], default: str) -> str:
    return val if isinstance(val, str) and val in allowed else default


def run_raytracer(args: list[str], timeout_sec: int = 120) -> tuple[bool, dict | str]:
    exe = find_raytracer_exe()
    if exe is None:
        return False, "未找到 raytracer.exe，请先使用 CMake 编译 Release 版本。"
    try:
        proc = subprocess.run(
            [str(exe), *args],
            cwd=str(ROOT_DIR),
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=timeout_sec,
        )
    except subprocess.TimeoutExpired:
        return False, "渲染超时（暴力遍历在高物体数/高分辨率下耗时很长，请调小物体数量或分辨率）。"
    except OSError as exc:
        return False, f"无法启动渲染程序: {exc}"

    if proc.returncode != 0:
        msg = (proc.stderr or proc.stdout or f"退出码 {proc.returncode}").strip()
        return False, msg

    raw = proc.stdout.strip()
    try:
        return True, json.loads(raw)
    except json.JSONDecodeError:
        return False, f"解析渲染输出失败: {raw[:200]}"


class RayTracerHandler(BaseHTTPRequestHandler):
    def log_message(self, format: str, *args) -> None:  # noqa: A002
        # 简洁日志，避免浏览器拉取图片时刷屏
        if "/cache/" not in (args[0] if args else ""):
            sys.stdout.write(f"[HTTP] {format % args}\n")

    def send_json(self, code: int, payload: dict) -> None:
        data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def send_file(self, path: Path, cache_control: str = "no-store") -> None:
        if not path.is_file():
            self.send_json(404, {"error": f"文件不存在: {path.name}"})
            return
        mime, _ = mimetypes.guess_type(str(path))
        if path.suffix.lower() == ".bmp":
            mime = "image/bmp"
        elif path.suffix.lower() == ".js":
            mime = "application/javascript; charset=utf-8"
        elif path.suffix.lower() == ".html":
            mime = "text/html; charset=utf-8"
        data = path.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", mime or "application/octet-stream")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", cache_control)
        self.end_headers()
        self.wfile.write(data)

    def read_json_body(self) -> dict:
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0 or length > 1024 * 1024:
            return {}
        raw = self.rfile.read(length)
        try:
            obj = json.loads(raw.decode("utf-8"))
            return obj if isinstance(obj, dict) else {}
        except json.JSONDecodeError:
            return {}

    def serve_from_dir(self, base: Path, rel: str) -> None:
        target = (base / rel).resolve()
        base_resolved = base.resolve()
        if base_resolved != target and base_resolved not in target.parents:
            self.send_json(403, {"error": "禁止访问"})
            return
        self.send_file(target)

    def do_GET(self) -> None:  # noqa: N802
        parsed = urllib.parse.urlparse(self.path)
        path = urllib.parse.unquote(parsed.path)

        if path in ("/", "/index.html"):
            self.send_file(UI_DIR / "index.html")
            return
        if path == "/api/status":
            exe = find_raytracer_exe()
            self.send_json(200, {
                "exeFound": exe is not None,
                "exePath": str(exe) if exe else "",
            })
            return
        if path.startswith("/cache/"):
            rel = path[len("/cache/"):]
            self.serve_from_dir(CACHE_DIR, rel)
            return

        self.send_json(404, {"error": "未知接口"})

    def do_POST(self) -> None:  # noqa: N802
        parsed = urllib.parse.urlparse(self.path)
        body = self.read_json_body()

        if parsed.path == "/api/render":
            self.handle_render(body)
        elif parsed.path == "/api/compare":
            self.handle_compare(body)
        elif parsed.path == "/api/probe":
            self.handle_probe(body)
        else:
            self.send_json(404, {"error": "未知接口"})

    def common_args(self, body: dict) -> list[str]:
        scene = safe_choice(
            body.get("scene"),
            {"showcase", "uniform", "clustered", "grid", "overlapping"},
            "showcase",
        )
        count = safe_int(body.get("count"), 512, 1, 20000)
        seed = safe_int(body.get("seed"), 42, 0, 999999)
        width = safe_int(body.get("width"), 640, 128, 1600)
        height = safe_int(body.get("height"), 480, 96, 1080)
        spp = 4 if safe_int(body.get("spp"), 1, 1, 4) >= 4 else 1
        depth = safe_int(body.get("depth"), 4, 1, 6)
        threads = safe_int(body.get("threads"), 0, 0, 64)
        mode = safe_choice(
            body.get("mode"),
            {"shaded", "heatmap_nodes", "heatmap_tests", "normal"},
            "shaded",
        )
        args = [
            "--scene", scene,
            "--count", str(count),
            "--seed", str(seed),
            "--width", str(width),
            "--height", str(height),
            "--spp", str(spp),
            "--depth", str(depth),
            "--threads", str(threads),
            "--mode", mode,
        ]
        if "yaw" in body and body["yaw"] is not None:
            args += ["--yaw", str(safe_float(body.get("yaw"), 20.0, -180.0, 180.0))]
        if "pitch" in body and body["pitch"] is not None:
            args += ["--pitch", str(safe_float(body.get("pitch"), 18.0, -85.0, 85.0))]
        if "zoom" in body and body["zoom"] is not None:
            args += ["--zoom", str(safe_float(body.get("zoom"), 1.0, 0.3, 6.0))]
        return args

    def handle_render(self, body: dict) -> None:
        accel = safe_choice(body.get("accel"), ALGORITHMS, "bvh")
        out_name = "latest_render.bmp"
        out_path = CACHE_DIR / out_name
        args = ["--accel", accel, *self.common_args(body), "--out", str(out_path)]
        with _render_lock:
            ok, data = run_raytracer(args)
        if not ok:
            self.send_json(500, {"error": data})
            return
        data["imageUrl"] = f"/cache/{out_name}?t={int(time.time() * 1000)}"
        self.send_json(200, data)

    def handle_compare(self, body: dict) -> None:
        pair = safe_choice(body.get("pair"), tuple(COMPARISONS), "bvh")
        names = COMPARISONS[pair]
        args = self.common_args(body)
        if pair == "all":
            args += ["--compare-all", "--out", str(CACHE_DIR / "compare_")]
        else:
            first, second = names
            args += [
                "--compare", "--baseline", first, "--accel", second,
                "--out", str(CACHE_DIR / f"compare_{first}.bmp"),
                "--out-bvh", str(CACHE_DIR / f"compare_{second}.bmp"),
            ]
        with _render_lock:
            ok, data = run_raytracer(args, timeout_sec=300 if "brute" in names else 180)
        if not ok:
            self.send_json(500, {"error": data})
            return
        if any(name not in data for name in names):
            self.send_json(500, {"error": "当前渲染器版本过旧，请运行 build.bat 重新编译。"})
            return
        stamp = int(time.time() * 1000)
        data["algorithms"] = names
        for name in names:
            data[name + "ImageUrl"] = f"/cache/compare_{name}.bmp?t={stamp}"
        self.send_json(200, data)

    def handle_probe(self, body: dict) -> None:
        accel = safe_choice(body.get("accel"), ALGORITHMS, "bvh")
        width = safe_int(body.get("width"), 640, 128, 1600)
        height = safe_int(body.get("height"), 480, 96, 1080)
        x = safe_int(body.get("x"), width // 2, 0, width - 1)
        y = safe_int(body.get("y"), height // 2, 0, height - 1)
        args = [
            "--accel", accel,
            *self.common_args(body),
            "--probe", str(x), str(y),
        ]
        with _render_lock:
            ok, data = run_raytracer(args, timeout_sec=30)
        if not ok:
            self.send_json(500, {"error": data})
            return
        data["pixel"] = [x, y]
        self.send_json(200, data)


def main() -> None:
    port = int(os.environ.get("RT_PORT", "8080"))
    open_browser = "--no-browser" not in sys.argv
    exe = find_raytracer_exe()

    server = ThreadingHTTPServer(("127.0.0.1", port), RayTracerHandler)
    url = f"http://127.0.0.1:{port}/"
    print("=" * 56)
    print("  实时光线追踪与空间加速结构 — 交互工作台")
    print(f"  访问地址: {url}")
    print(f"  渲染引擎: {exe if exe else '未找到（请先编译）'}")
    print("  按 Ctrl+C 可退出服务")
    print("=" * 56)

    if open_browser:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n服务已关闭。")
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
