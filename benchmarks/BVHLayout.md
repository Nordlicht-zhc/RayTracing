# BVH 存储方式对比

当前版本的 Median、SAH 和 Hybrid 均采用线性存储。以下实验来自 [双版本提交 961693b](https://github.com/Nordlicht-zhc/RayTracing/commit/961693b)。

实验中两版共享 Hybrid SAH、递归近优先遍历、距离剪枝和物体索引数组。实验版本的构造函数默认使用指针节点，传入 `BVH(SplitMethod::Hybrid, BVHLayout::Linear)` 可直接按先序构建连续数组。线性内部节点的左孩子在下一项，右孩子下标保存在 offset。叶节点复用 offset 表示物体起点，count 为物体数量。线性版采用 32 位下标，按二叉树最多 2N−1 个节点限制场景为至多 2³¹ 个物体。

## 复现

在仓库根目录用 PowerShell 执行以下命令，在独立工作树中复现实验。当前分支保留原始数据和汇总脚本。

```powershell
git worktree add --detach ../RayTracing-layout 961693b
Set-Location ../RayTracing-layout
.\build.bat
.\build\bin\Release\bvh_test.exe
.\build\bin\Release\scene_generator_test.exe
.\build\bin\Release\bvh_layout_benchmark.exe | Set-Content benchmarks/BVHLayoutRuns.csv -Encoding ascii
python benchmarks/BVHLayoutRender.py
python benchmarks/BVHLayoutSummary.py
```

在该实验工作树中，单次渲染对比可运行以下命令，输出 JSON 中 maxChannelDiff 为最大通道差。

```powershell
.\build\bin\Release\raytracer.exe --accel linear --compare --scene uniform --count 10000 --threads 4 --out build/pointer.bmp --out-bvh build/linear.bmp
```

## 实验方法

本次机器为 Intel Core Ultra 9 275HX，使用 MSVC x64、C++17、/O2。每组每种布局先预热一次，再交替顺序测量 8 轮，均从空树开始。建树包含线性数组收紧容量的时间，计时不含树销毁。节点存储按指针节点数乘 sizeof 或线性数组 capacity 乘 sizeof 计算，不含分配器开销、共享场景、物体编号数组及建树临时空间。

BVHLayoutRuns.csv 记录单线程查询。3 档规模、3 个种子和 5 种射线负载共 45 组。普通射线每组 16384 条，focused 向高重叠场景中心发射 2048 条射线，10 万物体时改用 256 条。逐射线比较命中状态、物体编号、距离和法向量，每轮核对节点数及遍历计数。不同射线数的耗时只在组内比较。

BVHLayoutRender.csv 记录 640×480、4 线程、每像素 1 次采样、深度 3 的着色渲染。每次渲染独立启动进程，使用渲染器内部计时，逐字节比对 BMP。场景种子固定为 42。

BVHLayoutSummary.csv 中 saved_pct 为 100 × (1 − 线性版耗时 / 指针版耗时)，正数表示节省时间。每组分别取建树、查询或渲染、两项之和的中位数，再对各组耗时比取等权几何平均。总时间按每轮先相加再取中位数计算。
