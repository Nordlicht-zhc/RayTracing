# BVH 射线方向倒数实验

以 94f35e8 的线性 BVH 为基准，MSVC x64 /O2 同一进程中依次运行两棵树。光线、几何、材质与相机保持一致，按场景和种子预热一轮，再交替顺序测六轮。计时外检查每条查询射线的命中状态、物体 ID、距离和法向量，逐字节检查渲染 RGB，并记录节点、包围盒及图元计数是否变化。每轮重新建树，task_ms 不含建树时间。

## 三轮对照

| 文件前缀 | direct | inverse |
|---|---|---|
| ReciprocalOnly | 原版 | 初版。在根节点前预计算倒数，保留按轴循环及每盒的尺度计算 |
| Reciprocal | 原版 | 最终版。根盒命中后预计算倒数与容差尺度，显式处理三个轴，使用 min/max 选取进出距离 |
| ReciprocalControl | 最终版的直接除法对照，缓存方向本身 | 最终版 |

第一轮为探索性记录，保留数据，项目源码采用第二轮的实现。第三轮用相同的遍历逻辑和尺度缓存，测量以倒数乘法替换除法的净效果。三轮独立计时，按轮内成对数据比较，不能把各轮的百分比相加。方向存在零分量、非正规数或倒数可能为非正规数时，仍使用原版包围盒求交。物体求交始终使用原始射线。

## 负载和统计

Hybrid 覆盖均匀、聚簇、网格和高重叠四种分布，Median 和分桶 SAH 补测一万物体均匀分布。种子 42、137、2026。单线程查询测试 1 万和 10 万物体，通常每组 16384 条射线，高重叠场景集中射向中心，分别使用 2048 和 256 条。四线程渲染仅测试 1 万物体，480×360，每像素一次采样，递归深度 3。

每轮 48 组，每组两版各 6 次，合计每轮 576 条正式记录。每组分别取 6 次任务耗时和 6 次总耗时的中位数，再按组等权计算几何平均。saved_pct 表示 100 × (1 − inverse / direct)，正值为耗时降低。all 包含该规模下 Hybrid 的四个场景。各组的射线数可能不同，汇总时间用于同组版本对照。

## 复测

在仓库根目录的 MSVC x64 开发者终端执行。脚本从本地 Git 读取基准版本，在 build/reciprocal 中生成独立的对照代码。复测会更新正式版与控制组 CSV。

~~~powershell
python benchmarks/RunReciprocal.py
python benchmarks/ReciprocalSummary.py
python benchmarks/RunReciprocal.py --control
python benchmarks/ReciprocalSummary.py Control
python benchmarks/ReciprocalSummary.py Only
~~~
