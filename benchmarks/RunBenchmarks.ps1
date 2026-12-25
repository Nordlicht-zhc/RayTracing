param([string]$Compiler = "g++", [string]$Output = (Join-Path $PSScriptRoot "run"), [int]$Rays = 4096, [int]$Repeats = 5)
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
New-Item -ItemType Directory -Force $Output | Out-Null
$common = @("$root/core/Accelerator.cpp", "$root/bvh/BVH.cpp", "$root/scene/SceneGenerator.cpp", "$root/kdtree/KDTree.cpp")
$test = Join-Path $Output "KDTreeTest.exe"
$bench = Join-Path $Output "AccelerationBenchmark.exe"
& $Compiler -std=c++17 -O2 -Wall -Wextra -Wpedantic -pthread @common "$root/tests/KDTreeTest.cpp" -o $test
if ($LASTEXITCODE -ne 0) { throw "Test compilation failed" }
& $test | Tee-Object -FilePath (Join-Path $Output "test.txt")
if ($LASTEXITCODE -ne 0) { throw "Correctness test failed" }
& $Compiler -std=c++17 -O3 -DNDEBUG -Wall -Wextra -Wpedantic -pthread @common "$root/benchmarks/AccelerationBenchmark.cpp" -o $bench
if ($LASTEXITCODE -ne 0) { throw "Benchmark compilation failed" }
& $bench $Rays $Repeats camera | Set-Content (Join-Path $Output "results.csv") -Encoding utf8
if ($LASTEXITCODE -ne 0) { throw "Camera benchmark failed" }
& $bench $Rays $Repeats focused | Set-Content (Join-Path $Output "results_focused.csv") -Encoding utf8
if ($LASTEXITCODE -ne 0) { throw "Focused benchmark failed" }
& (Join-Path $PSScriptRoot "GenerateChart.ps1") -Directory $Output
