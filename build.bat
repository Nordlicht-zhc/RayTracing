@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"

set "VS_DIR="
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if exist "%VSWHERE%" (
    for /f "usebackq tokens=*" %%i in (`"%VSWHERE%" -utf8 -latest -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do (
        set "VS_DIR=%%i"
    )
)
if not defined VS_DIR if exist "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" set "VS_DIR=C:\Program Files\Microsoft Visual Studio\2022\Community"
if not defined VS_DIR if exist "C:\Program Files\Microsoft Visual Studio\2022\Professional\VC\Auxiliary\Build\vcvars64.bat" set "VS_DIR=C:\Program Files\Microsoft Visual Studio\2022\Professional"
if not defined VS_DIR if exist "C:\Program Files\Microsoft Visual Studio\2022\Enterprise\VC\Auxiliary\Build\vcvars64.bat" set "VS_DIR=C:\Program Files\Microsoft Visual Studio\2022\Enterprise"

if not defined VS_DIR (
    echo [ERROR] Visual Studio C++ toolchain not found.
    exit /b 1
)

call "%VS_DIR%\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 (
    echo [ERROR] Failed to initialize vcvars64.bat at "%VS_DIR%".
    exit /b 1
)

if not exist "build\bin\Release" mkdir "build\bin\Release"
if not exist "build\obj\raytracer" mkdir "build\obj\raytracer"
if not exist "build\obj\bvh_test" mkdir "build\obj\bvh_test"
if not exist "build\obj\scene_generator_test" mkdir "build\obj\scene_generator_test"
if not exist "build\obj\preview_export" mkdir "build\obj\preview_export"

set "CXXFLAGS=/nologo /std:c++17 /O2 /EHsc /utf-8 /W3 /I."

echo [1/4] Building raytracer.exe ...
cl %CXXFLAGS% /Fo:build\obj\raytracer\ /Fe:build\bin\Release\raytracer.exe ^
    core\Accelerator.cpp bvh\BVH.cpp scene\SceneGenerator.cpp ^
    renderer\ShowcaseScene.cpp renderer\RayTracer.cpp renderer\main.cpp
if errorlevel 1 exit /b 1

echo [2/4] Building bvh_test.exe ...
cl %CXXFLAGS% /Fo:build\obj\bvh_test\ /Fe:build\bin\Release\bvh_test.exe ^
    core\Accelerator.cpp bvh\BVH.cpp tests\BVHTest.cpp
if errorlevel 1 exit /b 1

echo [3/4] Building scene_generator_test.exe ...
cl %CXXFLAGS% /Fo:build\obj\scene_generator_test\ /Fe:build\bin\Release\scene_generator_test.exe ^
    core\Accelerator.cpp bvh\BVH.cpp scene\SceneGenerator.cpp tests\SceneGeneratorTest.cpp
if errorlevel 1 exit /b 1

echo [4/4] Building preview_export.exe ...
cl %CXXFLAGS% /Fo:build\obj\preview_export\ /Fe:build\bin\Release\preview_export.exe ^
    core\Accelerator.cpp bvh\BVH.cpp scene\SceneGenerator.cpp preview\Export.cpp
if errorlevel 1 exit /b 1

echo.
echo [OK] All 4 targets built in build\bin\Release\
exit /b 0
