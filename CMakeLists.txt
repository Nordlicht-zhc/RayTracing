cmake_minimum_required(VERSION 3.16)
project(RayTracing LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
    add_compile_options(/utf-8 /W3)
else()
    add_compile_options(-Wall -Wextra)
endif()

# 统一输出到 build/bin，兼容单配置（Makefile/Ninja）和多配置（Visual Studio）
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
foreach(OUTPUTCONFIG Release Debug RelWithDebInfo MinSizeRel)
    string(TOUPPER "${OUTPUTCONFIG}" OUTPUTCONFIG_UPPER)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_${OUTPUTCONFIG_UPPER} "${CMAKE_BINARY_DIR}/bin/${OUTPUTCONFIG}")
endforeach()

# 光追渲染引擎主程序（成员 A）
add_executable(raytracer
    core/Accelerator.cpp
    bvh/BVH.cpp
    kdtree/KDTree.cpp
    scene/SceneGenerator.cpp
    renderer/ShowcaseScene.cpp
    renderer/RayTracer.cpp
    renderer/main.cpp
)
target_include_directories(raytracer PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

# 线程支持（Linux/macOS 需要显式链接 pthread，Windows MSVC 自带）
find_package(Threads REQUIRED)
target_link_libraries(raytracer PRIVATE Threads::Threads)

# 成员 B 的已有单元测试
add_executable(bvh_test
    core/Accelerator.cpp
    bvh/BVH.cpp
    tests/BVHTest.cpp
)
target_include_directories(bvh_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

add_executable(scene_generator_test
    core/Accelerator.cpp
    bvh/BVH.cpp
    scene/SceneGenerator.cpp
    tests/SceneGeneratorTest.cpp
)
target_include_directories(scene_generator_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

add_executable(kdtree_test
    core/Accelerator.cpp
    bvh/BVH.cpp
    kdtree/KDTree.cpp
    scene/SceneGenerator.cpp
    tests/KDTreeTest.cpp
)
target_link_libraries(kdtree_test PRIVATE Threads::Threads)
