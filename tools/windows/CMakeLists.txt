# GLFW and GoogleTest for the Windows build, built with the same compiler (tools/zig.py).
cmake_minimum_required(VERSION 3.24)
project(hakoniwa_sensor_pro_windows_dependencies LANGUAGES C CXX)

include(FetchContent)
set(BUILD_SHARED_LIBS OFF)
set(GLFW_LIBRARY_TYPE SHARED)
set(GLFW_BUILD_EXAMPLES OFF)
set(GLFW_BUILD_TESTS OFF)
set(GLFW_BUILD_DOCS OFF)
FetchContent_Declare(glfw
    URL https://github.com/glfw/glfw/archive/refs/tags/3.4.tar.gz
    URL_HASH SHA256=c038d34200234d071fae9345bc455e4a8f2f544ab60150765d7704e08f3dac01)
set(BUILD_GMOCK OFF)
FetchContent_Declare(googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.18.0.tar.gz
    URL_HASH SHA256=6e3191c1455468b3fc35a417fb565c1c5071aee1b7e7f85e30cf48a98d37d8b5)
FetchContent_MakeAvailable(glfw googletest)
