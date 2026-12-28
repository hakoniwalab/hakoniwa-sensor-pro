cmake_minimum_required(VERSION 3.16)

# Tests of the Hakoniwa sensor implementation, built against a binary set
# (dist/<platform>/, see tools/build-binaries.py or the release assets), its public
# headers and the public interface hakoniwa-sensor-adapter (MIT) only. The test
# sources are synchronised from the implementation's own repository by tools/sync.py.
project(hakoniwa_sensor_pro_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
set(HAKO_SENSOR_PRO_DIST "" CACHE PATH "Binary set directory (contains lib/ and include/)")
if(NOT EXISTS "${HAKO_SENSOR_PRO_DIST}/MANIFEST.json")
    message(FATAL_ERROR "Set HAKO_SENSOR_PRO_DIST to a binary set (dist/<platform>): ${HAKO_SENSOR_PRO_DIST}")
endif()

# The public interface, at the revision the binaries were built with (config/sources.json).
set(HAKONIWA_SENSOR_ADAPTER_ROOT "${REPO_ROOT}/../hakoniwa-sensor-adapter" CACHE PATH "hakoniwa-sensor-adapter checkout")
file(READ "${REPO_ROOT}/config/sources.json" _sources)
string(JSON _adapter_revision GET "${_sources}" sources sensor-adapter revision)
execute_process(COMMAND git -C "${HAKONIWA_SENSOR_ADAPTER_ROOT}" rev-parse HEAD
    OUTPUT_VARIABLE _adapter_head OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(NOT _adapter_head STREQUAL _adapter_revision)
    message(FATAL_ERROR "hakoniwa-sensor-adapter at ${HAKONIWA_SENSOR_ADAPTER_ROOT} is ${_adapter_head}; "
                        "the binaries were built with ${_adapter_revision}")
endif()

include(FetchContent)
find_package(nlohmann_json 3.11 QUIET)
if(NOT nlohmann_json_FOUND)
    FetchContent_Declare(json
        URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
    FetchContent_MakeAvailable(json)
    # The interface looks for an installed nlohmann/json; without one it leaves out its loader, which the
    # implementation_library test needs.
    set(HAKONIWA_SENSOR_ADAPTER_NLOHMANN_JSON_INCLUDE_DIR "${json_SOURCE_DIR}/include" CACHE PATH "" FORCE)
endif()
add_subdirectory("${HAKONIWA_SENSOR_ADAPTER_ROOT}" sensor-adapter)
find_package(GTest REQUIRED)
include(GoogleTest)
enable_testing()
if(WIN32)
    # Windows finds a program's DLLs beside it (no rpath): they are copied there after each link (end of this
    # file), so the gtest cases are listed when ctest runs.
    set(CMAKE_GTEST_DISCOVER_TESTS_DISCOVERY_MODE PRE_TEST)
endif()

# Seconds a test program may take to list its tests. CMake's default of 5 is too short where programs start
# slowly: on a Windows PC, test_mujoco_mount took 6.35 s and ctest stopped before running any test.
set(HAKO_TEST_DISCOVERY_TIMEOUT 60)

# The binaries. The IMU, magnetometer, barometer and GPS models are in their own two
# libraries, which the adapters library needs.
set(_lib "${HAKO_SENSOR_PRO_DIST}/lib")
set(_shared ".so")
if(WIN32)
    set(_shared ".dll")
endif()
set(_plugin "${_lib}/hakoniwa_mujoco_sensors_plugin${_shared}")
add_library(hakoniwa_imu_gnss_sensor_models STATIC IMPORTED)
set_target_properties(hakoniwa_imu_gnss_sensor_models PROPERTIES
    IMPORTED_LOCATION "${_lib}/libhakoniwa_imu_gnss_sensor_models.a"
    INTERFACE_LINK_LIBRARIES nlohmann_json::nlohmann_json)
add_library(hakoniwa_imu_gnss_sensor_adapters STATIC IMPORTED)
set_target_properties(hakoniwa_imu_gnss_sensor_adapters PROPERTIES
    IMPORTED_LOCATION "${_lib}/libhakoniwa_imu_gnss_sensor_adapters.a"
    INTERFACE_LINK_LIBRARIES "hakoniwa_sensor_adapter;hakoniwa_imu_gnss_sensor_models")
add_library(hakoniwa_mujoco_sensors_adapters STATIC IMPORTED)
set_target_properties(hakoniwa_mujoco_sensors_adapters PROPERTIES
    IMPORTED_LOCATION "${_lib}/libhakoniwa_mujoco_sensors_adapters.a"
    INTERFACE_INCLUDE_DIRECTORIES "${HAKO_SENSOR_PRO_DIST}/include"
    INTERFACE_LINK_LIBRARIES "hakoniwa_imu_gnss_sensor_adapters;hakoniwa_sensor_adapter;nlohmann_json::nlohmann_json")

set(_s "${CMAKE_CURRENT_SOURCE_DIR}/sensors")
set(_config "HAKO_SENSORS_CONFIG_DIR=\"${_s}/config\"")
function(sensor_gtest name)
    add_executable(${name} ${_s}/test/${name}.cpp)
    target_link_libraries(${name} PRIVATE ${ARGN} GTest::gtest_main)
    target_compile_definitions(${name} PRIVATE ${_config})
    gtest_discover_tests(${name} DISCOVERY_TIMEOUT ${HAKO_TEST_DISCOVERY_TIMEOUT})
endfunction()
function(sensor_test name test)
    add_executable(${name} ${_s}/test/${name}.cpp)
    target_link_libraries(${name} PRIVATE ${ARGN})
    target_compile_definitions(${name} PRIVATE ${_config})
    add_test(NAME ${test} COMMAND ${name})
endfunction()

# --- The binary set itself ---
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME no_physics_engine
         COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/binary/no_physics_engine.py ${HAKO_SENSOR_PRO_DIST})
add_test(NAME no_build_paths
         COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/binary/no_build_paths.py ${HAKO_SENSOR_PRO_DIST})
add_test(NAME exports
         COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/binary/exports.py ${HAKO_SENSOR_PRO_DIST})

# --- The sensor models behind the public interface ---
foreach(name test_rangefinder test_lidar test_depth_camera test_rgb_camera
             test_force_torque test_force_torque_vibration test_force_torque_vibration_run
             test_force_torque_vibration_load test_force_torque_vibration_motion test_force_torque_vibration_world
             test_joint_sensor test_touch_sensor test_implementation_descriptor)
    sensor_gtest(${name} hakoniwa_mujoco_sensors_adapters)
endforeach()
foreach(name test_force_torque_spec test_joint_spec)
    add_executable(${name} public/${name}.cpp)
    target_link_libraries(${name} PRIVATE hakoniwa_mujoco_sensors_adapters GTest::gtest_main)
    target_compile_definitions(${name} PRIVATE ${_config})
    gtest_discover_tests(${name} DISCOVERY_TIMEOUT ${HAKO_TEST_DISCOVERY_TIMEOUT})
endforeach()
target_compile_definitions(test_implementation_descriptor PRIVATE HAKO_SENSORS_WITH_IMU_GNSS=1)
foreach(sensor rangefinder lidar depth_camera rgb_camera)
    sensor_test(${sensor}_adapter_test ${sensor}_adapter hakoniwa_mujoco_sensors_adapters)
endforeach()

# --- IMU, magnetometer, barometer and GNSS ---
# These tests use the model classes directly, through the public headers in include/hakoniwa/imu_gnss_sensors.
set(_d "${CMAKE_CURRENT_SOURCE_DIR}/imu-gnss")
set_property(TARGET hakoniwa_imu_gnss_sensor_models APPEND PROPERTY
    INTERFACE_INCLUDE_DIRECTORIES "${HAKO_SENSOR_PRO_DIST}/include")
set_property(TARGET hakoniwa_imu_gnss_sensor_models APPEND PROPERTY
    INTERFACE_COMPILE_DEFINITIONS HAKO_ENABLE_SENSOR_MODEL_V2)
add_executable(test_sensor_models ${_d}/src/test/test_sensor_models.cpp)
target_link_libraries(test_sensor_models PRIVATE hakoniwa_imu_gnss_sensor_models GTest::gtest_main)
target_compile_definitions(test_sensor_models PRIVATE HAKO_TEST_PROJECT_ROOT="${_d}")
gtest_discover_tests(test_sensor_models DISCOVERY_TIMEOUT ${HAKO_TEST_DISCOVERY_TIMEOUT})
foreach(name test_hakoniwa_imu_sensor_adapter test_hakoniwa_mag_baro_gps_sensor_adapters)
    add_executable(${name} ${_d}/sensors/test/${name}.cpp)
    target_link_libraries(${name} PRIVATE hakoniwa_imu_gnss_sensor_adapters hakoniwa_imu_gnss_sensor_models)
    target_compile_definitions(${name} PRIVATE HAKO_SENSORS_CONFIG_DIR="${_d}/sensors/config")
    string(REPLACE "test_" "" _test ${name})
    add_test(NAME ${_test} COMMAND ${name})
endforeach()
# The IMU/GNSS outputs against the baseline recorded before the models were taken into Sensor PRO.
add_executable(test_imu_gnss_baseline ${_s}/test/test_imu_gnss_baseline.cpp)
target_include_directories(test_imu_gnss_baseline PRIVATE ${_s}/test)
target_link_libraries(test_imu_gnss_baseline PRIVATE hakoniwa_mujoco_sensors_adapters GTest::gtest_main)
target_compile_definitions(test_imu_gnss_baseline
    PRIVATE HAKO_IMU_GNSS_BASELINE_DIR="${_s}/test/data/imu-gnss-baseline")
gtest_discover_tests(test_imu_gnss_baseline DISCOVERY_TIMEOUT ${HAKO_TEST_DISCOVERY_TIMEOUT})
add_executable(test_imu_gnss_spec public/test_imu_gnss_spec.cpp)
target_link_libraries(test_imu_gnss_spec PRIVATE
    hakoniwa_imu_gnss_sensor_adapters hakoniwa_imu_gnss_sensor_models GTest::gtest_main)
target_compile_definitions(test_imu_gnss_spec PRIVATE HAKO_SENSORS_CONFIG_DIR="${_d}/sensors/config")
gtest_discover_tests(test_imu_gnss_spec DISCOVERY_TIMEOUT ${HAKO_TEST_DISCOVERY_TIMEOUT})

# --- The sensors on a MuJoCo model (rays, forces, joints, rendering) ---
set(HAKO_MUJOCO_ROOT "" CACHE PATH "MuJoCo release directory (include/, lib/) the binaries were built with")
set(HAKO_MUJOCO_LIBRARY "" CACHE FILEPATH "MuJoCo library")
if(HAKO_MUJOCO_ROOT AND HAKO_MUJOCO_LIBRARY)
    add_library(hakoniwa_mujoco_sensors_mujoco STATIC IMPORTED)
    set_target_properties(hakoniwa_mujoco_sensors_mujoco PROPERTIES
        IMPORTED_LOCATION "${_lib}/libhakoniwa_mujoco_sensors_mujoco.a"
        INTERFACE_INCLUDE_DIRECTORIES "${HAKO_SENSOR_PRO_DIST}/include;${HAKO_MUJOCO_ROOT}/include"
        INTERFACE_LINK_LIBRARIES "hakoniwa_sensor_adapter;${HAKO_MUJOCO_LIBRARY}")
    if(APPLE)
        set_property(TARGET hakoniwa_mujoco_sensors_mujoco APPEND PROPERTY
            INTERFACE_LINK_OPTIONS "-Wl,-rpath,${HAKO_MUJOCO_ROOT}")
    endif()
    # The shared library, opened by its name as a host does, against the static libraries linked in.
    get_filename_component(_mujoco_lib_dir "${HAKO_MUJOCO_LIBRARY}" DIRECTORY)
    set(_implementation "${_lib}/hakoniwa_sensor_pro${_shared}")
    add_executable(implementation_library_test ${_s}/test/implementation_library_test.cpp)
    target_link_libraries(implementation_library_test PRIVATE
        hakoniwa_mujoco_sensors_adapters hakoniwa_mujoco_sensors_mujoco hakoniwa_sensor_adapter_loader)
    target_compile_definitions(implementation_library_test PRIVATE HAS_HOST_MODEL HAS_RAY_CASTER)
    # The library carries no search path: the program supplies MuJoCo.
    set_target_properties(implementation_library_test PROPERTIES BUILD_RPATH "${_mujoco_lib_dir}")
    add_test(NAME implementation_library COMMAND implementation_library_test
        "${_implementation}" "${CMAKE_CURRENT_SOURCE_DIR}/imu-gnss/sensors/config/imu-full.json")
    set_tests_properties(implementation_library PROPERTIES ENVIRONMENT "LD_LIBRARY_PATH=${_mujoco_lib_dir}")
    find_package(OpenGL REQUIRED)
    find_package(glfw3 3.3 REQUIRED)
    add_library(hakoniwa_mujoco_sensors_renderer STATIC IMPORTED)
    set_target_properties(hakoniwa_mujoco_sensors_renderer PROPERTIES
        IMPORTED_LOCATION "${_lib}/libhakoniwa_mujoco_sensors_renderer.a"
        INTERFACE_LINK_LIBRARIES "hakoniwa_mujoco_sensors_mujoco;OpenGL::GL;glfw")

    sensor_gtest(test_mujoco_ray_caster hakoniwa_mujoco_sensors_mujoco)
    sensor_gtest(test_mujoco_bvh_ray_caster hakoniwa_mujoco_sensors_mujoco)
    # The ray caster provider through its public entry point (written from the specification).
    add_executable(test_ray_caster_provider_spec public/test_ray_caster_provider_spec.cpp)
    target_link_libraries(test_ray_caster_provider_spec PRIVATE hakoniwa_mujoco_sensors_mujoco GTest::gtest_main)
    gtest_discover_tests(test_ray_caster_provider_spec DISCOVERY_TIMEOUT ${HAKO_TEST_DISCOVERY_TIMEOUT})
    sensor_gtest(test_mujoco_mount hakoniwa_mujoco_sensors_renderer)
    target_compile_definitions(test_mujoco_mount PRIVATE HAKO_TEST_WITH_RENDERER)
    foreach(name test_mujoco_rangefinder test_mujoco_lidar test_mujoco_depth_camera
                 test_mujoco_force_torque test_mujoco_joint_sensor)
        sensor_gtest(${name} hakoniwa_mujoco_sensors_adapters hakoniwa_mujoco_sensors_mujoco)
    endforeach()
    sensor_test(mujoco_rangefinder_test mujoco_rangefinder hakoniwa_mujoco_sensors_adapters hakoniwa_mujoco_sensors_mujoco)
    sensor_test(mujoco_lidar_test mujoco_lidar hakoniwa_mujoco_sensors_adapters hakoniwa_mujoco_sensors_mujoco)
    sensor_test(mujoco_depth_camera_test mujoco_depth_camera hakoniwa_mujoco_sensors_adapters hakoniwa_mujoco_sensors_mujoco)
    sensor_gtest(test_mujoco_image_renderer hakoniwa_mujoco_sensors_renderer)
    sensor_gtest(test_mujoco_depth_render hakoniwa_mujoco_sensors_adapters hakoniwa_mujoco_sensors_renderer)
    sensor_test(mujoco_rgb_camera_test mujoco_rgb_camera hakoniwa_mujoco_sensors_adapters hakoniwa_mujoco_sensors_renderer)

    # Public C ABI test of the shipped external sensor plugin. It deliberately does not link
    # any plugin implementation library: the binary is reached only through dlopen/dlsym.
    # The plugin carries no library search path; like a host, the test supplies the Hakoniwa core
    # libraries (HAKONIWA_INSTALL_PREFIX), MuJoCo and GLFW.
    set(HAKONIWA_INSTALL_PREFIX "" CACHE PATH "Hakoniwa core install prefix, for the plugin tests")
    if(HAKONIWA_INSTALL_PREFIX)
        file(READ "${REPO_ROOT}/MUJOCO_VERSION.txt" _mujoco_version)
        string(STRIP "${_mujoco_version}" _mujoco_version)
        get_target_property(_glfw_location glfw LOCATION)
        get_filename_component(_glfw_dir "${_glfw_location}" DIRECTORY)
        get_filename_component(_mujoco_lib_dir "${HAKO_MUJOCO_LIBRARY}" DIRECTORY)
        set(_plugin_lib_dirs "${HAKONIWA_INSTALL_PREFIX}/lib;${_mujoco_lib_dir};${HAKO_MUJOCO_ROOT};${_glfw_dir}")
        add_executable(test_plugin_spec public/test_plugin_spec.cpp)
        target_include_directories(test_plugin_spec PRIVATE
            "${HAKONIWA_SENSOR_ADAPTER_ROOT}/include" "${HAKO_MUJOCO_ROOT}/include")
        target_link_libraries(test_plugin_spec PRIVATE
            "${HAKO_MUJOCO_LIBRARY}" GTest::gtest_main ${CMAKE_DL_LIBS})
        # macOS: the plugin's @rpath references resolve through the loading executable's run paths.
        set_target_properties(test_plugin_spec PROPERTIES BUILD_RPATH "${_plugin_lib_dirs}")
        target_compile_definitions(test_plugin_spec PRIVATE
            HAKO_EXTERNAL_SENSOR_PLUGIN_PATH="${_plugin}"
            HAKO_SENSORS_CONFIG_DIR="${_s}/config"
            HAKO_EXPECTED_MUJOCO_VERSION="${_mujoco_version}")
        # Linux: a dlopen'ed library's dependencies are found through LD_LIBRARY_PATH.
        string(REPLACE ";" ":" _plugin_lib_path "${_plugin_lib_dirs}")
        gtest_discover_tests(test_plugin_spec DISCOVERY_TIMEOUT ${HAKO_TEST_DISCOVERY_TIMEOUT} PROPERTIES ENVIRONMENT "LD_LIBRARY_PATH=${_plugin_lib_path}")
    endif()
endif()

if(WIN32 AND HAKO_MUJOCO_ROOT AND HAKO_MUJOCO_LIBRARY)
    # Copy MuJoCo's DLL and the DLLs of the imported targets (GoogleTest, GLFW) beside every test program,
    # one program at a time (programs link in parallel into one directory).
    get_property(_targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
    foreach(_target IN LISTS _targets)
        get_target_property(_type ${_target} TYPE)
        if(_type STREQUAL "EXECUTABLE")
            set(_dlls "${HAKO_MUJOCO_ROOT}/bin/mujoco.dll")
            if(HAKONIWA_INSTALL_PREFIX)
                # For the external sensor plugin.
                list(APPEND _dlls "${HAKONIWA_INSTALL_PREFIX}/bin/assets.dll" "${HAKONIWA_INSTALL_PREFIX}/bin/hako.dll")
            endif()
            if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.21)
                list(APPEND _dlls "$<TARGET_RUNTIME_DLLS:${_target}>")
            endif()
            add_custom_command(TARGET ${_target} POST_BUILD
                COMMAND ${CMAKE_COMMAND} "-DDLLS=$<JOIN:${_dlls},*>" "-DDEST=$<TARGET_FILE_DIR:${_target}>"
                    -P "${CMAKE_CURRENT_SOURCE_DIR}/copy_dlls.cmake")
        endif()
    endforeach()
endif()
