cmake_minimum_required(VERSION 3.20)

project(sensor_fusion
    VERSION 0.1.0
    DESCRIPTION "GNSS and IMU sensor fusion library"
    LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)

add_library(sensor_fusion INTERFACE)
add_library(sensor_fusion::sensor_fusion ALIAS sensor_fusion)

target_include_directories(sensor_fusion INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)

target_compile_features(sensor_fusion INTERFACE cxx_std_20)
target_link_libraries(sensor_fusion INTERFACE Threads::Threads)

# Tests
enable_testing()

add_executable(matrix_tests tests/matrix_tests.cpp)
target_link_libraries(matrix_tests PRIVATE sensor_fusion)
add_test(NAME matrix_tests COMMAND matrix_tests)

add_executable(nmea_tests tests/nmea_tests.cpp)
target_link_libraries(nmea_tests PRIVATE sensor_fusion)
add_test(NAME nmea_tests COMMAND nmea_tests)

add_executable(imu_tests tests/imu_tests.cpp)
target_link_libraries(imu_tests PRIVATE sensor_fusion)
add_test(NAME imu_tests COMMAND imu_tests)

add_executable(scenario_tests tests/scenario_tests.cpp)
target_link_libraries(scenario_tests PRIVATE sensor_fusion)
add_test(NAME scenario_tests COMMAND scenario_tests)

add_executable(synthetic_drive_tests tests/synthetic_drive_tests.cpp)
target_link_libraries(synthetic_drive_tests PRIVATE sensor_fusion)
add_test(NAME synthetic_drive_tests COMMAND synthetic_drive_tests)

add_executable(ekf_tests tests/ekf_tests.cpp)
target_link_libraries(ekf_tests PRIVATE sensor_fusion)
add_test(NAME ekf_tests COMMAND ekf_tests)
add_test(NAME ekf_synthetic_parity_tests COMMAND ekf_tests --synthetic-parity)

add_executable(ekf_batch_tests tests/ekf_batch_tests.cpp)
target_link_libraries(ekf_batch_tests PRIVATE sensor_fusion)
add_test(NAME ekf_batch_tests COMMAND ekf_batch_tests)

add_executable(ekf_consistency_tests tests/ekf_consistency_tests.cpp)
target_link_libraries(ekf_consistency_tests PRIVATE sensor_fusion)
add_test(NAME ekf_consistency_tests COMMAND ekf_consistency_tests)

add_executable(gnss_csv_tests tests/gnss_csv_tests.cpp)
target_link_libraries(gnss_csv_tests PRIVATE sensor_fusion)
add_test(NAME gnss_csv_tests COMMAND gnss_csv_tests)

add_executable(kitti_scenario_tests tests/kitti_scenario_tests.cpp)
target_link_libraries(kitti_scenario_tests PRIVATE sensor_fusion)
add_test(NAME kitti_scenario_tests COMMAND kitti_scenario_tests)

add_executable(metrics_tests tests/metrics_tests.cpp)
target_link_libraries(metrics_tests PRIVATE sensor_fusion)
add_test(NAME metrics_tests COMMAND metrics_tests)

add_executable(alloc_tests tests/alloc_tests.cpp)
target_link_libraries(alloc_tests PRIVATE sensor_fusion)
add_test(NAME alloc_tests COMMAND alloc_tests)

add_executable(machine_info_tests tests/machine_info_tests.cpp)
target_include_directories(machine_info_tests PRIVATE apps/report)
target_link_libraries(machine_info_tests PRIVATE sensor_fusion)
add_test(NAME machine_info_tests COMMAND machine_info_tests)

# Reports
add_executable(batch_scaling apps/report/batch_scaling.cpp)
target_link_libraries(batch_scaling PRIVATE sensor_fusion)

add_executable(kitti_run apps/report/kitti_run.cpp)
target_link_libraries(kitti_run PRIVATE sensor_fusion)
add_test(NAME kitti_run_tests
    COMMAND ${CMAKE_COMMAND}
        -DKITTI_RUN=$<TARGET_FILE:kitti_run>
        -DWORK=${CMAKE_CURRENT_BINARY_DIR}/kitti_run_tests
        -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/kitti_run_tests.cmake)

add_executable(accuracy apps/report/accuracy.cpp)
target_link_libraries(accuracy PRIVATE sensor_fusion)
add_test(NAME accuracy_tests
    COMMAND ${CMAKE_COMMAND}
        -DACCURACY=$<TARGET_FILE:accuracy>
        -DWORK=${CMAKE_CURRENT_BINARY_DIR}/accuracy_tests
        -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/accuracy_tests.cmake)

# CLI
add_executable(sensor_fusion_cli apps/cli/main.cpp)
target_link_libraries(sensor_fusion_cli PRIVATE sensor_fusion)
add_test(NAME sensor_fusion_cli_tests
    COMMAND ${CMAKE_COMMAND}
        -DCLI=$<TARGET_FILE:sensor_fusion_cli>
        -DWORK=${CMAKE_CURRENT_BINARY_DIR}/sensor_fusion_cli_tests
        -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/cli_tests.cmake)

# Benchmarks: criterion 4. Meaningful only in a Release build;
# tools/report.py builds them in <build>/bench with CMAKE_BUILD_TYPE=Release. ekf_bench uses the SIMD path of include/matrix.
# ekf_bench_scalar is the same source with MATRIX_USE_SIMD=0 and the
# compiler's auto-vectorization off, so neither hand-written nor generated
# vector code is left in it.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    set(SENSOR_FUSION_NO_VECTORIZE -fno-tree-vectorize)
elseif(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    set(SENSOR_FUSION_NO_VECTORIZE -fno-vectorize -fno-slp-vectorize)
else()
    set(SENSOR_FUSION_NO_VECTORIZE "")
endif()
string(TOUPPER "${CMAKE_BUILD_TYPE}" SENSOR_FUSION_BENCH_CONFIG)
string(STRIP "${CMAKE_CXX_FLAGS} ${CMAKE_CXX_FLAGS_${SENSOR_FUSION_BENCH_CONFIG}}"
    SENSOR_FUSION_BENCH_FLAGS)

# Every benchmark is built here, so that all of them share the flags, the
# SIMD switch and the build description they write into their JSON.
function(sensor_fusion_add_bench name source use_simd)
    add_executable(${name} ${source})
    target_include_directories(${name} PRIVATE apps/report benchmarks)
    target_link_libraries(${name} PRIVATE sensor_fusion)
    set(flags "${SENSOR_FUSION_BENCH_FLAGS}")
    set(autovectorize 1)
    if(NOT use_simd)
        target_compile_options(${name} PRIVATE ${SENSOR_FUSION_NO_VECTORIZE})
        list(JOIN SENSOR_FUSION_NO_VECTORIZE " " extra)
        string(STRIP "${flags} ${extra}" flags)
        if(SENSOR_FUSION_NO_VECTORIZE)
            set(autovectorize 0)
        endif()
    endif()
    target_compile_definitions(${name} PRIVATE
        MATRIX_USE_SIMD=${use_simd}
        SF_BENCH_AUTOVECTORIZE=${autovectorize}
        "SF_BENCH_BUILD_TYPE=\"${CMAKE_BUILD_TYPE}\""
        "SF_BENCH_CXX_FLAGS=\"${flags}\"")
endfunction()

sensor_fusion_add_bench(ekf_bench benchmarks/ekf_bench.cpp 1)
sensor_fusion_add_bench(ekf_bench_scalar benchmarks/ekf_bench.cpp 0)

# Comparison with Eigen: criterion 5. Eigen is a reference, not a dependency
# of the library, so only these two targets use it, and both are skipped when
# CMake does not find it. eigen_bench runs the filter of ekf.h on Eigen
# matrices beside our static and dynamic matrices; tools/report.py builds it
# in <build>/bench with the benchmarks above.
find_package(Eigen3 CONFIG QUIET)
if(TARGET Eigen3::Eigen)
    add_executable(eigen_ekf_tests tests/eigen_ekf_tests.cpp)
    target_include_directories(eigen_ekf_tests PRIVATE benchmarks)
    target_link_libraries(eigen_ekf_tests PRIVATE sensor_fusion Eigen3::Eigen)
    add_test(NAME eigen_ekf_tests COMMAND eigen_ekf_tests)

    sensor_fusion_add_bench(eigen_bench benchmarks/eigen_bench.cpp 1)
    target_link_libraries(eigen_bench PRIVATE Eigen3::Eigen)
else()
    message(STATUS "Eigen3 not found: eigen_bench and eigen_ekf_tests are not built")
endif()
