cmake_minimum_required(VERSION 3.16)
project(scan_localizer VERSION 1.0.0)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(SLOC_BUILD_ROS "Build ROS 2 lifecycle node and ament integration" ON)

find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)

if(SLOC_BUILD_ROS)
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rclcpp_lifecycle REQUIRED)
  find_package(rclcpp_components REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(diagnostic_msgs REQUIRED)
  find_package(lifecycle_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(std_srvs REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(bondcpp QUIET)
  find_package(nav2_msgs QUIET)
else()
  include(CTest)
endif()

set(SCAN_LOCALIZER_WARN_FLAGS -Wall -Wextra -Wpedantic)

# ============================================================================
# 构建期自动注入版本号 + Git 短提交号 + 本地脏改动短哈希（仅内容变化时重写）
# ============================================================================
set(SLOC_GEN_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
set(SLOC_VERSION_HEADER "${SLOC_GEN_DIR}/scan_localizer/version_info.hpp")
execute_process(
  COMMAND "${CMAKE_COMMAND}"
    -DSLOC_PROJECT_VERSION=${PROJECT_VERSION}
    -DSLOC_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
    -DSLOC_VERSION_OUTPUT=${SLOC_VERSION_HEADER}
    -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/gen_version.cmake"
)
add_custom_target(scan_localizer_gen_version ALL
  COMMAND "${CMAKE_COMMAND}"
    -DSLOC_PROJECT_VERSION=${PROJECT_VERSION}
    -DSLOC_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
    -DSLOC_VERSION_OUTPUT=${SLOC_VERSION_HEADER}
    -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/gen_version.cmake"
  COMMENT "Checking scan_localizer build version"
)

# ============================================================================
# 算法核心库（无 ROS 依赖，无仿真代码，可独立复用/单测/交叉编译）
# ============================================================================
add_library(scan_localizer_core STATIC
  src/map_field.cpp
  src/map_io.cpp
  src/submap_grid.cpp
  src/pose_graph_2d.cpp
  src/mapper_core.cpp
  src/async_loop_worker.cpp
  src/mapper_pipeline.cpp
  src/matchers.cpp
  src/global_search.cpp
  src/beam_physics.cpp
  src/particle_filter.cpp
  src/localizer_core.cpp
  src/localizer_pipeline.cpp
  src/online_calib_monitor.cpp
  src/hypothesis_tracker.cpp
  src/blackbox_recorder.cpp
  src/async_global_worker.cpp
  src/logging.cpp
  src/pose_persistence.cpp
  src/scan_filter.cpp
  src/semantic_zone.cpp
  src/version.cpp
)
add_dependencies(scan_localizer_core scan_localizer_gen_version)
target_include_directories(scan_localizer_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE
    ${SLOC_GEN_DIR}
)
target_link_libraries(scan_localizer_core PUBLIC Eigen3::Eigen Threads::Threads)
set_property(TARGET scan_localizer_core PROPERTY POSITION_INDEPENDENT_CODE ON)
target_compile_options(scan_localizer_core PRIVATE ${SCAN_LOCALIZER_WARN_FLAGS})

# ============================================================================
# 仿真世界辅助库（仅仿真节点、地图导出工具、基准测试与单测链接）
# ============================================================================
add_library(scan_localizer_sim_lib STATIC
  src/sim_world.cpp
)
target_link_libraries(scan_localizer_sim_lib PUBLIC scan_localizer_core)
set_property(TARGET scan_localizer_sim_lib PROPERTY POSITION_INDEPENDENT_CODE ON)
target_compile_options(scan_localizer_sim_lib PRIVATE ${SCAN_LOCALIZER_WARN_FLAGS})

# ============================================================================
# 基准测试与离线工具（ROS 无关）
# ============================================================================
add_executable(scan_localizer_benchmark test/benchmark.cpp)
target_link_libraries(scan_localizer_benchmark PRIVATE
  scan_localizer_core
  scan_localizer_sim_lib
)
target_compile_options(scan_localizer_benchmark PRIVATE ${SCAN_LOCALIZER_WARN_FLAGS})

add_executable(scan_mapper_benchmark test/benchmark_mapper.cpp)
target_link_libraries(scan_mapper_benchmark PRIVATE
  scan_localizer_core
  scan_localizer_sim_lib
)
target_compile_options(scan_mapper_benchmark PRIVATE ${SCAN_LOCALIZER_WARN_FLAGS})

add_executable(sim_map_export src/sim_map_export.cpp)
target_link_libraries(sim_map_export PRIVATE
  scan_localizer_core
  scan_localizer_sim_lib
)
target_compile_options(sim_map_export PRIVATE ${SCAN_LOCALIZER_WARN_FLAGS})

# ============================================================================
# ROS 2 组件节点与仿真源（SLOC_BUILD_ROS=ON 时启用）
# ============================================================================
if(SLOC_BUILD_ROS)
  add_library(localizer_node_component SHARED
    src/localizer_node.cpp
    src/localizer_node_params.cpp
  )
  ament_target_dependencies(localizer_node_component PUBLIC
    rclcpp
    rclcpp_lifecycle
    rclcpp_components
    sensor_msgs
    nav_msgs
    geometry_msgs
    diagnostic_msgs
    lifecycle_msgs
    std_msgs
    std_srvs
    tf2_ros
  )
  if(bondcpp_FOUND)
    ament_target_dependencies(localizer_node_component PUBLIC bondcpp)
    target_compile_definitions(localizer_node_component PRIVATE SLOC_HAS_BOND=1)
  endif()
  if(nav2_msgs_FOUND)
    ament_target_dependencies(localizer_node_component PUBLIC nav2_msgs)
    target_compile_definitions(localizer_node_component PRIVATE SLOC_HAS_NAV2_MSGS=1)
  endif()
  target_link_libraries(localizer_node_component PUBLIC scan_localizer_core)
  target_compile_options(localizer_node_component PRIVATE ${SCAN_LOCALIZER_WARN_FLAGS})
  rclcpp_components_register_node(localizer_node_component
    PLUGIN "sloc::LocalizerNode"
    EXECUTABLE scan_localizer_node
  )

  add_library(mapper_node_component SHARED
    src/mapper_node.cpp
  )
  ament_target_dependencies(mapper_node_component PUBLIC
    rclcpp
    rclcpp_lifecycle
    rclcpp_components
    sensor_msgs
    nav_msgs
    geometry_msgs
    diagnostic_msgs
    lifecycle_msgs
    std_msgs
    std_srvs
    tf2_ros
  )
  target_link_libraries(mapper_node_component PUBLIC scan_localizer_core)
  target_compile_options(mapper_node_component PRIVATE ${SCAN_LOCALIZER_WARN_FLAGS})
  rclcpp_components_register_node(mapper_node_component
    PLUGIN "sloc::MapperNode"
    EXECUTABLE scan_mapper_node
  )

  add_executable(scan_localizer_sim src/localizer_sim.cpp)
  ament_target_dependencies(scan_localizer_sim PUBLIC
    rclcpp
    geometry_msgs
    sensor_msgs
    nav_msgs
    tf2_ros
  )
  target_link_libraries(scan_localizer_sim PRIVATE
    scan_localizer_core
    scan_localizer_sim_lib
  )
  target_compile_options(scan_localizer_sim PRIVATE ${SCAN_LOCALIZER_WARN_FLAGS})

  install(TARGETS scan_localizer_core
    EXPORT export_${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
  install(TARGETS localizer_node_component mapper_node_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
  install(TARGETS scan_localizer_benchmark scan_mapper_benchmark scan_localizer_sim sim_map_export
    DESTINATION lib/${PROJECT_NAME}
  )
  install(PROGRAMS tools/inspect_blackbox.py tools/analyze_map_zones.py
    tools/run_acceptance_drill.py
    tools/calibrate_extrinsics_and_odom.py
    DESTINATION lib/${PROJECT_NAME}
  )
  install(DIRECTORY include/
    DESTINATION include
  )
  install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME}
  )
else()
  include(CMakePackageConfigHelpers)
  install(TARGETS scan_localizer_core
    EXPORT scan_localizerTargets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
  )
  install(EXPORT scan_localizerTargets
    FILE scan_localizerTargets.cmake
    NAMESPACE scan_localizer::
    DESTINATION lib/cmake/${PROJECT_NAME}
  )
  configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/scan_localizerConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/scan_localizerConfig.cmake
    INSTALL_DESTINATION lib/cmake/${PROJECT_NAME}
  )
  write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/scan_localizerConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
  )
  install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/scan_localizerConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/scan_localizerConfigVersion.cmake
    DESTINATION lib/cmake/${PROJECT_NAME}
  )
  install(PROGRAMS tools/inspect_blackbox.py tools/analyze_map_zones.py
    tools/run_acceptance_drill.py
    tools/calibrate_extrinsics_and_odom.py
    DESTINATION bin
  )
  install(DIRECTORY include/
    DESTINATION include
  )
endif()

# ============================================================================
# 单元测试（统一宏同时支持 ament_add_gtest 与独立 CTest）
# ============================================================================
function(sloc_add_gtest target_name src_file)
  if(SLOC_BUILD_ROS)
    ament_add_gtest(${target_name} ${src_file})
    if(TARGET ${target_name})
      # ament_add_gtest internally uses plain target_link_libraries
      target_link_libraries(${target_name} ${ARGN})
      target_compile_options(${target_name} PRIVATE ${SCAN_LOCALIZER_WARN_FLAGS})
    endif()
  else()
    add_executable(${target_name} ${src_file})
    target_link_libraries(${target_name} PRIVATE ${ARGN} GTest::gtest GTest::gtest_main)
    target_compile_options(${target_name} PRIVATE ${SCAN_LOCALIZER_WARN_FLAGS})
    add_test(NAME ${target_name} COMMAND ${target_name} --gtest_brief=1)
  endif()
endfunction()

if(BUILD_TESTING)
  if(SLOC_BUILD_ROS)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
    find_package(ament_cmake_gtest REQUIRED)
  else()
    find_package(GTest REQUIRED)
  endif()

  sloc_add_gtest(test_odom_sync_buffer test/test_odom_sync_buffer.cpp scan_localizer_core)
  sloc_add_gtest(test_se2 test/test_se2.cpp scan_localizer_core)
  sloc_add_gtest(test_map_io test/test_map_io.cpp scan_localizer_core)
  sloc_add_gtest(test_map_field test/test_map_field.cpp scan_localizer_core)
  sloc_add_gtest(test_blackbox_recorder test/test_blackbox_recorder.cpp
    scan_localizer_core scan_localizer_sim_lib)
  sloc_add_gtest(test_matchers test/test_matchers.cpp scan_localizer_core scan_localizer_sim_lib)
  sloc_add_gtest(test_particle_filter test/test_particle_filter.cpp
    scan_localizer_core scan_localizer_sim_lib)
  sloc_add_gtest(test_localizer_core test/test_localizer_core.cpp
    scan_localizer_core scan_localizer_sim_lib)
  sloc_add_gtest(test_sim_world test/test_sim_world.cpp
    scan_localizer_core scan_localizer_sim_lib)
  sloc_add_gtest(test_benchmark_regression test/test_benchmark_regression.cpp
    scan_localizer_core scan_localizer_sim_lib)
  sloc_add_gtest(test_generalization_matrix test/test_generalization_matrix.cpp
    scan_localizer_core scan_localizer_sim_lib)
  sloc_add_gtest(test_async_global_worker test/test_async_global_worker.cpp
    scan_localizer_core scan_localizer_sim_lib)
  sloc_add_gtest(test_pose_persistence_and_scan_filter
    test/test_pose_persistence_and_scan_filter.cpp
    scan_localizer_core scan_localizer_sim_lib)
  sloc_add_gtest(test_semantic_zone
    test/test_semantic_zone.cpp
    scan_localizer_core scan_localizer_sim_lib)
  sloc_add_gtest(test_localizer_pipeline
    test/test_localizer_pipeline.cpp
    scan_localizer_core scan_localizer_sim_lib)
  sloc_add_gtest(test_online_calib_monitor
    test/test_online_calib_monitor.cpp
    scan_localizer_core)
  sloc_add_gtest(test_submap_grid
    test/test_submap_grid.cpp
    scan_localizer_core scan_localizer_sim_lib)
  sloc_add_gtest(test_pose_graph_2d
    test/test_pose_graph_2d.cpp
    scan_localizer_core)
  sloc_add_gtest(test_mapper_core
    test/test_mapper_core.cpp
    scan_localizer_core scan_localizer_sim_lib)
  sloc_add_gtest(test_mapper_pipeline
    test/test_mapper_pipeline.cpp
    scan_localizer_core scan_localizer_sim_lib)
  sloc_add_gtest(test_mapper_regression
    test/test_mapper_regression.cpp
    scan_localizer_core scan_localizer_sim_lib)

  if(SLOC_BUILD_ROS)
    sloc_add_gtest(test_localizer_node test/test_localizer_node.cpp
      localizer_node_component scan_localizer_sim_lib)
    sloc_add_gtest(test_mapper_node test/test_mapper_node.cpp
      mapper_node_component scan_localizer_sim_lib)
  endif()
endif()

if(SLOC_BUILD_ROS)
  ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
  ament_export_dependencies(Eigen3)
  ament_package()
endif()
