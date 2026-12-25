cmake_minimum_required(VERSION 3.22)

project(slam LANGUAGES C CXX)

# ============================================================
# Build configuration
# ============================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING
        "Build type" FORCE)
endif()

option(
    SLAM_ENABLE_CUDA
    "Enable CUDA LoopVerifier acceleration"
    OFF
)

option(
    SLAM_NATIVE_OPTIMIZATION
    "Optimize for the local CPU architecture"
    OFF
)

if(SLAM_NATIVE_OPTIMIZATION)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        add_compile_options(
            "$<$<COMPILE_LANGUAGE:CXX>:-march=native>"
            "$<$<COMPILE_LANGUAGE:CXX>:-mtune=native>"
        )
    endif()
endif()

# ============================================================
# Dependencies
# ============================================================

find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(TBB REQUIRED)
find_package(fmt REQUIRED)
find_package(Threads REQUIRED)

find_library(LZ4_LIBRARY NAMES lz4 REQUIRED)

# ============================================================
# Optional CUDA acceleration
# ============================================================

set(LOOP_ACCEL_SOURCE
    src/loop/loop_verifier_cuda_stub.cpp
)

if(SLAM_ENABLE_CUDA)
    include(CheckLanguage)
    check_language(CUDA)

    if(NOT CMAKE_CUDA_COMPILER)
        message(FATAL_ERROR
            "CUDA requested but no CUDA compiler was found."
        )
    endif()

    enable_language(CUDA)

    set(CMAKE_CUDA_STANDARD 17)
    set(CMAKE_CUDA_STANDARD_REQUIRED ON)

    set(LOOP_ACCEL_SOURCE
        src/loop/loop_verifier_cuda.cu
    )
endif()

# ============================================================
# Bundled g2o
# ============================================================

set(BUILD_SHARED_LIBS ON CACHE BOOL "" FORCE)

set(BUILD_WITH_MARCH_NATIVE
    ${SLAM_NATIVE_OPTIMIZATION}
    CACHE BOOL "" FORCE
)

set(G2O_BUILD_APPS OFF CACHE BOOL "" FORCE)
set(G2O_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(G2O_USE_OPENGL OFF CACHE BOOL "" FORCE)

set(G2O_BUILD_SLAM2D_TYPES OFF CACHE BOOL "" FORCE)
set(G2O_BUILD_SLAM2D_ADDON_TYPES OFF CACHE BOOL "" FORCE)
set(G2O_BUILD_DATA_TYPES OFF CACHE BOOL "" FORCE)
set(G2O_BUILD_SCLAM2D_TYPES OFF CACHE BOOL "" FORCE)

set(G2O_BUILD_SLAM3D_TYPES ON CACHE BOOL "" FORCE)
set(G2O_BUILD_SLAM3D_ADDON_TYPES OFF CACHE BOOL "" FORCE)

set(G2O_BUILD_SBA_TYPES OFF CACHE BOOL "" FORCE)
set(G2O_BUILD_ICP_TYPES OFF CACHE BOOL "" FORCE)
set(G2O_BUILD_SIM3_TYPES OFF CACHE BOOL "" FORCE)

add_subdirectory(third_party/g2o)

# ============================================================
# LIO: frontend + constraints + mapping + backend
# ============================================================

add_executable(lio
    app/lio.cpp
    src/backend/backend_worker.cpp
    src/backend/global_map_backend.cpp
    src/backend/pgo_ground_confidence_bridge.cpp
    src/backend/pose_graph.cpp
    src/backend/pose_graph_backend.cpp
    src/backend/pose_graph_optimizer.cpp
    src/backend/post_pgo_refinement.cpp
    src/frontend/constraints/ground/ground_input_bridge.cpp
    src/frontend/constraints/ground/ground_segmenter.cpp
    src/frontend/constraints/plane/multi_plane_extractor.cpp
    src/frontend/constraints/plane/wall_association.cpp
    src/frontend/lio/ieskf.cpp
    src/frontend/lio/lio_frontend.cpp
    src/frontend/lio/lio_map_odom_bridge.cpp
    src/frontend/lio/lio_measurement.cpp
    src/frontend/lo/lo_frontend.cpp
    src/frontend/lo/lo_frontend_ground.cpp
    src/imu/imu_buffer.cpp
    src/imu/imu_initializer.cpp
    src/imu/imu_integrator.cpp
    src/lidar/lidar_deskew.cpp
    src/lidar/lidar_preprocessor.cpp
    src/lidar/lidar_registration.cpp
    src/lidar/lio_lidar_deskew.cpp
    src/lidar/lio_preprocessor.cpp
    src/loop/loop_closure.cpp
    src/loop/loop_consistency.cpp
    src/loop/loop_detector.cpp
    src/loop/loop_verifier.cpp
    src/loop/scan_context.cpp
    src/loop/scan_context_shadow.cpp
    src/loop/scan_context_window_shadow.cpp
    src/mapping/keyframe_detector.cpp
    src/mapping/keyframe_manager.cpp
    src/mapping/local_map.cpp
    src/mapping/submap_manager.cpp
    src/sensor/hesai_adapter.cpp
    src/sensor/imu_adapter.cpp
    src/sensor/livox_custom_adapter.cpp
    src/sensor/mid360s_adapter.cpp
    src/sensor/velodyne_adapter.cpp
    ${LOOP_ACCEL_SOURCE}
)

target_include_directories(lio PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/g2o
    ${CMAKE_CURRENT_BINARY_DIR}/third_party/g2o
    ${PCL_INCLUDE_DIRS}
)

ament_target_dependencies(lio
    rclcpp
    sensor_msgs
    std_msgs
    std_srvs
    nav_msgs
    geometry_msgs
    visualization_msgs
    builtin_interfaces
    tf2
    tf2_ros
    pcl_conversions
    livox_ros_driver2
)

target_link_libraries(lio
    ${PCL_LIBRARIES}
    Eigen3::Eigen
    types_slam3d
    solver_eigen
    core
    stuff
    TBB::tbb
    Threads::Threads
    fmt::fmt
    ${LZ4_LIBRARY}
)

target_compile_definitions(lio PRIVATE
    PCL_NO_PRECOMPILE
)

# ============================================================
# Initial relocalization + continuous localization
# ============================================================

add_executable(relocalization
    src/loop/scan_context.cpp
    src/relocalization/relocalization.cpp
    src/relocalization/tracking_point_to_plane.cpp
)

target_include_directories(relocalization PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${PCL_INCLUDE_DIRS}
)

ament_target_dependencies(relocalization
    rclcpp
    sensor_msgs
    nav_msgs
    geometry_msgs
    std_msgs
    std_srvs
    builtin_interfaces
    tf2
    tf2_ros
    pcl_conversions
)

target_link_libraries(relocalization
    ${PCL_LIBRARIES}
    Eigen3::Eigen
    Threads::Threads
    ${LZ4_LIBRARY}
)

target_compile_definitions(relocalization PRIVATE
    PCL_NO_PRECOMPILE
)

foreach(target lio relocalization)
    target_compile_options(${target} PRIVATE
        ${PCL_DEFINITIONS}
    )

    set_target_properties(${target} PROPERTIES
        INSTALL_RPATH "$ORIGIN/.."
    )
endforeach()

# ============================================================
# Install
# ============================================================

install(
    TARGETS lio relocalization
    RUNTIME DESTINATION lib/${PROJECT_NAME}
)

foreach(directory launch config rviz)
    if(IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/${directory}")
        install(
            DIRECTORY ${directory}
            DESTINATION share/${PROJECT_NAME}
        )
    endif()
endforeach()

message(STATUS "========================================")
message(STATUS "SLAM build type: ${CMAKE_BUILD_TYPE}")
message(STATUS "ROS_DISTRO: $ENV{ROS_DISTRO}")
message(STATUS "CUDA: ${SLAM_ENABLE_CUDA}")
message(STATUS "Native CPU: ${SLAM_NATIVE_OPTIMIZATION}")
message(STATUS "PCL: ${PCL_VERSION}")
message(STATUS "========================================")


# ============================================================
# Offline Virtual Scan Context generation
# ============================================================

add_executable(generate_virtual_sc
    tools/virtual_sc/generate_virtual_sc.cpp
    src/loop/scan_context.cpp
)

target_include_directories(generate_virtual_sc PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${PCL_INCLUDE_DIRS}
)

target_compile_features(generate_virtual_sc PRIVATE
    cxx_std_17
)

target_compile_definitions(generate_virtual_sc PRIVATE
    PCL_NO_PRECOMPILE
)

target_compile_options(generate_virtual_sc PRIVATE
    ${PCL_DEFINITIONS}
)

target_link_libraries(generate_virtual_sc PRIVATE
    ${PCL_LIBRARIES}
    Eigen3::Eigen
    Threads::Threads
)

install(
    TARGETS generate_virtual_sc
    RUNTIME DESTINATION lib/${PROJECT_NAME}
)



install(
    PROGRAMS tools/virtual_sc/prepare_virtual_sc
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
