cmake_minimum_required(VERSION 3.10)

project(orbslam3_test LANGUAGES CXX)

# ------------------------------------------------------------
# Build settings
# ------------------------------------------------------------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# ------------------------------------------------------------
# Paths
# ------------------------------------------------------------
set(
    ORB_SLAM3_ROOT
    "${CMAKE_CURRENT_SOURCE_DIR}/../ORB_SLAM3"
)

# ------------------------------------------------------------
# Dependencies
# ------------------------------------------------------------
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Pangolin REQUIRED)
find_package(realsense2 REQUIRED)

message(STATUS "OpenCV version      : ${OpenCV_VERSION}")
message(STATUS "ORB_SLAM3_ROOT      : ${ORB_SLAM3_ROOT}")
message(STATUS "Pangolin include    : ${Pangolin_INCLUDE_DIRS}")
message(STATUS "RealSense2 found")

# ------------------------------------------------------------
# Check ORB-SLAM3 libraries
# ------------------------------------------------------------
set(
    ORB_SLAM3_LIBS

    "${ORB_SLAM3_ROOT}/lib/libORB_SLAM3.so"

    "${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/lib/libDBoW2.so"

    "${ORB_SLAM3_ROOT}/Thirdparty/g2o/lib/libg2o.so"
)

foreach(lib ${ORB_SLAM3_LIBS})
    if(NOT EXISTS "${lib}")
        message(FATAL_ERROR "Required library not found: ${lib}")
    endif()
endforeach()

# ------------------------------------------------------------
# Common include directories
# ------------------------------------------------------------
set(
    COMMON_INCLUDE_DIRS

    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
    ${Pangolin_INCLUDE_DIRS}

    ${ORB_SLAM3_ROOT}
    ${ORB_SLAM3_ROOT}/include
    ${ORB_SLAM3_ROOT}/include/CameraModels
    ${ORB_SLAM3_ROOT}/Thirdparty/Sophus
)

# ------------------------------------------------------------
# Common libraries
# ------------------------------------------------------------
set(
    COMMON_LIBS

    ${ORB_SLAM3_LIBS}

    realsense2::realsense2

    ${OpenCV_LIBS}
    ${Pangolin_LIBRARIES}

    pthread
    dl
)

# ------------------------------------------------------------
# Executables
# ------------------------------------------------------------

# D435 RGB-D + ORB-SLAM3
add_executable(
    d435_orbslam3
    src/d435_orbslam3.cpp
)

# D435 RGB-D + ORB-SLAM3 + Dense point cloud mapping
add_executable(
    d435_orbslam3_rgbd_mapping
    src/d435_orbslam3_rgbd_mapping.cpp
)

# D435/D435i Stereo + ORB-SLAM3
add_executable(
    d435_stereo_orbslam3
    src/d435_stereo_orbslam3.cpp
)

# ------------------------------------------------------------
# All targets
# ------------------------------------------------------------
set(
    ORBSLAM_TARGETS

    d435_orbslam3
    d435_orbslam3_rgbd_mapping
    d435_stereo_orbslam3
)

# ------------------------------------------------------------
# Common include/link/RPATH settings
# ------------------------------------------------------------
foreach(target ${ORBSLAM_TARGETS})

    target_include_directories(
        ${target}
        PRIVATE
        ${COMMON_INCLUDE_DIRS}
    )

    target_link_libraries(
        ${target}
        PRIVATE
        ${COMMON_LIBS}
    )

    set_target_properties(
        ${target}
        PROPERTIES

        BUILD_RPATH
        "${ORB_SLAM3_ROOT}/lib;${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/lib;${ORB_SLAM3_ROOT}/Thirdparty/g2o/lib;/usr/local/lib"

        INSTALL_RPATH
        "${ORB_SLAM3_ROOT}/lib;${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/lib;${ORB_SLAM3_ROOT}/Thirdparty/g2o/lib;/usr/local/lib"
    )

endforeach()

# ------------------------------------------------------------
# Build information
# ------------------------------------------------------------
message(STATUS "")
message(STATUS "========== ORB-SLAM3 Test Build ==========")
message(STATUS "Build type : ${CMAKE_BUILD_TYPE}")
message(STATUS "C++        : C++${CMAKE_CXX_STANDARD}")
message(STATUS "")
message(STATUS "Targets:")
message(STATUS "  d435_orbslam3")
message(STATUS "  d435_orbslam3_rgbd_mapping")
message(STATUS "  d435_stereo_orbslam3")
message(STATUS "==========================================")
message(STATUS "")