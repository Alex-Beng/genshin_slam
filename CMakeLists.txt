cmake_minimum_required(VERSION 3.20)
project(genshin_slam LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ============================================================
# Third-party libraries (MSYS2 UCRT64 + custom OpenCV build)
# ============================================================
set(SLAM_DEPS_DIR "D:/Path" CACHE PATH "Root directory of SLAM dependencies")
set(SLAM_MSYS2_PREFIX "${SLAM_DEPS_DIR}/msys64/ucrt64" CACHE PATH
    "MSYS2 UCRT64 prefix")
set(SOPHUS_INCLUDE_DIR "${SLAM_DEPS_DIR}/sophus" CACHE PATH
    "Sophus repository root")
set(OpenCV_DIR "${SLAM_DEPS_DIR}/opencv" CACHE PATH
    "Custom OpenCV build with non-free SURF support")

list(PREPEND CMAKE_PREFIX_PATH "${SLAM_MSYS2_PREFIX}")

find_package(Eigen3 CONFIG REQUIRED)
find_package(Ceres CONFIG REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS
    core imgproc imgcodecs features2d calib3d videoio xfeatures2d)

add_library(slam_sophus INTERFACE)
target_include_directories(slam_sophus INTERFACE "${SOPHUS_INCLUDE_DIR}")
target_compile_definitions(slam_sophus INTERFACE
    SOPHUS_USE_BASIC_LOGGING=1)

# ============================================================
# Core SLAM library (no OpenCV dependency)
# ============================================================
set(SLAM_SOURCES
    src/ekf_slam.cpp
    src/graph_slam.cpp
)

add_library(slam_core STATIC ${SLAM_SOURCES})
target_include_directories(slam_core PUBLIC
    ${CMAKE_SOURCE_DIR}/include
)
target_compile_definitions(slam_core PUBLIC
    SOPHUS_USE_BASIC_LOGGING=1
    GLOG_USE_GLOG_EXPORT=1
)

target_link_libraries(slam_core PUBLIC Eigen3::Eigen Ceres::ceres slam_sophus)

# ============================================================
# Mock tests
# ============================================================
add_executable(mock_test src/mock_test.cpp)
target_link_libraries(mock_test slam_core)
target_compile_definitions(mock_test PRIVATE
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)

add_executable(graph_test src/graph_test.cpp)
target_link_libraries(graph_test slam_core)
target_compile_definitions(graph_test PRIVATE
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)

# ============================================================
# VO frontend + test (needs OpenCV for video I/O / features)
# ============================================================
add_executable(vo_test src/vo_test.cpp src/vo_frontend.cpp)
target_include_directories(vo_test PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(vo_test PRIVATE
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)
target_link_libraries(vo_test slam_core ${OpenCV_LIBS})

# ============================================================
# Minimap pipeline: capture + ROI extraction
# ============================================================
add_library(minimap_core STATIC
    src/capture.cpp
    src/minimap_pipeline.cpp
    src/surf_loc.cpp
    src/map_store.cpp
    src/minimap_odom.cpp
)
target_include_directories(minimap_core PUBLIC
    ${CMAKE_SOURCE_DIR}/include
    ${OpenCV_INCLUDE_DIRS}
)
target_compile_definitions(minimap_core PUBLIC
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)
target_link_libraries(minimap_core ${OpenCV_LIBS})

add_executable(capture_test src/capture_test.cpp)
target_include_directories(capture_test PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(capture_test PRIVATE
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)
target_link_libraries(capture_test minimap_core slam_core ${OpenCV_LIBS})

add_executable(map_test src/map_test.cpp)
target_link_libraries(map_test minimap_core slam_core ${OpenCV_LIBS})

add_executable(slam_main src/slam_main.cpp src/vo_frontend.cpp)
target_include_directories(slam_main PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(slam_main PRIVATE
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)
set(SLAM_MAIN_LIBS minimap_core slam_core ${OpenCV_LIBS})
if(WIN32)
    list(APPEND SLAM_MAIN_LIBS shell32)
endif()
target_link_libraries(slam_main PRIVATE ${SLAM_MAIN_LIBS})

add_executable(surf_test src/surf_test.cpp)
target_link_libraries(surf_test minimap_core slam_core ${OpenCV_LIBS})

add_executable(cache_check src/cache_check.cpp)
target_link_libraries(cache_check minimap_core slam_core ${OpenCV_LIBS})
