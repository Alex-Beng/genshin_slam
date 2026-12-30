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
find_package(Threads REQUIRED)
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
    src/pose_graph_2d.cpp
    src/result_protocol.cpp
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

add_executable(delayed_ekf_test src/delayed_ekf_test.cpp)
target_link_libraries(delayed_ekf_test slam_core)
target_compile_definitions(delayed_ekf_test PRIVATE
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)

# ============================================================
# Socket result publishing / viewer client (JSON Lines over TCP)
# ============================================================
add_library(result_network STATIC
    src/result_publisher.cpp
    viewer/viewer_client.cpp
)
target_include_directories(result_network PUBLIC
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/include
)
target_compile_definitions(result_network PUBLIC
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)
target_link_libraries(result_network PUBLIC slam_core Threads::Threads)
if(WIN32)
    target_link_libraries(result_network PUBLIC ws2_32)
endif()

add_executable(result_test src/result_test.cpp)
target_link_libraries(result_test result_network slam_core)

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
    src/minimap_detector.cpp
    src/minimap_cleaner.cpp
    src/minimap_mapper.cpp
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
target_link_libraries(minimap_core PUBLIC slam_core ${OpenCV_LIBS})

add_executable(capture_test src/capture_test.cpp)
target_include_directories(capture_test PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(capture_test PRIVATE
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)
target_link_libraries(capture_test minimap_core slam_core ${OpenCV_LIBS})

add_executable(minimap_test src/minimap_test.cpp)
target_link_libraries(minimap_test minimap_core slam_core ${OpenCV_LIBS})

add_executable(mapping_test src/mapping_test.cpp)
target_link_libraries(mapping_test minimap_core slam_core ${OpenCV_LIBS})

add_executable(video_slam src/video_slam_main.cpp)
target_include_directories(video_slam PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(video_slam PRIVATE
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)
set(VIDEO_SLAM_LIBS minimap_core slam_core result_network ${OpenCV_LIBS})
if(WIN32)
    list(APPEND VIDEO_SLAM_LIBS shell32)
endif()
target_link_libraries(video_slam PRIVATE ${VIDEO_SLAM_LIBS})

add_library(viewer_ui STATIC
    viewer/viewer_renderer.cpp
    viewer/viewer_window.cpp
)
target_include_directories(viewer_ui PUBLIC
    ${CMAKE_SOURCE_DIR}
    ${OpenCV_INCLUDE_DIRS}
)
target_compile_definitions(viewer_ui PUBLIC
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)
target_link_libraries(viewer_ui PUBLIC
    result_network ${OpenCV_LIBS})
if(WIN32)
    target_link_libraries(viewer_ui PUBLIC gdi32 user32)
endif()

add_executable(socket_viewer viewer/viewer_main.cpp)
target_link_libraries(socket_viewer PRIVATE viewer_ui)

add_executable(viewer_smoke_test src/viewer_smoke_test.cpp)
target_link_libraries(viewer_smoke_test PRIVATE viewer_ui)

add_executable(map_test src/map_test.cpp)
target_link_libraries(map_test minimap_core slam_core ${OpenCV_LIBS})

add_executable(slam_main src/slam_main.cpp src/vo_frontend.cpp)
target_include_directories(slam_main PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(slam_main PRIVATE
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)
set(SLAM_MAIN_LIBS minimap_core slam_core result_network ${OpenCV_LIBS})
if(WIN32)
    list(APPEND SLAM_MAIN_LIBS shell32)
endif()
target_link_libraries(slam_main PRIVATE ${SLAM_MAIN_LIBS})

add_executable(surf_test src/surf_test.cpp)
target_link_libraries(surf_test minimap_core slam_core ${OpenCV_LIBS})

add_executable(cache_check src/cache_check.cpp)
target_link_libraries(cache_check minimap_core slam_core ${OpenCV_LIBS})

# ============================================================
# Programmatic dual-view simulator + ground-truth comparison
# ============================================================
add_library(sim_core STATIC
    src/sim/sim_pose.cpp
    src/sim/sim_json.cpp
    src/sim/sim_world.cpp
    src/sim/sim_trajectory.cpp
    src/sim/minimap_renderer.cpp
    src/sim/camera_renderer.cpp
    src/sim/ui_renderer.cpp
    src/sim/sim_noise.cpp
    src/sim/sim_ground_truth.cpp
    src/sim/sim_scenario.cpp
)
target_include_directories(sim_core PUBLIC
    ${CMAKE_SOURCE_DIR}/include
    ${OpenCV_INCLUDE_DIRS}
)
target_compile_definitions(sim_core PUBLIC
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)
target_compile_definitions(sim_core PRIVATE
    SIM_DEFAULT_SCENARIO_DIR="${CMAKE_SOURCE_DIR}/scenarios")
target_link_libraries(sim_core PUBLIC slam_core ${OpenCV_LIBS})

add_executable(simulator_main src/simulator_main.cpp)
target_include_directories(simulator_main PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(simulator_main PRIVATE
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)
target_link_libraries(simulator_main PRIVATE
    sim_core result_network ${OpenCV_LIBS})

add_executable(simulator_compare src/simulator_compare.cpp)
target_include_directories(simulator_compare PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(simulator_compare PRIVATE
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)
target_link_libraries(simulator_compare PRIVATE
    sim_core slam_core ${OpenCV_LIBS})

add_executable(simulator_test src/simulator_test.cpp src/vo_frontend.cpp)
target_include_directories(simulator_test PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(simulator_test PRIVATE
    SOPHUS_USE_BASIC_LOGGING=1 GLOG_USE_GLOG_EXPORT=1)
target_link_libraries(simulator_test PRIVATE
    sim_core minimap_core slam_core ${OpenCV_LIBS})
