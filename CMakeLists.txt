cmake_minimum_required(VERSION 3.16)
project(gkd_arm_vision_27 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(OpenCV 4.7 REQUIRED COMPONENTS core imgproc calib3d objdetect imgcodecs videoio)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(fmt REQUIRED)

add_library(heavy_core STATIC
  tools/config.cpp
  tasks/controller.cpp
  tasks/vision/marker_detector.cpp
  tasks/vision/pose_solver.cpp
  tasks/vision/visual_servo.cpp
  tasks/arm/kinematics.cpp
  tasks/assembly/trajectory.cpp
  tasks/assembly/assembly.cpp
)
set_target_properties(heavy_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(heavy_core PUBLIC ${PROJECT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(heavy_core PUBLIC Eigen3::Eigen opencv_core opencv_imgproc opencv_objdetect opencv_calib3d)
if(TARGET yaml-cpp::yaml-cpp)
  set(HEAVY_YAML yaml-cpp::yaml-cpp)
else()
  set(HEAVY_YAML yaml-cpp)
endif()
target_link_libraries(heavy_core PRIVATE ${HEAVY_YAML})

add_library(arm_udp STATIC io/arm_udp.cpp)
target_include_directories(arm_udp PUBLIC ${PROJECT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(arm_udp PUBLIC Eigen3::Eigen opencv_core PRIVATE ${HEAVY_YAML})
add_executable(heavy_udp src/heavy_udp.cpp)
target_link_libraries(heavy_udp PRIVATE arm_udp heavy_core fmt::fmt opencv_imgcodecs opencv_videoio)

add_library(heavy_sim SHARED io/simulation.cpp)
target_link_libraries(heavy_sim PRIVATE heavy_core)
add_executable(heavy src/heavy.cpp io/camera.cpp)
target_link_libraries(heavy PRIVATE heavy_core fmt::fmt opencv_imgcodecs opencv_videoio)

include(CTest)
if(BUILD_TESTING)
  set(ARM_CONFIG "${PROJECT_SOURCE_DIR}/configs/gkdheavy.yaml")
  add_executable(arm_udp_test tests/arm_udp_test.cpp)
  target_link_libraries(arm_udp_test PRIVATE arm_udp)
  add_test(NAME heavy_udp_transport COMMAND arm_udp_test)
  set_tests_properties(heavy_udp_transport PROPERTIES TIMEOUT 5)
  add_executable(heavy_test tests/heavy_test.cpp)
  target_link_libraries(heavy_test PRIVATE heavy_core)
  add_test(NAME heavy_core_test COMMAND heavy_test "${ARM_CONFIG}")
  add_executable(config_test tests/config_test.cpp)
  target_link_libraries(config_test PRIVATE heavy_core ${HEAVY_YAML})
  add_test(NAME heavy_camera_config COMMAND config_test "${ARM_CONFIG}")
  add_executable(assembly_test tests/assembly_test.cpp)
  target_link_libraries(assembly_test PRIVATE heavy_core)
  add_test(NAME heavy_assembly_test COMMAND assembly_test "${ARM_CONFIG}")
  set(HEAD_IMAGE "${PROJECT_SOURCE_DIR}/mujoco_scene/preview/assembly/head_camera_rgb.png")
  if(EXISTS "${HEAD_IMAGE}")
    add_test(NAME heavy_image_replay COMMAND heavy "${ARM_CONFIG}" "${HEAD_IMAGE}")
    find_package(Python3 3.8 QUIET COMPONENTS Interpreter)
    if(Python3_Interpreter_FOUND)
      add_test(NAME heavy_udp_follow COMMAND "${Python3_EXECUTABLE}"
        "${PROJECT_SOURCE_DIR}/tests/udp_loopback.py" --build "$<TARGET_FILE_DIR:heavy_udp>"
        --image "${HEAD_IMAGE}")
      set_tests_properties(heavy_udp_follow PROPERTIES TIMEOUT 20)
    endif()
  endif()
endif()
