cmake_minimum_required(VERSION 3.16)
project(dds_channel LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 根据 CPU 架构选库
if(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "aarch64")
    set(EXTRA_LIBS libUnitreeMotorSDK_Arm64.so)
else()
    set(EXTRA_LIBS libUnitreeMotorSDK_Linux64.so)
endif()

set(MUJOCO_DIR "/home/wy/mujoco-3.3.7")  

# 1. 包含头文件（MuJoCo + GLFW）
include_directories(
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/simulate
    /usr/include  # GLFW头文件根目录
)

# 2. 链接库目录
link_directories(
    ${MUJOCO_DIR}/lib
    /usr/lib/x86_64-linux-gnu  # GLFW库目录
)

find_package(CycloneDDS-CXX REQUIRED)
find_package(CycloneDDS REQUIRED)

file(GLOB SIM_SRC
  # exclude mujoco/simulate/main.cc
  ${MUJOCO_DIR}/simulate/glfw_*.cc
  ${MUJOCO_DIR}/simulate/platform_*.cc
  ${MUJOCO_DIR}/simulate/simulate.cc
)


# 1. 共享库
set(SOURCES
    src/motor_cmd.cpp
    src/motor_cmds.cpp
    include/imu_state.cpp
    include/motor_state.cpp
    include/motor_states.cpp
)
add_library(motor_types SHARED ${SOURCES})
target_include_directories(motor_types PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_link_libraries(motor_types
    PUBLIC CycloneDDS-CXX::ddscxx CycloneDDS::ddsc
    PUBLIC ${EXTRA_LIBS})
target_link_directories(motor_types PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/lib)

# 2. 可执行文件
add_executable(motor_pub src/motor_pub.cpp)
add_executable(motor_txt src/motor_txt_pub.cpp)
add_executable(motor_sub src/motor_sub.cpp)
add_executable(stand src/stand_example.cpp)
add_executable(tort src/tort.cpp)
add_executable(ctr src/ctr.cpp)
add_executable(motor_test src/motor_test.cpp)
add_executable(sim src/mujoco.cpp src/RobotBridge.cpp ${SIM_SRC} ${MUJOCO_DIR}/simulate/lodepng.cpp)

target_link_libraries(motor_pub motor_types)
target_link_libraries(motor_txt motor_types)
target_link_libraries(motor_sub motor_types)
target_link_libraries(stand motor_types)
target_link_libraries(tort motor_types)
target_link_libraries(ctr motor_types)
target_link_libraries(motor_test motor_types)
target_link_libraries(sim motor_types)
target_link_libraries(sim
    mujoco          # MuJoCo 3.3.7 核心库
    glfw
)

