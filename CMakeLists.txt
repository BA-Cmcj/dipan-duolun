cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME YAYA-duolun)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # --- 算法 ---
    User/PID/pid.c                  # 通用 PID
    # --- 执行层 ---
    User/motor/m3508.c              # 单颗 M3508 速度环（驱动）
    User/motor/gm6020.c             # 单颗 GM6020 角度环（转向）
    User/motor/motor_can.c          # 8 颗电机实例 + CAN1 收发 + 1ms 调度
    # --- 遥控 ---
    User/remote_control/remote_control.c   # 遥控链路（模拟遥控 / 以后的 DR16）
    # --- 控制层 ---
    User/vehicle/vehicle.c          # 遥控 -> x/y/w -> 逆解目标
    User/vehicle/vehicle_math.c     # 四轮逆解/等比例限幅/最短路径/斜坡
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    User/PID
    User/motor
    User/remote_control
    User/vehicle
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# 用户代码额外打开 -Wextra / -Wshadow（当前是干净的）
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -Wextra -Wshadow)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
