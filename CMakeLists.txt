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
set(CMAKE_PROJECT_NAME JINGFANG_robot)

option(BUILD_MOTOR_TEST_FIRMWARE
       "构建独立电机实机测试固件（RZ7889+AB霍尔闭环主线，另保留TB6612兼容目标）"
       OFF)

option(BUILD_HARDWARE_TEST_FIRMWARES
       "构建独立的传感器实机测试固件"
       OFF)

option(BUILD_LIFT_TEST_FIRMWARE
       "构建独立的升降杆点动测试固件"
       OFF)

# Include toolchain file
include("cmake/gcc-arm-none-eabi.cmake")

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME} LANGUAGES C ASM)
message("Build type: " ${CMAKE_BUILD_TYPE})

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
    Firmware/App/Src/app.c
    Firmware/Services/Src/battery.c
    Firmware/Services/Src/charge_control.c
    Firmware/Platform/Src/platform_charge.c
    Firmware/Services/Src/battery_monitor.c
    Firmware/Platform/Src/platform_battery.c
    Firmware/Platform/Src/platform.c
    Firmware/Platform/Src/platform_crc.c
    Firmware/Platform/Src/platform_i2c.c
    Firmware/Platform/Src/dma_ring_cursor.c
    Firmware/Platform/Src/platform_uart_rx.c
    Firmware/Platform/Src/platform_uart_dma_rx.c
    Firmware/Platform/Src/platform_uart_imu.c
    Firmware/Protocol/Src/protocol_crc.c
    Firmware/Protocol/Src/chassis_protocol.c
    Firmware/Services/Src/communication.c
    Firmware/Services/Src/communication_command.c
    Firmware/Services/Src/communication_parameters.c
    Firmware/Services/Src/communication_rx.c
    Firmware/Services/Src/communication_telemetry.c
    Firmware/Services/Src/chassis_command_mailbox.c
    Firmware/Services/Src/encoder.c
    Firmware/Services/Src/imu.c
    Firmware/Services/Src/lift_actuator.c
    Firmware/Services/Src/magnetic_encoder.c
    Firmware/Services/Src/motor_diagnostic.c
    Firmware/Services/Src/robot_state.c
    Firmware/Services/Src/obstacle.c
    Firmware/Services/Src/obstacle_policy.c
    Firmware/Control/Src/incremental_pid.c
    Firmware/Control/Src/chassis_kinematics.c
    Firmware/Control/Src/chassis_controller.c
    Firmware/Control/Src/motor_output.c
    Firmware/Control/Src/wheel_speed_controller.c
    Firmware/Control/Src/wheel_speed_estimator.c
    Firmware/Devices/Motor/Src/rz7889.c
    Firmware/Devices/Motor/Src/motor_board.c
    Firmware/Devices/Motor/Src/lift_board.c
    Firmware/Devices/Encoder/Src/quadrature_decoder.c
    Firmware/Devices/Encoder/Src/encoder_board.c
    Firmware/Devices/IMU/Src/hiwonder_imu.c
    Firmware/Devices/MT6701/Src/mt6701.c
    Firmware/Devices/MT6701/Src/mt6701_board.c
    Firmware/Devices/ToF/VL53L0X/core/src/vl53l0x_api.c
    Firmware/Devices/ToF/VL53L0X/core/src/vl53l0x_api_calibration.c
    Firmware/Devices/ToF/VL53L0X/core/src/vl53l0x_api_core.c
    Firmware/Devices/ToF/VL53L0X/core/src/vl53l0x_api_ranging.c
    Firmware/Devices/ToF/VL53L0X/core/src/vl53l0x_api_strings.c
    Firmware/Devices/ToF/VL53L0X/platform/src/vl53l0x_platform.c
    Firmware/Devices/ToF/VL53L1X/core/VL53L1X_api.c
    Firmware/Devices/ToF/VL53L1X/core/VL53L1X_calibration.c
    Firmware/Devices/ToF/VL53L1X/platform/vl53l1_platform.c
    Firmware/Devices/ToF/Src/tof_vl53l0x.c
    Firmware/Devices/ToF/Src/tof_vl53l1x.c
    Firmware/Devices/ToF/Src/tof_board.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    Firmware/App/Inc
    Firmware/Platform/Inc
    Firmware/Protocol/Inc
    Firmware/Services/Inc
    Firmware/Control/Inc
    Firmware/Devices/Motor/Inc
    Firmware/Devices/Encoder/Inc
    Firmware/Devices/IMU/Inc
    Firmware/Devices/MT6701/Inc
    Firmware/Devices/ToF/Inc
    Firmware/Devices/ToF/VL53L0X/core/inc
    Firmware/Devices/ToF/VL53L0X/platform/inc
    Firmware/Devices/ToF/VL53L1X/core
    Firmware/Devices/ToF/VL53L1X/platform
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

if(BUILD_MOTOR_TEST_FIRMWARE)
    add_subdirectory(Tests/MotorTest)
endif()

if(BUILD_HARDWARE_TEST_FIRMWARES)
    add_subdirectory(Tests/Hardware)
endif()

if(BUILD_LIFT_TEST_FIRMWARE)
    add_subdirectory(Tests/LiftTest)
endif()
