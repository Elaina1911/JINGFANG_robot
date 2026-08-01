cmake_minimum_required(VERSION 3.22)

set(HARDWARE_TEST_COMMON_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/Src/app.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Src/platform.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Src/platform_crc.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Src/platform_i2c.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Services/Src/robot_state.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Encoder/Src/encoder_board.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Encoder/Src/quadrature_decoder.c
)

set(HARDWARE_TEST_INCLUDE_DIRS
    ${CMAKE_CURRENT_SOURCE_DIR}/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/App/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Protocol/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Services/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Control/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Encoder/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/IMU/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/MT6701/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Motor/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/VL53L0X/core/inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/VL53L0X/platform/inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/VL53L1X/core
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/VL53L1X/platform
)

function(add_hardware_test_target target_name case_id)
  add_executable(${target_name})
  target_sources(${target_name} PRIVATE ${HARDWARE_TEST_COMMON_SOURCES} ${ARGN})
  target_include_directories(${target_name} BEFORE PRIVATE
      ${HARDWARE_TEST_INCLUDE_DIRS})
  target_compile_definitions(${target_name} PRIVATE
      HARDWARE_TEST_CASE=${case_id})
  target_link_libraries(${target_name} PRIVATE stm32cubemx)
endfunction()

add_hardware_test_target(JINGFANG_encoder_hw_test 1
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Services/Src/encoder.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Control/Src/wheel_speed_estimator.c
)

add_hardware_test_target(JINGFANG_mt6701_hw_test 2
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Services/Src/magnetic_encoder.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/MT6701/Src/mt6701.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/MT6701/Src/mt6701_board.c
)

add_hardware_test_target(JINGFANG_imu_hw_test 3
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Src/dma_ring_cursor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Src/platform_uart_dma_rx.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Src/platform_uart_imu.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Services/Src/imu.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/IMU/Src/hiwonder_imu.c
)

add_hardware_test_target(JINGFANG_tof_hw_test 4
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Services/Src/obstacle.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Services/Src/obstacle_policy.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/Src/tof_board.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/Src/tof_vl53l0x.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/Src/tof_vl53l1x.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/VL53L0X/core/src/vl53l0x_api.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/VL53L0X/core/src/vl53l0x_api_calibration.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/VL53L0X/core/src/vl53l0x_api_core.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/VL53L0X/core/src/vl53l0x_api_ranging.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/VL53L0X/core/src/vl53l0x_api_strings.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/VL53L0X/platform/src/vl53l0x_platform.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/VL53L1X/core/VL53L1X_api.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/VL53L1X/core/VL53L1X_calibration.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/ToF/VL53L1X/platform/vl53l1_platform.c
)

add_hardware_test_target(JINGFANG_uart_stress_hw_test 5
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Src/dma_ring_cursor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Src/platform_uart_dma_rx.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Src/platform_uart_rx.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Src/uart_stress_test.c
)
