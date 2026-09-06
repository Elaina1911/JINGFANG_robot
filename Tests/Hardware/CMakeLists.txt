cmake_minimum_required(VERSION 3.22)

# 直接从当前 Arm GCC 工具链定位 objcopy，保证独立测试目标链接后同时产出
# 可供 STM32CubeProgrammer/J-Link 使用的 Intel HEX，不依赖桌面 PATH 配置。
get_filename_component(HARDWARE_TEST_TOOLCHAIN_BIN_DIR
    "${CMAKE_C_COMPILER}" DIRECTORY)
find_program(HARDWARE_TEST_OBJCOPY
    NAMES arm-none-eabi-objcopy arm-none-eabi-objcopy.exe
    HINTS "${HARDWARE_TEST_TOOLCHAIN_BIN_DIR}"
    NO_DEFAULT_PATH
    REQUIRED
)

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

  # ELF 保留用于调试；HEX 便于现场直接下载，二者由同一次链接生成。
  add_custom_command(TARGET ${target_name} POST_BUILD
      COMMAND ${HARDWARE_TEST_OBJCOPY}
              -O ihex
              $<TARGET_FILE:${target_name}>
              $<TARGET_FILE_DIR:${target_name}>/$<TARGET_FILE_BASE_NAME:${target_name}>.hex
      COMMENT "Generating ${target_name}.hex"
      VERBATIM
  )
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

add_hardware_test_target(JINGFANG_uart_text_hw_test 6
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Src/dma_ring_cursor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Src/platform_uart_dma_rx.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Src/platform_uart_rx.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Src/uart_text_test.c
)

# 电池/充电双路 ADC 独立测试。
# PF13/ADC2_INP2 与 PF10/ADC3_INP6 均由 JINGFANG_robot.ioc 和 CubeMX 生成层
# 初始化；测试入口只负责校准、采样、滤波、电压换算和 USART3 日志。
add_executable(JINGFANG_adc_voltage_hw_test)
target_sources(JINGFANG_adc_voltage_hw_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Src/adc_voltage_app.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Encoder/Src/encoder_board.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Encoder/Src/quadrature_decoder.c
)
target_include_directories(JINGFANG_adc_voltage_hw_test BEFORE PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Encoder/Inc
)
target_link_libraries(JINGFANG_adc_voltage_hw_test PRIVATE stm32cubemx)

add_custom_command(TARGET JINGFANG_adc_voltage_hw_test POST_BUILD
    COMMAND ${HARDWARE_TEST_OBJCOPY}
            -O ihex
            $<TARGET_FILE:JINGFANG_adc_voltage_hw_test>
            $<TARGET_FILE_DIR:JINGFANG_adc_voltage_hw_test>/$<TARGET_FILE_BASE_NAME:JINGFANG_adc_voltage_hw_test>.hex
    COMMENT "Generating JINGFANG_adc_voltage_hw_test.hex"
    VERBATIM
)

# 三路回仓红外接收独立测试。该目标不走通用 Hardware app，避免启动与红外
# 无关的平台、机器人状态机和传感器服务。CubeMX main.c 的 TIM7 回调固定调用
# EncoderBoard_SampleFromISR()，因此仍需链接最小编码器板级依赖，但测试任务不会
# 启动 TIM7 或编码器服务。
add_executable(JINGFANG_dock_ir_hw_test)
target_sources(JINGFANG_dock_ir_hw_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Src/dock_ir_app.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/DockIr/Src/dock_ir.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Encoder/Src/encoder_board.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Encoder/Src/quadrature_decoder.c
)
target_include_directories(JINGFANG_dock_ir_hw_test BEFORE PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/DockIr/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Encoder/Inc
)
target_link_libraries(JINGFANG_dock_ir_hw_test PRIVATE stm32cubemx)

add_custom_command(TARGET JINGFANG_dock_ir_hw_test POST_BUILD
    COMMAND ${HARDWARE_TEST_OBJCOPY}
            -O ihex
            $<TARGET_FILE:JINGFANG_dock_ir_hw_test>
            $<TARGET_FILE_DIR:JINGFANG_dock_ir_hw_test>/$<TARGET_FILE_BASE_NAME:JINGFANG_dock_ir_hw_test>.hex
    COMMENT "Generating JINGFANG_dock_ir_hw_test.hex"
    VERBATIM
)
