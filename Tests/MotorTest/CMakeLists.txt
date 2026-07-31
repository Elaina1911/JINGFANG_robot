cmake_minimum_required(VERSION 3.22)

add_executable(JINGFANG_motor_test)

# 该目标只复用 HAL/FreeRTOS、平台层和电机安全输出，不链接正式 App/Services。
target_sources(JINGFANG_motor_test PRIVATE
    Src/app.c
    Src/motor_test.c
    Src/encoder_stub.c
    ../../Firmware/Platform/Src/platform.c
    ../../Firmware/Platform/Src/platform_crc.c
    ../../Firmware/Platform/Src/platform_i2c.c
    ../../Firmware/Control/Src/motor_output.c
    ../../Firmware/Devices/Motor/Src/rz7889.c
    ../../Firmware/Devices/Motor/Src/motor_board.c
    ../../Firmware/Services/Src/robot_state.c
)

# 必须让 CubeMX freertos.c 优先找到本目录的 app.h，而不是正式 App/Inc/app.h。
target_include_directories(JINGFANG_motor_test BEFORE PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Control/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Motor/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Encoder/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Services/Inc
)

target_link_libraries(JINGFANG_motor_test PRIVATE stm32cubemx)
