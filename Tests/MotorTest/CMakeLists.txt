cmake_minimum_required(VERSION 3.22)

# CMake 会把编译器解析成绝对路径，但工具链中的 CMAKE_OBJCOPY 可能仍只是
# 命令名。直接从同一工具链目录定位 objcopy，避免桌面环境 PATH 不完整时
# 出现“ELF 已链接、HEX 转换失败”的半成品构建。
get_filename_component(MOTOR_TEST_TOOLCHAIN_BIN_DIR "${CMAKE_C_COMPILER}" DIRECTORY)
find_program(MOTOR_TEST_OBJCOPY
    NAMES arm-none-eabi-objcopy arm-none-eabi-objcopy.exe
    HINTS "${MOTOR_TEST_TOOLCHAIN_BIN_DIR}"
    NO_DEFAULT_PATH
    REQUIRED
)

# 为独立电机实机目标加入共享测试序列、安全闸门和 CubeMX 资源；RZ7889 目标
# 追加 MT6701，TB6612 旧板目标继续使用 AB 编码器服务。
# 驱动型号源文件由各目标单独追加；不链接正式 App、通信和底盘控制任务。
function(configure_motor_hardware_test target_name)
    target_sources(${target_name} PRIVATE
        Src/app.c
        Src/motor_test.c
        ../../Firmware/Platform/Src/platform.c
        ../../Firmware/Platform/Src/platform_crc.c
        ../../Firmware/Platform/Src/platform_i2c.c
        ../../Firmware/Control/Src/motor_output.c
        ../../Firmware/Control/Src/wheel_speed_estimator.c
        ../../Firmware/Devices/Encoder/Src/quadrature_decoder.c
        ../../Firmware/Devices/Encoder/Src/encoder_board.c
        ../../Firmware/Services/Src/encoder.c
        ../../Firmware/Services/Src/robot_state.c
    )

    # 必须让 CubeMX freertos.c 优先找到本目录的 app.h，而不是正式 App/Inc/app.h。
    target_include_directories(${target_name} BEFORE PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/Inc
        ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Platform/Inc
        ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Control/Inc
        ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Motor/Inc
        ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Encoder/Inc
        ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/MT6701/Inc
        ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Services/Inc
    )

    target_link_libraries(${target_name} PRIVATE stm32cubemx)

    # 每次链接 ELF 后自动生成可供常见下载工具直接使用的 Intel HEX。
    add_custom_command(TARGET ${target_name} POST_BUILD
        COMMAND ${MOTOR_TEST_OBJCOPY}
                -O ihex
                $<TARGET_FILE:${target_name}>
                $<TARGET_FILE_DIR:${target_name}>/$<TARGET_FILE_BASE_NAME:${target_name}>.hex
        COMMENT "Generating ${target_name}.hex"
        VERBATIM
    )
endfunction()

# RZ7889 目标使用已验证的 5 kHz PWM，并应用实测得到的 DRV1 方向反相。
add_executable(JINGFANG_motor_test)
configure_motor_hardware_test(JINGFANG_motor_test)
target_compile_definitions(JINGFANG_motor_test PRIVATE
    MOTOR_TEST_RZ7889=1
)
target_sources(JINGFANG_motor_test PRIVATE
    ../LiftTest/Src/lift_test.c
    ../../Firmware/Control/Src/incremental_pid.c
    ../../Firmware/Control/Src/wheel_speed_controller.c
    ../../Firmware/Services/Src/magnetic_encoder.c
    ../../Firmware/Devices/MT6701/Src/mt6701.c
    ../../Firmware/Devices/MT6701/Src/mt6701_board.c
    ../../Firmware/Devices/Motor/Src/rz7889.c
    ../../Firmware/Devices/Motor/Src/motor_board.c
    ../../Firmware/Devices/Motor/Src/lift_board.c
)
target_include_directories(JINGFANG_motor_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../LiftTest/Inc
)

# TB6612 仅存在于独立测试目标，不进入正式 JINGFANG_robot。
add_executable(JINGFANG_tb6612_motor_test)
configure_motor_hardware_test(JINGFANG_tb6612_motor_test)
target_sources(JINGFANG_tb6612_motor_test PRIVATE
    Src/tb6612.c
    Src/tb6612_motor_board.c
)
