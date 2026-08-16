cmake_minimum_required(VERSION 3.22)

# 从当前 ARM GCC 工具链目录寻找 objcopy，保证链接后能够稳定生成 HEX。
get_filename_component(LIFT_TEST_TOOLCHAIN_BIN_DIR "${CMAKE_C_COMPILER}" DIRECTORY)
find_program(LIFT_TEST_OBJCOPY
    NAMES arm-none-eabi-objcopy arm-none-eabi-objcopy.exe
    HINTS "${LIFT_TEST_TOOLCHAIN_BIN_DIR}"
    NO_DEFAULT_PATH
    REQUIRED
)

# 升降杆测试是独立固件，不链接正式 App、底盘控制、编码器或通信服务。
add_executable(JINGFANG_lift_test)
target_sources(JINGFANG_lift_test PRIVATE
    Src/app.c
    Src/lift_test.c
    ../../Firmware/Devices/Encoder/Src/quadrature_decoder.c
    ../../Firmware/Devices/Encoder/Src/encoder_board.c
)

# 让 CubeMX freertos.c 优先绑定本测试固件的 App_Run()。
target_include_directories(JINGFANG_lift_test BEFORE PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Firmware/Devices/Encoder/Inc
)

target_link_libraries(JINGFANG_lift_test PRIVATE stm32cubemx)

add_custom_command(TARGET JINGFANG_lift_test POST_BUILD
    COMMAND ${LIFT_TEST_OBJCOPY}
            -O ihex
            $<TARGET_FILE:JINGFANG_lift_test>
            $<TARGET_FILE_DIR:JINGFANG_lift_test>/JINGFANG_lift_test.hex
    COMMENT "Generating JINGFANG_lift_test.hex"
    VERBATIM
)
