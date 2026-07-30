cmake_minimum_required(VERSION 3.22)
project(jingfang_robot_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

enable_testing()

add_executable(robot_state_test
    robot_state_test.c
    ../Firmware/Services/Src/robot_state.c
)

target_include_directories(robot_state_test PRIVATE
    ../Firmware/Services/Inc
)

add_test(NAME robot_state_test COMMAND robot_state_test)

add_executable(protocol_crc_test
    protocol_crc_test.c
    crc16_test_backend.c
    ../Firmware/Protocol/Src/protocol_crc.c
)

target_include_directories(protocol_crc_test PRIVATE
    ../Firmware/Protocol/Inc
    ../Firmware/Platform/Inc
)

add_test(NAME protocol_crc_test COMMAND protocol_crc_test)

add_executable(protocol_stream_test
    protocol_stream_test.c
    crc16_test_backend.c
    ../Firmware/Protocol/Src/protocol_crc.c
    ../Firmware/Protocol/Src/protocol_stream.c
)

target_include_directories(protocol_stream_test PRIVATE
    ../Firmware/Protocol/Inc
    ../Firmware/Platform/Inc
)

add_test(NAME protocol_stream_test COMMAND protocol_stream_test)

add_executable(dma_ring_cursor_test
    dma_ring_cursor_test.c
    ../Firmware/Platform/Src/dma_ring_cursor.c
)

target_include_directories(dma_ring_cursor_test PRIVATE
    ../Firmware/Platform/Inc
)

add_test(NAME dma_ring_cursor_test COMMAND dma_ring_cursor_test)

add_executable(obstacle_policy_test
    obstacle_policy_test.c
    ../Firmware/Services/Src/obstacle_policy.c
)

target_include_directories(obstacle_policy_test PRIVATE
    ../Firmware/Services/Inc
)

add_test(NAME obstacle_policy_test COMMAND obstacle_policy_test)

add_executable(rz7889_test
    rz7889_test.c
    ../Firmware/Devices/Motor/Src/rz7889.c
)

target_include_directories(rz7889_test PRIVATE
    ../Firmware/Devices/Motor/Inc
)

add_test(NAME rz7889_test COMMAND rz7889_test)

add_executable(motor_output_test
    motor_output_test.c
    ../Firmware/Devices/Motor/Src/rz7889.c
    ../Firmware/Services/Src/motor_output.c
)

target_include_directories(motor_output_test PRIVATE
    ../Firmware/Devices/Motor/Inc
    ../Firmware/Platform/Inc
    ../Firmware/Services/Inc
)

add_test(NAME motor_output_test COMMAND motor_output_test)

add_executable(platform_motor_test
    platform_motor_test.c
    platform_motor_hal_stub.c
    ../Firmware/Platform/Src/platform_motor.c
)

target_include_directories(platform_motor_test PRIVATE
    support
    ../Firmware/Platform/Inc
)

add_test(NAME platform_motor_test COMMAND platform_motor_test)
