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

add_executable(chassis_protocol_test
    chassis_protocol_test.c
    crc16_test_backend.c
    ../Firmware/Protocol/Src/protocol_crc.c
    ../Firmware/Protocol/Src/chassis_protocol.c
)

target_include_directories(chassis_protocol_test PRIVATE
    ../Firmware/Protocol/Inc
    ../Firmware/Platform/Inc
)

add_test(NAME chassis_protocol_test COMMAND chassis_protocol_test)

add_executable(dma_ring_cursor_test
    dma_ring_cursor_test.c
    ../Firmware/Platform/Src/dma_ring_cursor.c
)

target_include_directories(dma_ring_cursor_test PRIVATE
    ../Firmware/Platform/Inc
)

add_test(NAME dma_ring_cursor_test COMMAND dma_ring_cursor_test)

add_executable(hiwonder_imu_test
    hiwonder_imu_test.c
    ../Firmware/Devices/IMU/Src/hiwonder_imu.c
)

target_include_directories(hiwonder_imu_test PRIVATE
    ../Firmware/Devices/IMU/Inc
)

add_test(NAME hiwonder_imu_test COMMAND hiwonder_imu_test)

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

add_executable(quadrature_decoder_test
    quadrature_decoder_test.c
    ../Firmware/Devices/Encoder/Src/quadrature_decoder.c
)

target_include_directories(quadrature_decoder_test PRIVATE
    ../Firmware/Devices/Encoder/Inc
)

add_test(NAME quadrature_decoder_test COMMAND quadrature_decoder_test)

add_executable(incremental_pid_test
    incremental_pid_test.c
    ../Firmware/Control/Src/incremental_pid.c
)

target_include_directories(incremental_pid_test PRIVATE
    ../Firmware/Control/Inc
)

add_test(NAME incremental_pid_test COMMAND incremental_pid_test)

add_executable(chassis_kinematics_test
    chassis_kinematics_test.c
    ../Firmware/Control/Src/chassis_kinematics.c
)

target_include_directories(chassis_kinematics_test PRIVATE
    ../Firmware/Control/Inc
)

add_test(NAME chassis_kinematics_test COMMAND chassis_kinematics_test)

add_executable(chassis_controller_test
    chassis_controller_test.c
    ../Firmware/Control/Src/chassis_kinematics.c
    ../Firmware/Control/Src/incremental_pid.c
    ../Firmware/Control/Src/wheel_speed_controller.c
    ../Firmware/Control/Src/chassis_controller.c
)

target_include_directories(chassis_controller_test PRIVATE
    ../Firmware/Control/Inc
)

add_test(NAME chassis_controller_test COMMAND chassis_controller_test)

add_executable(chassis_command_mailbox_test
    chassis_command_mailbox_test.c
    ../Firmware/Services/Src/chassis_command_mailbox.c
)

target_include_directories(chassis_command_mailbox_test PRIVATE
    ../Firmware/Control/Inc
    ../Firmware/Services/Inc
)

add_test(NAME chassis_command_mailbox_test COMMAND chassis_command_mailbox_test)

add_executable(wheel_speed_controller_test
    wheel_speed_controller_test.c
    ../Firmware/Control/Src/incremental_pid.c
    ../Firmware/Control/Src/wheel_speed_controller.c
)

target_include_directories(wheel_speed_controller_test PRIVATE
    ../Firmware/Control/Inc
)

add_test(NAME wheel_speed_controller_test COMMAND wheel_speed_controller_test)

add_executable(wheel_speed_estimator_test
    wheel_speed_estimator_test.c
    ../Firmware/Control/Src/wheel_speed_estimator.c
)

target_include_directories(wheel_speed_estimator_test PRIVATE
    ../Firmware/Control/Inc
)

add_test(NAME wheel_speed_estimator_test COMMAND wheel_speed_estimator_test)

add_executable(mt6701_test
    mt6701_test.c
    ../Firmware/Devices/MT6701/Src/mt6701.c
)

target_include_directories(mt6701_test PRIVATE
    ../Firmware/Devices/MT6701/Inc
)

add_test(NAME mt6701_test COMMAND mt6701_test)

add_executable(motor_output_test
    motor_output_test.c
    ../Firmware/Control/Src/motor_output.c
)

target_include_directories(motor_output_test PRIVATE
    ../Firmware/Control/Inc
    ../Firmware/Devices/Motor/Inc
    ../Firmware/Services/Inc
)

add_test(NAME motor_output_test COMMAND motor_output_test)
