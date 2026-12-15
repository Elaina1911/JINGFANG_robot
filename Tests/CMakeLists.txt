cmake_minimum_required(VERSION 3.22)
project(jingfang_robot_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

enable_testing()

# Exercise the real L1X wrapper and ST result decoder against fake registers.
add_executable(tof_l1x_freshness_test tof_l1x_freshness_test.c
    ../Firmware/Devices/ToF/Src/tof_vl53l1x.c
    ../Firmware/Devices/ToF/VL53L1X/core/VL53L1X_api.c)
target_include_directories(tof_l1x_freshness_test BEFORE PRIVATE HostStubs
    ../Firmware/Devices/ToF/Inc ../Firmware/Devices/ToF/VL53L1X/core
    ../Firmware/Devices/ToF/VL53L1X/platform ../Firmware/Platform/Inc)
add_test(NAME tof_l1x_freshness_test COMMAND tof_l1x_freshness_test)

add_executable(charge_control_test charge_control_test.c
    ../Firmware/Services/Src/charge_control.c)
target_include_directories(charge_control_test PRIVATE
    ../Firmware/Services/Inc ../Firmware/Platform/Inc)
add_test(NAME charge_control_test COMMAND charge_control_test)

add_executable(charge_sampling_test charge_sampling_test.c
    ../Firmware/Services/Src/charge_control.c ../Firmware/Services/Src/battery_monitor.c)
target_include_directories(charge_sampling_test PRIVATE
    ../Firmware/Services/Inc ../Firmware/App/Inc ../Firmware/Platform/Inc)
add_test(NAME charge_sampling_test COMMAND charge_sampling_test)

add_executable(app_charge_interlock_test app_charge_interlock_test.c
    ../Firmware/App/Src/app.c ../Firmware/Services/Src/charge_control.c
    ../Firmware/Services/Src/robot_state.c ../Firmware/Services/Src/chassis_command_mailbox.c)
target_include_directories(app_charge_interlock_test BEFORE PRIVATE HostStubs
    ../Firmware/App/Inc ../Firmware/Control/Inc ../Firmware/Services/Inc
    ../Firmware/Platform/Inc ../Firmware/Devices/Encoder/Inc
    ../Firmware/Devices/MT6701/Inc ../Firmware/Devices/IMU/Inc)
add_test(NAME app_charge_interlock_test COMMAND app_charge_interlock_test)

add_executable(battery_monitor_test battery_monitor_test.c
    ../Firmware/Services/Src/battery_monitor.c)
target_include_directories(battery_monitor_test PRIVATE ../Firmware/Services/Inc)
add_test(NAME battery_monitor_test COMMAND battery_monitor_test)

add_executable(battery_service_test battery_service_test.c
    ../Firmware/Services/Src/battery.c ../Firmware/Services/Src/battery_monitor.c)
target_include_directories(battery_service_test BEFORE PRIVATE HostStubs
    ../Firmware/Services/Inc ../Firmware/App/Inc ../Firmware/Platform/Inc)
add_test(NAME battery_service_test COMMAND battery_service_test)

add_executable(battery_telemetry_test battery_telemetry_test.c
    ../Firmware/Services/Src/communication_telemetry.c
    ../Firmware/Control/Src/chassis_kinematics.c)
target_include_directories(battery_telemetry_test BEFORE PRIVATE HostStubs
    ../Firmware/App/Inc ../Firmware/Control/Inc ../Firmware/Services/Inc
    ../Firmware/Services/Src ../Firmware/Protocol/Inc ../Firmware/Platform/Inc
    ../Firmware/Devices/IMU/Inc ../Firmware/Devices/Encoder/Inc
    ../Firmware/Devices/MT6701/Inc)
if(NOT MSVC)
    target_link_libraries(battery_telemetry_test PRIVATE m)
endif()
add_test(NAME battery_telemetry_test COMMAND battery_telemetry_test)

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

add_executable(platform_uart_dma_rx_test
    platform_uart_dma_rx_test.c
    ../Firmware/Platform/Src/dma_ring_cursor.c
    ../Firmware/Platform/Src/platform_uart_dma_rx.c
)

target_include_directories(platform_uart_dma_rx_test BEFORE PRIVATE
    HostStubs
    ../Firmware/Platform/Inc
)

add_test(NAME platform_uart_dma_rx_test COMMAND platform_uart_dma_rx_test)

add_executable(communication_codec_test
    communication_codec_test.c
    ../Firmware/Services/Src/communication.c
    ../Firmware/Protocol/Src/chassis_protocol.c
    ../Firmware/Protocol/Src/protocol_crc.c
    crc16_test_backend.c
    communication_codec_host_stubs.c
)

target_include_directories(communication_codec_test BEFORE PRIVATE
    HostStubs
    ../Firmware/App/Inc
    ../Firmware/Control/Inc
    ../Firmware/Protocol/Inc
    ../Firmware/Platform/Inc
    ../Firmware/Services/Inc
    ../Firmware/Services/Src
)

target_compile_options(communication_codec_test PRIVATE -ffunction-sections)
target_link_options(communication_codec_test PRIVATE -Wl,--gc-sections)
add_test(NAME communication_codec_test COMMAND communication_codec_test)

add_executable(communication_command_sequence_test
    communication_command_sequence_test.c
    ../Firmware/Services/Src/communication_command.c
    communication_command_sequence_host_stubs.c
)

target_include_directories(communication_command_sequence_test BEFORE PRIVATE
    HostStubs
    ../Firmware/App/Inc
    ../Firmware/Control/Inc
    ../Firmware/Protocol/Inc
    ../Firmware/Platform/Inc
    ../Firmware/Services/Inc
    ../Firmware/Services/Src
)

target_compile_options(communication_command_sequence_test PRIVATE
    -ffunction-sections
)
target_link_options(communication_command_sequence_test PRIVATE
    -Wl,--gc-sections
)
add_test(NAME communication_command_sequence_test
         COMMAND communication_command_sequence_test)

add_executable(communication_parameters_test
    communication_parameters_test.c
    ../Firmware/Services/Src/communication_parameters.c)
target_include_directories(communication_parameters_test BEFORE PRIVATE
    HostStubs
    ../Firmware/App/Inc
    ../Firmware/Control/Inc
    ../Firmware/Protocol/Inc
    ../Firmware/Platform/Inc
    ../Firmware/Services/Inc
    ../Firmware/Services/Src)
target_compile_options(communication_parameters_test PRIVATE
    -ffunction-sections)
target_link_options(communication_parameters_test PRIVATE
    -Wl,--gc-sections)
add_test(NAME communication_parameters_test COMMAND communication_parameters_test)

add_executable(encoder_service_test
    encoder_service_test.c
    ../Firmware/Services/Src/encoder.c
    ../Firmware/Control/Src/wheel_speed_estimator.c
)

target_include_directories(encoder_service_test BEFORE PRIVATE
    HostStubs
    ../Firmware/Control/Inc
    ../Firmware/Devices/Encoder/Inc
    ../Firmware/Services/Inc
)

add_test(NAME encoder_service_test COMMAND encoder_service_test)

add_executable(magnetic_encoder_service_test
    magnetic_encoder_service_test.c
    ../Firmware/Services/Src/magnetic_encoder.c
)

target_include_directories(magnetic_encoder_service_test BEFORE PRIVATE
    HostStubs
    ../Firmware/Control/Inc
    ../Firmware/Devices/MT6701/Inc
    ../Firmware/Services/Inc
)

add_test(NAME magnetic_encoder_service_test
         COMMAND magnetic_encoder_service_test)

add_executable(obstacle_service_test
    obstacle_service_test.c
    ../Firmware/Services/Src/obstacle.c
    ../Firmware/Services/Src/obstacle_policy.c
)

target_include_directories(obstacle_service_test BEFORE PRIVATE
    HostStubs
    ../Firmware/Platform/Inc
    ../Firmware/Services/Inc
)

add_test(NAME obstacle_service_test COMMAND obstacle_service_test)

add_executable(imu_service_test
    imu_service_test.c
    ../Firmware/Services/Src/imu.c
    ../Firmware/Devices/IMU/Src/hiwonder_imu.c
)

target_include_directories(imu_service_test BEFORE PRIVATE
    HostStubs
    ../Firmware/Platform/Inc
    ../Firmware/Devices/IMU/Inc
    ../Firmware/Services/Inc
)

add_test(NAME imu_service_test COMMAND imu_service_test)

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

add_executable(motor_diagnostic_test
    motor_diagnostic_test.c
    ../Firmware/Services/Src/motor_diagnostic.c
)

target_include_directories(motor_diagnostic_test PRIVATE
    ../Firmware/Services/Inc
)

add_test(NAME motor_diagnostic_test COMMAND motor_diagnostic_test)

add_executable(lift_actuator_test
    lift_actuator_test.c
    lift_actuator_board_stub.c
    ../Firmware/Services/Src/lift_actuator.c
)

target_include_directories(lift_actuator_test PRIVATE
    ../Firmware/Devices/Motor/Inc
    ../Firmware/Services/Inc
)

add_test(NAME lift_actuator_test COMMAND lift_actuator_test)

add_executable(tb6612_test
    tb6612_test.c
    MotorTest/Src/tb6612.c
)

target_include_directories(tb6612_test PRIVATE
    MotorTest/Inc
)

add_test(NAME tb6612_test COMMAND tb6612_test)
