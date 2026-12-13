cmake_minimum_required(VERSION 3.22)

add_library(ulysses_svc OBJECT)

target_link_libraries(ulysses_svc
    PRIVATE
        ulysses_layer_interface
        ulysses_lib
)

target_sources(ulysses_svc
    PRIVATE
        dev/baro/baro.c
        dev/baro/bmp585/baro_bmp585.c
        dev/buzzer/buzzer.c
        dev/buzzer/qmb09b05/buzzer_qmb09b05.c
        dev/gnss/gnss.c
        dev/imu/imu.c
        dev/imu/icm40609d/imu_icm40609d.c
        dev/mag/mag.c
        dev/mag/mmc5983/mag_mmc5983.c
        dev/status_led/status_led.c
        dev/status_led/gpio/status_led_gpio.c
        dev/servo/servo.c
        dev/servo/dynamixel/servo_dynamixel.c
        dev/servo/dynamixel/servo_dynamixel_ping.c
        dev/servo/dynamixel/servo_dynamixel_prepare_instruction.c
        dev/servo/dynamixel/servo_dynamixel_read_positions.c
        dev/servo/dynamixel/servo_dynamixel_receive_status.c
        dev/servo/dynamixel/servo_dynamixel_torque.c
        dev/servo/dynamixel/servo_dynamixel_write_positions.c
)

target_include_directories(ulysses_svc
    PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

# Services and drivers with their own CMakeLists.txt, added only on the core that uses them
if(ULYSSES_BUILD_CONTEXT STREQUAL "CM7")
    add_subdirectory(dev/lidar)
elseif(ULYSSES_BUILD_CONTEXT STREQUAL "CM4")
    add_subdirectory(px4_log)
endif()
