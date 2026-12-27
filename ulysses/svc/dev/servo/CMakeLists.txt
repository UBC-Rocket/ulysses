target_sources(ulysses_svc
    PRIVATE
        servo.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_svc
        PRIVATE
            dynamixel/servo_dynamixel.c
            dynamixel/servo_dynamixel_ping.c
            dynamixel/servo_dynamixel_prepare_instruction.c
            dynamixel/servo_dynamixel_read_positions.c
            dynamixel/servo_dynamixel_receive_status.c
            dynamixel/servo_dynamixel_torque.c
            dynamixel/servo_dynamixel_write_positions.c
    )
endif()
