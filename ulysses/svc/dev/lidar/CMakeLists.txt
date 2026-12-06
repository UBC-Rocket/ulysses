target_sources(ulysses_svc
    PRIVATE
        lidar.c
        vl53l4cx/lidar_vl53l4cx.c
)

# ST's VL53L4CX driver headers, only in the CM7's CubeMX project
target_link_libraries(ulysses_svc
    PRIVATE
        stm32cubemx
)
