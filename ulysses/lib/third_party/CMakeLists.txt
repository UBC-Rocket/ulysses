include(BuildRTT.cmake)

set(LWGPS_OPTS_FILE ${CMAKE_CURRENT_LIST_DIR}/lwgps/lwgps/src/include/lwgps/lwgps_opts.h)
add_subdirectory(lwgps/lwgps)

add_subdirectory(nanoprintf)
