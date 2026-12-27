add_library(nanoprintf STATIC)

target_sources(nanoprintf
    PRIVATE
        nanoprintf.c
)

target_include_directories(nanoprintf
    PUBLIC
        ${CMAKE_CURRENT_LIST_DIR}
)

target_compile_features(nanoprintf
    PRIVATE
        c_std_11
)
