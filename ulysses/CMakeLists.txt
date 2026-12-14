cmake_minimum_required(VERSION 3.22)

get_filename_component(ULYSSES_REPO_ROOT "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)

option(ULYSSES_BUILD_NATIVE "Build for the current host" OFF)
option(ULYSSES_BUILD_TESTS "Build unit tests" OFF)
option(ULYSSES_ASSERTIONS_ENABLE "Enable assertions" ON)
option(ULYSSES_DEBUG_LOG_ENABLE "Enable debug logging" ON)

# Interface library to link against for accessing public headers
set(ULYSSES_INCLUDE_DIR "${CMAKE_CURRENT_LIST_DIR}/include")
set(ULYSSES_PROJECT_INCLUDE_DIR "${ULYSSES_INCLUDE_DIR}/ulysses")
set(ULYSSES_GENERATED_INCLUDE_DIR "${CMAKE_CURRENT_BINARY_DIR}/include")
set(ULYSSES_VERSION_HEADER "${ULYSSES_GENERATED_INCLUDE_DIR}/ulysses/version.h")

add_custom_target(ulysses_version ALL
    BYPRODUCTS "${ULYSSES_VERSION_HEADER}"
    COMMAND "${CMAKE_COMMAND}"
        "-DOUTPUT_FILE=${ULYSSES_VERSION_HEADER}"
        -P "${CMAKE_CURRENT_LIST_DIR}/VersionHeader.cmake"
    COMMENT "Updating Ulysses software version header"
)

add_library(ulysses_public_headers INTERFACE)

add_dependencies(ulysses_public_headers ulysses_version)

if(ULYSSES_ASSERTIONS_ENABLE)
    target_compile_definitions(ulysses_public_headers INTERFACE ULYSSES_ASSERTIONS_ENABLE)
endif()

if(ULYSSES_DEBUG_LOG_ENABLE)
    target_compile_definitions(ulysses_public_headers INTERFACE ULYSSES_DEBUG_LOG_ENABLE)
endif()

target_include_directories(ulysses_public_headers
    INTERFACE
        ${ULYSSES_INCLUDE_DIR}
        ${ULYSSES_GENERATED_INCLUDE_DIR}
)

# Interface library to link against for generic layer build requirements
add_library(ulysses_layer_interface INTERFACE)

target_link_libraries(ulysses_layer_interface
    INTERFACE
        ulysses_public_headers
)

target_compile_options(ulysses_layer_interface
    INTERFACE
        -Wall
        -Wextra
        -Wpedantic
        -Werror
)

target_compile_features(ulysses_layer_interface
    INTERFACE
        c_std_11
)

set(ULYSSES_CODEGEN_TOOLS_DIR "${ULYSSES_REPO_ROOT}/tools/codegen")

add_subdirectory(lib)

if(NOT ULYSSES_BUILD_NATIVE)
    add_subdirectory(io)
    add_subdirectory(svc)
else()
    add_subdirectory(svc/px4_log)
endif()

if(ULYSSES_BUILD_TESTS)
    add_subdirectory(tests)
endif()
