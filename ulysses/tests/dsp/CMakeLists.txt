cmake_minimum_required(VERSION 3.22)
project(ulysses_dsp_tests LANGUAGES C)

enable_testing()
set(ULYSSES_BUILD_IO OFF CACHE BOOL "Build the STM32 I/O layer")
add_subdirectory(../.. ulysses)

# Compile inside the library to check its DSP headers and definitions, then
# link the runner without an explicit DSP dependency to check transitive linking.
target_sources(ulysses_lib PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test_dsp.c)
set_source_files_properties(test_dsp.c PROPERTIES COMPILE_OPTIONS -Werror)
add_executable(test_dsp test_dsp_main.c)
target_link_libraries(test_dsp PRIVATE ulysses_lib)
add_test(NAME dsp_integration COMMAND test_dsp)
