cmake_minimum_required(VERSION 3.20)
project(clib-bedsim LANGUAGES C)

add_library(clib-bedsim STATIC
    src/bedsim_math.c
    src/bedsim_collision.c
    src/bedsim_sim.c
)

target_include_directories(clib-bedsim PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# The C math functions live in a separate library on Linux
if(UNIX AND NOT APPLE)
    target_link_libraries(clib-bedsim PUBLIC m)
endif()

set_target_properties(clib-bedsim PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS OFF
)

if(MSVC)
    target_compile_options(clib-bedsim PRIVATE /W4 /WX-)
else()
    target_compile_options(clib-bedsim PRIVATE -Wall -Wextra -Wpedantic)
endif()

enable_testing()
add_executable(clib-bedsim-tests tests/test_bedsim.c)
target_link_libraries(clib-bedsim-tests PRIVATE clib-bedsim)
set_target_properties(clib-bedsim-tests PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS OFF
)
add_test(NAME clib_bedsim_unit_tests COMMAND clib-bedsim-tests)
