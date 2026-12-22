cmake_minimum_required(VERSION 3.20)
project(clib-bedsim LANGUAGES C)

option(CLIB_BEDSIM_ENABLE_SANITIZERS "Build clib-bedsim and its tests with ASan/UBSan" OFF)

add_library(clib-bedsim STATIC
    src/bedsim_math.c
    src/bedsim_collision.c
    src/bedsim_sim.c
)

target_include_directories(clib-bedsim PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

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

if(CLIB_BEDSIM_ENABLE_SANITIZERS)
    if(CMAKE_C_COMPILER_ID STREQUAL "GNU" OR
       (CMAKE_C_COMPILER_ID STREQUAL "Clang" AND CMAKE_C_COMPILER_FRONTEND_VARIANT STREQUAL "GNU"))
        foreach(target clib-bedsim clib-bedsim-tests)
            target_compile_options(${target} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
            target_link_options(${target} PRIVATE -fsanitize=address,undefined)
        endforeach()
    else()
        message(FATAL_ERROR "CLIB_BEDSIM_ENABLE_SANITIZERS requires GCC or Clang in GNU driver mode; MSVC and clang-cl do not support this ASan/UBSan combination")
    endif()
endif()
