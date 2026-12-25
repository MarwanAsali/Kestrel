cmake_minimum_required(VERSION 3.25)
project(kestrel LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)   # -std=c99, not gnu99

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo) # optimised, with debug information
endif()

option(KESTREL_SANITIZE "Build with AddressSanitizer and UBSan" OFF)

# Our own code links to this. Third-party code does not.
add_library(kestrel_flags INTERFACE)
target_compile_options(kestrel_flags INTERFACE
    -Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror)
if(KESTREL_SANITIZE)
    set(SAN -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
    target_compile_options(kestrel_flags INTERFACE ${SAN})
    target_link_options(kestrel_flags INTERFACE ${SAN})
endif()

# The flight software. It needs nothing but the C maths library.
add_library(fsw STATIC
    fsw/math/vec3.c
    fsw/math/quat.c
    fsw/math/mat7.c
    fsw/ekf/ekf.c
    fsw/attitude/stuck.c
    fsw/attitude/attitude.c)
target_include_directories(fsw PUBLIC fsw/math fsw/ekf fsw/attitude)
target_link_libraries(fsw PRIVATE kestrel_flags PUBLIC m)
set_target_properties(fsw PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The flight software plus the laptop HAL, as a shared library that Python can load.
add_library(kestrel_sim SHARED fsw/app/app.c hal/hal_sim.c)
target_include_directories(kestrel_sim PRIVATE fsw/app hal)
target_link_libraries(kestrel_sim PRIVATE kestrel_flags fsw)

enable_testing()
add_subdirectory(tests/unit)
