cmake_minimum_required(VERSION 3.25)
project(kestrel LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)   # -std=c99, not gnu99

option(KESTREL_SANITIZE "Build with AddressSanitizer and UBSan" OFF)

# Our own code links to this. Third-party code does not.
add_library(kestrel_flags INTERFACE)
target_compile_options(kestrel_flags INTERFACE
    -Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror -g)
if(KESTREL_SANITIZE)
    set(SAN -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
    target_compile_options(kestrel_flags INTERFACE ${SAN})
    target_link_options(kestrel_flags INTERFACE ${SAN})
endif()

# The flight software. It needs nothing but the C maths library.
add_library(fsw STATIC fsw/math/quat.c)
target_include_directories(fsw PUBLIC fsw/math)
target_link_libraries(fsw PRIVATE kestrel_flags PUBLIC m)

enable_testing()
add_subdirectory(tests/unit)
