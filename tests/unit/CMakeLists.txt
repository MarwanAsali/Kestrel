# Unity 2.7.0, unmodified, from https://github.com/ThrowTheSwitch/Unity (MIT).
# SYSTEM: our strict warnings do not apply to its headers.
add_library(unity STATIC unity/unity.c)
target_include_directories(unity SYSTEM PUBLIC unity)

foreach(name test_toolchain test_quat test_ekf test_attitude)
    add_executable(${name} ${name}.c)
    target_link_libraries(${name} PRIVATE kestrel_flags fsw unity)
    add_test(NAME ${name} COMMAND ${name})
endforeach()
