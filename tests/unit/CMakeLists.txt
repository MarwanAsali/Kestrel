add_executable(test_toolchain test_toolchain.c)
target_link_libraries(test_toolchain PRIVATE kestrel_flags)
add_test(NAME test_toolchain COMMAND test_toolchain)

# Unity 2.7.0, unmodified, from https://github.com/ThrowTheSwitch/Unity (MIT).
# SYSTEM: our strict warnings do not apply to its headers.
add_library(unity STATIC unity/unity.c)
target_include_directories(unity SYSTEM PUBLIC unity)

add_executable(test_quat test_quat.c)
target_link_libraries(test_quat PRIVATE kestrel_flags fsw unity)
add_test(NAME test_quat COMMAND test_quat)
