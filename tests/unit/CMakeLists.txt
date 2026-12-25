add_executable(test_toolchain test_toolchain.c)
target_link_libraries(test_toolchain PRIVATE kestrel_flags)
add_test(NAME test_toolchain COMMAND test_toolchain)

# Unity 2.7.0, unmodified, from https://github.com/ThrowTheSwitch/Unity (MIT).
# SYSTEM: our strict warnings do not apply to its headers.
add_library(unity STATIC unity/unity.c)
target_include_directories(unity SYSTEM PUBLIC unity)

# Until quat.c exists, the test fails with a clear message instead of stopping the
# whole build with a missing-file error.
set(FSW_MATH_DIR ${PROJECT_SOURCE_DIR}/fsw/math CACHE PATH "Folder with quat.c and quat.h")
if(EXISTS ${FSW_MATH_DIR}/quat.c AND EXISTS ${FSW_MATH_DIR}/quat.h)
    add_executable(test_quat test_quat.c ${FSW_MATH_DIR}/quat.c)
    target_include_directories(test_quat PRIVATE ${FSW_MATH_DIR})
    target_link_libraries(test_quat PRIVATE kestrel_flags unity m)
    add_test(NAME test_quat COMMAND test_quat)
else()
    add_test(NAME test_quat COMMAND ${CMAKE_COMMAND} -E cat fsw/math/quat.c fsw/math/quat.h
             WORKING_DIRECTORY ${PROJECT_SOURCE_DIR})
endif()
