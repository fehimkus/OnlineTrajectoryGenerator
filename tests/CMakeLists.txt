# plain C tests of the core, no Qt. run with ctest from the build directory
foreach(name test_brake test_moves test_params test_stress test_abuse)
    add_executable(${name} ${name}.c test_util.h)
    target_link_libraries(${name} PRIVATE motioncore)
    add_test(NAME ${name} COMMAND ${name})
endforeach()
