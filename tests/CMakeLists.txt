# plain C tests of the core. run with ctest from the build directory. each test compares its checks
# with tests/baseline/<test>.txt; OTG_RECORD_BASELINE=1 in the environment records a new one
# the tests' own arithmetic (the reference brake, the forced overshoot) unfused too, so every
# report reads the same on every CPU
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-ffp-contract=off)
endif()

set(OTG_TESTS test_brake test_moves test_params test_stress test_abuse test_limits test_input
              test_vel test_acc test_dec test_jerk test_allparams test_optimal test_scan test_scale test_velocity)

foreach(name ${OTG_TESTS})
    add_executable(${name} ${name}.c test_util.h)
    target_link_libraries(${name} PRIVATE motioncore)
    target_compile_definitions(${name} PRIVATE OTG_BASELINE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/baseline")
    add_test(NAME ${name} COMMAND ${name})

    # the same test again, its main renamed, for test_all
    add_library(${name}_obj OBJECT ${name}.c)
    target_compile_definitions(${name}_obj PRIVATE main=${name}_main OTG_BASELINE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/baseline")
    target_include_directories(${name}_obj PRIVATE $<TARGET_PROPERTY:motioncore,INTERFACE_INCLUDE_DIRECTORIES>)
    list(APPEND OTG_TEST_OBJECTS $<TARGET_OBJECTS:${name}_obj>)
endforeach()

# every test one after the other, with a summary; not a ctest entry of its own (it would run them twice)
add_executable(test_all test_all.c ${OTG_TEST_OBJECTS})
target_link_libraries(test_all PRIVATE motioncore)

# the cost of a scan, wall clock: a measurement, not a test, so not run by ctest or test_all
add_executable(bench_scan bench_scan.c test_util.h)
target_link_libraries(bench_scan PRIVATE motioncore)
