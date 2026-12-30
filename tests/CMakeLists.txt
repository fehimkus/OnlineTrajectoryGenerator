# plain C tests of the core. every test runs on its own (quick by default: `test_moves`, or
# `test_moves --full`), under ctest (quick), and inside the two runners:
#   quick_test   1000 fixed cases per test, compared with tests/baseline/quick exactly - the local check
#   full_test    200000 random cases per test, a new seed every run, compared with tests/baseline/full
# --record (or OTG_RECORD_BASELINE=1) writes the baselines of the mode that ran.
# the tests' own arithmetic (the reference brake, the forced overshoot) unfused too, so every report
# reads the same on every CPU
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-ffp-contract=off)
endif()

# the core links nothing; the tests use libm themselves
set(OTG_TEST_LIBS motioncore)
if(UNIX)
    list(APPEND OTG_TEST_LIBS m)
endif()

set(OTG_TESTS test_brake test_moves test_params test_stress test_abuse test_limits test_input
              test_vel test_acc test_dec test_jerk test_allparams test_optimal test_scan test_scale test_velocity
              test_retarget test_fuzz test_filter)
set(OTG_BASELINE "${CMAKE_CURRENT_SOURCE_DIR}/baseline")
set(OTG_FAILURES "${CMAKE_BINARY_DIR}/test-failures")      # how every failing case came about, one file per test and mode
file(MAKE_DIRECTORY "${OTG_FAILURES}/quick" "${OTG_FAILURES}/full")

foreach(name ${OTG_TESTS})
    add_executable(${name} ${name}.c test_util.h)
    target_link_libraries(${name} PRIVATE ${OTG_TEST_LIBS})
    target_compile_definitions(${name} PRIVATE OTG_BASELINE_DIR="${OTG_BASELINE}" OTG_FAILURE_DIR="${OTG_FAILURES}")
    add_test(NAME ${name} COMMAND ${name})

    # the same test again, its main renamed, for the two runners
    add_library(${name}_obj OBJECT ${name}.c)
    target_compile_definitions(${name}_obj PRIVATE main=${name}_main OTG_BASELINE_DIR="${OTG_BASELINE}" OTG_FAILURE_DIR="${OTG_FAILURES}")
    target_include_directories(${name}_obj PRIVATE $<TARGET_PROPERTY:motioncore,INTERFACE_INCLUDE_DIRECTORIES>)
    list(APPEND OTG_TEST_OBJECTS $<TARGET_OBJECTS:${name}_obj>)
endforeach()

# it holds a copy of the core of its own, with the float filter on: the same flag the core is built with
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_filter PRIVATE -fno-math-errno)
    target_compile_options(test_filter_obj PRIVATE -fno-math-errno)
endif()

# every test, split into its parts, on every core; not ctest entries (they would run everything twice)
add_executable(quick_test runner.c ${OTG_TEST_OBJECTS})
target_compile_definitions(quick_test PRIVATE RUN_FULL=0 OTG_BASELINE_DIR="${OTG_BASELINE}" OTG_FAILURE_DIR="${OTG_FAILURES}")
target_link_libraries(quick_test PRIVATE ${OTG_TEST_LIBS})

add_executable(full_test runner.c ${OTG_TEST_OBJECTS})
target_compile_definitions(full_test PRIVATE RUN_FULL=1 OTG_BASELINE_DIR="${OTG_BASELINE}" OTG_FAILURE_DIR="${OTG_FAILURES}")
target_link_libraries(full_test PRIVATE ${OTG_TEST_LIBS})

# the cost of a scan, wall clock: a measurement, not a test, so not run by ctest or the runners
add_executable(bench_scan bench_scan.c test_util.h)
target_link_libraries(bench_scan PRIVATE ${OTG_TEST_LIBS})
