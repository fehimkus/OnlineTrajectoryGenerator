cmake_minimum_required(VERSION 3.16)
project(OnlineTrajectoryGenerator VERSION 0.1 LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

option(OTG_BUILD_TESTS "build the core tests" ON)

# the trajectory core, plain C99 so it can be dropped into a controller as it is
add_library(motioncore STATIC
    src/TrajectoryGenerator.h
    src/TrajectoryGenerator.c
    src/TrajectoryMath.h
    src/TrajectoryMath.c
    src/TrajectoryFilter.h
)

target_include_directories(motioncore PUBLIC src)

# the core uses no library, not even libm. -fno-math-errno lets the square root be the cpu's own
# instruction (without it the core's integer square root runs: the same bits, slower); unlike
# -ffast-math it changes no result. -ffp-contract=off keeps a*b + c two roundings: GNU C fuses
# it into one FMA wherever the CPU has one (-march=native measured 47 report lines different), the
# same kind of change to the formulas. the optimisation level itself comes from the build type
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(motioncore PRIVATE -fno-math-errno -ffp-contract=off)
endif()

# link time optimisation of the core: the compiler sees both files at once. without a double fpu the
# division and the square root are calls into TrajectoryMath.c, and the split cost every scan there a
# few %; lto gives that back and more (cortex-m4: mean -4..-8 %, max -2..-6 %), bits the same. a
# controller built with -flto as a whole gains more: the core is inlined into its caller (x86, the
# bench under lto too: mean -8..-21 %). the tests here are not built with it. gcc only: its driver
# always loads the lto plugin, so the tests link the core without lto themselves; clang's objects
# need an lto aware link of every program that uses them (lld or the gold plugin) and broke the tests
option(OTG_LTO "link time optimisation of the core, with gcc" ON)

# the float filter of the two bisections (src/TrajectoryFilter.h). it switches itself on where the fpu is
# single precision only (cortex-m4f, esp32) and changes no output bit; ON forces it on here too, slower on a
# double fpu, to run every test through it: the reports have to read the same digit for digit
option(OTG_FLOAT_FILTER "force the float filter on" OFF)
if(OTG_FLOAT_FILTER)
    target_compile_definitions(motioncore PRIVATE OTG_FLOAT_FILTER=1)
endif()

# line and branch coverage of the core over the tests: tests/coverage.sh builds with it
option(OTG_COVERAGE "instrument the core for gcov" OFF)

if(OTG_LTO AND NOT OTG_COVERAGE AND (CMAKE_C_COMPILER_ID STREQUAL "GNU"))
    include(CheckIPOSupported)
    check_ipo_supported(RESULT otg_lto_supported LANGUAGES C)
    if(otg_lto_supported)
        set_property(TARGET motioncore PROPERTY INTERPROCEDURAL_OPTIMIZATION TRUE)
    endif()
endif()
if(OTG_COVERAGE)
    target_compile_options(motioncore PRIVATE --coverage -O0)
    target_link_options(motioncore PUBLIC --coverage)
endif()

if(OTG_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
