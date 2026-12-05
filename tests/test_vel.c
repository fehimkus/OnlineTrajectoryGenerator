// MaxVelocity raised (x1 .. x100) and lowered (x0.01 .. x1, or 0 - a feed hold - at ~10 % of the
// lowerings) on a Fibonacci clock: plain moves, with software limits, and with limits and new targets.
// see test_random.h
#include "test_random.h"

int main(int argc, char **argv)
{
    return RandomParameterTest(P_VEL, "test_vel", argc, argv);
}
