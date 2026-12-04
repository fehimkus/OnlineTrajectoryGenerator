// MaxDeceleration raised (x1 .. x100) and lowered (x0.01 .. x1) on a Fibonacci clock: plain moves, with software
// limits, and with limits and new targets. see test_random.h
#include "test_random.h"

int main(void)
{
    return RandomParameterTest(P_DEC, 150, "test_dec");
}
