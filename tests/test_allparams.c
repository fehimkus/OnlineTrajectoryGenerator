// all four motion parameters random together (each x0.01 .. x100) on a Fibonacci clock: plain moves, with software
// limits, and with limits and new targets. see test_random.h
#include "test_random.h"

int main(int argc, char **argv)
{
    return RandomParameterTest(P_ALL, "test_allparams", argc, argv);
}
