// every test, one after the other, in one executable. each test is compiled on its own with its
// main renamed (see CMakeLists.txt), so their counters and generators stay apart. prints every
// test's own report, then a summary that tells known defects from regressions. exit code: 0 all
// passed, 1 failures on known defects only, 2 a regression or a failure the baseline does not know
#include <stdio.h>
#include <time.h>

int test_brake_main(void);
int test_moves_main(void);
int test_params_main(void);
int test_stress_main(void);
int test_abuse_main(void);
int test_limits_main(void);
int test_input_main(void);
int test_vel_main(void);
int test_acc_main(void);
int test_dec_main(void);
int test_jerk_main(void);
int test_allparams_main(void);
int test_optimal_main(void);
int test_scan_main(void);
int test_scale_main(void);
int test_velocity_main(void);

typedef struct
{
    const char *name;
    int (*run)(void);
} Test;

static const Test TESTS[] =
{
    { "test_brake", test_brake_main },
    { "test_moves", test_moves_main },
    { "test_params", test_params_main },
    { "test_stress", test_stress_main },
    { "test_abuse", test_abuse_main },
    { "test_limits", test_limits_main },
    { "test_input", test_input_main },
    { "test_vel", test_vel_main },
    { "test_acc", test_acc_main },
    { "test_dec", test_dec_main },
    { "test_jerk", test_jerk_main },
    { "test_allparams", test_allparams_main },
    { "test_optimal", test_optimal_main },
    { "test_scan", test_scan_main },
    { "test_scale", test_scale_main },
    { "test_velocity", test_velocity_main },
};
#define N_TESTS ((int)(sizeof(TESTS) / sizeof(TESTS[0])))

int main(void)
{
    int result[N_TESTS];
    double seconds[N_TESTS];
    int passed = 0, known = 0, worse = 0;
    const clock_t start = clock();

    for (int i = 0; i < N_TESTS; i++)
    {
        printf("\n==================== %s ====================\n", TESTS[i].name);
        fflush(stdout);
        const clock_t t0 = clock();
        result[i] = TESTS[i].run();
        seconds[i] = (double)(clock() - t0) / (double)CLOCKS_PER_SEC;
        if (result[i] == 0) passed++;
        else if (result[i] == 1) known++;
        else worse++;
        fflush(stdout);
    }

    printf("\n==================== summary ====================\n");
    for (int i = 0; i < N_TESTS; i++)
    {
        const char *status = (result[i] == 0) ? "PASSED" : ((result[i] == 1) ? "FAILED, known defects" : "FAILED, REGRESSION OR NEW FAILURE");
        printf("  %-16s %-34s %6.2f s\n", TESTS[i].name, status, seconds[i]);
    }
    printf("  %d of %d tests passed (%.1f %%), %d on known defects, %d with a regression, %.1f s\n", passed, N_TESTS,
           100.0 * (double)passed / (double)N_TESTS, known, worse, (double)(clock() - start) / (double)CLOCKS_PER_SEC);

    return (worse > 0) ? 2 : ((known > 0) ? 1 : 0);
}
