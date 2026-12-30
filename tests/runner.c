// quick_test and full_test: every test in one executable, built twice from this file.
//   quick_test   TEST_QUICK_TRIALS cases per test, the fixed seed: the same cases on every run and
//                every platform, compared with tests/baseline/quick exactly. the local check of a change
//   full_test    TEST_FULL_TRIALS cases per test, a new random seed every run, compared with
//                tests/baseline/full statistically. the search for what the quick cases do not hit
// each test is split into its parts (sections whose report lines stand on their own) and every part
// runs as a child process, as many at once as there are cores. the reports are printed in test order,
// each test as soon as all its parts are in, then a summary that tells known defects from regressions.
// exit code: 0 all passed, 1 failures on known defects only, 2 a regression or a failure the baseline
// does not know; bit 4 on top: an EMERGENCY, a case out of position further than physics forced. arguments: -j N, --seed=X, --trials=N, --record (write the baselines), test names
// (only those). the tests themselves take the same --quick / --full / --seed / --case on their own
#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE         // wait4 on glibc
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#if defined(__unix__) || defined(__APPLE__)
#define RUNNER_FORK 1
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#else
#define RUNNER_FORK 0
#endif

#ifndef RUN_FULL
#define RUN_FULL 0
#endif
#ifndef OTG_BASELINE_DIR
#define OTG_BASELINE_DIR "baseline"
#endif
#ifndef OTG_FAILURE_DIR
#define OTG_FAILURE_DIR "test-failures"
#endif

#define QUICK_SEED "0x5eed"         // TEST_QUICK_SEED in test_util.h

int test_brake_main(int argc, char **argv);
int test_moves_main(int argc, char **argv);
int test_params_main(int argc, char **argv);
int test_stress_main(int argc, char **argv);
int test_abuse_main(int argc, char **argv);
int test_limits_main(int argc, char **argv);
int test_input_main(int argc, char **argv);
int test_vel_main(int argc, char **argv);
int test_acc_main(int argc, char **argv);
int test_dec_main(int argc, char **argv);
int test_jerk_main(int argc, char **argv);
int test_allparams_main(int argc, char **argv);
int test_optimal_main(int argc, char **argv);
int test_scan_main(int argc, char **argv);
int test_scale_main(int argc, char **argv);
int test_velocity_main(int argc, char **argv);
int test_retarget_main(int argc, char **argv);
int test_fuzz_main(int argc, char **argv);
int test_filter_main(int argc, char **argv);

typedef struct
{
    const char *name;
    int (*run)(int argc, char **argv);
    int heavy;              // started first: the long parts set the wall time
} Test;

static const Test TESTS[] =
{
    { "test_brake", test_brake_main, 0 },
    { "test_moves", test_moves_main, 1 },
    { "test_params", test_params_main, 1 },
    { "test_stress", test_stress_main, 2 },
    { "test_abuse", test_abuse_main, 2 },
    { "test_limits", test_limits_main, 1 },
    { "test_input", test_input_main, 1 },
    { "test_vel", test_vel_main, 2 },
    { "test_acc", test_acc_main, 2 },
    { "test_dec", test_dec_main, 2 },
    { "test_jerk", test_jerk_main, 2 },
    { "test_allparams", test_allparams_main, 2 },
    { "test_optimal", test_optimal_main, 1 },
    { "test_scan", test_scan_main, 1 },
    { "test_scale", test_scale_main, 2 },
    { "test_velocity", test_velocity_main, 0 },
    { "test_retarget", test_retarget_main, 1 },
    { "test_fuzz", test_fuzz_main, 1 },
    { "test_filter", test_filter_main, 0 },
};
#define N_TESTS ((int)(sizeof(TESTS) / sizeof(TESTS[0])))
#define MAX_PARTS 64
#define MAX_ARGS 12

static char opt_seed[40] = QUICK_SEED;
static char fail_dir[512] = OTG_FAILURE_DIR;
static char opt_trials[40] = "";
static int opt_record = 0;

// the arguments a part runs with: part >= 0 that part, -1 count them (--parts), -2 every part
// in this process (no fork); runner: hand the results back as machine lines
static int PartArgs(const Test *t, int part, int runner, char **argv, char store[MAX_ARGS][48])
{
    int n = 0;
    snprintf(store[n++], 48, "%s", t->name);
    snprintf(store[n++], 48, "%s", RUN_FULL ? "--full" : "--quick");
    snprintf(store[n++], 48, "--seed=%s", opt_seed);
    if (opt_trials[0] != '\0') snprintf(store[n++], 48, "--trials=%s", opt_trials);
    if (part >= 0) snprintf(store[n++], 48, "--part=%d", part);
    if (part == -1) snprintf(store[n++], 48, "--parts");
    if (runner) snprintf(store[n++], 48, "--runner");
    else if (opt_record) snprintf(store[n++], 48, "--record");
    for (int i = 0; i < n; i++) argv[i] = store[i];
    argv[n] = NULL;
    return n;
}

typedef struct
{
    int test, part;
    FILE *out;              // what the part printed
    double cpu;             // s
    int code;               // 0 / 1 / 2 as a test exits, bit 4 an emergency
    int crashed;
    int done;
} Job;

typedef struct
{
    int parts;
    int first_job;
    int printed;
    int code, known, worse, fresh, better;
    long emerg;             // cases out of position further than physics forced
    double cpu;
} TestRun;

static double Wall(void)
{
#if RUNNER_FORK
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (1e-9 * (double)t.tv_nsec);
#else
    return (double)clock() / (double)CLOCKS_PER_SEC;
#endif
}

#if RUNNER_FORK
#if defined(__GNUC__)
extern void __gcov_dump(void) __attribute__((weak));
#endif

// starts a part as a child process, its output into a temporary file
static pid_t Start(const Test *t, int part, FILE *out)
{
    char store[MAX_ARGS][48];
    char *argv[MAX_ARGS + 1];
    const int argc = PartArgs(t, part, 1, argv, store);
    fflush(stdout);
    fflush(stderr);
    const pid_t pid = fork();
    if (pid == 0)
    {
        dup2(fileno(out), STDOUT_FILENO);
        const int code = t->run(argc, argv);
        fflush(stdout);
#if defined(__GNUC__)
        if (__gcov_dump != NULL) __gcov_dump();     // a coverage build (tests/coverage.sh): _exit skips the handler that writes the counts
#endif
        _exit(code);
    }
    return pid;
}

static double CpuOf(const struct rusage *ru)
{
    return (double)ru->ru_utime.tv_sec + (1e-6 * (double)ru->ru_utime.tv_usec) + (double)ru->ru_stime.tv_sec + (1e-6 * (double)ru->ru_stime.tv_usec);
}
#endif

// the number of parts a test has: it runs once with none selected and counts them
static int CountParts(const Test *t)
{
#if RUNNER_FORK
    FILE *out = tmpfile();
    if (out == NULL) return 1;
    const pid_t pid = Start(t, -1, out);
    int status = 0;
    waitpid(pid, &status, 0);
    rewind(out);
    char line[512];
    int parts = 1;
    while (fgets(line, sizeof line, out) != NULL)
    {
        if (strncmp(line, "@parts ", 7) == 0) parts = atoi(line + 7);
    }
    fclose(out);
    return (parts < 1) ? 1 : ((parts > MAX_PARTS) ? MAX_PARTS : parts);
#else
    (void)t;
    return 1;
#endif
}

// prints a test's report: its parts' lines in order, the machine lines taken out and summed up
static void PrintTest(int ti, TestRun *tr, Job *jobs)
{
    const Test *t = &TESTS[ti];
    char path[512];
    FILE *rec = NULL;
    if (opt_record)
    {
        snprintf(path, sizeof path, "%s/%s/%s.txt", OTG_BASELINE_DIR, RUN_FULL ? "full" : "quick", t->name);
        rec = fopen(path, "w");
    }

    // how every failure came about: the parts' journals, in part order
    char log_path[600];
    snprintf(log_path, sizeof log_path, "%s/%s/%s.txt", fail_dir, RUN_FULL ? "full" : "quick", t->name);
    FILE *log = fopen(log_path, "w");
    long logged = 0;
    if (log != NULL)
        fprintf(log, "%s, %s, seed %s: every check that failed, with the cases it failed (up to 20 each) - how each case\n"
                "started, what was changed on the way (scan, time, where the axis was, from what to what) and where it broke\n",
                t->name, RUN_FULL ? "full" : "quick", opt_seed);

    printf("\n==================== %s ====================\n", t->name);
    tr->code = tr->known = tr->worse = tr->fresh = tr->better = 0;
    tr->emerg = 0;
    tr->cpu = 0.0;
    for (int k = 0; k < tr->parts; k++)
    {
        Job *j = &jobs[tr->first_job + k];
        char line[4096];
        int had_result = 0;
        rewind(j->out);
        while (fgets(line, sizeof line, j->out) != NULL)
        {
            if (strncmp(line, "@seen ", 6) == 0)
            {
                if (rec != NULL) fputs(line + 6, rec);
            }
            else if (strncmp(line, "@log ", 5) == 0)
            {
                if (log != NULL) fputs(line + 5, log);
                if (strncmp(line + 5, "case ", 5) == 0) logged++;
            }
            else if (strncmp(line, "@result ", 8) == 0)
            {
                int code = 0, known = 0, worse = 0, fresh = 0, better = 0, failures = 0;
                long emerg = 0;
                sscanf(line + 8, "%d %d %d %d %d %d %ld", &code, &known, &worse, &fresh, &better, &failures, &emerg);
                tr->emerg += emerg;
                tr->known += known;
                tr->worse += worse;
                tr->fresh += fresh;
                tr->better += better;
                had_result = 1;
            }
            else if (line[0] != '@')
            {
                fputs(line, stdout);
            }
        }
        fclose(j->out);
        j->out = NULL;
        if (j->crashed || !had_result)
        {
            printf("  FAIL  part %d %s\n", k, j->crashed ? "crashed" : "ended without a result");
            tr->fresh++;
            j->code = 2;
        }
        tr->code = (((j->code & 3) > (tr->code & 3)) ? (j->code & 3) : (tr->code & 3)) | ((j->code | tr->code) & 4);
        tr->cpu += j->cpu;
    }
    if (log != NULL)
    {
        if (logged == 0) fprintf(log, "\nno check failed\n");
        fclose(log);
    }
    if (rec != NULL)
    {
        fclose(rec);
        printf("%s: baseline recorded, %s\n", t->name, path);
    }
    else if (opt_record)
    {
        printf("%s: could not write the baseline %s\n", t->name, path);
    }
    if (tr->emerg > 0) printf("%s: !!! EMERGENCY: %ld cases went out of position further than physics forced\n", t->name, tr->emerg);
    printf("%s: %s (known %d, worse %d, new %d, better %d)\n", t->name,
           ((tr->code & 3) == 0) ? "PASSED" : (((tr->code & 3) == 1) ? "FAILED on known defects" : "FAILED - REGRESSION OR NEW FAILURE"),
           tr->known, tr->worse, tr->fresh, tr->better);
    fflush(stdout);
    tr->printed = 1;
}

static void Usage(const char *self)
{
    printf("usage: %s [-j N] [--seed=X] [--trials=N] [--record] [test names]\n"
           "  %s\n"
           "  -j N         parts run at once (default: the cores there are)\n"
           "  --seed=X     the run seed%s\n"
           "  --trials=N   cases per test instead of the mode's (not compared exactly, not recorded)\n"
           "  --record     write the results as the new baselines, tests/baseline/%s\n",
           self, RUN_FULL ? "200000 random cases per test, a new seed every run" : "1000 fixed cases per test, the same every run",
           RUN_FULL ? " (repeats a run)" : " (only the default one is compared exactly)", RUN_FULL ? "full" : "quick");
}

int main(int argc, char **argv)
{
    int only[N_TESTS];
    int n_only = 0;
    long jobs_at_once = 0;

#if RUNNER_FORK
    jobs_at_once = sysconf(_SC_NPROCESSORS_ONLN);
#endif
    if (RUN_FULL)
    {
        uint64_t s = 0;
        FILE *f = fopen("/dev/urandom", "rb");
        if (f != NULL)
        {
            if (fread(&s, sizeof s, 1, f) != 1) s = 0;
            fclose(f);
        }
        if (s == 0) s = ((uint64_t)time(NULL) * 2654435761ull) ^ (uint64_t)clock();
        snprintf(opt_seed, sizeof opt_seed, "0x%llx", (unsigned long long)s);
    }
    for (int i = 1; i < argc; i++)
    {
        const char *a = argv[i];
        if ((strcmp(a, "-j") == 0) && ((i + 1) < argc)) jobs_at_once = atol(argv[++i]);
        else if (strncmp(a, "-j", 2) == 0) jobs_at_once = atol(a + 2);
        else if (strncmp(a, "--seed=", 7) == 0) snprintf(opt_seed, sizeof opt_seed, "%s", a + 7);
        else if (strncmp(a, "--trials=", 9) == 0) snprintf(opt_trials, sizeof opt_trials, "%s", a + 9);
        else if (strcmp(a, "--record") == 0) opt_record = 1;
        else if ((strcmp(a, "-h") == 0) || (strcmp(a, "--help") == 0)) { Usage(argv[0]); return 0; }
        else
        {
            int found = -1;
            for (int k = 0; k < N_TESTS; k++) if (strcmp(TESTS[k].name, a) == 0) found = k;
            if (found < 0) { printf("unknown test or option: %s\n", a); Usage(argv[0]); return 2; }
            only[n_only++] = found;
        }
    }
    if (jobs_at_once < 1) jobs_at_once = 1;
    if (opt_record && (opt_trials[0] != '\0'))
    {
        printf("--record writes a baseline only for the mode's own number of cases\n");
        return 2;
    }

    int selected[N_TESTS];
    for (int k = 0; k < N_TESTS; k++) selected[k] = (n_only == 0);
    for (int k = 0; k < n_only; k++) selected[only[k]] = 1;

    {
        const char *dir = getenv("OTG_FAILURE_DIR");
        if ((dir != NULL) && (dir[0] != '\0')) snprintf(fail_dir, sizeof fail_dir, "%s", dir);
#if RUNNER_FORK
        char sub[600];
        mkdir(fail_dir, 0777);
        snprintf(sub, sizeof sub, "%s/%s", fail_dir, RUN_FULL ? "full" : "quick");
        mkdir(sub, 0777);
#endif
    }
    printf("%s: %s cases per test, seed %s%s, %ld parts at once\n", RUN_FULL ? "full_test" : "quick_test",
           (opt_trials[0] != '\0') ? opt_trials : (RUN_FULL ? "200000" : "1000"), opt_seed,
           RUN_FULL ? " (repeat this run: full_test --seed=this; one case: test_<name> --full --seed=this --case=P:S:I)" : "",
           jobs_at_once);
    fflush(stdout);
    const double start = Wall();

    static TestRun runs[N_TESTS];
    static Job jobs[N_TESTS * MAX_PARTS];
    int n_jobs = 0;
    memset(runs, 0, sizeof runs);

#if RUNNER_FORK
    for (int k = 0; k < N_TESTS; k++)
    {
        if (!selected[k]) continue;
        runs[k].parts = CountParts(&TESTS[k]);
        runs[k].first_job = n_jobs;
        for (int part = 0; part < runs[k].parts; part++)
        {
            Job *j = &jobs[n_jobs++];
            memset(j, 0, sizeof *j);
            j->test = k;
            j->part = part;
        }
    }

    // the order they start in: the heavy tests first, so the long parts do not start last
    int order[N_TESTS * MAX_PARTS];
    int n_order = 0;
    for (int heavy = 2; heavy >= 0; heavy--)
    {
        for (int i = 0; i < n_jobs; i++) if (TESTS[jobs[i].test].heavy == heavy) order[n_order++] = i;
    }

    pid_t pids[N_TESTS * MAX_PARTS];
    int next = 0, running = 0, finished = 0, next_print = 0;
    const int tty = isatty(STDERR_FILENO);
    while (finished < n_jobs)
    {
        while ((running < jobs_at_once) && (next < n_order))
        {
            Job *j = &jobs[order[next]];
            j->out = tmpfile();
            if (j->out == NULL) { perror("tmpfile"); return 2; }
            pids[order[next]] = Start(&TESTS[j->test], j->part, j->out);
            next++;
            running++;
        }
        int status = 0;
        struct rusage ru;
        const pid_t pid = wait4(-1, &status, 0, &ru);
        if (pid < 0) { perror("wait4"); return 2; }
        for (int i = 0; i < n_jobs; i++)
        {
            if ((pids[i] != pid) || jobs[i].done) continue;
            Job *j = &jobs[i];
            j->done = 1;
            j->cpu = CpuOf(&ru);
            j->crashed = !WIFEXITED(status);
            j->code = WIFEXITED(status) ? WEXITSTATUS(status) : 2;
            running--;
            finished++;
            break;
        }
        if (tty) fprintf(stderr, "\r  %d of %d parts done, %.0f s ", finished, n_jobs, Wall() - start);
        // print every test whose parts are all in, in test order
        while (next_print < N_TESTS)
        {
            if (!selected[next_print]) { next_print++; continue; }
            int all = 1;
            for (int p = 0; p < runs[next_print].parts; p++) all = all && jobs[runs[next_print].first_job + p].done;
            if (!all) break;
            if (tty) fprintf(stderr, "\r%60s\r", "");
            PrintTest(next_print, &runs[next_print], jobs);
            next_print++;
        }
    }
    if (tty) fprintf(stderr, "\r%60s\r", "");
#else
    // no fork: every test in this process, one after the other, all its parts at once
    for (int k = 0; k < N_TESTS; k++)
    {
        if (!selected[k]) continue;
        char store[MAX_ARGS][48];
        char *targv[MAX_ARGS + 1];
        const int targc = PartArgs(&TESTS[k], -2, 0, targv, store);
        printf("\n==================== %s ====================\n", TESTS[k].name);
        const double t0 = Wall();
        runs[k].code = TESTS[k].run(targc, targv);
        runs[k].cpu = Wall() - t0;
        runs[k].printed = 1;
    }
#endif

    int passed = 0, known = 0, worse = 0, n_sel = 0, emergencies = 0;
    long emerg_cases = 0;
    printf("\n==================== summary ====================\n");
    for (int k = 0; k < N_TESTS; k++)
    {
        if (!selected[k]) continue;
        n_sel++;
        const int code = runs[k].code;
        if ((code & 3) == 0) passed++;
        else if ((code & 3) == 1) known++;
        else worse++;
        if ((code & 4) != 0) { emergencies++; emerg_cases += runs[k].emerg; }
        const char *status = ((code & 3) == 0) ? "PASSED" : (((code & 3) == 1) ? "FAILED, known defects" : "FAILED, REGRESSION OR NEW FAILURE");
        char emerg[48] = "";
        if ((code & 4) != 0) snprintf(emerg, sizeof emerg, " + EMERGENCY x%ld", runs[k].emerg);
        printf("  %-16s %-34s%-18s %2d parts, cpu %8.2f s\n", TESTS[k].name, status, emerg, runs[k].parts, runs[k].cpu);
    }
#if RUNNER_FORK
    {
        // the longest parts set the wall time: worth splitting further when one stands out
        int top[5] = { -1, -1, -1, -1, -1 };
        for (int i = 0; i < n_jobs; i++)
        {
            for (int k = 0; k < 5; k++)
            {
                if ((top[k] < 0) || (jobs[i].cpu > jobs[top[k]].cpu))
                {
                    for (int m = 4; m > k; m--) top[m] = top[m - 1];
                    top[k] = i;
                    break;
                }
            }
        }
        printf("  longest parts:");
        for (int k = 0; (k < 5) && (top[k] >= 0); k++) printf("%s %s#%d %.1f", (k > 0) ? "," : "", TESTS[jobs[top[k]].test].name, jobs[top[k]].part, jobs[top[k]].cpu);
        printf(" s\n");
    }
#endif
    printf("  %d of %d tests passed (%.1f %%), %d on known defects, %d with a regression or a new failure, %.1f s\n",
           passed, n_sel, 100.0 * (double)passed / (double)n_sel, known, worse, Wall() - start);
    if (emergencies > 0)
        printf("  !!! EMERGENCY in %d tests: %ld cases went past their target or a software limit further than physics forced,\n"
               "  !!! or moved while parked (exit code bit 4) - see \"EMERG\" in the reports\n", emergencies, emerg_cases);
    else
        printf("  position held in every test: no case past its target or a limit further than physics forced, none moved while parked\n");
    if (RUN_FULL) printf("  seed %s\n", opt_seed);
    printf("  failure details, how each failing case started and what changed on the way: %s/%s/<test>.txt\n", fail_dir, RUN_FULL ? "full" : "quick");

    return ((worse > 0) ? 2 : ((known > 0) ? 1 : 0)) | ((emergencies > 0) ? 4 : 0);
}
