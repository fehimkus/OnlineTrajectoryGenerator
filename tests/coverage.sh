#!/bin/sh
# line and branch coverage of the core over the whole test suite, with gcov. builds an instrumented
# copy in build-coverage, runs quick_test once, and prints what gcov says about TrajectoryGenerator.c;
# the annotated source marks every line that never ran with #####. gcovr, when installed, adds an
# HTML report with branches
set -e
root=$(cd "$(dirname "$0")/.." && pwd)
build="$root/build-coverage"
cmake -B "$build" -S "$root" -DOTG_COVERAGE=ON -DCMAKE_BUILD_TYPE=Debug > /dev/null
cmake --build "$build" -j > /dev/null
find "$build" -name '*.gcda' -delete
"$build/tests/quick_test" > "$build/quick_test.txt" || true
obj=$(dirname "$(find "$build" -name 'TrajectoryGenerator.c.gcno' | head -n 1)")
cd "$obj"
gcov -b -c TrajectoryGenerator.c.o | sed -n "/TrajectoryGenerator.c'/,/^$/p"
echo "lines never run:"
grep '#####' TrajectoryGenerator.c.gcov | sed 's/^/    /'
echo "lines with a branch never taken:"
awk '/^ +[0-9#*-]+: +[0-9]+:/{last=$0} /^branch +[0-9]+ taken 0( |$)/{print last}' TrajectoryGenerator.c.gcov | sort -u | grep -v ':$' | sed 's/^/    /'
echo "annotated source: $obj/TrajectoryGenerator.c.gcov"
if command -v gcovr > /dev/null; then
    gcovr -r "$root" --filter "$root/src/" --html-details -o "$build/coverage.html" "$build" > /dev/null
    echo "html report: $build/coverage.html"
fi
