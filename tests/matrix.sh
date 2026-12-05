#!/bin/sh
# the same tests under other optimisation levels (and clang, when installed). quick_test is
# deterministic, so every report has to come out the same as the Release build's, digit for digit;
# a difference means the arithmetic is not what the formulas say (contraction, reassociation, x87).
# prints per configuration whether its reports match, and the first differing lines if not.
# exits 1 when any configuration differs (the CI badge), 0 when all that ran are the same
set -e
root=$(cd "$(dirname "$0")/.." && pwd)
out="$root/build-matrix"
mkdir -p "$out"

run() {      # name, C compiler, release flags
    dir="$out/$1"
    cmake -B "$dir" -S "$root" -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER="$2" -DCMAKE_C_FLAGS_RELEASE="$3" > /dev/null
    cmake --build "$dir" -j > /dev/null
    "$dir/tests/quick_test" | grep -v ' s$' | grep -v ' s)$' | grep -v 'parts at once$' | grep -v '^  failure details' > "$out/$1.txt" || true
}

run reference cc "-O2"
differ=0
for cfg in "gcc-O0:gcc:-O0" "gcc-O1:gcc:-O1" "gcc-O3:gcc:-O3" "gcc-O2-native:gcc:-O2 -march=native" "clang-O2:clang:-O2"; do
    name=${cfg%%:*}; rest=${cfg#*:}; cc=${rest%%:*}; flags=${rest#*:}
    if ! command -v "$cc" > /dev/null; then echo "  skip   $name ($cc not installed)"; continue; fi
    run "$name" "$cc" "$flags"
    if cmp -s "$out/reference.txt" "$out/$name.txt"; then
        echo "  same   $name"
    else
        differ=1
        echo "  DIFFER $name ($(diff "$out/reference.txt" "$out/$name.txt" | grep -c '^<') lines), first ones:"
        diff "$out/reference.txt" "$out/$name.txt" | head -n 6 | sed 's/^/           /'
    fi
done
exit $differ
