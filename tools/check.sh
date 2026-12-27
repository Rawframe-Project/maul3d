#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Sirac Ozmen
#
# The checks, in four tiers. Each tier includes the one before it.
#
#   tools/check.sh quick     the source and test hygiene rules, and the
#                            format of the files changed against
#                            origin/main. It builds nothing; the pre-push
#                            hook runs it, and CI runs the rest.
#   tools/check.sh changed   also, for the files changed against
#                            origin/main: the bindings when the API or a
#                            binding changed, clang-tidy on the changed
#                            sources (on every source when a header
#                            changed), the linux-clang-20-asan preset
#                            (assertions on) for the tests the changes
#                            reach, and five seconds of each fuzz target
#                            when the library code, a build file or a
#                            fuzz target changed. Under two minutes on a
#                            warm build.
#   tools/check.sh pr        what the pull request check runs on this
#                            machine: every rule, formatting of every file,
#                            the bindings, the documentation site,
#                            clang-tidy on every source, the linux-gcc-14
#                            and linux-clang-20-asan presets, and ten
#                            seconds of each fuzz target.
#   tools/check.sh full      also every other Linux preset (Clang Release,
#                            ThreadSanitizer, shared with the exports test,
#                            32-bit x86 with GCC and Clang), the bench
#                            scenes and a minute of each fuzz target.
#
# The builds are the CI cells' CMake presets (CMakePresets.json), in
# out/<preset>; the other trees go to out/check-*. Needs gcc-14, clang-20,
# clang-tidy-20, ninja and the clang-format version CI pins; the
# documentation site also needs python3-markdown, and full needs 32-bit
# libraries for the i686 presets. The organization's CI image has them
# all. ThreadSanitizer does not start inside docker unless the container
# runs with --security-opt seccomp=unconfined. The org documentation check
# runs when the organization's .github checkout is at ORG_DEFAULTS
# (default: ../../.github from the repository). On a shared machine, run
# it through the workspace's tools/heavy.sh.
# JOBS sets the parallel jobs, at most CMAKE_BUILD_PARALLEL_LEVEL when that
# is set; the default is 8.
set -euo pipefail

tier=${1:-changed}
case "$tier" in
quick | changed | pr | full) ;;
*)
    echo "usage: tools/check.sh [quick|changed|pr|full]" >&2
    exit 2
    ;;
esac

cd "$(dirname "$0")/.."
root=$PWD
out=$root/out
mkdir -p "$out"
org=${ORG_DEFAULTS:-$root/../../.github}
# Parallel jobs: JOBS, else CMAKE_BUILD_PARALLEL_LEVEL, else 8, and never
# more than CMAKE_BUILD_PARALLEL_LEVEL when it is set, since a shared
# machine sets it as the cap.
jobs=${JOBS:-${CMAKE_BUILD_PARALLEL_LEVEL:-8}}
cap=${CMAKE_BUILD_PARALLEL_LEVEL:-$jobs}
for n in "$jobs" "$cap"; do
    [[ "$n" =~ ^[1-9][0-9]*$ ]] || {
        echo "JOBS and CMAKE_BUILD_PARALLEL_LEVEL must be positive integers" >&2
        exit 2
    }
done
[ "$jobs" -le "$cap" ] || jobs=$cap

step() { printf '\n== %s\n' "$*"; }

# A CI cell: its configure, build and test presets. More ctest arguments
# (a label filter) follow the preset's name.
preset() {
    local name=$1
    shift
    step "preset $name, $jobs jobs"
    cmake --preset "$name" >"$out/$name.log"
    python3 tools/check_test_hygiene.py --ctest "out/$name"
    cmake --build --preset "$name" -j "$jobs" >>"$out/$name.log"
    ctest --preset "$name" -j "$jobs" "$@"
}

# The ctest labels a changed path reaches; "all" when it reaches every
# suite. Nearly every library source does: the golden scenes step the
# whole engine.
labels_for() {
    case "$1" in
    *.md | LICENSE | LICENSES/* | .github/* | docs/* | bindings/* | tools/*.py | tools/*.txt | tools/check.sh) ;;
    test/fuzz_*) ;; # the fuzz targets run beside the tests: see reaches_fuzz
    bench/* | test/test_bench.c) ;; # the bench scenes run in Release only: tools/check.sh full
    test/test_golden.c) echo "golden golden_hostile" ;;
    test/test_edges.c) echo "edges edges_fast" ;;
    test/test_heightfield.c) echo "heightfield heightfield_fine" ;;
    test/test_*.c) [ ! -f "$1" ] || basename "$1" .c | sed 's/^test_//' ;;
    *) echo all ;;
    esac
}

# Whether a changed path reaches the fuzz targets: the targets
# themselves, or any library code or build file. fuzz_restore_step steps
# the worlds it restores and fuzz_journal steps after replaying ops
# through the public API, so the targets run nearly every source.
reaches_fuzz() {
    case "$1" in
    src/* | include/* | test/fuzz_* | CMakeLists.txt | cmake/*) return 0 ;;
    *) return 1 ;;
    esac
}

source_checks() {
    step "source, documentation, module, length, float environment, snippet, test hygiene and nodiscard rules"
    python3 tools/check_source.py
    python3 tools/check_docs.py
    python3 tools/check_modules.py
    python3 tools/check_lengths.py
    python3 tools/check_float_env.py
    python3 tools/check_guide.py
    python3 tools/check_test_hygiene.py --self-test
    python3 tools/check_test_hygiene.py
    python3 tools/check_nodiscard.py --self-test
    python3 tools/check_nodiscard.py
    if [ -f "$org/scripts/docs_check.py" ]; then
        python3 "$org/scripts/docs_check.py"
    else
        echo "skipped the organization's documentation check: no checkout at $org"
    fi
}

# Each fuzz target from its corpus in out/corpus and the seeds fuzz_seeds
# writes from the shared scene.
fuzz() { # seconds per target
    step "fuzzing, $1 seconds per target"
    cmake -S "$root" -B "$out/check-fuzz" -G Ninja -DCMAKE_C_COMPILER=clang-20 -DMAUL3D_FUZZ=ON \
        -DMAUL3D_BUILD_TESTS=OFF -DMAUL3D_BUILD_SAMPLES=OFF -DMAUL3D_BUILD_BENCH=OFF \
        -DMAUL3D_BUILD_TOOLS=OFF -DMAUL3D_WERROR=ON >"$out/check-fuzz.log"
    cmake --build "$out/check-fuzz" -j "$jobs" >>"$out/check-fuzz.log"
    rm -rf "$out/seeds"
    "$out/check-fuzz/fuzz_seeds" "$out/seeds" >>"$out/check-fuzz.log"
    for target in snapshot journal replay restore_step; do
        mkdir -p "$out/corpus/fuzz_$target"
        "$out/check-fuzz/fuzz_$target" -max_total_time="$1" -timeout=10 \
            -artifact_prefix="$out/fuzz_$target-" "$out/corpus/fuzz_$target" \
            "$out/seeds/fuzz_$target" >"$out/fuzz_$target.log" 2>&1 ||
            {
                tail -30 "$out/fuzz_$target.log"
                exit 1
            }
        echo "fuzz_$target: no finding"
    done
}

bindings() {
    step "the bindings match the C API"
    python3 tools/check_bindings.py clang-20
}

# As CI's checks job: on the Release build, where the assertions compile
# out, and on the Debug build, where they are live. Each hides findings
# the other shows. The header filter comes from tools/tidy_filter.sh,
# anchored at the tree's source directory: clang-tidy 20 run from a
# checkout's root reads the HeaderFilterRegex of .clang-tidy from the
# directory above it, so the file's own would drop every header finding,
# and an unanchored one would take in the headers of dependencies
# fetched under out/.
tidy() { # files
    local filter
    for build in Release Debug; do
        step "clang-tidy on $# files, $build"
        cmake --preset linux-clang-20 -S "$root" -B "$out/check-tidy-$build" \
            -DCMAKE_BUILD_TYPE=$build -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DMAUL3D_BUILD_TESTS=OFF \
            -DMAUL3D_BUILD_SAMPLES=OFF -DMAUL3D_BUILD_BENCH=OFF -DMAUL3D_BUILD_TOOLS=OFF \
            >"$out/check-tidy-$build.log"
        filter=$(tools/tidy_filter.sh "$out/check-tidy-$build")
        printf '%s\n' "$@" | xargs -P "$jobs" -n 1 clang-tidy-20 -p "$out/check-tidy-$build" \
            --quiet --warnings-as-errors='*' --checks=-readability-function-cognitive-complexity \
            --header-filter="$filter" 2>/dev/null
    done
}

# The files CI formats, untracked ones included, since they are about to
# be committed: the bindings keep their own languages' styles.
all_c_files() {
    git ls-files --cached --others --exclude-standard 'include/*.h' 'src/*.[ch]' 'test/*.[ch]' \
        'tools/*.[ch]' 'bench/*.[ch]' 'samples/*.[ch]' 'testbed/*.[ch]'
}

# Whether CI formats this path: the same globs, where * crosses folders
# as it does in git's pathspecs.
formatted() {
    case "$1" in
    include/*.h | src/*.[ch] | test/*.[ch] | tools/*.[ch] | bench/*.[ch] | samples/*.[ch] | \
        testbed/*.[ch]) return 0 ;;
    *) return 1 ;;
    esac
}

if [ "$tier" = quick ] || [ "$tier" = changed ]; then
    # Against HEAD the diff would hold only uncommitted work and check
    # nothing that is committed.
    if ! git rev-parse --verify --quiet origin/main >/dev/null; then
        echo "origin/main is missing: run git fetch origin main first" >&2
        exit 2
    fi
    base=$(git merge-base HEAD origin/main)
    mapfile -t changed < <({
        git diff --name-only "$base"
        git ls-files --others --exclude-standard
    } | sort -u)
    if [ ${#changed[@]} -eq 0 ]; then
        echo "nothing changed against origin/main"
        exit 0
    fi
    source_checks
    present=()
    for f in "${changed[@]}"; do
        if [ -f "$f" ] && formatted "$f"; then
            present+=("$f")
        fi
    done
    if [ ${#present[@]} -gt 0 ]; then
        step "clang-format on ${#present[@]} changed files"
        clang-format --dry-run -Werror "${present[@]}"
    fi
    if [ "$tier" = quick ]; then
        exit 0
    fi
    for f in "${changed[@]}"; do
        case "$f" in
        include/maul3d/* | bindings/*)
            bindings
            break
            ;;
        esac
    done
    # A changed header, kept or deleted, reaches every source that
    # includes it, so it tidies them all.
    sources=()
    for f in "${present[@]+"${present[@]}"}"; do
        case "$f" in src/*.c) sources+=("$f") ;; esac
    done
    for f in "${changed[@]}"; do
        if [[ $f == src/*.h || $f == include/*.h ]]; then
            mapfile -t sources < <(git ls-files --cached --others --exclude-standard 'src/*.c')
            break
        fi
    done
    if [ ${#sources[@]} -gt 0 ]; then
        tidy "${sources[@]}"
    fi
    labels=""
    for f in "${changed[@]}"; do labels="$labels $(labels_for "$f")"; done
    if [ -z "${labels// /}" ]; then
        echo "no test reached by the changes"
    elif [[ " $labels " == *" all "* ]]; then
        preset linux-clang-20-asan
    else
        regex=$(tr ' ' '\n' <<<"$labels" | grep -v '^$' | sort -u | paste -sd '|')
        echo "tests labeled $regex"
        preset linux-clang-20-asan -L "^($regex)\$"
    fi
    for f in "${changed[@]}"; do
        if reaches_fuzz "$f"; then
            fuzz 5
            break
        fi
    done
    exit 0
fi

source_checks

step "clang-format on every file"
mapfile -t files < <(all_c_files)
# An empty list would make clang-format read stdin and pass.
[ ${#files[@]} -gt 0 ] || {
    echo "no files to format" >&2
    exit 1
}
clang-format --dry-run -Werror "${files[@]}"

bindings

step "the documentation site builds"
if python3 -c 'import markdown' 2>/dev/null; then
    python3 tools/build_docs.py
else
    echo "skipped: python3-markdown is not installed (the CI image has it)"
fi

# Every library source, untracked ones included, as all_c_files lists
# them: a new file is checked before it is committed, not first in CI.
mapfile -t sources < <(git ls-files --cached --others --exclude-standard 'src/*.c')
tidy "${sources[@]}"

preset linux-gcc-14
preset linux-clang-20-asan

if [ "$tier" = pr ]; then
    fuzz 10
    exit 0
fi

fuzz 60

for name in linux-clang-20 linux-clang-20-tsan linux-shared linux-i686-gcc-14 linux-i686-clang-20 \
    linux-gcc-14-bench; do
    preset "$name"
done

step "all checks passed"
