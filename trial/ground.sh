#!/usr/bin/env bash
# ground.sh FROM TO GROUP...: what the ground search finds, seed by seed, four at a time
set -eu; from=$1; to=$2; shift 2; mkdir -p o
sed -i 's/highest %.0f mm/highest %.17g mm/' tools/ground_search.c
ls src/*.c | xargs -P 4 -n1 sh -c 'clang-20 -std=gnu23 -O2 -DNDEBUG -ffp-contract=off -mavx2 -mfma -w -Iinclude -Isrc -c $0 -o o/$(basename $0 .c).o'
clang-20 -std=gnu23 -O2 -DNDEBUG -ffp-contract=off -mavx2 -mfma -w -Iinclude -Isrc -Itest -Itools tools/ground_search.c $(ls tools/ground_*.c | grep -v ground_search.c) o/*.o -lm -lpthread -o gs
for g in "$@"; do for s in $(seq $from $to); do echo $g $s; done; done | xargs -P 4 -L1 sh -c './gs $0 $1 | head -1 | sed "s/^/LINE /"'
