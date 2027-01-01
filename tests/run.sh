#!/bin/bash
# Runs the robot code and LemLib's real source against a simulated robot. No V5 needed.
# Usage: tests/run.sh            all groups, in parallel
#        tests/run.sh mcl tuner  only these
set -eo pipefail
cd "$(dirname "$0")"
BUILD="${TMPDIR:-/tmp}/pinnacle-tests"
mkdir -p "$BUILD/obj"
[ -d "$BUILD/LemLib" ] || git clone -q --depth 1 -b v0.5.6 https://github.com/LemLib/LemLib "$BUILD/LemLib" 2>/dev/null
L="$BUILD/LemLib/src/lemlib"
JOBS=$(( $(sysctl -n hw.ncpu 2>/dev/null || nproc) / 2 + 1 ))
export BUILD

compile() {
    out="$BUILD/obj/$(echo "$1" | tr '/.' '__').o"
    case "$1" in "$BUILD"/LemLib/*) [ "$out" -nt fake/sim.hpp ] && exit 0 ;; esac # cached
    clang++ -std=c++20 -O1 -g -w -DFMT_HEADER_ONLY -DFMT_CONSTEVAL= -Disnanf=isnan \
        -Ifake -I../include -I../include/lemlib -c "$1" -o "$out"
}
export -f compile

SOURCES=(test_main.cpp fake/sim.cpp fake/logger.cpp ../src/{mcl,tuner,match,robot}/*.cpp ../src/autons.cpp
    "$L"/{pid,exitcondition,util,timer,pose,driveCurve}.cpp "$L"/chassis/{chassis,odom,trackingWheel,opcontrol}.cpp
    "$L"/chassis/motions/{turnToHeading,moveToPoint}.cpp)
find "$BUILD/obj" -name '*.o' ! -name '*LemLib*' -delete
printf '%s\0' "${SOURCES[@]}" | xargs -0 -P "$JOBS" -I{} bash -c 'compile "$1"' _ {}
clang++ "$BUILD"/obj/*.o -o "$BUILD/tests"

GROUPS_TO_RUN=("$@")
[ $# -gt 0 ] || GROUPS_TO_RUN=(odom mcl dead0 dead1 dead2 dead3 safety tuner pid gains log match touch lift claw raised backward bands)
cd "$BUILD"
pids=()
for g in "${GROUPS_TO_RUN[@]}"; do ./tests "$g" > "$g.log" 2>&1 & pids+=($!); done
status=0
for i in "${!pids[@]}"; do
    wait "${pids[$i]}" || status=1
    cat "${GROUPS_TO_RUN[$i]}.log"
done
exit $status
