#!/bin/bash
# Headless NanoMap demo: upstream unit tests + synthetic benchmark. Prints [demo] RESULT: PASS|FAIL
B=/opt/nanomap/build
rc=0
echo "[demo] === upstream gtest (nanomap_ros/test/test_nanomap.cpp) ==="
$B/test_nanomap; t=$?
echo "[demo] gtest exit code: $t"
echo "[demo] === benchmark A: 80x60 binned depth (K as in upstream benchmarking_node), N=150 ==="
$B/nanomap_bench 4 300 150 0.6 7 || rc=1
echo "[demo] === benchmark B: full 320x240 depth (paper's sensor size), N=150 ==="
$B/nanomap_bench 1 240 150 0.6 7 || rc=1
if [ $rc -eq 0 ]; then echo "[demo] RESULT: PASS (gtest exit $t)"; else echo "[demo] RESULT: FAIL (gtest exit $t)"; fi
exit $rc
