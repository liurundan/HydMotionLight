#!/bin/bash
# Build and run the named tests (default: the motion-feed set).
cd ~/project/hdy-motion-light || exit 1
cmake --build --preset unixgcc 2>&1 | grep -E 'error|pressure_controller.c.*warning|motion_control.c.*warning' | head -20
tests="$*"
if [ -z "$tests" ]; then
  tests="test_parameter_access test_pressure_hold_feedforward test_pressure_motion_feed test_pressure_motion_feed_closed_loop"
fi
for t in $tests; do
  echo "== $t"
  ./out/build/unixgcc/$t 2>&1 | tail -16
done
