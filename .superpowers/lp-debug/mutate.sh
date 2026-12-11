#!/bin/bash
# Mutation checks for the motion feed: each mutation must make test_pressure_motion_feed
# (or the closed-loop test) fail. Restores the source after each run.
cd ~/project/hdy-motion-light || exit 1
src=src/pressure_controller.c
mc=src/motion_control.c
cp $src /tmp/pc.orig
cp $mc /tmp/mc.orig
run() {
  name="$1"
  cmake --build out/build/unixgcc --target test_pressure_motion_feed test_pressure_motion_feed_closed_loop >/dev/null 2>&1 || { echo "$name: BUILD FAILED"; return; }
  if ./out/build/unixgcc/test_pressure_motion_feed >/tmp/mut.log 2>&1 && ./out/build/unixgcc/test_pressure_motion_feed_closed_loop >>/tmp/mut.log 2>&1; then
    echo "$name: SURVIVED (tests passed)"
  else
    echo "$name: killed -> $(grep -m1 -o 'Assertion.*' /tmp/mut.log)"
  fi
}
restore() { cp /tmp/pc.orig $src; cp /tmp/mc.orig $mc; touch $src $mc; }

sed -i 's/!(target < input->motionFeedMaxTarget) || state->pushActive/state->pushActive/' $src
run "M1 no target<44 gate"; restore

sed -i 's/input->measuredPressure + rate \* HYD_PUSH_TD <=/input->measuredPressure + 0.0f * rate * HYD_PUSH_TD <=/' $src
run "M2 no rate prediction"; restore

sed -i 's/target - HYD_THRESH_PRESSURE_MOTION_MARGIN_BAR)) {/target + 100.0f)) {/' $src
run "M3 no pressure cut"; restore

sed -i 's/if (fb->_lastActiveDirection == HYD_DIRECTION_NEGATIVE) return -fb->_motionRate;/if (fb->_lastActiveDirection == HYD_DIRECTION_NEGATIVE) return fabs(fb->_motionRate);/' $mc
run "M4 direction ignored"; restore

sed -i 's/if (seed > state->motionShare) state->motionShare = seed;/(void)seed;/' $src
run "M5 no bumpless seed"; restore

sed -i 's/        state->motionShare -= step;/        state->motionShare = 0.0f;/' $src
run "M6 immediate back-off"; restore

perl -0pi -e 's/if \(HYD_ExecuteZeroTargetDump\(segment, state, input, output\)\) \{\n        state->motionShare = 0.0f;/if (HYD_ExecuteZeroTargetDump(segment, state, input, output)) {/' $src
run "M7 zero target keeps share"; restore

sed -i 's/        state->motionShare += step;/        state->motionShare = 1.0f;/' $src
run "M8 no ramp-in"; restore

sed -i 's/pressureInput.drivenVelocity = HYD_GetDrivenVelocity(fb);/pressureInput.drivenVelocity = 1.0e6f;/' $mc
run "M9 motion always detected"; restore

cmake --build out/build/unixgcc --target test_pressure_motion_feed test_pressure_motion_feed_closed_loop >/dev/null 2>&1
git diff --stat -- $src $mc | tail -1
