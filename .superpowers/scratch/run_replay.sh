#!/bin/bash
set -e
cd ~/project/hdy-motion-light
if [ ! -d out/build/unixgcc ]; then cmake --preset unixgcc > /dev/null; fi
cmake --build out/build/unixgcc --target pressure_replay 2>&1 | tail -2
./out/build/unixgcc/pressure_replay --passes 1 --gain 21.053 --pump-limit 1700 --flow-pct 20 --ramp-ms 5 \
  --param 25=2 --param 34=3.8 --param 37=2.0 --param 11=0.6 --param 14=4.0 --param 16=0.5 \
  --param 43=46 --param 44=60 \
  .superpowers/scratch/lp_replay_in.csv > .superpowers/scratch/lp_replay_out.csv 2> .superpowers/scratch/lp_replay_err.txt
cat .superpowers/scratch/lp_replay_err.txt | head -20
