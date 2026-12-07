cd ~/project/hdy-motion-light
build() {  # $1 = include root, $2 = library
  gcc -std=c99 -O1 -I.superpowers/lp-debug -I$1/include -I$1/include/matiec/lib/C .superpowers/lp-debug/lp_replay.c $2 -lm -o /tmp/lp_replay
}
echo "=== working tree"
build . out/build/unixgcc/libHydroMotionLib.a && /tmp/lp_replay
