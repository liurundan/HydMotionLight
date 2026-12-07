cd ~/project/hdy-motion-light
rm -rf /tmp/head_tree && mkdir -p /tmp/head_tree && git archive HEAD src include | tar -x -C /tmp/head_tree
# Build HEAD's core library sources directly (no CMake), same flags for both trees.
build_lib() {  # $1 = tree root, $2 = output archive
  rm -rf /tmp/objs && mkdir -p /tmp/objs
  for f in $(find $1/src -name '*.c' -not -path "*/sim/*"); do
    gcc -std=c99 -O1 -c -I$1/include -I$1/include/matiec/lib/C $f -o /tmp/objs/$(echo $f | tr '/' '_').o 2>/dev/null || echo "compile failed: $f"
  done
  ar rcs $2 /tmp/objs/*.o || echo "ar failed for $1"
}
build_lib /tmp/head_tree /tmp/libhead.a
build_lib "$PWD" /tmp/libcur.a
gcc -std=c99 -O1 -I.superpowers/lp-debug -I/tmp/head_tree/include -I/tmp/head_tree/include/matiec/lib/C .superpowers/lp-debug/lp_replay.c /tmp/libhead.a -lm -o /tmp/lp_head
gcc -std=c99 -O1 -I.superpowers/lp-debug -Iinclude -Iinclude/matiec/lib/C .superpowers/lp-debug/lp_replay.c /tmp/libcur.a -lm -o /tmp/lp_cur
LP_DUMP=1 /tmp/lp_head > /tmp/lp_head.txt; LP_DUMP=1 /tmp/lp_cur > /tmp/lp_cur.txt
wc -l /tmp/lp_head.txt /tmp/lp_cur.txt
if cmp -s /tmp/lp_head.txt /tmp/lp_cur.txt; then echo "IDENTICAL: 45 = 0 replay (pump speed + debug slot 2) matches HEAD"; else diff /tmp/lp_head.txt /tmp/lp_cur.txt | head; fi
