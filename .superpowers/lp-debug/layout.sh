cd ~/project/hdy-motion-light
echo "== current"
gcc -std=c99 -fshort-enums -Iinclude -Iinclude/matiec/lib/C .superpowers/lp-debug/layout.c -o /tmp/layout_cur && /tmp/layout_cur
rm -rf /tmp/base_tree && mkdir -p /tmp/base_tree && git archive HEAD include | tar -x -C /tmp/base_tree
echo "== HEAD"
gcc -std=c99 -fshort-enums -I/tmp/base_tree/include -I/tmp/base_tree/include/matiec/lib/C .superpowers/lp-debug/layout.c -o /tmp/layout_base && /tmp/layout_base
