cd ~/project/hdy-motion-light
cp .superpowers/lp-debug/sz.c /tmp/sz.c
echo -n "short-enums: "; gcc -std=c99 -fshort-enums -Iinclude -Iinclude/matiec/lib/C /tmp/sz.c -o /tmp/sz && /tmp/sz
echo -n "host:        "; gcc -std=c99 -Iinclude -Iinclude/matiec/lib/C /tmp/sz.c -o /tmp/sz && /tmp/sz
rm -rf /tmp/base_tree && mkdir -p /tmp/base_tree && git archive HEAD include | tar -x -C /tmp/base_tree
echo -n "HEAD host:   "; gcc -std=c99 -I/tmp/base_tree/include -I/tmp/base_tree/include/matiec/lib/C /tmp/sz.c -o /tmp/sz && /tmp/sz
