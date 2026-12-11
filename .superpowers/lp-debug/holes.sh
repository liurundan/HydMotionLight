cd ~/project/hdy-motion-light
printf '#include "motion_control.h"\nHYD_MotionControlFB g_fb;\nint main(void){return (int)sizeof(g_fb);}\n' > /tmp/holes.c
gcc -g -std=c99 -fshort-enums -Iinclude -Iinclude/matiec/lib/C /tmp/holes.c -o /tmp/holes || exit 1
which gdb || echo "no gdb"
gdb -batch -ex 'ptype /o HYD_MotionControlFB' /tmp/holes > /tmp/holes.txt 2>&1
wc -l /tmp/holes.txt
grep -nE "byte hole" /tmp/holes.txt | head -40
