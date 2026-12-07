cd ~/project/hdy-motion-light
echo '#include "motion_control.h"' > /tmp/padded.c
echo 'int x = sizeof(HYD_MotionControlFB);' >> /tmp/padded.c
gcc -std=c99 -fshort-enums -Wpadded -Iinclude -Iinclude/matiec/lib/C -c /tmp/padded.c -o /tmp/padded.o 2>&1 | grep -E "motion_control.h|pressure_controller.h|common_types.h" | grep -v "note:" | sed 's#.*/include/##'
