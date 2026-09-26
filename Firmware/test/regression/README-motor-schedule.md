Motor/schedule regression test (uses the same pure helpers as production):

```sh
c++ -std=c++11 -Wall -Wextra -Werror -I Firmware/src Firmware/test/regression/motor_schedule_test.cpp -o /tmp/kh-motor-schedule-test
/tmp/kh-motor-schedule-test
/tmp/kh-motor-schedule-test dst
```

Run from the repository root. This is separate from the Unity/PlatformIO suite.
It tests command rejection, pulse accounting, abort/timeout/shutdown policy,
TMC2209 shutdown versus warning bits, and civil scheduling over both DST
transitions. It cannot verify UART communication, actual rotor movement or
liquid delivery. Full embedded build and existing native tests are also required.
