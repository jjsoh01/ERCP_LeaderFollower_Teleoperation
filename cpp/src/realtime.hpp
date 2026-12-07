#pragma once
// Linux: SCHED_FIFO priority for this process (threads started later, like the SDK's
// state/command threads, inherit it), optional CPU pin, memory lock.
// Call before connecting to the robot. prio <= 0: off. cpu < 0: no pin.
void setup_realtime(int prio = 80, int cpu = -1);
