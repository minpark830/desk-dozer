/* 100 Hz system tick. main.c runs it on TCB0 and owns the counter. */
#ifndef TIMEBASE_H
#define TIMEBASE_H

#include <stdint.h>

// Ticks per second. One tick is one centisecond, hence the _cs suffix on tick counts.
#define TIMEBASE_HZ 100UL

// Returns the tick count. It wraps after 655.36 s, so compare two readings by unsigned subtraction.
uint16_t read_time_cs(void);

#endif
