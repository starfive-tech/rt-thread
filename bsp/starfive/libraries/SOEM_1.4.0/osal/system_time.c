#include "system_time.h"
#include <ktime.h>
#include <stdint.h>

int get_cur_system(struct timeval *tv) {

  struct timeval cur_time;
  rt_ktime_boottime_get_us(&cur_time);

  tv->tv_sec = cur_time.tv_sec;
  tv->tv_usec = cur_time.tv_usec;

  return 0;
}
