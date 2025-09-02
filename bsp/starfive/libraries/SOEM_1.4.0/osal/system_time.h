#ifndef __SYSTEM_TIME_H

#define __SYSTEM_TIME_H

#include <stdint.h>
#include <sys/time.h>
#include <time.h>

int get_cur_system(struct timeval *tv);

#endif
