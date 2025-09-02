
/** \file
 * \brief
 * Headerfile for oshw.c
 */

#ifndef _oshw_
#define _oshw_

#include "ethercattype.h"
#include "nicdrv.h"
#include "ethercatmain.h"

#ifndef htons
#define htons(x) ((((x)&0xff) << 8) | (((x)&0xff00) >> 8))
#endif

#ifndef ntohs
#define ntohs(x) htons(x)
#endif

#ifndef htonl
#define htonl(x) ((((x) & 0xff) << 24) |    \
                  (((x) & 0xff00) << 8) |   \
                  (((x) & 0xff0000) >> 8) | \
                  (((x) & 0xff000000) >> 24))
#endif

uint16 oshw_htons(uint16 host);
uint16 oshw_ntohs(uint16 network);

ec_adaptert *oshw_find_adapters(void);
void oshw_free_adapters(ec_adaptert *adapter);

#endif
