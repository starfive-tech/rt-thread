/*
 * Licensed under the GNU General Public License version 2 with exceptions. See
 * LICENSE file in the project root for full license information
 */

/** \file
 * \brief
 * Headerfile for all ethercat headers
 */

#ifndef _EC_ETHERCAT_H
#define _EC_ETHERCAT_H

#include "ethercattype.h"
#include "nicdrv.h"
#include "ethercatbase.h"
#include "ethercatmain.h"
#include "ethercatdc.h"
#include "ethercatcoe.h"
#include "ethercatfoe.h"
#include "ethercatsoe.h"
#include "ethercateoe.h"
#include "ethercatconfig.h"
#include "ethercatprint.h"
#include <rtthread.h>

extern boolean op_120;
extern rt_atomic_t op_state;
extern rt_atomic_t init_stage;

int open_ethercat_soem();
int64_t ethercat_timer(void);
#endif /* _EC_ETHERCAT_H */
