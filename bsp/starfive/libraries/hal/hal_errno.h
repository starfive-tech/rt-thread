/**
 ******************************************************************************
 * @copyright Copyright (c) 2020 StarFive Technology Co.,Ltd.
 * @file hal_io.h
 * @author StarFive SW Team
 * @brief
 ******************************************************************************
 */
#ifndef __HAL_ERRNO_H__
#define __HAL_ERRNO_H__

#ifndef EINTR
#define EINTR		4      /* Interrupted system call */
#endif

#ifndef EIO
#define EIO		5      /* I/O error */
#endif

#ifndef ENOMEM
#define ENOMEM		12      /* Out of memory */
#endif

#ifndef EINVAL
#define EINVAL		22      /* Invalid argument */
#endif

#ifndef ENOTSUPP
#define ENOTSUPP	524     /* Operation is not supported */
#endif

#ifndef ETIMEDOUT
#define ETIMEDOUT	110
#endif

#endif /* __HAL_ERRNO_H__ */
