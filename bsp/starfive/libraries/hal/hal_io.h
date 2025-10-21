/**
 ******************************************************************************
 * @copyright Copyright (c) 2020 StarFive Technology Co.,Ltd.
 * @file hal_io.h
 * @author StarFive SW Team
 * @brief
 ******************************************************************************
 */
#ifndef __HAL_IO_H__
#define __HAL_IO_H__

#define __I	volatile const	/* Defines 'read only' permissions */
#define __O	volatile	/* Defines 'write only' permissions */
#define __IO	volatile	/* Defines 'read / write' permissions */

#define HAL_BIT(pos)		(1U << (pos))

#define rounddown(x, y) (				\
{							\
	typeof(x) __x = (x);				\
	__x - (__x % (y));				\
}							\
)

#define uswap_32(x) \
	((((x) & 0xff000000) >> 24) | \
	 (((x) & 0x00ff0000) >>  8) | \
	 (((x) & 0x0000ff00) <<  8) | \
	 (((x) & 0x000000ff) << 24))

#define cpu_to_be32(x)		uswap_32(x)

/*
static inline uint8_t __raw_readb(const volatile void *addr)
{
    uint8_t val;

    asm volatile("lb %0, 0(%1)"
                 : "=r"(val)
                 : "r"(addr));
    return val;
}

static inline uint16_t __raw_readw(const volatile void *addr)
{
    uint16_t val;

    asm volatile("lh %0, 0(%1)"
                 : "=r"(val)
                 : "r"(addr));
    return val;
}

static inline uint32_t __raw_readl(const volatile void *addr)
{
    uint32_t val;

    asm volatile("lw %0, 0(%1)"
                 : "=r"(val)
                 : "r"(addr));
    return val;
}

static inline void __raw_writeb(uint8_t val, volatile void *addr)
{
    asm volatile("sb %0, 0(%1)"
                 :
                 : "r"(val), "r"(addr));
}

static inline void __raw_writew(uint16_t val, volatile void *addr)
{
    asm volatile("sh %0, 0(%1)"
                 :
                 : "r"(val), "r"(addr));
}

static inline void __raw_writel(uint32_t val, volatile void *addr)
{
    asm volatile("sw %0, 0(%1)"
                 :
                 : "r"(val), "r"(addr));
}

#define sys_readb(c)    (__raw_readb((const volatile void *)c))
#define sys_readw(c)    (__raw_readw((const volatile void *)c))
#define sys_readl(c)    (__raw_readl((const volatile void *)c))

#define sys_writeb(v,c) (__raw_writeb((v),((void *)c)))
#define sys_writew(v,c) (__raw_writew((v),((void *)c)))
#define sys_writel(v,c) (__raw_writel((v),((void *)c)))
#define sys_modl(c, m, v) (__raw_writel(((__raw_readl((void *)c) & ~(m)) | ((v) & (m))), ((void *)c)))

#define sys_clrbits(addr, clear) \
    sys_writel(sys_readl(addr) & ~(clear), addr)

#define sys_setbits(addr, set) \
    sys_writel(sys_readl(addr) | (set), addr)

#define sys_clrsetbits(addr, clear, set) \
    sys_writel((sys_readl(addr) & ~(clear)) | (set), addr)
*/


#endif /* __HAL_IO_H__ */
