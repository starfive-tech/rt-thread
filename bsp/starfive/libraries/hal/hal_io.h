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

#define BIT(n)		(1UL << (n))


#if 0
#define SYS_IO_TRACE_NONE   (0)
#define SYS_IO_TRACE_READ   (1<<0)
#define SYS_IO_TRACE_WRITE  (1<<1)

#define SYS_CACHELINE_SIZE   64

#define RISCV_FENCE(p, s) \
    __asm__ __volatile__ ("fence " #p "," #s : : : "memory")

/* These barriers need to enforce ordering on both devices or memory. */
#define mb()         RISCV_FENCE(iorw,iorw)
#define rmb()        RISCV_FENCE(ir,ir)
#define wmb()        RISCV_FENCE(ow,ow)

extern int __sys_io_trace;

static inline void sys_set_io_trace(int flags)
{
    __sys_io_trace = flags;
}

static inline void sys_set_io_trace_message(int flags, const char *msg)
{
    if (msg) {
        printf("\n---- trace io: %s ----\n", msg);
    }
    sys_set_io_trace(flags);
}

static inline uint64_t sys_to_sysport(uint64_t addr)
{
    return ((addr) >= DDR_MEMPORT_START && (addr) <= DDR_MEMPORT_END  ?  ((addr) + (DDR_SYSPORT_START - DDR_MEMPORT_START))  :  (addr));
}

static inline uint64_t sys_to_memport(uint64_t addr)
{
    return ((addr) >= DDR_SYSPORT_START && (addr) <= DDR_SYSPORT_END  ?  ((addr) - (DDR_SYSPORT_START - DDR_MEMPORT_START))  :  (addr));
}

/*FIXME:implement this function when need flush cache*/
static inline int sys_flush(uint64_t start, uint64_t len)
{
    if(start >= DDR_MEMPORT_START && start <= DDR_MEMPORT_END)
    {
        unsigned long line = start;
        while(line < (start + len))
        {
            *(unsigned long *)0x2010200 = line;
            __asm__ __volatile__ ("fence.i");         // FENCE
            line += SYS_CACHELINE_SIZE;
        }
    }
    return 0;
}
#endif

#endif /* __HAL_IO_H__ */
