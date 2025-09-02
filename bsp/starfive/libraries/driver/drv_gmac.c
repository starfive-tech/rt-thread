#include "rtconfig.h"

#if defined(BSP_USING_GMAC)

#include "board.h"
#include "hal_gmac.h"
#include "interrupt.h"
#include "plic.h"
#include <cache.h>
#include <rtdevice.h>
#include <rtthread.h>
#include <stdio.h>

/* The `const' in roundup() prevents gcc-3.3 from calling __divdi3 */
#define roundup(x, y)                                                          \
  ({                                                                           \
    const typeof(y) __y = y;                                                   \
    (((x) + (__y - 1)) / __y) * __y;                                           \
  })
#define rounddown(x, y)                                                        \
  ({                                                                           \
    typeof(x) __x = (x);                                                       \
    __x - (__x % (y));                                                         \
  })

enum {
  GMAC_START = -1,
#if defined(BSP_USING_GMAC0)
  GMAC0_IDX,
#endif
#if defined(BSP_USING_GMAC1)
  GMAC1_IDX,
#endif
#if defined(BSP_USING_EXT_GMAC)
  GMAC_EXT_IDX,
#endif
  GMAC_CNT,
};

#define HAL_ETHERNET_MTU 1536

/* Add missing macro definition */
#define NIOCTL_GADDR 0x01

/* Private variables */
volatile gmac_handle_t dw_gmac[] = {
#if defined(BSP_USING_GMAC0)
    {
        .name = "g0",
        .id = 0,
        .parent = RT_NULL,  // 初始化为NULL
    },
#endif
#if defined(BSP_USING_GMAC1)
    {
        .name = "g1",
        .id = 1,
        .parent = RT_NULL,  // 初始化为NULL
    },
#endif
#if defined(BSP_USING_EXT_GMAC)
    {
        .name = "ge",
        .id = 2,
        .pcie_iobase = 0,
        .parent = RT_NULL,  // 初始化为NULL
    },
#endif
};

void gmac_link_change(gmac_handle_t *dev, int up) {
  if (up) {
    rt_kprintf("gmac %s link up\n", dev->name);
    if (dev->phy_dev->mode_changed) {
      dev->ops->set_speed_and_duplex(dev->priv);
      dev->phy_dev->mode_changed = 0;
    }

    dev->phy_dev->link_status = RT_TRUE;
    if (!dev->phy_dev->pcie_netcard) {
      plic_set_priority(dev->gmac_config.irq, 2);
      rt_hw_plic_irq_enable(dev->gmac_config.irq);
    }
  } else {
    rt_kprintf("gmac %s link down\n", dev->name);
    if (!dev->phy_dev->pcie_netcard)
      rt_hw_plic_irq_disable(dev->gmac_config.irq);
    dev->phy_dev->link_status = RT_FALSE;
  }
}

static void rt_hw_gmac_isr(int irq, void *arg) {
  gmac_handle_t *gmac = (gmac_handle_t *)arg;
  rt_uint32_t status_dma_reg = 0;
  int ret;

  rt_ubase_t level = rt_hw_interrupt_disable();
  ret = gmac->ops->gmac_isr(gmac->priv);
  if (ret < 0) {
    rt_kprintf("isr: tx hard_error\n");
    return;
  }

  if (ret & INT_RX) {
    // 接收中断处理
  }

  rt_hw_interrupt_enable(level);
}

void phy_link_detect(void *param) {
  unsigned short bmsr = 0;
  unsigned short link_status = 0;
  unsigned short phy_val;
  int ret = -1, i;

  while (1) {
    for (i = (GMAC_START + 1); i < GMAC_CNT; i++) {
      gmac_handle_t *gmac = (gmac_handle_t *)&dw_gmac[i];
      
      if (gmac->phy_dev && gmac->phy_dev->phy_detect_start) {
        if (gmac->phy_dev->ops && gmac->phy_dev->ops->check_link_status)
        	gmac->phy_dev->ops->check_link_status(gmac);
      }
    }
    sys_tick_sleep(RT_TICK_PER_SECOND);
  }
}

static rt_err_t dw_gmac_init(rt_device_t device) {
  gmac_handle_t *gmac = (gmac_handle_t *)device;
  char gmac_name[8] = "gmac0";
  int ret;
  RT_ASSERT(device);

  if (gmac->pcie_iobase)
    gmac->msi_handler = rt_hw_gmac_isr;
  gmac = gmac->ops->open(gmac);

  if (!gmac)
    return -RT_ERROR;

  gmac_name[4] = '0' + gmac->id;
  if (!gmac->pcie_iobase)
    rt_hw_interrupt_install(gmac->gmac_config.irq, rt_hw_gmac_isr, gmac,
                            gmac_name);

  if (gmac->phy_dev) {
    if (gmac->phy_dev->link_status)
      gmac_link_change(gmac, 1);
    gmac->phy_dev->phy_detect_start = 1;
  }

  return 0;
}

static rt_err_t dw_gmac_open(rt_device_t dev, rt_uint16_t oflag) {
  return RT_EOK;
}

static rt_err_t dw_gmac_close(rt_device_t dev) { return RT_EOK; }

static rt_ssize_t dw_gmac_read(rt_device_t dev, rt_off_t pos, void *buffer,
                               rt_size_t size) {
  rt_set_errno(-RT_ENOSYS);
  return 0;
}

static rt_ssize_t dw_gmac_write(rt_device_t dev, rt_off_t pos,
                                const void *buffer, rt_size_t size) {
  rt_set_errno(-RT_ENOSYS);
  return 0;
}

static rt_err_t dw_gmac_control(rt_device_t device, int cmd, void *args) {
  gmac_handle_t *gmac = (gmac_handle_t *)device;
  RT_ASSERT(device);

  switch (cmd) {
  case NIOCTL_GADDR:
    if (args)
      rt_memcpy(args, &gmac->gmac_config.enetaddr[0], 6);
    else
      return -RT_ERROR;
    break;
  default:
    break;
  }

  return RT_EOK;
}

static void inval_buffer_generic(void *buf, int size) {
  unsigned long start = rounddown((unsigned long)buf, 64);
  unsigned long end = roundup((unsigned long)buf + size, 64);

  invalidate_dcache_range(start, end);
}

static void get_gmac_addr_from_sharemem(gmac_handle_t *gmac, int index) {
  void *base = get_rpmsg_sharemem_base();
  const char *addr = gmac->gmac_config.enetaddr;

  if (index == 0)
    rt_memcpy(gmac->gmac_config.enetaddr, base, 6);
  else if (index == 1)
    rt_memcpy(gmac->gmac_config.enetaddr, base + 8, 6);

  /* assigned default mac address */
  if (gmac->gmac_config.enetaddr[0] == 0xff &&
      gmac->gmac_config.enetaddr[1] == 0xff) {
    gmac->gmac_config.enetaddr[0] = 0x6c;
    gmac->gmac_config.enetaddr[1] = 0xcf;
    gmac->gmac_config.enetaddr[2] = 0x39;
    gmac->gmac_config.enetaddr[3] = 0x7c;
    gmac->gmac_config.enetaddr[4] = 0xae;
    gmac->gmac_config.enetaddr[5] = 0x5d;
  }
}

int rt_hw_gmac_init_internal(void) {
  int i;
  rt_err_t ret = RT_EOK;
  rt_thread_t link_detect;
  
  for (i = (GMAC_START + 1); i < GMAC_CNT; i++) {
    gmac_handle_t *gmac = (gmac_handle_t *)&dw_gmac[i];

#if defined(BSP_USING_EXT_GMAC)
    if (i == GMAC_EXT_IDX) {
      ret = rtl_gmac_ops_init(gmac);
      if (ret < 0)
        break;
    } else
#endif
      eqos_gmac_ops_init(gmac);

    if (gmac->ops && gmac->ops->open) {
        gmac = gmac->ops->open(gmac);
        if (!gmac) {
            printf("Failed to open GMAC %d\n", i);
            continue;
        }

        if (gmac->phy_dev)
            gmac->phy_dev->phy_detect_start = 1;
        
        if (!gmac->pcie_iobase)
           rt_hw_interrupt_install(gmac->gmac_config.irq, rt_hw_gmac_isr, gmac, gmac->name);

    } else {
        printf("GMAC %d: no open function available\n", i);
        continue;
    }

    /* Create and initialize rt_device structure */
    rt_device_t dev = rt_malloc(sizeof(struct rt_device));
    if (!dev) {
      rt_kprintf("Failed to allocate device structure\n");
      continue;
    }
    
    /* Initialize device structure */
    dev->type = RT_Device_Class_Char;
    dev->init = dw_gmac_init;
    dev->open = dw_gmac_open;
    dev->close = dw_gmac_close;
    dev->read = dw_gmac_read;
    dev->write = dw_gmac_write;
    dev->control = dw_gmac_control;
    dev->user_data = gmac;
    
    /* Save to gmac structure */
    gmac->parent = dev;

#if defined(BSP_USING_EXT_GMAC)
    if (i != GMAC_EXT_IDX)
#endif
      get_gmac_addr_from_sharemem(gmac, gmac->id);

    /* Register as character device instead of network device */
    ret = rt_device_register(dev, gmac->name, RT_DEVICE_FLAG_RDWR);
    RT_ASSERT(ret == RT_EOK);
  }
  
  link_detect =
      rt_thread_create("link_detect", phy_link_detect, NULL, 4096, 13, 20);

  if (link_detect != RT_NULL) {
    rt_thread_startup(link_detect);
  } else {
    printf("link_detect thread failed\n");
  }

  return 0;
}

/**
 * @brief System-level GMAC initialization function - declared in board.h
 * @return 0 on success, negative on failure
 */
int rt_hw_gmac_init(void) {
    return rt_hw_gmac_init_internal();
}

/* New: Pure HAL layer GMAC interface functions */

/**
 * @brief Send Ethernet data packet
 * @param gmac_id GMAC device ID (0, 1, 2)
 * @param data Data buffer
 * @param len Data length
 * @return 0 on success, negative on failure
 */
int gmac_send_packet(int gmac_id, const void *data, rt_size_t len) {
    if (gmac_id < 0 || gmac_id >= GMAC_CNT) {
        return -RT_EINVAL;
    }
    
    gmac_handle_t *gmac = &dw_gmac[gmac_id];
    if (!gmac->phy_dev || !gmac->phy_dev->link_status) {
        return -RT_EBUSY;
    }
    
    if (len > HAL_ETHERNET_MTU) {
        return -RT_EINVAL;
    }
    
    /* Get send descriptor */
    void *dist;
    int ret = gmac->ops->check_descriptor(gmac->priv, &dist);
    if (ret < 0) {
        return ret;
    }
    
    /* Copy data to DMA buffer */
    rt_memcpy(dist, data, len);
    
    /* Send data */
    return gmac->ops->send(gmac->priv, len);
}

/**
 * @brief Receive Ethernet data packet
 * @param gmac_id GMAC device ID (0, 1, 2)
 * @param data Data buffer
 * @param max_len Maximum receive length
 * @param timeout Timeout (ms)
 * @return Success returns received data length, negative on failure
 */
int gmac_recv_packet(int gmac_id, void *data, rt_size_t max_len, rt_uint32_t timeout) {
    if (gmac_id < 0 || gmac_id >= GMAC_CNT) {
        return -RT_EINVAL;
    }
    
    gmac_handle_t *gmac = &dw_gmac[gmac_id];
    if (!gmac->phy_dev || !gmac->phy_dev->link_status) {
        return -RT_EBUSY;
    }
    
            /* Try to receive data */
    void *packetp;
    int pkt_len = gmac->ops->recv(gmac->priv, &packetp);
    
    if (pkt_len > 0 && pkt_len <= max_len) {
                    /* Copy data to user buffer */
        rt_memcpy(data, packetp, pkt_len);
        
                    /* Free data packet */
        gmac->ops->free_pkt(gmac->priv, packetp);
        
        return pkt_len;
    }
    
    return -RT_ERROR;
}

/**
 * @brief Get GMAC link status
 * @param gmac_id GMAC device ID (0, 1, 2)
 * @return 1 for connected, 0 for disconnected
 */
int gmac_get_link_status(int gmac_id) {
    if (gmac_id < 0 || gmac_id >= GMAC_CNT) {
        return 0;
    }
    
    gmac_handle_t *gmac = &dw_gmac[gmac_id];
    

    
    return (gmac->phy_dev && gmac->phy_dev->link_status) ? 1 : 0;
}

/**
 * @brief Get GMAC MAC address
 * @param gmac_id GMAC device ID (0, 1)
 * @param mac_addr MAC address buffer (6 bytes)
 * @return 0 on success, negative on failure
 */
int gmac_get_mac_address(int gmac_id, rt_uint8_t *mac_addr) {
    if (gmac_id < 0 || gmac_id >= GMAC_CNT || !mac_addr) {
        return -RT_EINVAL;
    }
    
    rt_memcpy(mac_addr, dw_gmac[gmac_id].gmac_config.enetaddr, 6);
    return 0;
}

/**
 * @brief Set GMAC MAC address
 * @param gmac_id GMAC device ID (0, 1)
 * @param mac_addr MAC address buffer (6 bytes)
 * @return 0 on success, negative on failure
 */
int gmac_set_mac_address(int gmac_id, const rt_uint8_t *mac_addr) {
    if (gmac_id < 0 || gmac_id >= GMAC_CNT || !mac_addr) {
        return -RT_EINVAL;
    }
    
    gmac_handle_t *gmac = &dw_gmac[gmac_id];
    if (gmac->ops && gmac->ops->open) {
        /* If device is opened, use HAL layer interface to set MAC address */
        return gmac_set_macaddr(gmac, mac_addr);
    } else {
        /* If device is not opened, set directly */
        rt_memcpy(gmac->gmac_config.enetaddr, mac_addr, 6);
        return 0;
    }
}

/**
 * @brief Wait for GMAC link to be connected
 * @param gmac_id GMAC device ID (0, 1)
 * @param timeout Timeout (ms)
 * @return 0 on success, negative on failure
 */
int gmac_wait_link_up(int gmac_id, rt_uint32_t timeout) {
    if (gmac_id < 0 || gmac_id >= GMAC_CNT) {
        return -RT_EINVAL;
    }
    
    gmac_handle_t *gmac = &dw_gmac[gmac_id];
    rt_uint32_t start_time = rt_tick_get();
    
    while (!gmac->phy_dev || !gmac->phy_dev->link_status) {
        if (timeout != RT_WAITING_FOREVER) {
            if ((rt_tick_get() - start_time) * (1000 / RT_TICK_PER_SECOND) > timeout) {
                return -RT_ETIMEOUT;
            }
        }
        rt_thread_mdelay(10); /* Check every 10ms */
    }
    
    return 0;
}

/**
 * @brief Check if GMAC is ready
 * @param gmac_id GMAC device ID (0, 1, 2)
 * @return 1 for ready, 0 for not ready
 */
int gmac_is_ready(int gmac_id) {
    if (gmac_id < 0 || gmac_id >= GMAC_CNT) {
        return 0;
    }
    
    gmac_handle_t *gmac = &dw_gmac[gmac_id];
    return (gmac->phy_dev && gmac->phy_dev->link_status && gmac->ops) ? 1 : 0;
}

#endif /* HAL_GMAC_ENABLED */
