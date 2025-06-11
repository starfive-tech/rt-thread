
//#if defined(BSP_USING_CAN)

#include <rtthread.h>
#include <rtdevice.h>

#include "drv_can.h"

/* Private Define ---------------------------------------------------------------*/
#define IS_CAN_STDID(STDID)   ((STDID) <= 0x7FFU)
#define IS_CAN_EXTID(EXTID)   ((EXTID) <= 0x1FFFFFFFU)
#define IS_CAN_DLC(DLC)       ((DLC) <= 8U)

/* Default config for serial_configure structure */
#define IPMS_CANFD_CONFIG_DEFAULT                  \
{                                              \
    CAN500kBaud,           /* 500k bits/s       */ \
    RT_CANMSG_BOX_SZ,    /* message box max size */ \
    RT_CANSND_BOX_NUM,   /* message box number   */ \
    RT_CAN_MODE_NORMAL,  /* Normal mode     */ \
    0,                   /* privmode        */ \
    0,                   /* reserved        */ \
    100,                 /* Timeout Tick    */ \
}

enum {
	CANFD_START = -1,
#if defined(BSP_USING_CAN0)
	CAN0_IDX,
#endif
#if defined(BSP_USING_CAN1)
	CAN1_IDX,
#endif
	CANFD_CNT
};


/* Private functions ------------------------------------------------------------*/
static rt_err_t canfd_configure(struct rt_can_device *can, struct can_configure *cfg);
static rt_err_t canfd_control(struct rt_can_device *can, int cmd, void *arg);
static rt_ssize_t canfd_sendmsg(struct rt_can_device *can, const void *buf, rt_uint32_t boxno);
static rt_ssize_t canfd_recvmsg(struct rt_can_device *can, void *buf, rt_uint32_t boxno);

static struct starfive_can cans_inst[] = {
#if defined(BSP_USING_CAN0)
	{
		.name = "can0",
		.can_handle.index = 0,
	},
#endif
#if defined(BSP_USING_CAN1)
	{
		.name = "can1",
		.can_handle.index = 1,
	},
#endif
};

/* Public functions ------------------------------------------------------------*/

/* Private variables ------------------------------------------------------------*/
static const struct rt_can_ops canfd_ops =
{
	.configure = canfd_configure,
	.control = canfd_control,
	.sendmsg = canfd_sendmsg,
	.recvmsg = canfd_recvmsg,
};

static const struct can_configure ipms_canfd_default_config = IPMS_CANFD_CONFIG_DEFAULT;

/* Interrupt Handle Function  ----------------------------------------------------*/
static void canfd_isr(int vector, void *param)
{
	/* Get base address of can_handle register */
	struct starfive_can *can = (struct starfive_can *)param;
	struct hal_canfd  *can_handle = &can->can_handle;
	rt_uint32_t status;

	rt_interrupt_enter();

	status = canfd_interrupt(can_handle->priv);
	//rt_kprintf("canfd_isr: 0x%x\n", status);
	if (status & CAN_TX_DONE) {
		//rt_kprintf("canfd_isr: tx done\n");
		rt_hw_can_isr(&can->can_dev, RT_CAN_EVENT_TX_DONE);
	}

	if (status & CAN_RX_IND) {
		//rt_kprintf("canfd_isr: rx done\n");
		rt_hw_can_isr(&can->can_dev, RT_CAN_EVENT_RX_IND);
	}

	if (status & CAN_RX_OVERFLOW)
		rt_hw_can_isr(&can->can_dev, RT_CAN_EVENT_RXOF_IND);

	if (status & CAN_ERROR)
		rt_hw_can_isr(&can->can_dev, RT_CAN_EVENT_TX_FAIL);

	rt_interrupt_leave();
}

static void ipms_canfd_ie(struct starfive_can *can)
{
}

static rt_err_t canfd_configure(struct rt_can_device *dev, struct can_configure *cfg)
{
	struct starfive_can *can;
	int ctrlmode = 0;
	int ret;

	RT_ASSERT(dev);
	RT_ASSERT(cfg);

	can = (struct starfive_can *)dev->parent.user_data;

	switch (cfg->mode) {
	case RT_CAN_MODE_NORMAL:    // Normal
		break;
	case RT_CAN_MODE_LOOPBACK:  // Test - Internal loopback
		ctrlmode |= CAN_CTRLMODE_LOOPBACK;
		break;
	default:
		rt_kprintf("Unsupported Operating mode\n");
		return RT_ERROR;
	}

	ret = hal_can_init(&can->can_handle, ctrlmode);
	if (ret)
		return -RT_ERROR;

	return RT_EOK;
}

static rt_err_t canfd_control(struct rt_can_device *dev, int cmd, void *arg)
{
	unsigned long argval = (unsigned long)arg;
	struct starfive_can *can;

	RT_ASSERT(dev);
	can = (struct starfive_can *)dev->parent.user_data;

	switch (cmd) {
	case RT_DEVICE_CTRL_SET_INT:
		can->can_handle.int_flag |= argval;
		break;
	case RT_DEVICE_CTRL_CLR_INT:
		can->can_handle.int_flag &= ~argval;
		break;
	case RT_CAN_CMD_SET_MODE:
		if ((argval == RT_CAN_MODE_NORMAL) ||
			//(argval == RT_CAN_MODE_LISTEN) ||
			(argval == RT_CAN_MODE_LOOPBACK))
			//(argval == RT_CAN_MODE_LOOPBACKANLISTEN)
		{
			if (argval != dev->config.mode) {
				dev->config.mode = argval;
				return canfd_configure(dev, &dev->config);
			}
		} else {
			return -(RT_ERROR);
		}
		break;

	case RT_CAN_CMD_SET_BAUD:
		if ((argval == CAN1MBaud) ||
			(argval == CAN800kBaud) ||
			(argval == CAN500kBaud) ||
			(argval == CAN250kBaud) ||
			(argval == CAN125kBaud) ||
			(argval == CAN100kBaud) ||
			(argval == CAN50kBaud) ||
			(argval == CAN20kBaud) ||
			(argval == CAN10kBaud)) {
			if (argval != dev->config.baud_rate) {
				dev->config.baud_rate = argval;
				can->can_handle.baudrate = argval;
				//return ipms_canfd_configure(can, &can->config);
			}
		} else {
			return -(RT_ERROR);
		}
		break;

	case RT_CAN_CMD_GET_STATUS:
		break;

	default:
        	return -(RT_EINVAL);
	}

	return RT_EOK;
}

static rt_ssize_t canfd_sendmsg(struct rt_can_device *dev, const void *buf, rt_uint32_t boxno)
{
	struct starfive_can *can;
	int ret = RT_EOK;

	RT_ASSERT(dev);
	RT_ASSERT(buf);
	can = (struct starfive_can *)dev->parent.user_data;

	ret = hal_can_send(&can->can_handle, buf, 0);
	if (ret <  0)
		return (rt_ssize_t)-RT_ERROR;

	return (rt_ssize_t)RT_EOK;
}

static rt_ssize_t canfd_recvmsg(struct rt_can_device *dev, void *buf, rt_uint32_t boxno)
{
	struct starfive_can *can;
	int ret = RT_EOK;

	RT_ASSERT(dev);
	RT_ASSERT(buf);
	can = (struct starfive_can *)dev->parent.user_data;

	ret = hal_can_recv(&can->can_handle, buf);
	if (ret <  0)
		return (rt_ssize_t)-RT_ERROR;

	return (rt_ssize_t)RT_EOK;
}

/**
 * Hardware CAN Initialization
 */
static int can_init(struct starfive_can *can)
{
	rt_err_t ret = RT_EOK;

	/* Register can device */
	ret = rt_hw_can_register(&can->can_dev, can->name, &canfd_ops, can);
	if (ret)
		return -RT_ERROR;

	/* Register ISR. */
	rt_hw_interrupt_install(can->can_handle.irq, canfd_isr, (void *)can, can->name);

	/* Unmask interrupt. */
	rt_hw_interrupt_umask(can->can_handle.irq);
	return ret;
}

int rt_hw_can_init(void)
{
	int i;
	rt_err_t ret = RT_EOK;

	for (i = (CANFD_START + 1); i < CANFD_CNT; i++) {
		can_plat_init(&cans_inst[i]);
		cans_inst[i].can_dev.config = ipms_canfd_default_config;

#ifdef RT_CAN_USING_HDR
		cans_inst[i].can_dev.config.maxhdr = RT_CANMSG_BOX_SZ;
#endif

		ret = can_init(&cans_inst[i]);
	}

	return (int)ret;
}
//#endif
