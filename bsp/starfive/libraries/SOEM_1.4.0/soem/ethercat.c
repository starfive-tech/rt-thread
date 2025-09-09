/** \file
 * \brief Example code for Simple Open EtherCAT master
 *
 * Usage : red_test [ifname1] [ifname2] [cycletime]
 * ifname is NIC interface, f.e. eth0
 * cycletime in us, f.e. 500
 *
 * This is a redundancy test.
 *
 * (c)Arthur Ketels 2008
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h> 

#include <math.h>
#include <string.h>

#include "board.h"
#include "drv_gmac.h"
#include "drv_timer.h"
#include "ethercat.h"
#include "ethercatmain.h"
#include "rtdef.h"
#include <rtdevice.h>
#include "hal_timer.h"

#define NSEC_PER_SEC 1000000000
#define EC_TIMEOUTMON 500
#define TIMER_CLK 24000000UL

#define HWTIMER_DEV_NAME "timer0"
#define TIMER_US_TO_COUNT(usec) (usec * (TIMER_CLK / 1000000))

static rt_thread_t ethercat_init_thread = RT_NULL;
rt_atomic_t init_stage = 0; // 原子类型 初始化阶段
rt_atomic_t op_state = 0;   // 原子类型 op状态

static rt_err_t timeout_cb(rt_device_t dev, rt_size_t size)
{
	int64_t off_time = ethercat_timer();
    uint32_t usec = TIMER_US_TO_COUNT(1000 + off_time / 1000); // 1 ms + 偏移时间
    rt_hwtimerval_t timeout_s;

    timeout_s.sec = 0;          /* 秒 */
    timeout_s.usec = usec;     /* 微秒 */
	if (rt_device_write(dev, 0, &timeout_s, sizeof(timeout_s)) != sizeof(timeout_s)) {
		rt_kprintf("set timeout value failed\n");
		return RT_ERROR;
	}

	return RT_EOK;
}

// 写入值
void set_shared_i16(rt_atomic_t* rt_atomic, rt_int16_t value)
{
    rt_atomic_store(rt_atomic, (rt_atomic_t)value);
}

// 读取值
rt_int16_t get_shared_i16(rt_atomic_t* rt_atomic)
{
    return (rt_int16_t)rt_atomic_load(rt_atomic);
}

int timer_start1(void)
{
    int i;
    rt_err_t ret = RT_EOK;
    rt_hwtimerval_t timeout_s;    /* 定时器超时值 */
    rt_device_t hw_dev = RT_NULL; /* 定时器设备句柄 */
    rt_hwtimer_mode_t mode;       /* 定时器模式 */

    /* 查找定时器设备 */
    hw_dev = rt_device_find(HWTIMER_DEV_NAME);

    if (hw_dev == RT_NULL)
    {
        rt_kprintf("hwtimer sample run failed! can't find %s device!\n",
                   HWTIMER_DEV_NAME);
        return RT_ERROR;
    }

    /* 以读写方式打开设备 */
    ret = rt_device_open(hw_dev, RT_DEVICE_OFLAG_RDWR);
    if (ret != RT_EOK)
    {
        rt_kprintf("open %s device failed!\n", HWTIMER_DEV_NAME);
        return ret;
    }

    /* 设置超时回调函数 */
    rt_device_set_rx_indicate(hw_dev, timeout_cb);

    /* 设置模式为周期性定时器（若未设置，默认是HWTIMER_MODE_ONESHOT）*/
    mode = HWTIMER_MODE_PERIOD; // HWTIMER_MODE_ONESHOT;	//HWTIMER_MODE_PERIOD;
    ret = rt_device_control(hw_dev, HWTIMER_CTRL_MODE_SET, &mode);
    if (ret != RT_EOK)
    {
        rt_kprintf("set mode failed! ret is :%d\n", ret);
        return ret;
    }

    /* 设置定时器超时值为5s并启动定时器 */
    timeout_s.sec = 0;     /* 秒 */
    timeout_s.usec = 1000; /* 微秒 */
    if (rt_device_write(hw_dev, 0, &timeout_s, sizeof(timeout_s)) !=
        sizeof(timeout_s))
    {
        rt_kprintf("set timeout value failed\n");
        return RT_ERROR;
    }
}

char IOmap[1024];

int dorun = 0;
int deltat, tmax = 0;
int64 toff, gl_delta;
int DCdiff;
int os;
uint8 ob;
uint16 ob2;
uint8* digout = 0;
int expectedWKC;
boolean needlf;
volatile int wkc;
boolean inOP;
uint8 currentgroup = 0;

/* PI calculation to get linux time synced to DC time */
void ec_sync(int64 reftime, int64 cycletime, int64* offsettime)
{
    static int64 integral = 0;
    int64 delta;
    /* set linux sync point 50us later than DC sync, just as example */
    delta = (reftime - 50000) % cycletime;
    if (delta > (cycletime / 2))
    {
        delta = delta - cycletime;
    }
    if (delta > 0)
    {
        integral++;
    }
    if (delta < 0)
    {
        integral--;
    }
    *offsettime = -(delta / 100) - (integral / 20);
    gl_delta = delta;
}

/* 定时器超时回调函数 */
int64_t ethercat_timer(void)
{
    int64_t off_time;
    get_shared_i16(&init_stage);

    switch (init_stage)
    {
        case 0:

            break;

        case 1:
            ec_send_processdata_to_op();
            ec_receive_processdata(EC_TIMEOUTRET);
            break;

        case 2:
            ec_send_processdata();

            ec_receive_processdata(EC_TIMEOUTRET);
            break;
    }

    ec_sync(ec_DCtime, 1000 * 1000, &off_time);
    return off_time;
}

int Servosetup(uint16 slave)
{
    int retval;
    uint16 u16val;
    uint8 u8val;
    uint32 u32val;
    retval = 0;

    u8val = 0;
    retval += ec_SDOwrite(slave, 0x1c12, 0x00, FALSE, sizeof(u8val), &u8val,
                          EC_TIMEOUTRXM);
    u8val = 0;
    retval += ec_SDOwrite(slave, 0x1600, 0x00, FALSE, sizeof(u8val), &u8val,
                          EC_TIMEOUTRXM);

    u32val = 0x60400010; // con_word
    retval += ec_SDOwrite(slave, 0x1600, 0x01, FALSE, sizeof(u32val), &u32val,
                          EC_TIMEOUTRXM);
    u32val = 0x60600008; // set_mode
    retval += ec_SDOwrite(slave, 0x1600, 0x02, FALSE, sizeof(u32val), &u32val,
                          EC_TIMEOUTRXM);
    u32val = 0x607a0020; // tar_pos
    retval += ec_SDOwrite(slave, 0x1600, 0x03, FALSE, sizeof(u32val), &u32val,
                          EC_TIMEOUTRXM);

    u8val = 3;
    retval += ec_SDOwrite(slave, 0x1600, 0x00, FALSE, sizeof(u8val), &u8val,
                          EC_TIMEOUTRXM);
    u16val = 0x1600;
    retval += ec_SDOwrite(slave, 0x1c12, 0x01, FALSE, sizeof(u16val), &u16val,
                          EC_TIMEOUTRXM);
    u8val = 1;
    retval += ec_SDOwrite(slave, 0x1c12, 0x00, FALSE, sizeof(u8val), &u8val,
                          EC_TIMEOUTRXM);

    u8val = 0;
    retval += ec_SDOwrite(slave, 0x1c13, 0x00, FALSE, sizeof(u8val), &u8val,
                          EC_TIMEOUTRXM);
    u8val = 0;
    retval += ec_SDOwrite(slave, 0x1a00, 0x00, FALSE, sizeof(u8val), &u8val,
                          EC_TIMEOUTRXM);

    u32val = 0x60410010; // sta_word
    retval += ec_SDOwrite(slave, 0x1a00, 0x01, FALSE, sizeof(u32val), &u32val,
                          EC_TIMEOUTRXM);
    u32val = 0x60610008; // dis_mode
    retval += ec_SDOwrite(slave, 0x1a00, 0x02, FALSE, sizeof(u32val), &u32val,
                          EC_TIMEOUTRXM);
    u32val = 0x60640020; // feed_pos
    retval += ec_SDOwrite(slave, 0x1a00, 0x03, FALSE, sizeof(u32val), &u32val,
                          EC_TIMEOUTRXM);
    u32val = 0x603f0010; // error_word
    retval += ec_SDOwrite(slave, 0x1a00, 0x04, FALSE, sizeof(u32val), &u32val,
                          EC_TIMEOUTRXM);

    u8val = 4;
    retval += ec_SDOwrite(slave, 0x1a00, 0x00, FALSE, sizeof(u8val), &u8val,
                          EC_TIMEOUTRXM);

    u16val = 0x1a00;
    retval += ec_SDOwrite(slave, 0x1c13, 0x01, FALSE, sizeof(u16val), &u16val,
                          EC_TIMEOUTRXM);
    u8val = 1;
    retval += ec_SDOwrite(slave, 0x1c13, 0x00, FALSE, sizeof(u8val), &u8val,
                          EC_TIMEOUTRXM);

    // op mode 8-csp
    u8val = 8;
    retval += ec_SDOwrite(slave, 0x6060, 0x00, FALSE, sizeof(u8val), &u8val,
                          EC_TIMEOUTRXM);

    // 急停后状态为quick_stop
    u16val = 5;
    retval += ec_SDOwrite(slave, 0x605a, 0x00, FALSE, sizeof(u16val), &u16val,
                          EC_TIMEOUTRXM);

    // 减速停止模式选择
    u16val = 1;
    retval += ec_SDOwrite(slave, 0x605b, 0x00, FALSE, sizeof(u16val), &u16val,
                          EC_TIMEOUTRXM);

    // 断使能选择急停
    u16val = 0;
    retval += ec_SDOwrite(slave, 0x605c, 0x00, FALSE, sizeof(u16val), &u16val,
                          EC_TIMEOUTRXM);

    return 1;
}

void ect_init(void)
{
    int slave_num = 0, slc, cnt, j;
    char* eth0 = "eth0";
    ec_init(eth0);
    printf("ec_init on %s succeeded.\n", eth0);

    while (0 == slave_num)
    {
        printf("ec_send_to_init\n");
        slave_num = ec_send_to_init();
        printf("slave_num:%d\n", slave_num);
    }
    ec_config_init(FALSE);

    for (slc = 1; slc <= ec_slavecount; slc++)
    {
        EC_PRINT("Found %s at position %d\r\n", ec_slave[slc].name, slc);

        ec_slave[slc].PO2SOconfig = Servosetup; // 同步位置模式PDO配置
    }
    for (slc = 1; slc <= ec_slavecount; slc++)
    {
        ec_dcsync0(slc, FALSE, 1000 * 1000,
                   1000 * 1000 * 0.5); // 1000us转纳秒，同步偏移采用0.3倍同步周期
    }

    ec_configdc();

    for (slc = 1; slc <= ec_slavecount; slc++)
    {
        ec_dcsync0(slc, TRUE, 1000 * 1000,
                   1000 * 1000 * 0.5); // 1000us转纳秒，同步偏移采用0.3倍同步周期
    }

    ec_config_map(&IOmap);

    ec_send_to_safe_op();
    printf("Slaves mapped, state to SAFE_OP.\r\n");

    /* Print som information on the mapped network */
    for (cnt = 1; cnt <= ec_slavecount; cnt++)
    {
        printf("\r\nSlave:%d\n Name:%s\r\n Output size: %dbits\r\n Input size: "
               "%dbits\r\n State: %d\r\n Delay: %d[ns]\r\n Has DC: %d\r\n",
               cnt, ec_slave[cnt].name, ec_slave[cnt].Obits, ec_slave[cnt].Ibits,
               ec_slave[cnt].state, ec_slave[cnt].pdelay, ec_slave[cnt].hasdc);
        printf(" Configured address: %x\r\n", ec_slave[cnt].configadr);
        printf(" Outputs address: %x\r\n", ec_slave[cnt].outputs);
        printf(" Inputs address: %x\r\n", ec_slave[cnt].inputs);

        for (j = 0; j < ec_slave[cnt].FMMUunused; j++)
        {
            printf(
                " FMMU%1d Ls:%x Ll:%4d Lsb:%d Leb:%d Ps:%x Psb:%d Ty:%x Act:%x\r\n",
                j, (int)ec_slave[cnt].FMMU[j].LogStart,
                ec_slave[cnt].FMMU[j].LogLength, ec_slave[cnt].FMMU[j].LogStartbit,
                ec_slave[cnt].FMMU[j].LogEndbit, ec_slave[cnt].FMMU[j].PhysStart,
                ec_slave[cnt].FMMU[j].PhysStartBit, ec_slave[cnt].FMMU[j].FMMUtype,
                ec_slave[cnt].FMMU[j].FMMUactive);
        }
        printf(" FMMUfunc 0:%d 1:%d 2:%d 3:%d\r\n", ec_slave[cnt].FMMU0func,
               ec_slave[cnt].FMMU2func, ec_slave[cnt].FMMU2func,
               ec_slave[cnt].FMMU3func);
    }
    printf("Request operational state for all slaves\r\n");
    timer_start1();

    set_shared_i16(&init_stage, 1);

    ec_slave[0].state = EC_STATE_OPERATIONAL;

    while (get_shared_i16(&op_state) != EC_STATE_OPERATIONAL)
    {
        sys_tick_sleep(RT_TICK_PER_SECOND);
    }

    set_shared_i16(&init_stage, 2);

    printf("Operational state reached for all slaves.\n");
}

/* 高优先级线程入口函数 */
void soem_init_thread_entry(void* parameter)
{
    while (1)
    {
        int link_status = gmac_get_link_status(0);

        if (!link_status)
        {
            printf("no_link.\n");
        }
        else
        {
            if (init_stage < 2)
            {
                ect_init();
            }
        }

        sys_tick_sleep(RT_TICK_PER_SECOND);
    }
}

int open_ethercat_soem()
{
    /* 创建EtherCat初始化线程 */
    ethercat_init_thread =
        rt_thread_create("soem_init", soem_init_thread_entry, NULL, 1048576,
                         5, // 高优先级
                         20);
    if (ethercat_init_thread != RT_NULL)
    {
        rt_thread_startup(ethercat_init_thread);
    }
    return 0;
}
