/*
* Copyright (c) 2019-2025 StarFive Technology Co., Ltd. ALL rights reserved.
*/

#ifndef __HAL_RTC_H__
#define __HAL_RTC_H__

#include "hal_io.h"

typedef struct {
	uint32_t    cfg_rtc;			//0x00
	uint32_t    sw_cal_value;		//0x04
	uint32_t    hw_cal_cfg;			//0x08
	uint32_t    cmp_cfg;			//0x0C
	uint32_t    irq_en;			//0x10
	uint32_t    irq_event;			//0x14
	uint32_t    irq_status;			//0x18
	uint32_t    unused_1c[(0x24 - 0x1C) / 4];	//0x1C
	uint32_t    cal_value;			//0x24
	uint32_t    cfg_time;			//0x28
	uint32_t    cfg_date;			//0x2C
	uint32_t    unused_30[(0x34 - 0x30) / 4];	//0x30
	uint32_t    act_time;			//0x34
	uint32_t    act_date;			//0x38
	uint32_t    rtc_time;			//0x3C
	uint32_t    rtc_date;			//0x40
	uint32_t    rtc_time_latch;		//0x44
	uint32_t    rtc_date_latch;		//0x48
} rtc_regs_t;

#define CFG_RTC_ENABLE				HAL_BIT(0)
#define CFG_RTC_CAL_EN_HW			HAL_BIT(1)
#define CFG_RTC_CAL_SEL				HAL_BIT(2)
#define CFG_RTC_MODE_24				HAL_BIT(3)

#define HW_CAL_CFG_REF_SEL_SHIFT		0
#define HW_CAL_CFG_FRQ_SEL_SHIFT		1
#define HW_CAL_CFG_FRQ_SEL_MASK			0x1F


//for irq_en,irq_event,irq_status
#define IRQ_CAL_START_IRQ			HAL_BIT(0)
#define IRQ_CAL_FINISH_IRQ			HAL_BIT(1)
#define IRQ_CMP_IRQ				HAL_BIT(2)
#define IRQ_1SEC_IRQ				HAL_BIT(3)
#define IRQ_ALARM_IRQ				HAL_BIT(4)

#define IRQ_EVENT_UPDATE_PULSE			HAL_BIT(31)

//for cfg_time,act_time,rtc_time
#define TIME_SECOND01_SHIFT			0
#define TIME_SECOND10_SHIFT			4
#define TIME_MINUTE01_SHIFT			7
#define TIME_MINUTE10_SHIFT			11
#define TIME_HOUR01_SHIFT			14
#define TIME_HOUR10_SHIFT			18

#define TIME_SECOND_MASK			0x7F
#define TIME_MINUTE_MASK			0x7F
#define TIME_HOUR_MASK				0x7F

//for cfg_date,act_date,rtc_date
#define DATE_DAY01_SHIFT			0
#define DATE_DAY10_SHIFT			4
#define DATE_MONTH01_SHIFT			6
#define DATE_MONTH10_SHIFT			10
#define DATE_YEAR01_SHIFT			11
#define DATE_YEAR10_SHIFT			15

#define DATE_DAY_MASK				0x3F
#define DATE_MONTH_MASK				0x1F
#define DATE_YEAR_MASK				0xFF

/*
unsigned _bcd2bin(unsigned char val)
{
	return (val & 0x0f) + (val >> 4) * 10;
}

unsigned char _bin2bcd(unsigned val)
{
	return ((val / 10) << 4) + val % 10;
}

#define const_bcd2bin(x)	(((x) & 0x0f) + ((x) >> 4) * 10)
#define const_bin2bcd(x)	((((x) / 10) << 4) + (x) % 10)

#define bcd2bin(x)					\
		(__builtin_constant_p((u8 )(x)) ?	\
		const_bcd2bin(x) :			\
		_bcd2bin(x))

#define bin2bcd(x)					\
		(__builtin_constant_p((u8 )(x)) ?	\
		const_bin2bcd(x) :			\
		_bin2bcd(x))
*/

typedef struct rtc_time {
    /*
     * the number of seconds after the minute, normally in the range
     * 0 to 59, but can be up to 60 to allow for leap seconds
     */
    int tm_sec;
    /* the number of minutes after the hour, in the range 0 to 59*/
    int tm_min;
    /* the number of hours past midnight, in the range 0 to 23 */
    int tm_hour;
    /* the day of the month, in the range 1 to 31 */
    int tm_mday;
    /* the number of months since January, in the range 0 to 11 */
    int tm_mon;
    /* 
    the number of years since 1900 
    in some IPs,such as sft_hms,only support 2000-2099,It should be converted within the module.
    */
    int tm_year;
    int tm_wday;  //What day of the week, from 0 to 6, where 0 represents Sunday
    int tm_yday;  //What day of the year, ranging from 0 to 365
    int tm_isdst; //the flag of daylight saving time, 1 indicate dst.
} rtc_time_t;

//void hal_rtc_init(rtc_regs_t *regs, rtc_time_t *tm);
void hal_rtc_init(rtc_regs_t *regs);
void hal_rtc_get_datetime(rtc_regs_t *regs, rtc_time_t *tm);
int hal_rtc_set_datetime(rtc_regs_t *regs, rtc_time_t *tm);

#endif /* __HAL_RTC_H__ */
