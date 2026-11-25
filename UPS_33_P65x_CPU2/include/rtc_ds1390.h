#ifndef RTC_DS1390_H
#define RTC_DS1390_H

#include <stdint.h>
#include "modbus_regs.h"

typedef struct
{
    uint16_t seconds;
    uint16_t minutes;
    uint16_t hours;
    uint16_t day;
    uint16_t date;
    uint16_t month;
    uint16_t year;      /* 0..99 => 2000..2099 */
} RTC_TIME_t;

typedef struct
{
    uint16_t year;      /* 2000..2099 */
    uint8_t  month;     /* 1..12      */
    uint8_t  day;       /* 1..7       */
    uint8_t  hour;      /* 0..23      */
    uint8_t  minute;    /* 0..59      */
    uint8_t  second;    /* 0..59      */
    uint8_t  date;      /* 1..31      */
    uint32_t ms_tick;   /* CPU2 1 ms tick at the time of the read */
} RtcTimestamp_t;

#define MB_RTC_SECONDS          (MB_RTC_BASE + 0U)
#define MB_RTC_MINUTES          (MB_RTC_BASE + 1U)
#define MB_RTC_HOURS            (MB_RTC_BASE + 2U)
#define MB_RTC_DAY              (MB_RTC_BASE + 3U)
#define MB_RTC_DATE             (MB_RTC_BASE + 4U)
#define MB_RTC_MONTH            (MB_RTC_BASE + 5U)
#define MB_RTC_YEAR             (MB_RTC_BASE + 6U)
#define MB_RTC_COMMAND          (MB_RTC_BASE + 7U)

#define RTC_CMD_NONE            0U
#define RTC_CMD_SET             1U

#define RTC_STATUS_IDLE         0U
#define RTC_STATUS_SETTING      1U
#define RTC_STATUS_SUCCESS      2U
#define RTC_STATUS_INVALID      3U
#define RTC_STATUS_SPI_ERROR    4U
#define RTC_STATUS_VERIFY_ERROR 5U
#define RTC_STATUS_READ_ERROR   6U

void RTC_DS1390_InitGPIO(void);
void RTC_SPI_Init(void);
void RTC_Init(void);
uint16_t RTC_ReadTime(RTC_TIME_t *t);
void RTC_GetTimestamp(RtcTimestamp_t *ts);
uint16_t RTC_SetTime(const RTC_TIME_t *t);
uint16_t RTC_GetStatus(void);
void RTC_ClearStatus(void);
RTC_TIME_t RTC_GetStagedTime(void);
RTC_TIME_t RTC_GetLastReadTime(void);

uint16_t MB_RTC_ReadRegister(uint16_t reg, uint16_t *value);
uint16_t MB_RTC_RefreshReadback(void);
uint16_t MB_RTC_GetCachedRegister(uint16_t reg, uint16_t *value);
uint16_t MB_RTC_WriteRegisters(uint16_t start_reg, uint16_t count,
                               const uint16_t *values);

#endif /* RTC_DS1390_H */
