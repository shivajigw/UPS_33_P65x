/*******************************************************************************
 * rtc_comm.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * Real-Time Clock communication via SPIA.
 *
 * RTC chip: DS3231 or compatible (SPI or I2C variant).
 * Here we assume an SPI RTC with BCD registers.
 * SPI: SPIA (GPIO54 MOSI pin98, GPIO59 MISO pin104, GPIO56 CLK pin101)
 * CS:  GPIO50 (pin94) – active low
 *
 * Register map (BCD values):
 *   0x00: Seconds  (BCD 00–59)
 *   0x01: Minutes  (BCD 00–59)
 *   0x02: Hours    (BCD 00–23, 24-hour mode)
 *   0x03: Day of week (1–7)
 *   0x04: Date     (BCD 01–31)
 *   0x05: Month    (BCD 01–12)
 *   0x06: Year     (BCD 00–99, century bit in month register)
 *
 * SPI read:  CS low → 0x00 (register address, MSB=1 for read) → clock data
 * SPI write: CS low → register address (MSB=0) → data byte
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/ups_metering.h"
#include <string.h>

/* RTC CS pin */
#define RTC_CS_PIN      50U

/* SPI clock: 1 MHz for RTC */
#define RTC_SPI_BAUD    1000000U

/* Static current timestamp */
static RtcTimestamp_t s_rtc_time;

/*============================================================================
 * HELPER: BCD to decimal
 *===========================================================================*/
static inline uint8_t BCD2Dec(uint8_t bcd)
{
    return (uint8_t)(((bcd >> 4U) & 0x0FU) * 10U + (bcd & 0x0FU));
}

static inline uint8_t Dec2BCD(uint8_t dec)
{
    return (uint8_t)(((dec / 10U) << 4U) | (dec % 10U));
}

/*============================================================================
 * HELPER: SPI byte transfer (blocking)
 *===========================================================================*/
static uint16_t SPI_Transfer(uint16_t tx_byte)
{
    /* Wait for TX FIFO ready */
    while(SPI_getTxFIFOStatus(SPIA_BASE) == SPI_FIFO_TX16) {}
    SPI_writeDataBlockingFIFO(SPIA_BASE, (uint16_t)(tx_byte << 8U));
    /* Wait for RX */
    while(SPI_getRxFIFOStatus(SPIA_BASE) == SPI_FIFO_RX0) {}
    return (SPI_readDataBlockingFIFO(SPIA_BASE) & 0xFFU);
}

/*============================================================================
 * RTC_Init()
 *===========================================================================*/
void RTC_Init(void)
{
    memset(&s_rtc_time, 0, sizeof(s_rtc_time));

    /* Configure SPIA for RTC: mode 3 (CPOL=1, CPHA=1), 8-bit */
    SPI_disableModule(SPIA_BASE);
    SPI_setConfig(SPIA_BASE, LSPCLK_HZ, SPI_PROT_POL1PHA1,
                  SPI_MODE_CONTROLLER, RTC_SPI_BAUD, 8U);
    SPI_enableFIFO(SPIA_BASE);
    SPI_resetRxFIFO(SPIA_BASE);
    SPI_resetTxFIFO(SPIA_BASE);
    SPI_enableModule(SPIA_BASE);

    GPIO_writePin(RTC_CS_PIN, 1U);   /* CS deasserted */

    /* Default time if RTC not responding: 2026-01-01 00:00:00 */
    s_rtc_time.year   = 2026U;
    s_rtc_time.month  = 1U;
    s_rtc_time.day    = 1U;
    s_rtc_time.hour   = 0U;
    s_rtc_time.minute = 0U;
    s_rtc_time.second = 0U;
    s_rtc_time.ms_tick = 0UL;
}

/*============================================================================
 * RTC_ReadTime()
 * Read all time registers from RTC chip.
 *===========================================================================*/
void RTC_ReadTime(void)
{
    uint8_t regs[7];
    uint16_t i;

    GPIO_writePin(RTC_CS_PIN, 0U);   /* CS assert */
    SPI_Transfer(0x80U);              /* Read command: register 0x00, MSB=1  */
    for(i = 0U; i < 7U; i++)
    {
        regs[i] = (uint8_t)SPI_Transfer(0x00U);
    }
    GPIO_writePin(RTC_CS_PIN, 1U);   /* CS deassert */

    s_rtc_time.second = BCD2Dec(regs[0] & 0x7FU);
    s_rtc_time.minute = BCD2Dec(regs[1] & 0x7FU);
    s_rtc_time.hour   = BCD2Dec(regs[2] & 0x3FU);
    /* regs[3] = day of week, skip */
    s_rtc_time.day    = BCD2Dec(regs[4] & 0x3FU);
    s_rtc_time.month  = BCD2Dec(regs[5] & 0x1FU);
    uint8_t year_bcd  = BCD2Dec(regs[6]);
    s_rtc_time.year   = 2000U + (uint16_t)year_bcd;
}

/*============================================================================
 * RTC_SetTime()
 * Write time to RTC. Called by HMI_Comm when HMI sends CMD_SET_TIME.
 *===========================================================================*/
void RTC_SetTime(uint16_t year, uint8_t month, uint8_t day,
                 uint8_t hour, uint8_t minute, uint8_t second)
{
    s_rtc_time.year   = year;
    s_rtc_time.month  = month;
    s_rtc_time.day    = day;
    s_rtc_time.hour   = hour;
    s_rtc_time.minute = minute;
    s_rtc_time.second = second;

    uint8_t yr_short = (uint8_t)((year > 2000U) ? (year - 2000U) : 0U);

    GPIO_writePin(RTC_CS_PIN, 0U);
    SPI_Transfer(0x00U);                    /* Write register 0x00            */
    SPI_Transfer(Dec2BCD(second));
    SPI_Transfer(Dec2BCD(minute));
    SPI_Transfer(Dec2BCD(hour));
    SPI_Transfer(0x01U);                    /* Day of week = 1 (not tracked)  */
    SPI_Transfer(Dec2BCD(day));
    SPI_Transfer(Dec2BCD(month));
    SPI_Transfer(Dec2BCD(yr_short));
    GPIO_writePin(RTC_CS_PIN, 1U);
}

/*============================================================================
 * RTC_GetTimestamp()
 * Return current timestamp (read from RTC; ms_tick from 1ms task counter).
 *===========================================================================*/
extern volatile uint32_t g_task_1ms_count;

void RTC_GetTimestamp(RtcTimestamp_t *ts)
{
    *ts = s_rtc_time;
    ts->ms_tick = g_task_1ms_count;
}
