/******************************************************************************
 * File: RTC_ds1390_driver.c
 *
 * Target : Texas Instruments TMS320F28P650
 * RTC    : Analog Devices / Maxim DS1390
 * Bus    : SPIA
 * RTC CS : GPIO50
 *
 * Modbus RTC register map
 * -----------------------
 * 3000 : Seconds      (0..59)
 * 3001 : Minutes      (0..59)
 * 3002 : Hours        (0..23)
 * 3003 : Day          (1..7)
 * 3004 : Date         (1..31)
 * 3005 : Month        (1..12)
 * 3006 : Year         (0..99 => 2000..2099)
 * 3007 : Command      (0 = none, 1 = set RTC)
 *
 * Notes
 * -----
 * 1. HMI/Modbus uses normal binary values, NOT BCD.
 * 2. Conversion to/from BCD is done only inside this driver.
 * 3. RTC hardware is written only when register 3007 is written with 1.
 * 4. FC03 should call RTC_ReadTime() and return fresh RTC values.
 * 5. This file assumes your SPIA peripheral is already initialized for DS1390.
 *
 ******************************************************************************/

#include <stdint.h>
#include <string.h>
#include "driverlib.h"
#include "device.h"
#include "../include/rtc_ds1390.h"

/*============================================================================
 * USER / PROJECT INTEGRATION
 *===========================================================================*/

/*
 * These symbols/functions are expected to exist in your existing Modbus file.
 * If the names are different in your project, rename them here.
 */

#ifndef MB_FC_WRITE_MULTI_REGS
#define MB_FC_WRITE_MULTI_REGS     0x10U
#endif

#ifndef MB_EX_ILLEGAL_ADDR
#define MB_EX_ILLEGAL_ADDR         0x02U
#endif

#ifndef MB_EX_ILLEGAL_VALUE
#define MB_EX_ILLEGAL_VALUE        0x03U
#endif

#ifndef MB_MAX_WRITE_REGS
#define MB_MAX_WRITE_REGS          123U
#endif




/*
 * IMPORTANT:
 * The following declarations must match your existing Modbus implementation.
 *
 * Example expected structure:
 *
 * typedef struct
 * {
 *     uint8_t  rx_buf[256];
 *     uint8_t  tx_buf[256];
 *     uint16_t rx_len;
 * } MB_CONTEXT_t;
 *
 * extern MB_CONTEXT_t s_mb;
 * extern uint16_t mbHoldingRegs[MB_TOTAL_REGS];
 *
 * extern void MB_SendException(uint8_t fc, uint8_t ex);
 * extern void MB_SendResponse(uint16_t len_without_crc);
 *
 * If these are already declared in a project header, include that header
 * instead and remove/disable the declarations below.
 */

/* Uncomment and modify if required by your project.
extern MB_CONTEXT_t s_mb;
extern uint16_t mbHoldingRegs[MB_TOTAL_REGS];
extern void MB_SendException(uint8_t fc, uint8_t ex);
extern void MB_SendResponse(uint16_t len_without_crc);
*/

/*============================================================================
 * RTC MODBUS REGISTER MAP
 *===========================================================================*/

#ifndef MB_RTC_BASE
#define MB_RTC_BASE              3000U
#endif

#ifndef MB_RTC_SECONDS
#define MB_RTC_SECONDS           (MB_RTC_BASE + 0U)
#endif
#ifndef MB_RTC_MINUTES
#define MB_RTC_MINUTES           (MB_RTC_BASE + 1U)
#endif
#ifndef MB_RTC_HOURS
#define MB_RTC_HOURS             (MB_RTC_BASE + 2U)
#endif
#ifndef MB_RTC_DAY
#define MB_RTC_DAY               (MB_RTC_BASE + 3U)
#endif
#ifndef MB_RTC_DATE
#define MB_RTC_DATE              (MB_RTC_BASE + 4U)
#endif
#ifndef MB_RTC_MONTH
#define MB_RTC_MONTH             (MB_RTC_BASE + 5U)
#endif
#ifndef MB_RTC_YEAR
#define MB_RTC_YEAR              (MB_RTC_BASE + 6U)
#endif
#ifndef MB_RTC_COMMAND
#define MB_RTC_COMMAND           (MB_RTC_BASE + 7U)
#endif

#ifndef MB_RTC_REG_COUNT
#define MB_RTC_REG_COUNT         8U
#endif

/* RTC command values */
#ifndef RTC_CMD_NONE
#define RTC_CMD_NONE             0U
#endif
#ifndef RTC_CMD_SET
#define RTC_CMD_SET              1U
#endif

/* RTC status values */
#ifndef RTC_STATUS_IDLE
#define RTC_STATUS_IDLE          0U
#endif
#ifndef RTC_STATUS_SETTING
#define RTC_STATUS_SETTING       1U
#endif
#ifndef RTC_STATUS_SUCCESS
#define RTC_STATUS_SUCCESS       2U
#endif
#ifndef RTC_STATUS_INVALID
#define RTC_STATUS_INVALID       3U
#endif
#ifndef RTC_STATUS_SPI_ERROR
#define RTC_STATUS_SPI_ERROR     4U
#endif
#ifndef RTC_STATUS_VERIFY_ERROR
#define RTC_STATUS_VERIFY_ERROR  5U
#endif
#ifndef RTC_STATUS_READ_ERROR
#define RTC_STATUS_READ_ERROR    6U
#endif

/*============================================================================
 * DS1390 REGISTER MAP
 *===========================================================================*/

#define DS1390_REG_HUNDREDTHS    0x00U
#define DS1390_REG_SECONDS       0x01U
#define DS1390_REG_MINUTES       0x02U
#define DS1390_REG_HOURS         0x03U
#define DS1390_REG_DAY           0x04U
#define DS1390_REG_DATE          0x05U
#define DS1390_REG_MONTH         0x06U
#define DS1390_REG_YEAR          0x07U
#define DS1390_REG_CONTROL       0x0DU
#define DS1390_REG_STATUS        0x0EU

#define DS1390_WRITE_MASK        0x80U
#define DS1390_CTRL_EOSC         0x80U
#define DS1390_CTRL_AIE          0x01U
#define DS1390_STATUS_OSF        0x80U

/*============================================================================
 * HARDWARE DEFINITIONS
 *===========================================================================*/

#define RTC_SPI_BASE             SPIA_BASE
#define RTC_CS_GPIO              50U
#define FRAM_CS_GPIO             57U
#define RTC_CS_SETUP_US          2U
#define RTC_CS_HOLD_US           20U
#define RTC_BYTE_GUARD_US        2U
#define RTC_BYTE_TIME_US         30U
#define RTC_SPI_BAUDRATE         400000UL
#define RTC_SPI_TIMEOUT_COUNT    50000UL
#define RTC_SPI_PROTOCOL         SPI_PROT_POL0PHA0
#define RTC_VERIFY_RETRY_COUNT   5U
#define RTC_VERIFY_RETRY_US      2000U
#define RTC_VERIFY_SEC_WINDOW    2U

#define RTC_CS_LOW()             do { GPIO_writePin(FRAM_CS_GPIO, 1U); GPIO_writePin(RTC_CS_GPIO, 1U); DEVICE_DELAY_US(RTC_CS_HOLD_US); GPIO_writePin(RTC_CS_GPIO, 0U); DEVICE_DELAY_US(RTC_CS_SETUP_US); } while(0)
#define RTC_CS_HIGH()            do { GPIO_writePin(RTC_CS_GPIO, 1U); DEVICE_DELAY_US(RTC_CS_HOLD_US); } while(0)
#define RTC_SET_STATUS(status_)  do { g_rtcStatus = (status_); } while(0)

/*============================================================================
 * MODULE VARIABLES
 *===========================================================================*/

/* Staging structure written from HMI/Modbus */
static RTC_TIME_t g_rtcSetTime;

/* Latest actual value read from DS1390 */
static RTC_TIME_t g_rtcReadTime;

/* Internal status */
static volatile uint16_t g_rtcStatus = RTC_STATUS_IDLE;

/*============================================================================
 * LOCAL FUNCTION PROTOTYPES
 *===========================================================================*/

static uint8_t  RTC_BinToBCD(uint16_t value);
static uint16_t RTC_BCDToBin(uint8_t value);

static uint16_t RTC_IsLeapYear(uint16_t year);
static uint16_t RTC_GetDaysInMonth(uint16_t month, uint16_t year);
static uint16_t RTC_ValidateTime(const RTC_TIME_t *t);
static uint16_t RTC_RawRegsValid(const uint8_t *regs);
static void     RTC_ReadTimeBurstRaw(uint8_t *regs);
static void     RTC_FlushRx(void);

static uint8_t  DS1390_SPITransferByte(uint8_t txData);
static uint8_t  DS1390_ReadRegister(uint8_t reg);
static void     DS1390_WriteRegister(uint8_t reg, uint8_t data);
static void     DS1390_WriteTimeBurst(const uint8_t *regs);

static uint16_t RTC_VerifyTime(const RTC_TIME_t *setTime);
static uint16_t RTC_ProcessSetCommand(void);

static uint16_t MB_IsRtcRange(uint16_t start_reg, uint16_t count);
static uint16_t MB_IsHoldingRange(uint16_t start_reg, uint16_t count);
static uint16_t MB_WriteRtcRegister(uint16_t reg, uint16_t value);

/*============================================================================
 * OPTIONAL INITIALIZATION
 *===========================================================================*/

void RTC_DS1390_InitGPIO(void)
{
    GPIO_setPinConfig(GPIO_50_GPIO50);
    GPIO_setPinConfig(GPIO_57_GPIO57);
    GPIO_writePin(RTC_CS_GPIO, 1U);
    GPIO_writePin(FRAM_CS_GPIO, 1U);
    GPIO_setDirectionMode(RTC_CS_GPIO, GPIO_DIR_MODE_OUT);
    GPIO_setDirectionMode(FRAM_CS_GPIO, GPIO_DIR_MODE_OUT);
}

void RTC_SPI_Init(void)
{
    RTC_DS1390_InitGPIO();

    SPI_disableModule(RTC_SPI_BASE);
    SPI_setConfig(RTC_SPI_BASE,
                  (uint32_t)(DEVICE_SYSCLK_FREQ / 4U),
                  RTC_SPI_PROTOCOL,
                  SPI_MODE_CONTROLLER,
                  RTC_SPI_BAUDRATE,
                  8U);
    SPI_setPTESignalPolarity(RTC_SPI_BASE, SPI_PTE_ACTIVE_LOW);
    SPI_disableFIFO(RTC_SPI_BASE);
    SPI_disableLoopback(RTC_SPI_BASE);
    SPI_setEmulationMode(RTC_SPI_BASE, SPI_EMULATION_STOP_AFTER_TRANSMIT);
    SPI_enableModule(RTC_SPI_BASE);

    if((HWREGH(RTC_SPI_BASE + SPI_O_STS) & SPI_STS_INT_FLAG) != 0U)
    {
        (void)HWREGH(RTC_SPI_BASE + SPI_O_RXBUF);
    }
   
}

void RTC_Init(void)
{
    RTC_DS1390_InitGPIO();
    RTC_SET_STATUS(RTC_STATUS_IDLE);
    (void)RTC_ReadTime(&g_rtcReadTime);
}

static void RTC_FlushRx(void)
{
    while((HWREGH(RTC_SPI_BASE + SPI_O_STS) & SPI_STS_INT_FLAG) != 0U)
    {
        (void)HWREGH(RTC_SPI_BASE + SPI_O_RXBUF);
    }
}

/*============================================================================
 * BINARY / BCD CONVERSION
 *===========================================================================*/

static uint8_t RTC_BinToBCD(uint16_t value)
{
    return (uint8_t)((((value / 10U) & 0x0FU) << 4U) |
                     ((value % 10U) & 0x0FU));
}

static uint16_t RTC_BCDToBin(uint8_t value)
{
    return (uint16_t)((((uint16_t)(value >> 4U) & 0x0FU) * 10U) +
                      ((uint16_t)value & 0x0FU));
}

/*============================================================================
 * DATE VALIDATION
 *===========================================================================*/

static uint16_t RTC_IsLeapYear(uint16_t year)
{
    uint16_t fullYear = (uint16_t)(2000U + year);

    if((fullYear % 400U) == 0U)
    {
        return 1U;
    }

    if((fullYear % 100U) == 0U)
    {
        return 0U;
    }

    return (((fullYear % 4U) == 0U) ? 1U : 0U);
}

static uint16_t RTC_GetDaysInMonth(uint16_t month, uint16_t year)
{
    switch(month)
    {
        case 1U:
        case 3U:
        case 5U:
        case 7U:
        case 8U:
        case 10U:
        case 12U:
            return 31U;

        case 4U:
        case 6U:
        case 9U:
        case 11U:
            return 30U;

        case 2U:
            return (RTC_IsLeapYear(year) != 0U) ? 29U : 28U;

        default:
            return 0U;
    }
}

static uint16_t RTC_ValidateTime(const RTC_TIME_t *t)
{
    uint16_t maxDays;

    if(t == (const RTC_TIME_t *)0)
    {
        return 0U;
    }

    if(t->seconds > 59U)
    {
        return 0U;
    }

    if(t->minutes > 59U)
    {
        return 0U;
    }

    if(t->hours > 23U)
    {
        return 0U;
    }

    if((t->day < 1U) || (t->day > 7U))
    {
        return 0U;
    }

    if((t->month < 1U) || (t->month > 12U))
    {
        return 0U;
    }

    if(t->year > 99U)
    {
        return 0U;
    }

    maxDays = RTC_GetDaysInMonth(t->month, t->year);

    if((t->date < 1U) || (t->date > maxDays))
    {
        return 0U;
    }

    return 1U;
}

static uint16_t RTC_RawRegsValid(const uint8_t *regs)
{
    uint8_t hours;

    if(regs == (const uint8_t *)0)
    {
        return 0U;
    }

    if((regs[DS1390_REG_SECONDS] & 0x80U) != 0U)
    {
        return 0U;
    }
    if(((regs[DS1390_REG_SECONDS] & 0x70U) > 0x50U) ||
       ((regs[DS1390_REG_SECONDS] & 0x0FU) > 9U))
    {
        return 0U;
    }

    if((regs[DS1390_REG_MINUTES] & 0x80U) != 0U)
    {
        return 0U;
    }
    if(((regs[DS1390_REG_MINUTES] & 0x70U) > 0x50U) ||
       ((regs[DS1390_REG_MINUTES] & 0x0FU) > 9U))
    {
        return 0U;
    }

    hours = regs[DS1390_REG_HOURS];
    if((hours & 0x80U) != 0U)
    {
        return 0U;
    }
    if((hours & 0x40U) == 0U)
    {
        if((((hours >> 4U) & 0x03U) > 2U) ||
           ((hours & 0x0FU) > 9U) ||
           (RTC_BCDToBin((uint8_t)(hours & 0x3FU)) > 23U))
        {
            return 0U;
        }
    }

    if((regs[DS1390_REG_DAY] & 0xF8U) != 0U)
    {
        return 0U;
    }
    if((RTC_BCDToBin((uint8_t)(regs[DS1390_REG_DAY] & 0x07U)) < 1U) ||
       (RTC_BCDToBin((uint8_t)(regs[DS1390_REG_DAY] & 0x07U)) > 7U))
    {
        return 0U;
    }

    if((regs[DS1390_REG_DATE] & 0xC0U) != 0U)
    {
        return 0U;
    }
    if((RTC_BCDToBin((uint8_t)(regs[DS1390_REG_DATE] & 0x3FU)) < 1U) ||
       (RTC_BCDToBin((uint8_t)(regs[DS1390_REG_DATE] & 0x3FU)) > 31U))
    {
        return 0U;
    }

    if((regs[DS1390_REG_MONTH] & 0x60U) != 0U)
    {
        return 0U;
    }
    if((RTC_BCDToBin((uint8_t)(regs[DS1390_REG_MONTH] & 0x1FU)) < 1U) ||
       (RTC_BCDToBin((uint8_t)(regs[DS1390_REG_MONTH] & 0x1FU)) > 12U))
    {
        return 0U;
    }

    if(((regs[DS1390_REG_YEAR] & 0xF0U) > 0x90U) ||
       ((regs[DS1390_REG_YEAR] & 0x0FU) > 9U))
    {
        return 0U;
    }

    return 1U;
}

/*============================================================================
 * LOW-LEVEL SPI
 *===========================================================================*/

/*
 * IMPORTANT:
 *
 * This function assumes SPIA is configured for 8-bit character length.
 *
 * If you already have a known-good SPI byte transfer function used for
 * FRAM or RTC, replace the body of this function with that function.
 *
 * Example:
 *
 *     return SPIA_TransferByte(txData);
 */
 static uint8_t DS1390_SPITransferByte(uint8_t txData)
{
    uint32_t timeout;
    uint16_t rxbuf;

    timeout = RTC_SPI_TIMEOUT_COUNT;
    while(((HWREGH(RTC_SPI_BASE + SPI_O_STS) &
            SPI_STS_BUFFULL_FLAG) != 0U) &&
          (timeout > 0UL))
    {
        timeout--;
    }

    if(timeout == 0UL)
    {
        return 0U;
    }

    HWREGH(RTC_SPI_BASE + SPI_O_TXBUF) =
        ((uint16_t)txData & 0x00FFU) << 8U;

    timeout = RTC_SPI_TIMEOUT_COUNT;
    while(((HWREGH(RTC_SPI_BASE + SPI_O_STS) &
            SPI_STS_INT_FLAG) == 0U) &&
          (timeout > 0UL))
    {
        timeout--;
    }

    if(timeout == 0UL)
    {
        return 0U;
    }

    rxbuf = HWREGH(RTC_SPI_BASE + SPI_O_RXBUF);

#if RTC_BYTE_GUARD_US > 0U
    DEVICE_DELAY_US(RTC_BYTE_GUARD_US);
#endif

    return (uint8_t)(rxbuf & 0x00FFU);
}
/*============================================================================
 * SINGLE-REGISTER ACCESS
 *===========================================================================*/

static uint8_t DS1390_ReadRegister(uint8_t reg)
{
    uint8_t data;

    RTC_FlushRx();

    RTC_CS_LOW();
    (void)DS1390_SPITransferByte((uint8_t)(reg & 0x7FU));
    data = DS1390_SPITransferByte(0U);
    RTC_CS_HIGH();

    return data;
}

static void DS1390_WriteRegister(uint8_t reg, uint8_t data)
{
    RTC_FlushRx();

    RTC_CS_LOW();
    (void)DS1390_SPITransferByte((uint8_t)(reg | DS1390_WRITE_MASK));
    (void)DS1390_SPITransferByte(data);
    RTC_CS_HIGH();
}

static void DS1390_WriteTimeBurst(const uint8_t *regs)
{
    uint16_t i;

    if(regs == (const uint8_t *)0)
    {
        return;
    }

    RTC_FlushRx();
    RTC_CS_LOW();

    (void)DS1390_SPITransferByte(DS1390_REG_HUNDREDTHS | DS1390_WRITE_MASK);

    for(i = DS1390_REG_HUNDREDTHS; i <= DS1390_REG_YEAR; i++)
    {
        (void)DS1390_SPITransferByte(regs[i]);
    }

    RTC_CS_HIGH();
}

static void RTC_ReadTimeBurstRaw(uint8_t *regs)
{
    uint16_t i;

    if(regs == (uint8_t *)0)
    {
        return;
    }

    RTC_FlushRx();
    RTC_CS_LOW();

    (void)DS1390_SPITransferByte(DS1390_REG_HUNDREDTHS);

    for(i = DS1390_REG_HUNDREDTHS; i <= DS1390_REG_YEAR; i++)
    {
        regs[i] = DS1390_SPITransferByte(0U);
    }

    RTC_CS_HIGH();
}

/*============================================================================
 * RTC SET TIME
 *===========================================================================*/

uint16_t RTC_SetTime(const RTC_TIME_t *t)
{
    uint8_t regs[8];

    if(t == (const RTC_TIME_t *)0)
    {
        return 0U;
    }

    if(RTC_ValidateTime(t) == 0U)
    {
        return 0U;
    }

    RTC_SPI_Init();

    /*
     * Match the old DS1390 driver set-time sequence:
     * enable oscillator, disable alarm interrupt, and clear status flags before
     * writing the time burst. If EOSC/status is left stale, the readback can
     * remain at the previous time and verification reports status 5.
     */
    DS1390_WriteRegister(DS1390_REG_CONTROL, 0U);
    DS1390_WriteRegister(DS1390_REG_STATUS, 0U);

    regs[DS1390_REG_HUNDREDTHS] = 0x00U;
    regs[DS1390_REG_SECONDS]    = RTC_BinToBCD(t->seconds);
    regs[DS1390_REG_MINUTES]    = RTC_BinToBCD(t->minutes);

    /*
     * 24-hour mode.
     * Bit 6 must remain 0.
     */
    regs[DS1390_REG_HOURS]      = (uint8_t)(RTC_BinToBCD(t->hours) & 0x3FU);
    regs[DS1390_REG_DAY]        = RTC_BinToBCD(t->day);
    regs[DS1390_REG_DATE]       = RTC_BinToBCD(t->date);
    regs[DS1390_REG_MONTH]      = RTC_BinToBCD(t->month);
    regs[DS1390_REG_YEAR]       = RTC_BinToBCD(t->year);

    DS1390_WriteTimeBurst(regs);

    return 1U;
}

/*============================================================================
 * RTC READ TIME
 *===========================================================================*/

uint16_t RTC_ReadTime(RTC_TIME_t *t)
{
    uint8_t regs[8];
    uint8_t seconds;
    uint8_t minutes;
    uint8_t hours;
    uint8_t day;
    uint8_t date;
    uint8_t month;
    uint8_t year;

    if(t == (RTC_TIME_t *)0)
    {
        return 0U;
    }

    RTC_SPI_Init();

    memset(regs, 0, sizeof(regs));

    RTC_ReadTimeBurstRaw(regs);
    if(RTC_RawRegsValid(regs) == 0U)
    {
        return 0U;
    }

    seconds = regs[DS1390_REG_SECONDS];
    minutes = regs[DS1390_REG_MINUTES];
    hours   = regs[DS1390_REG_HOURS];
    day     = regs[DS1390_REG_DAY];
    date    = regs[DS1390_REG_DATE];
    month   = regs[DS1390_REG_MONTH];
    year    = regs[DS1390_REG_YEAR];

    /* Remove control / unused bits */
    seconds &= 0x7FU;
    minutes &= 0x7FU;
    hours   &= 0x3FU;
    day     &= 0x07U;
    date    &= 0x3FU;
    month   &= 0x1FU;

    /* BCD -> normal binary */
    t->seconds = RTC_BCDToBin(seconds);
    t->minutes = RTC_BCDToBin(minutes);
    t->hours   = RTC_BCDToBin(hours);
    t->day     = RTC_BCDToBin(day);
    t->date    = RTC_BCDToBin(date);
    t->month   = RTC_BCDToBin(month);
    t->year    = RTC_BCDToBin(year);

    if(RTC_ValidateTime(t) == 0U)
    {
        return 0U;
    }

    return 1U;
}

/*============================================================================
 * RTC WRITE VERIFICATION
 *===========================================================================*/

static uint16_t RTC_VerifyTime(const RTC_TIME_t *setTime)
{
    RTC_TIME_t readTime;
    uint16_t retry;
    uint16_t readOk;

    if(setTime == (const RTC_TIME_t *)0)
    {
        return 0U;
    }

    readOk = 0U;

    for(retry = 0U; retry < RTC_VERIFY_RETRY_COUNT; retry++)
    {
        uint16_t secondDelta;

        if(RTC_ReadTime(&readTime) == 0U)
        {
            DEVICE_DELAY_US(RTC_VERIFY_RETRY_US);
            continue;
        }

        readOk = 1U;
        g_rtcReadTime = readTime;

        /*
         * Accept normal RTC second rollover during the immediate verification
         * read. Calendar field rollover at xx:xx:59 is handled by retrying.
         */
        if((readTime.minutes == setTime->minutes) &&
           (readTime.hours   == setTime->hours) &&
           (readTime.day     == setTime->day) &&
           (readTime.date    == setTime->date) &&
           (readTime.month   == setTime->month) &&
           (readTime.year    == setTime->year))
        {
            if(readTime.seconds >= setTime->seconds)
            {
                secondDelta = (uint16_t)(readTime.seconds - setTime->seconds);
            }
            else
            {
                secondDelta = (uint16_t)((60U - setTime->seconds) +
                                         readTime.seconds);
            }

            if(secondDelta <= RTC_VERIFY_SEC_WINDOW)
            {
                return RTC_STATUS_SUCCESS;
            }
        }

        DEVICE_DELAY_US(RTC_VERIFY_RETRY_US);
    }

    return (readOk == 0U) ? RTC_STATUS_READ_ERROR : RTC_STATUS_VERIFY_ERROR;
}

/*============================================================================
 * PROCESS RTC SET COMMAND
 *===========================================================================*/

static uint16_t RTC_ProcessSetCommand(void)
{
    RTC_SET_STATUS(RTC_STATUS_SETTING);

    if(RTC_ValidateTime(&g_rtcSetTime) == 0U)
    {
        RTC_SET_STATUS(RTC_STATUS_INVALID);
        return 0U;
    }

    if(RTC_SetTime(&g_rtcSetTime) == 0U)
    {
        RTC_SET_STATUS(RTC_STATUS_SPI_ERROR);
        return 0U;
    }

    {
        uint16_t verifyStatus = RTC_VerifyTime(&g_rtcSetTime);
        if(verifyStatus != RTC_STATUS_SUCCESS)
        {
            RTC_SET_STATUS(verifyStatus);
            return 0U;
        }
    }

    RTC_SET_STATUS(RTC_STATUS_SUCCESS);
    (void)RTC_ReadTime(&g_rtcReadTime);

    return 1U;
}

/*============================================================================
 * MODBUS RTC RANGE HELPERS
 *===========================================================================*/

static uint16_t MB_IsRtcRange(uint16_t start_reg, uint16_t count)
{
    uint32_t end_reg;

    end_reg = (uint32_t)start_reg + (uint32_t)count;

    return ((count != 0U) &&
            ((uint32_t)start_reg >= (uint32_t)MB_RTC_BASE) &&
            (end_reg <= ((uint32_t)MB_RTC_BASE +
                         (uint32_t)MB_RTC_REG_COUNT)))
               ? 1U
               : 0U;
}

static uint16_t MB_IsHoldingRange(uint16_t start_reg, uint16_t count)
{
    return ((((uint32_t)start_reg + (uint32_t)count)
             <= (uint32_t)MB_TOTAL_REGS) ||
            (MB_IsRtcRange(start_reg, count) != 0U))
               ? 1U
               : 0U;
}

/*============================================================================
 * WRITE ONE RTC MODBUS REGISTER INTO STAGING STRUCTURE
 *===========================================================================*/

static uint16_t MB_WriteRtcRegister(uint16_t reg, uint16_t value)
{
    switch(reg)
    {
        case MB_RTC_SECONDS:

            if(value > 59U)
            {
                return 0U;
            }

            g_rtcSetTime.seconds = value;
            break;

        case MB_RTC_MINUTES:

            if(value > 59U)
            {
                return 0U;
            }

            g_rtcSetTime.minutes = value;
            break;

        case MB_RTC_HOURS:

            if(value > 23U)
            {
                return 0U;
            }

            g_rtcSetTime.hours = value;
            break;

        case MB_RTC_DAY:

            if((value < 1U) || (value > 7U))
            {
                return 0U;
            }

            g_rtcSetTime.day = value;
            break;

        case MB_RTC_DATE:

            if((value < 1U) || (value > 31U))
            {
                return 0U;
            }

            g_rtcSetTime.date = value;
            break;

        case MB_RTC_MONTH:

            if((value < 1U) || (value > 12U))
            {
                return 0U;
            }

            g_rtcSetTime.month = value;
            break;

        case MB_RTC_YEAR:

            if(value > 99U)
            {
                return 0U;
            }

            g_rtcSetTime.year = value;
            break;

        case MB_RTC_COMMAND:

            if((value != RTC_CMD_NONE) &&
               (value != RTC_CMD_SET))
            {
                return 0U;
            }

            /*
             * Do not execute command here.
             * FC10 executes the command after all registers are staged.
             */
            break;

        default:
            return 0U;
    }

    return 1U;
}

/*============================================================================
 * READ ONE RTC VALUE FOR MODBUS FC03
 *===========================================================================*/

uint16_t MB_RTC_ReadRegister(uint16_t reg, uint16_t *value)
{
    if(value == (uint16_t *)0)
    {
        return 0U;
    }

    /*
     * Read actual hardware for each FC03 RTC request.
     * You may optimize this by calling RTC_ReadTime() once in FC03
     * before looping through all RTC registers.
     */
    if((reg >= MB_RTC_SECONDS) && (reg <= MB_RTC_YEAR))
    {
        if(RTC_ReadTime(&g_rtcReadTime) == 0U)
        {
            return 0U;
        }
    }

    switch(reg)
    {
        case MB_RTC_SECONDS:
            *value = g_rtcReadTime.seconds;
            break;

        case MB_RTC_MINUTES:
            *value = g_rtcReadTime.minutes;
            break;

        case MB_RTC_HOURS:
            *value = g_rtcReadTime.hours;
            break;

        case MB_RTC_DAY:
            *value = g_rtcReadTime.day;
            break;

        case MB_RTC_DATE:
            *value = g_rtcReadTime.date;
            break;

        case MB_RTC_MONTH:
            *value = g_rtcReadTime.month;
            break;

        case MB_RTC_YEAR:
            *value = g_rtcReadTime.year;
            break;

        case MB_RTC_COMMAND:
            /*
             * Since register 3007 is command-only,
             * return current RTC status here.
             *
             * Alternatively, add register 3008 for status.
             */
            *value = g_rtcStatus;
            break;

        default:
            return 0U;
    }

    return 1U;
}

/*============================================================================
 * OPTIONAL HELPER:
 * READ COMPLETE RTC BLOCK ONCE BEFORE FC03 LOOP
 *===========================================================================*/

uint16_t MB_RTC_RefreshReadback(void)
{
    return RTC_ReadTime(&g_rtcReadTime);
}

uint16_t MB_RTC_GetCachedRegister(uint16_t reg, uint16_t *value)
{
    if(value == (uint16_t *)0)
    {
        return 0U;
    }

    switch(reg)
    {
        case MB_RTC_SECONDS:
            *value = g_rtcReadTime.seconds;
            break;

        case MB_RTC_MINUTES:
            *value = g_rtcReadTime.minutes;
            break;

        case MB_RTC_HOURS:
            *value = g_rtcReadTime.hours;
            break;

        case MB_RTC_DAY:
            *value = g_rtcReadTime.day;
            break;

        case MB_RTC_DATE:
            *value = g_rtcReadTime.date;
            break;

        case MB_RTC_MONTH:
            *value = g_rtcReadTime.month;
            break;

        case MB_RTC_YEAR:
            *value = g_rtcReadTime.year;
            break;

        case MB_RTC_COMMAND:
            *value = g_rtcStatus;
            break;

        default:
            return 0U;
    }

    return 1U;
}

/*============================================================================
 * FC10 — WRITE MULTIPLE HOLDING REGISTERS
 *
 * IMPORTANT:
 *
 * This function uses:
 *
 *     s_mb.rx_buf[]
 *     s_mb.tx_buf[]
 *     s_mb.rx_len
 *     mbHoldingRegs[]
 *     MB_SendException()
 *     MB_SendResponse()
 *
 * Therefore paste/compile this function only after those project symbols are
 * visible through your Modbus header.
 *
 * If this file is compiled separately, include your Modbus header at the top.
 *===========================================================================*/

uint16_t MB_RTC_WriteRegisters(uint16_t start_reg, uint16_t count,
                               const uint16_t *values)
{
    uint16_t i;
    uint16_t commandReceived = 0U;
    uint16_t commandValue = RTC_CMD_NONE;

    if((values == (const uint16_t *)0) ||
       (MB_IsRtcRange(start_reg, count) == 0U))
    {
        return 0U;
    }

    for(i = 0U; i < count; i++)
    {
        uint16_t reg = (uint16_t)(start_reg + i);
        uint16_t value = values[i];

        if(MB_WriteRtcRegister(reg, value) == 0U)
        {
            RTC_SET_STATUS(RTC_STATUS_INVALID);
            return 0U;
        }

        if(reg == MB_RTC_COMMAND)
        {
            commandReceived = 1U;
            commandValue = value;
        }
    }

    if((commandReceived != 0U) && (commandValue == RTC_CMD_SET))
    {
        /*
         * The Modbus write itself is valid once all fields are staged.
         * Hardware/verification result is reported through MB_RTC_COMMAND
         * readback as g_rtcStatus, so the HMI can show the real cause.
         */
        (void)RTC_ProcessSetCommand();
    }

    return 1U;
}

extern volatile uint32_t g_task_1ms_count;

void RTC_GetTimestamp(RtcTimestamp_t *ts)
{
    RTC_TIME_t now;

    if(ts == (RtcTimestamp_t *)0)
    {
        return;
    }

    if(RTC_ReadTime(&now) == 0U)
    {
        now = g_rtcReadTime;
    }

    ts->year    = 2000U + now.year;
    ts->month   = (uint8_t)now.month;
    ts->day     = (uint8_t)now.day;
    ts->hour    = (uint8_t)now.hours;
    ts->minute  = (uint8_t)now.minutes;
    ts->second  = (uint8_t)now.seconds;
    ts->date    = (uint8_t)now.date;
    ts->ms_tick = g_task_1ms_count;
}

#if defined(RTC_DS1390_INCLUDE_FC10)

static void MB_FC10_WriteMultiple(void)
{
    uint16_t reg_addr;
    uint16_t reg_cnt;
    uint16_t byte_cnt;
    uint16_t i;
    uint16_t reg;
    uint16_t value;
    uint16_t data_index;
    uint16_t rtcCommandReceived;
    uint16_t rtcCommandValue;

    rtcCommandReceived = 0U;
    rtcCommandValue    = RTC_CMD_NONE;

    if(s_mb.rx_len < 9U)
    {
        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                         MB_EX_ILLEGAL_VALUE);
        return;
    }

    reg_addr =
        ((uint16_t)s_mb.rx_buf[2] << 8U) |
         (uint16_t)s_mb.rx_buf[3];

    reg_cnt =
        ((uint16_t)s_mb.rx_buf[4] << 8U) |
         (uint16_t)s_mb.rx_buf[5];

    if((reg_cnt == 0U) ||
       (reg_cnt > MB_MAX_WRITE_REGS))
    {
        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                         MB_EX_ILLEGAL_VALUE);
        return;
    }

    if(MB_IsHoldingRange(reg_addr, reg_cnt) == 0U)
    {
        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                         MB_EX_ILLEGAL_ADDR);
        return;
    }

    byte_cnt = s_mb.rx_buf[6];

    if(byte_cnt != (uint16_t)(reg_cnt * 2U))
    {
        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                         MB_EX_ILLEGAL_VALUE);
        return;
    }

    if(s_mb.rx_len < (uint16_t)(9U + byte_cnt))
    {
        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                         MB_EX_ILLEGAL_VALUE);
        return;
    }

    /*======================================================================
     * FIRST PASS: validate all values before modifying RAM.
     *=====================================================================*/

    data_index = 7U;

    for(i = 0U; i < reg_cnt; i++)
    {
        reg = (uint16_t)(reg_addr + i);

        value =
            ((uint16_t)s_mb.rx_buf[data_index] << 8U) |
             (uint16_t)s_mb.rx_buf[data_index + 1U];

        data_index += 2U;

        if((reg >= MB_RTC_BASE) &&
           (reg < (MB_RTC_BASE + MB_RTC_REG_COUNT)))
        {
            switch(reg)
            {
                case MB_RTC_SECONDS:
                    if(value > 59U)
                    {
                        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                                         MB_EX_ILLEGAL_VALUE);
                        return;
                    }
                    break;

                case MB_RTC_MINUTES:
                    if(value > 59U)
                    {
                        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                                         MB_EX_ILLEGAL_VALUE);
                        return;
                    }
                    break;

                case MB_RTC_HOURS:
                    if(value > 23U)
                    {
                        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                                         MB_EX_ILLEGAL_VALUE);
                        return;
                    }
                    break;

                case MB_RTC_DAY:
                    if((value < 1U) || (value > 7U))
                    {
                        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                                         MB_EX_ILLEGAL_VALUE);
                        return;
                    }
                    break;

                case MB_RTC_DATE:
                    if((value < 1U) || (value > 31U))
                    {
                        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                                         MB_EX_ILLEGAL_VALUE);
                        return;
                    }
                    break;

                case MB_RTC_MONTH:
                    if((value < 1U) || (value > 12U))
                    {
                        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                                         MB_EX_ILLEGAL_VALUE);
                        return;
                    }
                    break;

                case MB_RTC_YEAR:
                    if(value > 99U)
                    {
                        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                                         MB_EX_ILLEGAL_VALUE);
                        return;
                    }
                    break;

                case MB_RTC_COMMAND:
                    if((value != RTC_CMD_NONE) &&
                       (value != RTC_CMD_SET))
                    {
                        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                                         MB_EX_ILLEGAL_VALUE);
                        return;
                    }
                    break;

                default:
                    MB_SendException(MB_FC_WRITE_MULTI_REGS,
                                     MB_EX_ILLEGAL_ADDR);
                    return;
            }
        }
    }

    /*======================================================================
     * SECOND PASS: commit values.
     *=====================================================================*/

    data_index = 7U;

    for(i = 0U; i < reg_cnt; i++)
    {
        reg = (uint16_t)(reg_addr + i);

        value =
            ((uint16_t)s_mb.rx_buf[data_index] << 8U) |
             (uint16_t)s_mb.rx_buf[data_index + 1U];

        data_index += 2U;

        if((reg >= MB_RTC_BASE) &&
           (reg < (MB_RTC_BASE + MB_RTC_REG_COUNT)))
        {
            if(reg == MB_RTC_COMMAND)
            {
                rtcCommandReceived = 1U;
                rtcCommandValue    = value;
            }
            else
            {
                if(MB_WriteRtcRegister(reg, value) == 0U)
                {
                    MB_SendException(MB_FC_WRITE_MULTI_REGS,
                                     MB_EX_ILLEGAL_VALUE);
                    return;
                }
            }
        }
        else
        {
            /*
             * Existing holding-register write.
             *
             * If your project uses a function such as:
             *
             *     MB_WriteHoldingRegister(reg, value);
             *
             * replace this line accordingly.
             */
            mbHoldingRegs[reg] = value;
        }
    }

    /*======================================================================
     * Execute SET only after ALL RTC fields have been staged.
     *=====================================================================*/

    if((rtcCommandReceived != 0U) &&
       (rtcCommandValue == RTC_CMD_SET))
    {
        if(RTC_ValidateTime(&g_rtcSetTime) == 0U)
        {
            RTC_SET_STATUS(RTC_STATUS_INVALID);

            MB_SendException(MB_FC_WRITE_MULTI_REGS,
                             MB_EX_ILLEGAL_VALUE);
            return;
        }

        /*
         * Hardware failure is reflected through g_rtcStatus.
         * The FC10 request itself can still receive its normal response.
         */
        (void)RTC_ProcessSetCommand();
    }

    /*======================================================================
     * Normal FC10 response:
     *
     * Slave
     * Function
     * Start address Hi
     * Start address Lo
     * Quantity Hi
     * Quantity Lo
     *===========================================================================*/

    s_mb.tx_buf[0] = s_mb.rx_buf[0];
    s_mb.tx_buf[1] = MB_FC_WRITE_MULTI_REGS;

    s_mb.tx_buf[2] = (uint8_t)(reg_addr >> 8U);
    s_mb.tx_buf[3] = (uint8_t)(reg_addr & 0x00FFU);

    s_mb.tx_buf[4] = (uint8_t)(reg_cnt >> 8U);
    s_mb.tx_buf[5] = (uint8_t)(reg_cnt & 0x00FFU);

    MB_SendResponse(6U);
}

#endif /* RTC_DS1390_INCLUDE_FC10 */

/*============================================================================
 * PUBLIC STATUS / STAGING HELPERS
 *===========================================================================*/

uint16_t RTC_GetStatus(void)
{
    return g_rtcStatus;
}

void RTC_ClearStatus(void)
{
    RTC_SET_STATUS(RTC_STATUS_IDLE);
}

RTC_TIME_t RTC_GetStagedTime(void)
{
    return g_rtcSetTime;
}

RTC_TIME_t RTC_GetLastReadTime(void)
{
    return g_rtcReadTime;
}

/*============================================================================
 * END OF FILE
 *===========================================================================*/
