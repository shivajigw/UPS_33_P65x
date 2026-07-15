/*******************************************************************************
 * fram.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * FRAM (Ferroelectric RAM) parameter storage via SPIA.
 *
 * FRAM chip: FM25V10 or compatible (1 Mbit, SPI)
 * SPI: SPIA (GPIO54 MOSI, GPIO59 MISO, GPIO56 CLK)
 * CS:  GPIO57 (pin102) – active low
 *
 * FRAM address map:
 *   0x0000–0x003F: Modbus holding registers (64 × 2 bytes = 128 bytes)
 *   0x0080–0x03FF: Fault log ring buffer (32 entries × FaultLog_t)
 *   0x0400–0x04FF: UPS configuration parameters (future)
 *
 * FRAM operations:
 *   FRAM_LoadParams()   : Load Modbus holding registers from FRAM at startup
 *   FRAM_BackupParams() : Save Modbus holding registers to FRAM periodically
 *   FRAM_WriteFaultLog(): Append fault log entry to FRAM ring buffer
 *
 * FRAM commands (SPI):
 *   0x06: WREN (Write Enable Latch)
 *   0x04: WRDI (Write Disable)
 *   0x05: RDSR (Read Status Register)
 *   0x01: WRSR (Write Status Register)
 *   0x03: READ (Read Memory Data)
 *   0x02: WRITE (Write Memory Data)
 ******************************************************************************/

#include "driverlib.h"
#include "device.h"
#include "../include/ups_metering.h"
#include <string.h>

#define FRAM_CS_PIN         57U

/* FRAM SPI commands */
#define FRAM_CMD_WREN       0x06U
#define FRAM_CMD_WRDI       0x04U
#define FRAM_CMD_RDSR       0x05U
#define FRAM_CMD_READ       0x03U
#define FRAM_CMD_WRITE      0x02U

/* FRAM address regions */
#define FRAM_ADDR_HOLD_REGS     0x0000U  /* Modbus holding regs (128 B)      */
#define FRAM_ADDR_FAULT_LOG     0x0080U  /* Fault log ring buffer            */
#define FRAM_FAULT_LOG_ENTRY_SZ sizeof(FaultLog_t)

/* Modbus holding register count (must match modbus_rtu.c) */
#define FRAM_HOLD_REG_COUNT     48U

/* Local copy of holding registers (loaded from FRAM at startup)             */
static uint16_t s_hold_regs_shadow[FRAM_HOLD_REG_COUNT];
static uint16_t s_fram_fault_idx = 0U;

/* Reference to Modbus holding register array (defined in modbus_rtu.c)
 * Access via extern – FRAM copies to/from this array.                       */
/* NOTE: In the real build, expose s_hold_regs via a modbus_rtu.h accessor.  */

/*============================================================================
 * HELPER: SPI byte exchange (blocking, SPIA)
 *===========================================================================*/
static uint16_t FRAM_SPI_Exchange(uint16_t tx)
{
    while(SPI_getTxFIFOStatus(SPIA_BASE) == SPI_FIFO_TX16) {}
    SPI_writeDataBlockingFIFO(SPIA_BASE, (uint16_t)(tx << 8U));
    while(SPI_getRxFIFOStatus(SPIA_BASE) == SPI_FIFO_RX0) {}
    return SPI_readDataBlockingFIFO(SPIA_BASE) & 0xFFU;
}

/*============================================================================
 * HELPER: Write enable
 *===========================================================================*/
static void FRAM_WriteEnable(void)
{
    GPIO_writePin(FRAM_CS_PIN, 0U);
    FRAM_SPI_Exchange(FRAM_CMD_WREN);
    GPIO_writePin(FRAM_CS_PIN, 1U);
}

/*============================================================================
 * HELPER: Read N bytes from FRAM address into buf
 *===========================================================================*/
static void FRAM_Read(uint16_t addr, uint8_t *buf, uint16_t len)
{
    uint16_t i;
    GPIO_writePin(FRAM_CS_PIN, 0U);
    FRAM_SPI_Exchange(FRAM_CMD_READ);
    FRAM_SPI_Exchange((uint16_t)((addr >> 8U) & 0xFFU));
    FRAM_SPI_Exchange((uint16_t)(addr & 0xFFU));
    for(i = 0U; i < len; i++) { buf[i] = (uint8_t)FRAM_SPI_Exchange(0x00U); }
    GPIO_writePin(FRAM_CS_PIN, 1U);
}

/*============================================================================
 * HELPER: Write N bytes to FRAM address from buf
 *===========================================================================*/
static void FRAM_Write(uint16_t addr, const uint8_t *buf, uint16_t len)
{
    uint16_t i;
    FRAM_WriteEnable();
    GPIO_writePin(FRAM_CS_PIN, 0U);
    FRAM_SPI_Exchange(FRAM_CMD_WRITE);
    FRAM_SPI_Exchange((uint16_t)((addr >> 8U) & 0xFFU));
    FRAM_SPI_Exchange((uint16_t)(addr & 0xFFU));
    for(i = 0U; i < len; i++) { FRAM_SPI_Exchange((uint16_t)buf[i]); }
    GPIO_writePin(FRAM_CS_PIN, 1U);
}

/*============================================================================
 * FRAM_Init()
 *===========================================================================*/
void FRAM_Init(void)
{
    /* SPIA already configured by RTC init (shared bus).
     * FRAM uses mode 0 (CPOL=0, CPHA=0); RTC uses mode 3.
     * If sharing SPIA, reconfigure mode before each device access.
     * TODO: If RTC and FRAM conflict on mode, use mode 0 for both or
     *       add a separate SPI bus. DS3231 SPI also works in mode 0 read.  */
    GPIO_writePin(FRAM_CS_PIN, 1U);
    s_fram_fault_idx = 0U;
    memset(s_hold_regs_shadow, 0, sizeof(s_hold_regs_shadow));
}

/*============================================================================
 * FRAM_LoadParams()
 * Load Modbus holding registers from FRAM into shadow; called at startup.
 *===========================================================================*/
void FRAM_LoadParams(void)
{
    uint8_t  raw[FRAM_HOLD_REG_COUNT * 2U];
    uint16_t i;

    FRAM_Read(FRAM_ADDR_HOLD_REGS, raw, (uint16_t)(FRAM_HOLD_REG_COUNT * 2U));

    for(i = 0U; i < FRAM_HOLD_REG_COUNT; i++)
    {
        s_hold_regs_shadow[i] = ((uint16_t)raw[i * 2U] << 8U) | raw[i * 2U + 1U];
    }

    /* Validate: check for all-0xFF (erased FRAM) – use defaults if so      */
    uint16_t all_ff = 1U;
    for(i = 0U; i < FRAM_HOLD_REG_COUNT; i++)
    {
        if(s_hold_regs_shadow[i] != 0xFFFFU) { all_ff = 0U; break; }
    }
    if(all_ff)
    {
        /* First boot: initialise defaults */
        s_hold_regs_shadow[3]  = 8000U;   /* DC bus ref 800.0 V */
        s_hold_regs_shadow[4]  = 0U;
        s_hold_regs_shadow[5]  = 8000U;   /* Fsw 8000 Hz */
        s_hold_regs_shadow[6]  = 100U;    /* Charge I 10.0 A */
        s_hold_regs_shadow[7]  = 5520U;   /* Charge V 552.0 V */
        s_hold_regs_shadow[8]  = 800U;    /* DOD 80% */
        s_hold_regs_shadow[9]  = 8500U;   /* OV slow 850.0 V */
        s_hold_regs_shadow[10] = 10U;     /* OV slow delay 10 ms */
        FRAM_BackupParams();
    }

    /* TODO: copy s_hold_regs_shadow into modbus_rtu.c s_hold_regs array
     * via an accessor function exposed from modbus_rtu.h                   */
}

/*============================================================================
 * FRAM_BackupParams()
 * Save current holding registers to FRAM; called every 1 second from 1ms task.
 *===========================================================================*/
void FRAM_BackupParams(void)
{
    uint8_t  raw[FRAM_HOLD_REG_COUNT * 2U];
    uint16_t i;

    /* TODO: read current values from modbus_rtu.c via accessor              */
    /* For now, backup the shadow copy */
    for(i = 0U; i < FRAM_HOLD_REG_COUNT; i++)
    {
        raw[i * 2U]      = (uint8_t)(s_hold_regs_shadow[i] >> 8U);
        raw[i * 2U + 1U] = (uint8_t)(s_hold_regs_shadow[i] & 0xFFU);
    }

    FRAM_Write(FRAM_ADDR_HOLD_REGS, raw, (uint16_t)(FRAM_HOLD_REG_COUNT * 2U));
}

/*============================================================================
 * FRAM_WriteFaultLog()
 * Append a fault log entry to the FRAM ring buffer.
 *===========================================================================*/
void FRAM_WriteFaultLog(const FaultLog_t *entry)
{
    uint16_t offset = (uint16_t)(FRAM_ADDR_FAULT_LOG
                      + s_fram_fault_idx * (uint16_t)FRAM_FAULT_LOG_ENTRY_SZ);

    /* Keep index within FRAM_FAULT_LOG_ENTRY_SZ bounds (32 entries)        */
    if(s_fram_fault_idx >= FAULT_LOG_MAX_ENTRIES)
    {
        s_fram_fault_idx = 0U;   /* Wrap ring buffer                         */
    }

    FRAM_Write(offset, (const uint8_t *)entry, (uint16_t)FRAM_FAULT_LOG_ENTRY_SZ);
    s_fram_fault_idx++;
}
