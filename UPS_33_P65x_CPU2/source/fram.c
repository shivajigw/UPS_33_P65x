/*******************************************************************************
 * fram.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * FRAM (Ferroelectric RAM) parameter storage via SPIA.
 *
 * FRAM chip: FM25V05 or compatible (512 Kbit = 64 KB, SPI, 2-byte address)
 * SPI: SPIA (GPIO54 MOSI/PICO, GPIO59 MISO/POCI, GPIO56 CLK)
 * CS:  GPIO57 (pin102) – active low
 *
 * SPI configuration: Mode 1 (CPOL=0, CPHA=1), 8-bit, master, 400 kHz.
 * This matches the proven AHF_P65x FRAM driver used on the same C2000
 * platform.  The RTC is explicitly deselected before each FRAM transaction.
 * Non-FIFO blocking transfers — one byte at a time, left-justified in 16-bit
 * SPITXBUF (C28x has no native uint8_t).
 *
 * FRAM address map:
 *   0x0800 - 0x0801 : Last accepted UPS run request (0=OFF, 1=ON)
 *   0x0000 – 0x0003 : Header (map magic + format word)
 *   0x0004 – 0x04A1 : Compact parameter image (591 × 2 = 1182 bytes)
 *   0x1000 – 0x15FF : Fault log ring buffer (32 × 48 bytes = 1536 bytes)
 *   0x2000 –        : Reserved
 *
 * FRAM operations:
 *   FRAM_Init()          : Configure SPIA, SPI loopback self-test, flush stale RX
 *   FRAM_LoadParams()    : Load the compact parameter image
 *   FRAM_BackupParams()  : Save the compact parameter image (call from
 *                          background loop, NOT from ISR)
 *   FRAM_WriteFaultLog() : Append fault entry to FRAM ring buffer
 ******************************************************************************/

#include "driverlib.h"
#include "device.h"
#include "../include/modbus_regs.h"
#include "../include/ups_metering.h"
#include <string.h>

/* Group globals defined in modbus_rtu.c; extern'd via modbus_regs.h */

/* SPI loopback self-test result (set in FRAM_Init):
 *   0 = not yet run
 *   1 = PASS
 *   2 = FAIL (SPI peripheral not clocking — check wiring/clock) */
#pragma DATA_SECTION(g_spi_loopback_result, ".cpu2_debug")
#pragma DATA_SECTION(g_spi_timeout_count, ".cpu2_debug")
#pragma DATA_SECTION(g_fram_last_magic, ".cpu2_debug")
#pragma DATA_SECTION(g_fram_last_stored_crc, ".cpu2_debug")
#pragma DATA_SECTION(g_fram_last_computed_crc, ".cpu2_debug")
#pragma DATA_SECTION(g_fram_load_status, ".cpu2_debug")
uint16_t g_spi_loopback_result = 0U;
uint16_t g_spi_timeout_count = 0U;
uint16_t g_fram_last_magic = 0U;
uint16_t g_fram_last_stored_crc = 0U;
uint16_t g_fram_last_computed_crc = 0U;
uint16_t g_fram_load_status = 0U;    /* 1=valid, 2=spi fail, 3=format fail, 5=blank id */

/* ============================================================================
 * CONSTANTS
 * ========================================================================== */
#define FRAM_CS_PIN             57U
#define RTC_CS_PIN              50U

#define FRAM_CMD_WREN           0x06U
#define FRAM_CMD_WRDI           0x04U
#define FRAM_CMD_RDSR           0x05U
#define FRAM_CMD_READ           0x03U
#define FRAM_CMD_WRITE          0x02U

/* FRAM address layout */
#define FRAM_ADDR_HEADER        0x0000U  /* Map magic word                      */
#define FRAM_ADDR_FORMAT        0x0002U  /* Parameter-map format marker          */
#define FRAM_ADDR_PARAMS        0x0004U  /* Compact parameter register image     */
#define FRAM_ADDR_RUN_COMMAND   0x0800U  /* Last accepted ON/OFF request          */
#define FRAM_ADDR_FAULT_LOG     0x1000U  /* Fault log ring: 32×48 = 1536 B     */

#define FRAM_MAGIC              0xA65CU  /* Parameter-map sentinel               */
#define FRAM_FORMAT_DIRECT      0x0001U  /* Direct compact image, no data CRC    */
#define FRAM_PARAM_GROUP_COUNT  20U
#define FRAM_MAX_GROUP_REGS     48U
#define FRAM_FORCE_FACTORY_DEFAULTS 0U   /* 1 = ignore stored FRAM and use defaults */

#define FRAM_FAULT_ENTRY_BYTES  48U
#define SPIA_TIMEOUT_COUNT      50000UL
static uint16_t s_fault_idx = 0U;

typedef struct
{
    uint16_t base;
    uint16_t count;  /* Active fields plus this group's configured reserve. */
} FramParamGroup_t;

static const FramParamGroup_t s_param_groups[FRAM_PARAM_GROUP_COUNT] =
{
    { MB_BASE_IDENTITY,      MB_BASE_VERSION      - MB_BASE_IDENTITY },
    { MB_BASE_VERSION,       MB_BASE_INV_NOMINAL  - MB_BASE_VERSION },
    { MB_BASE_INV_NOMINAL,   MB_BASE_INV_USER     - MB_BASE_INV_NOMINAL },
    { MB_BASE_INV_USER,      MB_BASE_INV_CAL      - MB_BASE_INV_USER },
    { MB_BASE_INV_CAL,       MB_BASE_INV_OFF_CAL  - MB_BASE_INV_CAL },
    { MB_BASE_INV_OFF_CAL,   MB_BASE_INV_ALARM    - MB_BASE_INV_OFF_CAL },
    { MB_BASE_INV_ALARM,     MB_BASE_INV_HARM     - MB_BASE_INV_ALARM },
    { MB_BASE_INV_HARM,      MB_BASE_INV_PID      - MB_BASE_INV_HARM },
    { MB_BASE_INV_PID,       MB_BASE_OP_MODE      - MB_BASE_INV_PID },
    { MB_BASE_OP_MODE,       MB_BASE_INV_EXPERT   - MB_BASE_OP_MODE },
    { MB_BASE_INV_EXPERT,    MB_BASE_RECT_NOMINAL - MB_BASE_INV_EXPERT },
    { MB_BASE_RECT_NOMINAL,  MB_BASE_RECT_USER    - MB_BASE_RECT_NOMINAL },
    { MB_BASE_RECT_USER,     MB_BASE_RECT_CAL     - MB_BASE_RECT_USER },
    { MB_BASE_RECT_CAL,      MB_BASE_RECT_ADC_CAL - MB_BASE_RECT_CAL },
    { MB_BASE_RECT_ADC_CAL,  MB_BASE_RECT_ALARM   - MB_BASE_RECT_ADC_CAL },
    { MB_BASE_RECT_ALARM,    MB_BASE_RECT_HARM    - MB_BASE_RECT_ALARM },
    { MB_BASE_RECT_HARM,     MB_BASE_RECT_PID     - MB_BASE_RECT_HARM },
    { MB_BASE_RECT_PID,      MB_BASE_RECT_OP_MODE - MB_BASE_RECT_PID },
    { MB_BASE_RECT_OP_MODE,  MB_BASE_RECT_EXPERT  - MB_BASE_RECT_OP_MODE },
    { MB_BASE_RECT_EXPERT,   MB_PARAM_REGS        - MB_BASE_RECT_EXPERT }
};

uint16_t FRAM_ReadParamRange(uint16_t start_reg, uint16_t count,
                             uint16_t *values);

/* FRAM and the RTC (RTC_ds1390_driver.c) share this SPI bus (SPIA). Matches
 * the setup/hold margin RTC_ds1390_driver.c's own RTC_CS_LOW()/RTC_CS_HIGH()
 * already use on this same bus -- FRAM's chip-select previously had none at
 * all, which let back-to-back individual-register FRAM transactions (no
 * settling time between CS transitions) return stale/duplicate data from an
 * adjacent register. */
#define FRAM_CS_SETUP_US        2U
#define FRAM_CS_HOLD_US         20U

/* SPIA is shared with the DS1390 RTC.  The RTC uses Mode 0 and reconfigures
 * SPIA whenever it is accessed; the FRAM requires Mode 1.  Reclaim and
 * configure the bus before every FRAM transaction so an RTC read cannot leave
 * subsequent parameter reads/writes running with the wrong clock phase. */
static void FRAM_ConfigureBus(void)
{
    GPIO_writePin(RTC_CS_PIN, 1U);
    GPIO_writePin(FRAM_CS_PIN, 1U);

    SPI_disableModule(SPIA_BASE);
    SPI_setConfig(SPIA_BASE,
                  (uint32_t)(DEVICE_SYSCLK_FREQ / 4U),
                  SPI_PROT_POL0PHA1,
                  SPI_MODE_CONTROLLER,
                  400000UL,
                  8U);
    SPI_setPTESignalPolarity(SPIA_BASE, SPI_PTE_ACTIVE_LOW);
    SPI_disableFIFO(SPIA_BASE);
    SPI_disableLoopback(SPIA_BASE);
    SPI_setEmulationMode(SPIA_BASE, SPI_EMULATION_STOP_MIDWAY);
    SPI_enableModule(SPIA_BASE);

    if((HWREGH(SPIA_BASE + SPI_O_STS) & SPI_STS_INT_FLAG) != 0U)
    {
        (void)HWREGH(SPIA_BASE + SPI_O_RXBUF);
    }
}

/* ============================================================================
 * CS HELPERS
 * ========================================================================== */
static inline void FRAM_CS_Low(void)
{
    FRAM_ConfigureBus();
    GPIO_writePin(RTC_CS_PIN, 1U);
    DEVICE_DELAY_US(FRAM_CS_HOLD_US);
    GPIO_writePin(FRAM_CS_PIN, 0U);
    DEVICE_DELAY_US(FRAM_CS_SETUP_US);
}

static inline void FRAM_CS_High(void)
{
    GPIO_writePin(FRAM_CS_PIN, 1U);
    DEVICE_DELAY_US(FRAM_CS_HOLD_US);
}

/* ============================================================================
 * SPIA_Xfer
 * Exchange one SPI byte (non-FIFO blocking, matching AHF pattern).
 * C28x: left-justify 8-bit data into bits 15:8 of SPITXBUF; receive
 * result is right-justified, mask lower 8 bits.
 * ========================================================================== */
static uint16_t SPIA_Xfer(uint16_t tx)
{
    SPI_writeDataBlockingNonFIFO(SPIA_BASE, (tx & 0x00FFU) << 8U);
    return SPI_readDataBlockingNonFIFO(SPIA_BASE) & 0x00FFU;
}

static void FRAM_SendAddr(uint16_t addr)
{
    SPIA_Xfer((uint16_t)((addr >> 8U) & 0xFFU));
    SPIA_Xfer((uint16_t)(addr & 0xFFU));
}

/* ============================================================================
 * FRAM_WriteEnable — must precede every WRITE command
 * ========================================================================== */
static void FRAM_WriteEnable(void)
{
    FRAM_CS_Low();
    SPIA_Xfer(FRAM_CMD_WREN);
    FRAM_CS_High();
}

void FRAM_ReadBytes(uint16_t addr, uint16_t *buf, uint16_t len)
{
    uint16_t i;

    FRAM_CS_Low();
    SPIA_Xfer(FRAM_CMD_READ);
    FRAM_SendAddr(addr);
    for(i = 0U; i < len; i++)
    {
        buf[i] = SPIA_Xfer(0U);
    }
    FRAM_CS_High();
}

void FRAM_WriteBytes(uint16_t addr, const uint16_t *buf, uint16_t len)
{
    uint16_t i;

    FRAM_WriteEnable();
    FRAM_CS_Low();
    SPIA_Xfer(FRAM_CMD_WRITE);
    FRAM_SendAddr(addr);
    for(i = 0U; i < len; i++)
    {
        SPIA_Xfer(buf[i] & 0x00FFU);
    }
    FRAM_CS_High();
}

static uint16_t FRAM_ReadWord(uint16_t addr)
{
    uint16_t raw[2];

    FRAM_ReadBytes(addr, raw, 2U);
    return (uint16_t)((raw[0] << 8U) | raw[1]);
}

static void FRAM_WriteWord(uint16_t addr, uint16_t value)
{
    uint16_t raw[2];

    raw[0] = (uint16_t)((value >> 8U) & 0xFFU);
    raw[1] = (uint16_t)(value & 0xFFU);
    FRAM_WriteBytes(addr, raw, 2U);
}

static uint16_t FRAM_WriteVerifiedWord(uint16_t addr, uint16_t value)
{
    uint16_t attempt;

    for(attempt = 0U; attempt < 3U; attempt++)
    {
        FRAM_WriteWord(addr, value);
        if(FRAM_ReadWord(addr) == value)
        {
            return 1U;
        }
    }

    return 0U;
}

/* Persist only the requested run state. Loading this value never starts the
 * power stages automatically; an explicit HMI/monitor ON command is required
 * after every CPU reset. */
uint16_t FRAM_SaveRunCommandState(uint16_t run_on)
{
    return FRAM_WriteVerifiedWord(FRAM_ADDR_RUN_COMMAND,
                                  (run_on != 0U) ? 1U : 0U);
}

uint16_t FRAM_LoadRunCommandState(void)
{
    uint16_t value = FRAM_ReadWord(FRAM_ADDR_RUN_COMMAND);

    if(value > 1U)
    {
        value = 0U;
        (void)FRAM_WriteVerifiedWord(FRAM_ADDR_RUN_COMMAND, value);
    }

    return value;
}

/* ============================================================================
 * FRAM_SetDefaults
 * Factory defaults for g_mb_params. Called on first boot (blank FRAM).
 * ========================================================================== */
void FRAM_BackupParams(void);  /* forward declaration */

static void FRAM_SetDefaults(void)
{
    /* Zero all group structs */
    memset(&g_mb_identity,     0, sizeof(g_mb_identity));
    memset(&g_mb_version,      0, sizeof(g_mb_version));
    memset(&g_mb_inv_nominal,  0, sizeof(g_mb_inv_nominal));
    memset(&g_mb_inv_user,     0, sizeof(g_mb_inv_user));
    memset(&g_mb_inv_cal,      0, sizeof(g_mb_inv_cal));
    memset(&g_mb_inv_off_cal,  0, sizeof(g_mb_inv_off_cal));
    memset(&g_mb_inv_alarm,    0, sizeof(g_mb_inv_alarm));
    memset(&g_mb_inv_harm,     0, sizeof(g_mb_inv_harm));
    memset(&g_mb_inv_pid,      0, sizeof(g_mb_inv_pid));
    memset(&g_mb_op_mode,      0, sizeof(g_mb_op_mode));
    memset(&g_mb_inv_expert,   0, sizeof(g_mb_inv_expert));
    memset(&g_mb_rect_nominal, 0, sizeof(g_mb_rect_nominal));
    memset(&g_mb_rect_user,    0, sizeof(g_mb_rect_user));
    memset(&g_mb_rect_cal,     0, sizeof(g_mb_rect_cal));
    memset(&g_mb_rect_adc_cal, 0, sizeof(g_mb_rect_adc_cal));
    memset(&g_mb_rect_alarm,   0, sizeof(g_mb_rect_alarm));
    memset(&g_mb_rect_harm,    0, sizeof(g_mb_rect_harm));
    memset(&g_mb_rect_pid,     0, sizeof(g_mb_rect_pid));
    memset(&g_mb_rect_op_mode, 0, sizeof(g_mb_rect_op_mode));
    memset(&g_mb_rect_expert,  0, sizeof(g_mb_rect_expert));

    /* --- Identity --------------------------------------------------------- */
    g_mb_identity.product_id    = 1U;
    g_mb_identity.system_rating = 330U;    /* 33.0 kVA */
    g_mb_identity.serial_no     = 1U;

    /* --- Version ---------------------------------------------------------- */
    g_mb_version.dsp_version     = 1U;
    g_mb_version.display_version = 1U;

    /* --- Inv Nominal ------------------------------------------------------ */
    g_mb_inv_nominal.nominal_kw    = 300U;   /* 30.0 kW  */
    g_mb_inv_nominal.nominal_kva   = 330U;   /* 33.0 kVA */
    g_mb_inv_nominal.nominal_out_v = 2300U;  /* 230.0 V  */
    g_mb_inv_nominal.out_freq      = 500U;   /* 50.0 Hz  */
    g_mb_inv_nominal.modbus_id     = 1U;

    /* --- Inv User --------------------------------------------------------- */
    g_mb_inv_user.out_uv            = 1800U;
    g_mb_inv_user.out_ov            = 2800U;
    g_mb_inv_user.out_uv_delay      = 100U;
    g_mb_inv_user.out_ov_delay      = 100U;
    g_mb_inv_user.out_ok_voltage    = 2300U;
    g_mb_inv_user.out_ok_delay      = 1000U;
    g_mb_inv_user.out_voltage_ref   = 2300U;
    g_mb_inv_user.bypass_uv         = 1800U;
    g_mb_inv_user.bypass_ov         = 2800U;
    g_mb_inv_user.bypass_freq_min   = 450U;
    g_mb_inv_user.bypass_freq_max   = 550U;
    g_mb_inv_user.bypass_uv_delay   = 100U;
    g_mb_inv_user.bypass_ov_delay   = 100U;
    g_mb_inv_user.bypass_freq_delay = 100U;
    g_mb_inv_user.bypass_fail_delay = 100U;
    g_mb_inv_user.bypass_ok_voltage = 2300U;
    g_mb_inv_user.bypass_ok_delay   = 100U;
    g_mb_inv_user.ss_con_on_v       = 2300U;

    /* --- Inv Cal: all calibration factors = 1.000 (raw 1000) ------------- */
    {
        MbInvCal_t *c = &g_mb_inv_cal;
        c->out_v_u_cal  = 1000U; c->out_v_v_cal  = 1000U; c->out_v_w_cal  = 1000U;
        c->out_i_u_cal  = 1000U; c->out_i_v_cal  = 1000U; c->out_i_w_cal  = 1000U;
        c->out_kw_u_cal = 1000U; c->out_kw_v_cal = 1000U; c->out_kw_w_cal = 1000U;
        c->inv_v_u_cal  = 1000U; c->inv_v_v_cal  = 1000U; c->inv_v_w_cal  = 1000U;
        c->inv_i_u_cal  = 1000U; c->inv_i_v_cal  = 1000U; c->inv_i_w_cal  = 1000U;
        c->bypass_v_r_cal = 1000U; c->bypass_v_y_cal = 1000U; c->bypass_v_b_cal = 1000U;
        c->dc_v_pos_cal = 1000U; c->dc_v_neg_cal = 1000U;
        /* Full-scale defaults match this board's validated transducer scale
         * (system_params.h's OUTPUT/INV/BYPASS_VOLT_FULLSCALE_V,
         * OUTPUT_CURR_FULLSCALE_A, INV_BRIDGE_CURR_FULLSCALE_A,
         * DCBUS_POS/NEG_FULLSCALE_V), not ref's generic placeholder values --
         * a mismatch here silently overrides CPU1's compiled fallback via
         * Cpu2ToCpu1Data once this calibration path goes live. */
        c->out_v_max    = 8000U; c->out_i_max    = 3000U;
        c->inv_v_max    = 8000U; c->inv_i_max    = 3000U;
        c->bypass_v_max = 8000U;
        c->dc_v_pos_max = 6300U; c->dc_v_neg_max = 6300U;
    }

    /* --- Inv Alarm -------------------------------------------------------- */
    g_mb_inv_alarm.dc_ok_level       = 6500U;
    /* Per-capacitor, V x10 (main_cpu2.c's PublishCpu2ParamsFromModbus() --
     * 4250 -> 425.0V/cap, same real trip point as before this register's
     * convention was corrected; was 8500 under the old, wrong 0.05f scale). */
    g_mb_inv_alarm.dc_ov_level       = 4250U;
    g_mb_inv_alarm.dc_ov_delay       = 50U;
    /* Per-capacitor, V x10 -- 2750 -> 275.0V/cap (was 5500 under 0.05f). */
    g_mb_inv_alarm.dc_uv_level       = 2750U;
    g_mb_inv_alarm.dc_uv_delay       = 100U;
    g_mb_inv_alarm.overload_110_time = 600U;
    g_mb_inv_alarm.overload_125_time = 100U;
    g_mb_inv_alarm.overload_150_time = 10U;
    g_mb_inv_alarm.ot_trip_level     = 900U;
    g_mb_inv_alarm.ot_alarm_level    = 800U;
    g_mb_inv_alarm.ot_trip_delay     = 1000U;
    g_mb_inv_alarm.oc_delay          = 50U;
    g_mb_inv_alarm.dsat_disable      = 0U;
    g_mb_inv_alarm.dsat_level        = 0U;
    g_mb_inv_alarm.dsat_delay        = 1U;

    /* --- Inv PID defaults ------------------------------------------------- */
    {
        MbInvPid_t *p = &g_mb_inv_pid;
        /* UPS_Inv_P65x GV_OPV defaults: Kp=.4, Ki=.003, clamp +/-0.4 pu. */
        p->op_v_pos_iq.kp = 400; p->op_v_pos_iq.ki = 3;
        p->op_v_pos_iq.kd = 0;   p->op_v_pos_iq.out_max = 400; p->op_v_pos_iq.out_min = -400;
        p->op_v_pos_id.kp = 400; p->op_v_pos_id.ki = 3;
        p->op_v_pos_id.kd = 0;   p->op_v_pos_id.out_max = 400; p->op_v_pos_id.out_min = -400;
        p->op_v_neg_iq.kp = 400; p->op_v_neg_iq.ki = 3;
        p->op_v_neg_iq.kd = 0;   p->op_v_neg_iq.out_max = 400; p->op_v_neg_iq.out_min = -400;
        p->op_v_neg_id.kp = 400; p->op_v_neg_id.ki = 3;
        p->op_v_neg_id.kd = 0;   p->op_v_neg_id.out_max = 400; p->op_v_neg_id.out_min = -400;
    }

    /* --- Op Mode ---------------------------------------------------------- */
    g_mb_op_mode.stand_alone = 1U;

    /* --- Inv Expert ------------------------------------------------------- */
    g_mb_inv_expert.sw_freq_inv           = 5250U;
    g_mb_inv_expert.sampling_freq         = 10500U;
    g_mb_inv_expert.dead_band             = 200U;
    g_mb_inv_expert.g_vff                 = 1000U;
    g_mb_inv_expert.g_hc                  = 500U;
    g_mb_inv_expert.g_vref                = 1000U;
    g_mb_inv_expert.g_iff                 = 500U;
    g_mb_inv_expert.g_invc                = 1000U;
    g_mb_inv_expert.dc_voltage_ref        = 7000U;
    g_mb_inv_expert.inv_voltage_ref       = 2300U;
    g_mb_inv_expert.slew_rate             = 10000U;
    g_mb_inv_expert.transfer_delay        = 200U;
    g_mb_inv_expert.retransfer_v_diff     = 50U;
    g_mb_inv_expert.retransfer_overlap_dly= 20U;
    g_mb_inv_expert.sync_freq_diff        = 2U;
    g_mb_inv_expert.sync_phase_lock_range = 50U;
    g_mb_inv_expert.async_transfer_delay  = 50U;

    /* --- Rect Nominal ----------------------------------------------------- */
    g_mb_rect_nominal.nominal_input_v = 2300U;
    g_mb_rect_nominal.modbus_id       = 2U;
    g_mb_rect_nominal.rect_frequency  = 500U;
    g_mb_rect_nominal.nominal_kw      = 300U;
    g_mb_rect_nominal.nominal_kva     = 330U;

    /* --- Rect User -------------------------------------------------------- */
    g_mb_rect_user.batt_float_v         = 5480U;
    g_mb_rect_user.batt_boost_v         = 5640U;
    g_mb_rect_user.batt_chg_current     = 500U;
    g_mb_rect_user.batt_nominal_v       = 5000U;
    g_mb_rect_user.batt_ov              = 5600U;
    g_mb_rect_user.batt_low_trip_v      = 4200U;
    g_mb_rect_user.batt_low_pre_alarm_v = 4500U;
    g_mb_rect_user.batt_low_level_delay = 5000U;
    g_mb_rect_user.input_uv             = 1800U;
    g_mb_rect_user.input_ov             = 2800U;
    g_mb_rect_user.input_freq_min       = 450U;
    g_mb_rect_user.input_freq_max       = 550U;
    g_mb_rect_user.input_uv_delay       = 500U;
    g_mb_rect_user.input_ov_delay       = 100U;
    g_mb_rect_user.input_freq_delay     = 500U;
    g_mb_rect_user.input_fail_delay     = 100U;
    g_mb_rect_user.input_ok_v           = 2100U;
    g_mb_rect_user.input_ok_delay       = 5000U;
    g_mb_rect_user.walk_in_time         = 5000U;

    /* --- Rect Cal: all calibration factors = 1.000 ----------------------- */
    {
        MbRectCal_t *c = &g_mb_rect_cal;
        c->input_i_r_cal = 1000U; c->input_i_y_cal = 1000U; c->input_i_b_cal = 1000U;
        c->input_v_r_cal = 1000U; c->input_v_y_cal = 1000U; c->input_v_b_cal = 1000U;
        c->input_kw_r_cal = 1000U; c->input_kw_y_cal = 1000U; c->input_kw_b_cal = 1000U;
        c->batt_v_pos_cal = 1000U; c->batt_v_neg_cal = 1000U;
        c->batt_i_chg_pos_cal  = 1000U; c->batt_i_dchg_pos_cal = 1000U;
        c->batt_i_chg_neg_cal  = 1000U; c->batt_i_dchg_neg_cal = 1000U;
        c->dc_v_pos_cal = 1000U; c->dc_v_neg_cal = 1000U;
        c->rect_bridge_i_r_cal = 1000U;
        c->rect_bridge_i_y_cal = 1000U;
        c->rect_bridge_i_b_cal = 1000U;
        c->boost1_bridge_i_cal = 1000U;
        c->boost2_bridge_i_cal = 1000U;
        /* Same reasoning as the inv cal block above -- match this board's
         * validated compiled fallback (system_params.h), not ref's generic
         * placeholder values. */
        c->input_i_max  = 3000U; c->input_v_max  = 8000U; c->input_kw_max = 400U;
        c->batt_v_max   = 7000U;
        c->dc_v_pos_max = 6300U; c->dc_v_neg_max = 6300U;
    }

    /* --- Rect Alarm ------------------------------------------------------- */
    /* Per-capacitor, V x10 -- 4250 -> 425.0V/cap. Was 8500 (850.0V/cap), 2x
     * the intended trip point -- rect_dc_ov_level_V's scaling (main_cpu2.c)
     * was already correct (0.1f, per-capacitor), only this default was
     * wrong, silently overriding the safe 425.0V/cap compile-time default
     * (OVERVOLT_DC_SLOW_V) at every boot via Prot_UpdateAdvParams(). */
    g_mb_rect_alarm.dc_ov_level           = 4250U;
    g_mb_rect_alarm.dc_ov_delay           = 50U;
    g_mb_rect_alarm.walk_in_time          = 5000U;
    g_mb_inv_harm.harm_mu = 100U;  /* Common learning rate 0.100 */
    g_mb_rect_harm.harm_mu = 100U;
    g_mb_rect_alarm.overload_102_time = 36000U; /* 3600 seconds */
    g_mb_rect_alarm.overload_125_time     = 100U;
    g_mb_rect_alarm.overload_150_time     = 10U;
    g_mb_rect_alarm.ot_trip_level         = 900U;
    g_mb_rect_alarm.ot_alarm_level        = 800U;
    g_mb_rect_alarm.ot_delay              = 1000U;
    g_mb_rect_alarm.oc_delay              = 50U;
    g_mb_rect_alarm.precharge_holdoff_dly = 2000U;
    g_mb_rect_alarm.dsat_enable           = 1U;
    g_mb_rect_alarm.boost_ot_trip_level   = 900U;
    g_mb_rect_alarm.boost_ot_alarm_level  = 800U;

    /* --- Rect PID defaults ------------------------------------------------ */
    {
        MbRectPid_t *p = &g_mb_rect_pid;
        /* UPS_Rect_P65x per-unit PI defaults (raw values are x0.001).
         * ki is DOUBLED vs ref's own tuned value -- rectifier_ctrl.c's
         * Rectifier_Init() runs these loops at half ref's update rate (1x
         * Fsw vs ref's 2x), so ki must double to preserve ref's tuned
         * integral bandwidth (see that function's comment for the full
         * derivation). kp/out_min/out_max are not Ts-dependent and are
         * ref's values unchanged. These FRAM defaults previously still had
         * ref's un-doubled ki (an under-tuned, slow-to-converge DC bus/
         * current loop) because the fix was applied only to
         * rectifier_ctrl.c's compiled fallback and never mirrored here --
         * any nonzero Modbus/FRAM value unconditionally overrides that
         * compiled default via Rectifier_ApplyParams(), so the stale value
         * was silently winning every boot. */
        p->ip_i_pos_iq.kp = 600; p->ip_i_pos_iq.ki = 20;
        p->ip_i_pos_iq.kd = 0;   p->ip_i_pos_iq.out_max = 800; p->ip_i_pos_iq.out_min = -800;
        p->ip_i_pos_id.kp = 600; p->ip_i_pos_id.ki = 20;
        p->ip_i_pos_id.kd = 0;   p->ip_i_pos_id.out_max = 600; p->ip_i_pos_id.out_min = -600;
        p->ip_i_neg_iq.kp = 300; p->ip_i_neg_iq.ki = 6;
        p->ip_i_neg_iq.kd = 0;   p->ip_i_neg_iq.out_max = 400; p->ip_i_neg_iq.out_min = -400;
        p->ip_i_neg_id.kp = 300; p->ip_i_neg_id.ki = 6;
        p->ip_i_neg_id.kd = 0;   p->ip_i_neg_id.out_max = 400; p->ip_i_neg_id.out_min = -400;
        p->dc_v.kp   = 1300; p->dc_v.ki   = 20;
        p->dc_v.kd   = 0;    p->dc_v.out_max   = 970; p->dc_v.out_min   = -970;
        /* ki doubled same as the loops above (buckboost_ctrl.c's
         * BuckBoost_Init() runs at the same halved call rate as the
         * rectifier). batt_i.out_max was 970 (0.97), matching neither ref's
         * GI_BI_PI_MAX (1.0) nor any derived value -- corrected to 1000. */
        p->batt_v.kp = 800; p->batt_v.ki = 20;
        p->batt_v.kd = 0;   p->batt_v.out_max = 950; p->batt_v.out_min = 0;
        p->batt_i.kp = 600; p->batt_i.ki = 100;
        p->batt_i.kd = 0;   p->batt_i.out_max = 1000; p->batt_i.out_min = 0;
        /* Boost/discharge DC-bus voltage loop -- added this session (register
         * map grew 35->40 words). Matches BuckBoost_Init()'s compiled
         * fallback (kp=0.9/ki=0.04/out_min=-0.2/out_max=0.8) so the loop is
         * never actually zero at boot -- see the gap-fill below for existing
         * FRAM images that predate this field. */
        p->boost_v.kp = 900; p->boost_v.ki = 40;
        p->boost_v.kd = 0;   p->boost_v.out_max = 800; p->boost_v.out_min = -200;
    }

    /* --- Rect Expert ------------------------------------------------------ */
    g_mb_rect_expert.sw_freq_rect    = 5250U;
    g_mb_rect_expert.sw_freq_charger = 5250U;
    g_mb_rect_expert.sw_freq_booster = 5250U;
    g_mb_rect_expert.sampling_freq   = 10500U;
    g_mb_rect_expert.dead_band       = 200U;
    g_mb_rect_expert.dc_voltage_ref  = 7000U;
    g_mb_rect_expert.boost_voltage_ref = 7000U;
    g_mb_rect_expert.buck_to_boost_v = 6800U;
    g_mb_rect_expert.boost_to_buck_v = 7200U;
    g_mb_rect_expert.g_hc            = 500U;
    g_mb_rect_expert.g_recc          = 1000U;
    g_mb_rect_expert.g_vff           = 1000U;
}

/* ============================================================================
 * FRAM_Init
 * Configure SPIA for FRAM:
 *   Mode 1 (CPOL=0, CPHA=1), 400 kHz, 8-bit, non-FIFO.
 * Runs SPI loopback self-test and flushes any stale RX byte.
 * ========================================================================== */
void FRAM_Init(void)
{
    /* SPIA: Mode 1 (CPOL=0 CPHA=1), master, 400 kHz, 8-bit, non-FIFO.
     * LSPCLK = CPU/4 = 50 MHz (set by SysCtl_setLowSpeedClock in Device_init). */
    FRAM_ConfigureBus();

    /* Keep external SPI devices deselected during internal loopback. */
    GPIO_writePin(RTC_CS_PIN, 1U);
    FRAM_CS_High();

    /* SPI loopback self-test: enables internal loopback (MOSI→MISO),
     * sends 0xA5, checks the echo. CS is kept high (FRAM excluded).
     * g_spi_loopback_result = 1 (PASS) or 2 (FAIL).                         */
    {
        uint16_t lb_rx;
        g_spi_timeout_count = 0U;
        SPI_enableLoopback(SPIA_BASE);
        lb_rx = SPIA_Xfer(0xA5U);
        g_spi_loopback_result = ((g_spi_timeout_count == 0U) &&
                                 (lb_rx == 0xA5U)) ? 1U : 2U;
        SPI_disableLoopback(SPIA_BASE);
        /* Drain any residual RX byte left by loopback */
        if((HWREGH(SPIA_BASE + SPI_O_STS) & SPI_STS_INT_FLAG) != 0U)
            (void)HWREGH(SPIA_BASE + SPI_O_RXBUF);
    }

    /* Ensure external SPI devices are deasserted on the SPIA bus. */
    GPIO_writePin(RTC_CS_PIN, 1U);
    FRAM_CS_High();

    /* Flush stale RX from warm-reset debug session */
    if((HWREGH(SPIA_BASE + SPI_O_STS) & SPI_STS_INT_FLAG) != 0U)
        (void)HWREGH(SPIA_BASE + SPI_O_RXBUF);

    s_fault_idx = 0U;
}

/* ============================================================================
 * FRAM_LoadParams
 * Load each group directly; parameter data has no stored/computed CRC check.
 * ========================================================================== */
void FRAM_LoadParams(void)
{
    uint16_t group_idx;
    uint16_t magic;
    uint16_t format;
    uint16_t values[FRAM_MAX_GROUP_REGS];

    if(g_spi_loopback_result != 1U)
    {
        FRAM_SetDefaults();
        g_fram_load_status = 2U;
        return;
    }

#if FRAM_FORCE_FACTORY_DEFAULTS
    FRAM_SetDefaults();
    g_fram_load_status = 6U;    /* Forced factory defaults for settings */
    return;
#endif

    magic = FRAM_ReadWord(FRAM_ADDR_HEADER);
    format = FRAM_ReadWord(FRAM_ADDR_FORMAT);
    g_fram_last_magic = magic;

    if((magic != FRAM_MAGIC) || (format != FRAM_FORMAT_DIRECT))
    {
        FRAM_SetDefaults();
        /* Migrate an old/blank FRAM image immediately.  Normal Modbus writes
         * can then remain short, range-local transactions. */
        FRAM_BackupParams();
        g_fram_load_status = 3U;
        return;
    }

    FRAM_SetDefaults();

    for(group_idx = 0U; group_idx < FRAM_PARAM_GROUP_COUNT; group_idx++)
    {
        uint16_t i;
        const FramParamGroup_t *group = &s_param_groups[group_idx];

        FRAM_CS_Low();
        SPIA_Xfer(FRAM_CMD_READ);
        FRAM_SendAddr((uint16_t)(FRAM_ADDR_PARAMS + (group->base * 2U)));
        for(i = 0U; i < group->count; i++)
        {
            uint16_t hi = SPIA_Xfer(0U);
            uint16_t lo = SPIA_Xfer(0U);
            values[i] = (uint16_t)((hi << 8U) | lo);
        }
        FRAM_CS_High();

        for(i = 0U; i < group->count; i++)
        {
            uint16_t *ptr = MB_RegPtr((uint16_t)(group->base + i));
            if(ptr != NULL) { *ptr = values[i]; }
        }
    }

    /* Reject an all-zero identity block. This can happen if a previous debug
     * build saved blank RAM with a valid CRC. */
    if((g_mb_identity.product_id == 0U) &&
       (g_mb_identity.system_rating == 0U) &&
       (g_mb_identity.serial_no == 0U))
    {
        FRAM_SetDefaults();
        FRAM_BackupParams();
        g_fram_load_status = 5U;
        return;
    }

    /* Formerly reserved slots may be zero in existing FRAM images.
     * Keep valid saved settings; restore defaults for unset/invalid values. */
    if(g_mb_inv_harm.harm_mu == 0U || g_mb_inv_harm.harm_mu >= 1000U)
        g_mb_inv_harm.harm_mu = 100U;
    if(g_mb_rect_harm.harm_mu == 0U || g_mb_rect_harm.harm_mu >= 1000U)
        g_mb_rect_harm.harm_mu = 100U;
    if(g_mb_rect_alarm.overload_102_time == 0U)
        g_mb_rect_alarm.overload_102_time = 36000U;

    /* Buck-boost PID loops: a loop is only treated as "unset" when BOTH kp
     * and ki read back as exactly zero -- a deliberately-configured single
     * zero gain (e.g. ki=0 for pure-P tuning) must survive untouched. This
     * mirrors the harm_mu/overload_102_time gap-fill above and is what lets
     * BuckBoost_ApplyParams() assign these fields unconditionally instead of
     * guarding every tick with ">0.0f". */
    if(g_mb_rect_pid.batt_i.kp == 0 && g_mb_rect_pid.batt_i.ki == 0)
    {
        g_mb_rect_pid.batt_i.kp = 600; g_mb_rect_pid.batt_i.ki = 100;
        g_mb_rect_pid.batt_i.out_max = 1000; g_mb_rect_pid.batt_i.out_min = 0;
    }
    if(g_mb_rect_pid.batt_v.kp == 0 && g_mb_rect_pid.batt_v.ki == 0)
    {
        g_mb_rect_pid.batt_v.kp = 800; g_mb_rect_pid.batt_v.ki = 20;
        g_mb_rect_pid.batt_v.out_max = 950; g_mb_rect_pid.batt_v.out_min = 0;
    }
    if(g_mb_rect_pid.boost_v.kp == 0 && g_mb_rect_pid.boost_v.ki == 0)
    {
        g_mb_rect_pid.boost_v.kp = 900; g_mb_rect_pid.boost_v.ki = 40;
        g_mb_rect_pid.boost_v.out_max = 800; g_mb_rect_pid.boost_v.out_min = -200;
    }

    g_fram_last_stored_crc = 0U;
    g_fram_last_computed_crc = 0U;
    g_fram_load_status = 1U;
}

/* ============================================================================
 * FRAM_BackupParams
 * Write the compact parameter image. The magic is
 * committed last so an interrupted backup is rejected on the next boot.
 *
 * IMPORTANT: Do NOT call from an ISR.
 * Call from the background loop when g_fram_backup_req flag is set.
 * ========================================================================== */
void FRAM_BackupParams(void)
{
    uint16_t i;

    /* Use verified word transactions.  A single long WRITE transaction can
     * monopolize the shared FRAM/RTC SPI bus and block the Modbus response. */
    if(FRAM_WriteVerifiedWord(FRAM_ADDR_HEADER, 0U) == 0U) { return; }
    if(FRAM_WriteVerifiedWord(FRAM_ADDR_FORMAT, FRAM_FORMAT_DIRECT) == 0U) { return; }

    for(i = 0U; i < MB_PARAM_REGS; i++)
    {
        uint16_t *ptr = MB_RegPtr(i);
        uint16_t val  = ptr ? *ptr : 0U;
        uint16_t addr = (uint16_t)(FRAM_ADDR_PARAMS + (i * 2U));

        if(FRAM_WriteVerifiedWord(addr, val) == 0U) { return; }

        if((i & 0x001FU) == 0x001FU)
        {
            SysCtl_serviceWatchdog();
        }
    }

    (void)FRAM_WriteVerifiedWord(FRAM_ADDR_HEADER, FRAM_MAGIC);
}

uint16_t FRAM_ReadParamReg(uint16_t reg_addr)
{
    uint16_t value;

    if(FRAM_ReadParamRange(reg_addr, 1U, &value) == 0U)
    {
        return 0U;
    }

    return value;
}

uint16_t FRAM_ReadParamRange(uint16_t start_reg, uint16_t count,
                             uint16_t *values)
{
    uint16_t i;

    if((values == NULL) ||
       (count == 0U) ||
       (start_reg >= MB_PARAM_REGS) ||
       (((uint32_t)start_reg + (uint32_t)count) > (uint32_t)MB_PARAM_REGS))
    {
        return 0U;
    }

    /* Read adjacent registers under one chip-select assertion.  Besides being
     * faster, this prevents the stale/duplicate data seen when FC03 issued a
     * separate SPI transaction for every register in a multi-register read. */
    FRAM_CS_Low();
    SPIA_Xfer(FRAM_CMD_READ);
    FRAM_SendAddr((uint16_t)(FRAM_ADDR_PARAMS + (start_reg * 2U)));
    for(i = 0U; i < count; i++)
    {
        uint16_t hi = SPIA_Xfer(0U);
        uint16_t lo = SPIA_Xfer(0U);
        values[i] = (uint16_t)((hi << 8U) | lo);
    }
    FRAM_CS_High();

    return 1U;
}

uint16_t FRAM_WriteParamRange(uint16_t start_reg, uint16_t count)
{
    uint16_t i;

    if((count == 0U) ||
       (start_reg >= MB_PARAM_REGS) ||
       (((uint32_t)start_reg + (uint32_t)count) > (uint32_t)MB_PARAM_REGS))
    {
        return 0U;
    }

    /* Initialize the complete direct-image format once. */
    if((FRAM_ReadWord(FRAM_ADDR_HEADER) != FRAM_MAGIC) ||
       (FRAM_ReadWord(FRAM_ADDR_FORMAT) != FRAM_FORMAT_DIRECT))
    {
        FRAM_BackupParams();
        return ((FRAM_ReadWord(FRAM_ADDR_HEADER) == FRAM_MAGIC) &&
                (FRAM_ReadWord(FRAM_ADDR_FORMAT) == FRAM_FORMAT_DIRECT)) ? 1U : 0U;
    }

    for(i = 0U; i < count; i++)
    {
        uint16_t reg  = start_reg + i;
        uint16_t addr = (uint16_t)(FRAM_ADDR_PARAMS + (reg * 2U));
        uint16_t *ptr = MB_RegPtr(reg);
        uint16_t val  = ptr ? *ptr : 0U;
        if(FRAM_WriteVerifiedWord(addr, val) == 0U)
        {
            return 0U;
        }
    }

    return 1U;
}

/* ============================================================================
 * FRAM_WriteFaultLog
 * Append fault entry to the FRAM ring buffer (32-entry wrap, 48 bytes each).
 * ========================================================================== */
void FRAM_WriteFaultLog(const FaultLog_t *entry)
{
    const uint8_t *src = (const uint8_t *)entry;
    uint16_t i;
    uint16_t offset;

    if(s_fault_idx >= FAULT_LOG_MAX_ENTRIES) { s_fault_idx = 0U; }

    offset = (uint16_t)(FRAM_ADDR_FAULT_LOG
                        + s_fault_idx * FRAM_FAULT_ENTRY_BYTES);

    FRAM_WriteEnable();
    FRAM_CS_Low();
    SPIA_Xfer(FRAM_CMD_WRITE);
    SPIA_Xfer((uint16_t)((offset >> 8U) & 0xFFU));
    SPIA_Xfer((uint16_t)(offset & 0xFFU));
    for(i = 0U; i < FRAM_FAULT_ENTRY_BYTES; i++)
    {
        SPIA_Xfer((uint16_t)src[i]);
    }
    FRAM_CS_High();

    s_fault_idx++;
}
