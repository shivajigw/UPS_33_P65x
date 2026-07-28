/*******************************************************************************
 * fram.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * FRAM (Ferroelectric RAM) parameter storage via SPIA.
 *
 * FRAM chip: FM25V10 or compatible (1 Mbit = 128 KB, SPI)
 * SPI: SPIA (GPIO54 MOSI, GPIO59 MISO, GPIO56 CLK)
 * CS:  GPIO57 (pin102) – active low
 *
 * FRAM address map:
 *   0x0000 – 0x0F9F : MbParams_t holding registers  (2000 × 2 = 4000 bytes)
 *   0x1000 – 0x15FF : Fault log ring buffer          (32 × 48 bytes = 1536 bytes)
 *   0x2000 –        : Reserved for future use
 *
 * All 4000 bytes of MbParams_t.regs[] are stored in a single SPI transaction
 * (no intermediate byte buffer required, FM25V10 allows arbitrary burst length).
 *
 * PID parameters are stored as uint16_t register pairs inside MbParams_t
 * (inv_pid_raw[] / rect_pid_raw[]).  Use MB_PID_WRITE_F32 / MB_PID_READ_F32
 * macros in the Modbus handler to serialise / deserialise the float values.
 *
 * FRAM operations:
 *   FRAM_Init()          : CS idle, clear state
 *   FRAM_LoadParams()    : Load MbParams_t from FRAM at startup; apply defaults
 *                          if FRAM is erased (all 0xFF)
 *   FRAM_BackupParams()  : Save MbParams_t to FRAM (call every ~1 s)
 *   FRAM_WriteFaultLog() : Append fault entry to FRAM ring buffer
 *
 * FRAM SPI commands:
 *   0x06: WREN   0x04: WRDI   0x05: RDSR
 *   0x03: READ   0x02: WRITE
 ******************************************************************************/

#include "driverlib.h"
#include "device.h"
#include "../include/modbus_regs.h"
#include "../include/ups_metering.h"
#include <string.h>

/* External MbParams_t owned by modbus_rtu.c (CPU2) */
extern MbParams_t g_mb_params;

/* ============================================================================
 * CONSTANTS
 * ========================================================================== */
#define FRAM_CS_PIN             57U

/* SPI commands */
#define FRAM_CMD_WREN           0x06U
#define FRAM_CMD_WRDI           0x04U
#define FRAM_CMD_RDSR           0x05U
#define FRAM_CMD_READ           0x03U
#define FRAM_CMD_WRITE          0x02U

/* FRAM address regions */
#define FRAM_ADDR_PARAMS        0x0000U  /* MbParams_t: 2000×2 = 4000 bytes    */
#define FRAM_ADDR_FAULT_LOG     0x1000U  /* Fault log : 32×48  = 1536 bytes    */

#define FRAM_PARAMS_BYTES       ((uint16_t)(MB_TOTAL_REGS * 2U))  /* 4000      */

/* Fault log */
#define FRAM_FAULT_ENTRY_BYTES  48U      /* Physical bytes per FaultLog_t entry */

static uint16_t s_fault_idx = 0U;

/* ============================================================================
 * SPI HELPERS
 * ========================================================================== */
static uint16_t FRAM_SPI_Exchange(uint16_t tx)
{
    while(SPI_getTxFIFOStatus(SPIA_BASE) == SPI_FIFO_TX16) {}
    SPI_writeDataBlockingFIFO(SPIA_BASE, (uint16_t)(tx << 8U));
    while(SPI_getRxFIFOStatus(SPIA_BASE) == SPI_FIFO_RX0) {}
    return SPI_readDataBlockingFIFO(SPIA_BASE) & 0xFFU;
}

static void FRAM_WriteEnable(void)
{
    GPIO_writePin(FRAM_CS_PIN, 0U);
    FRAM_SPI_Exchange(FRAM_CMD_WREN);
    GPIO_writePin(FRAM_CS_PIN, 1U);
}

void FRAM_BackupParams(void);  /* forward declaration */

/* ============================================================================
 * FRAM_SetDefaults()
 * Populate g_mb_params with factory defaults.
 * Called on first boot (erased FRAM) before FRAM_BackupParams().
 * ========================================================================== */
static void FRAM_SetDefaults(void)
{
    memset(&g_mb_params, 0, sizeof(g_mb_params));

    /* --- Identity --------------------------------------------------------- */
    g_mb_params.f.identity.product_id    = 1U;
    g_mb_params.f.identity.system_rating = 330U;    /* 33.0 kVA              */

    /* --- Version ---------------------------------------------------------- */
    g_mb_params.f.version.dsp_version     = 1U;
    g_mb_params.f.version.display_version = 1U;

    /* --- Inv Nominal ------------------------------------------------------ */
    g_mb_params.f.inv_nominal.nominal_kw     = 300U;   /* 30.0 kW             */
    g_mb_params.f.inv_nominal.nominal_kva    = 330U;   /* 33.0 kVA            */
    g_mb_params.f.inv_nominal.nominal_out_v  = 2300U;  /* 230.0 V             */
    g_mb_params.f.inv_nominal.out_freq       = 500U;   /* 50.0 Hz             */
    g_mb_params.f.inv_nominal.modbus_id      = 1U;

    /* --- Inv User --------------------------------------------------------- */
    g_mb_params.f.inv_user.out_uv            = 1800U;  /* 180.0 V             */
    g_mb_params.f.inv_user.out_ov            = 2800U;  /* 280.0 V             */
    g_mb_params.f.inv_user.out_uv_delay      = 100U;   /* 100 ms              */
    g_mb_params.f.inv_user.out_ov_delay      = 100U;
    g_mb_params.f.inv_user.out_ok_voltage    = 2300U;  /* 230.0 V             */
    g_mb_params.f.inv_user.out_ok_delay      = 100U;
    g_mb_params.f.inv_user.out_voltage_ref   = 2300U;
    g_mb_params.f.inv_user.bypass_uv         = 1800U;
    g_mb_params.f.inv_user.bypass_ov         = 2800U;
    g_mb_params.f.inv_user.bypass_freq_min   = 450U;   /* 45.0 Hz             */
    g_mb_params.f.inv_user.bypass_freq_max   = 550U;   /* 55.0 Hz             */
    g_mb_params.f.inv_user.bypass_uv_delay   = 100U;
    g_mb_params.f.inv_user.bypass_ov_delay   = 100U;
    g_mb_params.f.inv_user.bypass_freq_delay = 100U;
    g_mb_params.f.inv_user.bypass_fail_delay = 100U;
    g_mb_params.f.inv_user.bypass_ok_voltage = 2300U;
    g_mb_params.f.inv_user.bypass_ok_delay   = 100U;

    /* --- Inv Cal: all calibration factors = 1.000 (raw 1000) ------------- */
    {
        MbInvCal_t *c = &g_mb_params.f.inv_cal;
        c->out_v_u_cal  = 1000U; c->out_v_v_cal  = 1000U; c->out_v_w_cal  = 1000U;
        c->out_i_u_cal  = 1000U; c->out_i_v_cal  = 1000U; c->out_i_w_cal  = 1000U;
        c->out_kw_u_cal = 1000U; c->out_kw_v_cal = 1000U; c->out_kw_w_cal = 1000U;
        c->inv_v_u_cal  = 1000U; c->inv_v_v_cal  = 1000U; c->inv_v_w_cal  = 1000U;
        c->inv_i_u_cal  = 1000U; c->inv_i_v_cal  = 1000U; c->inv_i_w_cal  = 1000U;
        c->bypass_v_r_cal = 1000U; c->bypass_v_y_cal = 1000U; c->bypass_v_b_cal = 1000U;
        c->dc_v_pos_cal = 1000U; c->dc_v_neg_cal = 1000U;
        c->out_v_max    = 3000U;  /* 300.0 V full-scale                      */
        c->out_i_max    = 1500U;  /* 150.0 A                                 */
        c->inv_v_max    = 3000U;
        c->inv_i_max    = 2000U;
        c->bypass_v_max = 3000U;
        c->dc_v_pos_max = 9000U;  /* 900.0 V                                 */
        c->dc_v_neg_max = 9000U;
    }

    /* --- Inv Alarm -------------------------------------------------------- */
    g_mb_params.f.inv_alarm.dc_ok_level        = 6500U;  /* 650.0 V           */
    g_mb_params.f.inv_alarm.dc_ov_level        = 8500U;  /* 850.0 V           */
    g_mb_params.f.inv_alarm.dc_ov_delay        = 50U;
    g_mb_params.f.inv_alarm.dc_uv_level        = 5500U;  /* 550.0 V           */
    g_mb_params.f.inv_alarm.dc_uv_delay        = 100U;
    g_mb_params.f.inv_alarm.overload_110_time  = 600U;   /* 60.0 s            */
    g_mb_params.f.inv_alarm.overload_125_time  = 100U;   /* 10.0 s            */
    g_mb_params.f.inv_alarm.overload_150_time  = 10U;    /* 1.0 s             */
    g_mb_params.f.inv_alarm.ot_trip_level      = 900U;   /* 90.0 °C           */
    g_mb_params.f.inv_alarm.ot_alarm_level     = 800U;   /* 80.0 °C           */
    g_mb_params.f.inv_alarm.ot_trip_delay      = 1000U;
    g_mb_params.f.inv_alarm.oc_delay           = 50U;
    g_mb_params.f.inv_alarm.dsat_disable       = 0U;     /* DSAT enabled      */

    /* --- Inv Harm: all off by default ------------------------------------- */
    /* (already zero from memset)                                             */

    /* --- Inv PID defaults (int16, ×0.001: 1000=1.000) -------------------- */
    {
        MbInvPid_t *p = &g_mb_params.f.inv_pid;
        /* op_v_pos_iq */
        p->op_v_pos_iq.kp = 1000; p->op_v_pos_iq.ki = 10;
        p->op_v_pos_iq.kd = 0;    p->op_v_pos_iq.out_max = 1000; p->op_v_pos_iq.out_min = -1000;
        /* op_v_pos_id */
        p->op_v_pos_id.kp = 1000; p->op_v_pos_id.ki = 10;
        p->op_v_pos_id.kd = 0;    p->op_v_pos_id.out_max = 1000; p->op_v_pos_id.out_min = -1000;
        /* op_v_neg_iq */
        p->op_v_neg_iq.kp = 500;  p->op_v_neg_iq.ki = 5;
        p->op_v_neg_iq.kd = 0;    p->op_v_neg_iq.out_max = 1000; p->op_v_neg_iq.out_min = -1000;
        /* op_v_neg_id */
        p->op_v_neg_id.kp = 500;  p->op_v_neg_id.ki = 5;
        p->op_v_neg_id.kd = 0;    p->op_v_neg_id.out_max = 1000; p->op_v_neg_id.out_min = -1000;
    }

    /* --- Op Mode: stand-alone by default ---------------------------------- */
    g_mb_params.f.op_mode.stand_alone = 1U;

    /* --- Inv Expert ------------------------------------------------------- */
    g_mb_params.f.inv_expert.sw_freq_inv      = 8000U;
    g_mb_params.f.inv_expert.sampling_freq    = 16000U;
    g_mb_params.f.inv_expert.dead_band        = 200U;   /* 200 ns              */
    g_mb_params.f.inv_expert.g_vff            = 1000U;  /* 1.000               */
    g_mb_params.f.inv_expert.g_hc             = 500U;   /* 0.500               */
    g_mb_params.f.inv_expert.g_vref           = 1000U;
    g_mb_params.f.inv_expert.g_iff            = 500U;
    g_mb_params.f.inv_expert.g_invc           = 1000U;
    g_mb_params.f.inv_expert.dc_voltage_ref   = 7000U;  /* 700.0 V             */
    g_mb_params.f.inv_expert.inv_voltage_ref  = 2300U;
    g_mb_params.f.inv_expert.slew_rate        = 10000U; /* 1000.0 V/s          */
    g_mb_params.f.inv_expert.transfer_delay   = 200U;
    g_mb_params.f.inv_expert.retransfer_v_diff     = 50U;
    g_mb_params.f.inv_expert.retransfer_overlap_dly= 20U;
    g_mb_params.f.inv_expert.sync_freq_diff   = 2U;
    g_mb_params.f.inv_expert.sync_phase_lock_range = 50U;  /* 5.0 deg         */
    g_mb_params.f.inv_expert.async_transfer_delay  = 50U;

    /* --- Rect Nominal ----------------------------------------------------- */
    g_mb_params.f.rect_nominal.nominal_input_v = 2300U; /* 230.0 V            */
    g_mb_params.f.rect_nominal.modbus_id       = 2U;
    g_mb_params.f.rect_nominal.rect_frequency  = 500U;  /* 50.0 Hz            */
    g_mb_params.f.rect_nominal.nominal_kw      = 300U;
    g_mb_params.f.rect_nominal.nominal_kva     = 330U;

    /* --- Rect User -------------------------------------------------------- */
    g_mb_params.f.rect_user.batt_float_v         = 5480U;  /* 548.0 V          */
    g_mb_params.f.rect_user.batt_boost_v         = 5640U;  /* 564.0 V          */
    g_mb_params.f.rect_user.batt_chg_current     = 500U;   /* 50.0 A           */
    g_mb_params.f.rect_user.batt_nominal_v       = 5000U;  /* 500.0 V (240×2V) */
    g_mb_params.f.rect_user.batt_low_trip_v      = 4200U;  /* 420.0 V          */
    g_mb_params.f.rect_user.batt_low_pre_alarm_v = 4500U;  /* 450.0 V          */
    g_mb_params.f.rect_user.batt_low_level_delay = 5000U;  /* 5000 ms          */
    g_mb_params.f.rect_user.input_uv             = 1800U;
    g_mb_params.f.rect_user.input_ov             = 2800U;
    g_mb_params.f.rect_user.input_freq_min       = 450U;
    g_mb_params.f.rect_user.input_freq_max       = 550U;
    g_mb_params.f.rect_user.input_uv_delay       = 500U;
    g_mb_params.f.rect_user.input_ov_delay       = 100U;
    g_mb_params.f.rect_user.input_freq_delay     = 500U;
    g_mb_params.f.rect_user.input_fail_delay     = 100U;
    g_mb_params.f.rect_user.input_ok_v           = 2100U;  /* 210.0 V          */
    g_mb_params.f.rect_user.input_ok_delay       = 5000U;
    g_mb_params.f.rect_user.walk_in_time         = 5000U;

    /* --- Rect Cal: all calibration factors = 1.000 ----------------------- */
    {
        MbRectCal_t *c = &g_mb_params.f.rect_cal;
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
        c->input_i_max  = 1500U;  /* 150.0 A                                 */
        c->input_v_max  = 3000U;  /* 300.0 V                                 */
        c->input_kw_max = 400U;   /* 40.0 kW                                 */
        c->batt_v_max   = 7000U;  /* 700.0 V                                 */
        c->dc_v_pos_max = 9000U;  /* 900.0 V                                 */
        c->dc_v_neg_max = 9000U;
    }

    /* --- Rect Alarm ------------------------------------------------------- */
    g_mb_params.f.rect_alarm.dc_ov_level        = 8500U;
    g_mb_params.f.rect_alarm.dc_ov_delay        = 50U;
    g_mb_params.f.rect_alarm.walk_in_time       = 5000U;
    g_mb_params.f.rect_alarm.overload_125_time  = 100U;
    g_mb_params.f.rect_alarm.overload_150_time  = 10U;
    g_mb_params.f.rect_alarm.ot_trip_level      = 900U;
    g_mb_params.f.rect_alarm.ot_alarm_level     = 800U;
    g_mb_params.f.rect_alarm.ot_delay           = 1000U;
    g_mb_params.f.rect_alarm.oc_delay           = 50U;
    g_mb_params.f.rect_alarm.precharge_holdoff_dly = 2000U;
    g_mb_params.f.rect_alarm.dsat_enable        = 1U;
    g_mb_params.f.rect_alarm.boost_ot_trip_level  = 900U;
    g_mb_params.f.rect_alarm.boost_ot_alarm_level = 800U;

    /* --- Rect PID defaults (int16, ×0.001) -------------------------------- */
    {
        MbRectPid_t *p = &g_mb_params.f.rect_pid;
        /* ip_i_pos_iq */
        p->ip_i_pos_iq.kp = 1000; p->ip_i_pos_iq.ki = 10;
        p->ip_i_pos_iq.kd = 0;    p->ip_i_pos_iq.out_max = 1000; p->ip_i_pos_iq.out_min = -1000;
        /* ip_i_pos_id */
        p->ip_i_pos_id.kp = 1000; p->ip_i_pos_id.ki = 10;
        p->ip_i_pos_id.kd = 0;    p->ip_i_pos_id.out_max = 1000; p->ip_i_pos_id.out_min = -1000;
        /* ip_i_neg_iq */
        p->ip_i_neg_iq.kp = 500;  p->ip_i_neg_iq.ki = 5;
        p->ip_i_neg_iq.kd = 0;    p->ip_i_neg_iq.out_max = 1000; p->ip_i_neg_iq.out_min = -1000;
        /* ip_i_neg_id */
        p->ip_i_neg_id.kp = 500;  p->ip_i_neg_id.ki = 5;
        p->ip_i_neg_id.kd = 0;    p->ip_i_neg_id.out_max = 1000; p->ip_i_neg_id.out_min = -1000;
        /* dc_v */
        p->dc_v.kp = 100; p->dc_v.ki = 1;
        p->dc_v.kd = 0;   p->dc_v.out_max = 1000; p->dc_v.out_min = 0;
        /* batt_v */
        p->batt_v.kp = 500; p->batt_v.ki = 5;
        p->batt_v.kd = 0;   p->batt_v.out_max = 1000; p->batt_v.out_min = 0;
        /* batt_i */
        p->batt_i.kp = 500; p->batt_i.ki = 5;
        p->batt_i.kd = 0;   p->batt_i.out_max = 1000; p->batt_i.out_min = 0;
    }

    /* --- Rect Expert ------------------------------------------------------ */
    g_mb_params.f.rect_expert.sw_freq_rect      = 8000U;
    g_mb_params.f.rect_expert.sw_freq_charger   = 8000U;
    g_mb_params.f.rect_expert.sw_freq_booster   = 8000U;
    g_mb_params.f.rect_expert.sampling_freq     = 16000U;
    g_mb_params.f.rect_expert.dead_band         = 200U;
    g_mb_params.f.rect_expert.dc_voltage_ref    = 7000U;  /* 700.0 V          */
    g_mb_params.f.rect_expert.g_hc              = 500U;
    g_mb_params.f.rect_expert.g_recc            = 1000U;
    g_mb_params.f.rect_expert.g_vff             = 1000U;
}

/* ============================================================================
 * FRAM_Init()
 * ========================================================================== */
void FRAM_Init(void)
{
    GPIO_writePin(FRAM_CS_PIN, 1U);
    s_fault_idx = 0U;
}

/* ============================================================================
 * FRAM_LoadParams()
 * Read MbParams_t.regs[] (4000 bytes) from FRAM into g_mb_params.
 * If FRAM is erased (first boot), apply factory defaults and back up.
 * ========================================================================== */
void FRAM_LoadParams(void)
{
    uint16_t i;
    uint16_t all_ff = 1U;

    /* Read 2000 uint16_t registers (2 bytes each) from FRAM */
    GPIO_writePin(FRAM_CS_PIN, 0U);
    FRAM_SPI_Exchange(FRAM_CMD_READ);
    FRAM_SPI_Exchange((uint16_t)((FRAM_ADDR_PARAMS >> 8U) & 0xFFU));
    FRAM_SPI_Exchange((uint16_t)(FRAM_ADDR_PARAMS & 0xFFU));
    for(i = 0U; i < MB_TOTAL_REGS; i++)
    {
        uint16_t hi = FRAM_SPI_Exchange(0x00U);
        uint16_t lo = FRAM_SPI_Exchange(0x00U);
        g_mb_params.regs[i] = (hi << 8U) | lo;
        if(g_mb_params.regs[i] != 0xFFFFU) { all_ff = 0U; }
    }
    GPIO_writePin(FRAM_CS_PIN, 1U);

    /* First boot: FRAM erased – apply defaults and save */
    if(all_ff)
    {
        FRAM_SetDefaults();
        FRAM_BackupParams();
    }
}

/* ============================================================================
 * FRAM_BackupParams()
 * Write g_mb_params.regs[] (2000 × 2 = 4000 bytes) to FRAM.
 * Call every ~1 s from the 1 ms task (use a seconds divider).
 * ========================================================================== */
void FRAM_BackupParams(void)
{
    uint16_t i;

    FRAM_WriteEnable();
    GPIO_writePin(FRAM_CS_PIN, 0U);
    FRAM_SPI_Exchange(FRAM_CMD_WRITE);
    FRAM_SPI_Exchange((uint16_t)((FRAM_ADDR_PARAMS >> 8U) & 0xFFU));
    FRAM_SPI_Exchange((uint16_t)(FRAM_ADDR_PARAMS & 0xFFU));
    for(i = 0U; i < MB_TOTAL_REGS; i++)
    {
        FRAM_SPI_Exchange((uint16_t)(g_mb_params.regs[i] >> 8U));
        FRAM_SPI_Exchange((uint16_t)(g_mb_params.regs[i] & 0xFFU));
    }
    GPIO_writePin(FRAM_CS_PIN, 1U);
}

/* ============================================================================
 * FRAM_WriteFaultLog()
 * Append a fault log entry to the FRAM ring buffer (32-entry wrap).
 * Each entry is 48 physical bytes (see FaultLog_t in ups_metering.h).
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
    GPIO_writePin(FRAM_CS_PIN, 0U);
    FRAM_SPI_Exchange(FRAM_CMD_WRITE);
    FRAM_SPI_Exchange((uint16_t)((offset >> 8U) & 0xFFU));
    FRAM_SPI_Exchange((uint16_t)(offset & 0xFFU));
    for(i = 0U; i < FRAM_FAULT_ENTRY_BYTES; i++)
    {
        FRAM_SPI_Exchange((uint16_t)src[i]);
    }
    GPIO_writePin(FRAM_CS_PIN, 1U);

    s_fault_idx++;
}
