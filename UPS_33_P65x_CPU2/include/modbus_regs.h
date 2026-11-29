/*******************************************************************************
 * modbus_regs.h
 * UPS_33_P65x  –  Advanced Settings Modbus Holding Register Map
 *
 * Source: adv_setting_modbus.csv
 * Total holding registers: 2000  (0x0000 – 0x07CF)
 *
 * Register address layout – block-of-100 alignment:
 *   Each group occupies exactly 100 holding registers.
 *   Unused addresses within a block are reserved (read 0, writes ignored).
 *   Group N starts at address N × 100.
 *
 *   Block  Base  Group
 *   ─────  ────  ──────────────────
 *     0       0  Identity           (3 active /  97 reserved)
 *     1     100  Version            (4 active /  96 reserved)
 *     2     200  Inv Nominal        (10 active /  90 reserved)
 *     3     300  Inv User           (25 active /  75 reserved)
 *     4     400  Inv Cal            (36 active /  64 reserved)
 *     5     500  Inv Off Cal        (26 active /  74 reserved)
 *     6     600  Inv Alarm          (31 active /  69 reserved)
 *     7     700  Inv Harm           (16 active /  84 reserved)
 *     8     800  Inv PID (int16×0.001)(20 active /  80 reserved)
 *     9     900  Op Mode            (10 active /  90 reserved)
 *    10    1000  Inv Expert         (36 active /  64 reserved)
 *    11    1100  Rect Nominal       (14 active /  86 reserved)
 *    12    1200  Rect User          (38 active /  62 reserved)
 *    13    1300  Rect Cal           (38 active /  62 reserved)
 *    14    1400  Rect ADC Cal       (23 active /  77 reserved)
 *    15    1500  Rect Alarm         (29 active /  71 reserved)
 *    16    1600  Rect Harm          (16 active /  84 reserved)
 *    17    1700  Rect PID (int16×0.001)(35 active /  65 reserved)
 *    18    1800  Rect Op Mode       (8  active /  92 reserved)
 *    19    1900  Rect Expert        (33 active /  67 reserved)
 *
 * PID group parameters are stored as int16_t with ×0.001 scale
 * (e.g. raw 1000 = gain 1.000, raw -500 = -0.500).  One register per param.
 * The DSP converts int16 → float via MB_PID_TO_FLOAT() before applying to
 * the DCL controller.  All other parameters are uint16_t (1 register each).
 *
 * Scale conventions for uint16_t registers (Raw → Physical):
 *   Voltage  (V)       : Physical = Raw × 0.1   (e.g. 2300 = 230.0 V)
 *   Current  (A)       : Physical = Raw × 0.1   (e.g. 1000 = 100.0 A)
 *   Freq     (Hz)      : Physical = Raw × 0.1   (e.g.  500 =  50.0 Hz)
 *   Power    (kW/kVA)  : Physical = Raw × 0.1
 *   Time     (ms)      : Physical = Raw (direct, 1 LSB = 1 ms)
 *   Time     (min)     : Physical = Raw × 0.1
 *   Temp     (°C)      : Physical = Raw × 0.1
 *   Cal factor         : Physical = Raw × 0.001 (1000 = 1.000, nominal)
 *   Offset  (signed)   : Physical = (int16_t)Raw × 0.1
 *   Percent (%)        : Physical = Raw × 0.1
 *   Mode / ID / bitmap : Raw = Physical (direct)
 *
 * PID parameters (int16_t, 1 register each, ×0.001 scale):
 *   kp, ki, kd  – controller gains  (signed, e.g. 1000 = 1.000)
 *   out_max     – upper output clamp (e.g.  1000 = 1.000)
 *   out_min     – lower output clamp (e.g. -1000 = -1.000, typically negative)
 *
 * Usage (CPU2):
 *   MbParams_t   g_mb_params;   // all 2000 holding registers
 *   MbInvPidF_t  g_inv_pid_f;   // float PID (converted from registers)
 *   MbRectPidF_t g_rect_pid_f;  // float PID
 *
 *   // Field access (non-PID):
 *   g_mb_params.f.inv_user.out_uv = 1800U;
 *   // PID register access:
 *   g_mb_params.f.inv_pid.op_v_pos_iq.kp = 1000;  // = 1.000
 *   // Convert to float for DCL:
 *   g_inv_pid_f.op_v_pos_iq.kp = MB_PID_TO_FLOAT(
 *       g_mb_params.f.inv_pid.op_v_pos_iq.kp);
 *
 * This file is identical in CPU1 and CPU2 projects.
 ******************************************************************************/
#ifndef MODBUS_REGS_H
#define MODBUS_REGS_H

#include <stdint.h>

/*============================================================================
 * REGISTER GROUP BASE ADDRESSES  (block-of-100 alignment)
 * Each group occupies one 100-register block.  Addresses not used by active
 * fields within the block are reserved (read 0, writes silently ignored).
 *
 * PID blocks: 4 loops × 5 floats × 2 regs = 40 active (60 reserved)
 *             7 loops × 5 floats × 2 regs = 70 active (30 reserved)
 *===========================================================================*/
#define MB_GROUP_SIZE           100U  /* Registers per group block             */

#define MB_BASE_IDENTITY          0U  /* Block  0: 0x0000 – 0x0063  ( 3 used) */
#define MB_BASE_VERSION         100U  /* Block  1: 0x0064 – 0x00C7  ( 4 used) */
#define MB_BASE_INV_NOMINAL     200U  /* Block  2: 0x00C8 – 0x012B  (10 used) */
#define MB_REG_INV_MODBUS_ID    (MB_BASE_INV_NOMINAL + 4U)
#define MB_BASE_INV_USER        300U  /* Block  3: 0x012C – 0x018F  (25 used) */
#define MB_BASE_INV_CAL         400U  /* Block  4: 0x0190 – 0x01F3  (36 used) */
#define MB_BASE_INV_OFF_CAL     500U  /* Block  5: 0x01F4 – 0x0257  (26 used) */
#define MB_BASE_INV_ALARM       600U  /* Block  6: 0x0258 – 0x02BB  (31 used) */
#define MB_REG_INV_AUTO_OFFSET_CAL  (MB_BASE_INV_ALARM  + 17U)
#define MB_REG_RECT_AUTO_OFFSET_CAL (MB_BASE_RECT_ALARM + 17U)
#define MB_BASE_INV_HARM        700U  /* Block  7: 0x02BC – 0x031F  (16 used) */
#define MB_BASE_INV_PID         800U  /* Block  8: 0x0320 – 0x0383  (20 used) */
#define MB_BASE_OP_MODE         900U  /* Block  9: 0x0384 – 0x03E7  (10 used) */
#define MB_BASE_INV_EXPERT     1000U  /* Block 10: 0x03E8 – 0x044B  (36 used) */
#define MB_REG_DACA_SELECT     (MB_BASE_INV_EXPERT + 34U)
#define MB_REG_DACC_SELECT     (MB_BASE_INV_EXPERT + 35U)
#define MB_BASE_RECT_NOMINAL   1100U  /* Block 11: 0x044C – 0x04AF  (14 used) */
#define MB_BASE_RECT_USER      1200U  /* Block 12: 0x04B0 – 0x0513  (38 used) */
#define MB_BASE_RECT_CAL       1300U  /* Block 13: 0x0514 – 0x0577  (38 used) */
#define MB_BASE_RECT_ADC_CAL   1400U  /* Block 14: 0x0578 – 0x05DB  (23 used) */
#define MB_BASE_RECT_ALARM     1500U  /* Block 15: 0x05DC – 0x063F  (29 used) */
#define MB_BASE_RECT_HARM      1600U  /* Block 16: 0x0640 – 0x06A3  (16 used) */
#define MB_BASE_RECT_PID       1700U  /* Block 17: 0x06A4 – 0x0707  (35 used) */
#define MB_BASE_RECT_OP_MODE   1800U  /* Block 18: 0x0708 – 0x076B  ( 8 used) */
#define MB_BASE_RECT_EXPERT    1900U  /* Block 19: 0x076C – 0x07CF  (33 used) */
#define MB_TOTAL_REGS          2000U  /* 20 blocks × 100 = 0x07D0              */
#define MB_RTC_BASE            3000U  /* DS1390 binary RTC window             */
#define MB_RTC_REG_COUNT       8U     /* sec, min, hr, day, date, month, year, command/status */
#define MB_HOLD_TOTAL_REGS     (MB_RTC_BASE + MB_RTC_REG_COUNT)

/* Diagnostic DAC selectors (holding registers 1034/1035).
 * Bipolar outputs are centred at midscale; unipolar outputs use 0..fullscale. */
typedef enum
{
    DAC_DIAG_OFF_MIDSCALE       = 0U,
    DAC_DIAG_VOUT_U_V           = 1U,  /* +/-500 V */
    DAC_DIAG_VOUT_REF_U_V       = 2U,  /* +/-500 V */
    DAC_DIAG_VOUT_ERR_U_V       = 3U,  /* +/-100 V */
    DAC_DIAG_IOUT_U_A           = 4U,  /* +/-200 A */
    DAC_DIAG_IOUT_REF_U_A       = 5U,  /* +/-200 A */
    DAC_DIAG_INV_MOD_U          = 6U,  /* +/-1.0 */
    DAC_DIAG_VIN_R_V            = 7U,  /* +/-500 V */
    DAC_DIAG_IIN_R_A            = 8U,  /* +/-200 A */
    DAC_DIAG_RECT_ID_REF_A      = 9U,  /* +/-200 A */
    DAC_DIAG_RECT_ID_A          = 10U, /* +/-200 A */
    DAC_DIAG_RECT_MOD_R         = 11U, /* +/-1.0 */
    DAC_DIAG_VDC_TOTAL_V        = 12U, /* 0..1000 V */
    DAC_DIAG_VDC_REF_V          = 13U, /* 0..1000 V */
    DAC_DIAG_VDC_ERR_V          = 14U, /* +/-200 V */
    DAC_DIAG_VBATT_V            = 15U, /* 0..800 V */
    DAC_DIAG_IBATT_A            = 16U, /* +/-200 A */
    DAC_DIAG_IBATT_REF_A        = 17U, /* +/-200 A */
    DAC_DIAG_BB_DUTY            = 18U, /* 0..1.0 */
    DAC_DIAG_VDC_IMBALANCE_V    = 19U, /* +/-100 V */
    DAC_DIAG_DCBAL_DUTY         = 20U, /* 0..1.0 */
    DAC_DIAG_VBYPASS_R_V        = 21U, /* +/-500 V */
    DAC_DIAG_SYNC_ERROR_RAD     = 22U, /* +/-pi rad */
    DAC_DIAG_INV_BRIDGE_I_U_A   = 23U, /* +/-200 A */
    DAC_DIAG_RECT_BRIDGE_I_R_A  = 24U  /* +/-200 A */
} DacDiagSelect_t;

#define DAC_DIAG_SELECT_MAX DAC_DIAG_RECT_BRIDGE_I_R_A

/*============================================================================
 * PID LOOP REGISTER STRUCT  (5 × int16_t = 5 Modbus registers per loop)
 *
 * All fields are signed integers with ×0.001 scale:
 *   Raw  1000 → float  1.000
 *   Raw   500 → float  0.500
 *   Raw -1000 → float -1.000
 *
 * Convert to float with MB_PID_TO_FLOAT() before applying to the DCL
 * PI controller.
 *===========================================================================*/
typedef struct
{
    int16_t kp;       /* Proportional gain  (×0.001)                         */
    int16_t ki;       /* Integral gain      (×0.001)                         */
    int16_t kd;       /* Derivative gain    (×0.001)                         */
    int16_t out_max;  /* Output upper clamp (×0.001, typically +1000)        */
    int16_t out_min;  /* Output lower clamp (×0.001, typically -1000)        */
} MbPidLoop_t;

/*============================================================================
 * INVERTER PID REGISTER STRUCT  (base MB_BASE_INV_PID, 20 Modbus registers)
 * 4 voltage-control loops: positive/negative sequence × iq/id axes.
 *===========================================================================*/
typedef struct
{
    MbPidLoop_t op_v_pos_iq;   /* Output V positive sequence – iq (reactive) */
    MbPidLoop_t op_v_pos_id;   /* Output V positive sequence – id (active)   */
    MbPidLoop_t op_v_neg_iq;   /* Output V negative sequence – iq            */
    MbPidLoop_t op_v_neg_id;   /* Output V negative sequence – id            */
} MbInvPid_t;

/*============================================================================
 * RECTIFIER PID REGISTER STRUCT  (base MB_BASE_RECT_PID, 35 Modbus registers)
 * 7 loops: 4 current (pos/neg × iq/id) + DC voltage + batt voltage + batt I
 *===========================================================================*/
typedef struct
{
    MbPidLoop_t ip_i_pos_iq;   /* Input I positive sequence – iq             */
    MbPidLoop_t ip_i_pos_id;   /* Input I positive sequence – id             */
    MbPidLoop_t ip_i_neg_iq;   /* Input I negative sequence – iq             */
    MbPidLoop_t ip_i_neg_id;   /* Input I negative sequence – id             */
    MbPidLoop_t dc_v;          /* DC bus voltage outer loop                  */
    MbPidLoop_t batt_v;        /* Battery voltage loop                       */
    MbPidLoop_t batt_i;        /* Battery current loop                       */
} MbRectPid_t;

/*============================================================================
 * FLOAT PID STRUCTS  (application-side, NOT Modbus register layout)
 * Derived from MbInvPid_t / MbRectPid_t by calling MB_PID_TO_FLOAT().
 * These are used directly by the DCL PI controller in inverter_ctrl.c /
 * rectifier_ctrl.c.
 *===========================================================================*/
typedef struct
{
    float kp, ki, kd, out_max, out_min;
} MbPidLoopF_t;

typedef struct
{
    MbPidLoopF_t op_v_pos_iq;
    MbPidLoopF_t op_v_pos_id;
    MbPidLoopF_t op_v_neg_iq;
    MbPidLoopF_t op_v_neg_id;
} MbInvPidF_t;

typedef struct
{
    MbPidLoopF_t ip_i_pos_iq;
    MbPidLoopF_t ip_i_pos_id;
    MbPidLoopF_t ip_i_neg_iq;
    MbPidLoopF_t ip_i_neg_id;
    MbPidLoopF_t dc_v;
    MbPidLoopF_t batt_v;
    MbPidLoopF_t batt_i;
} MbRectPidF_t;

/*============================================================================
 * PID CONVERSION HELPERS
 * MB_PID_TO_FLOAT   : int16 Modbus register → float for DCL controller
 * MB_PID_FROM_FLOAT : float → int16 Modbus register (for readback / init)
 * MB_PidLoopConvert : convert one MbPidLoop_t → MbPidLoopF_t
 *===========================================================================*/
#define MB_PID_TO_FLOAT(raw)       ((float)(int16_t)(raw) * 0.001f)
#define MB_PID_FROM_FLOAT(val)     ((int16_t)((val) * 1000.0f))

static inline void MB_PidLoopConvert(const MbPidLoop_t *src, MbPidLoopF_t *dst)
{
    dst->kp      = MB_PID_TO_FLOAT(src->kp);
    dst->ki      = MB_PID_TO_FLOAT(src->ki);
    dst->kd      = MB_PID_TO_FLOAT(src->kd);
    dst->out_max = MB_PID_TO_FLOAT(src->out_max);
    dst->out_min = MB_PID_TO_FLOAT(src->out_min);
}

/*============================================================================
 * IDENTITY GROUP  (base 0, size 3)
 *===========================================================================*/
typedef struct
{
    uint16_t product_id;        /* Product identifier (direct)                */
    uint16_t system_rating;     /* System rating (kVA × 10)                   */
    uint16_t serial_no;         /* Serial number (direct)                     */
} MbIdentity_t;

/*============================================================================
 * VERSION GROUP  (base 3, size 4)
 *===========================================================================*/
typedef struct
{
    uint16_t dsp_version;       /* DSP firmware version (direct, def 1)       */
    uint16_t display_version;   /* Display firmware version (direct, def 1)   */
    uint16_t res1;
    uint16_t res2;
} MbVersion_t;

/*============================================================================
 * INVERTER NOMINAL GROUP  (base 7, size 10)
 *===========================================================================*/
typedef struct
{
    uint16_t nominal_kw;        /* Nominal power (kW × 10)                    */
    uint16_t nominal_kva;       /* Nominal apparent power (kVA × 10)          */
    uint16_t nominal_out_v;     /* Nominal output voltage (V × 10, def 2300)  */
    uint16_t out_freq;          /* Output frequency (Hz × 10, def 500)        */
    uint16_t modbus_id;         /* Inverter Modbus slave ID (direct, def 1)   */
    uint16_t r1;
    uint16_t r2;
    uint16_t r3;
    uint16_t r4;
    uint16_t r5;
} MbInvNominal_t;

/*============================================================================
 * INVERTER USER GROUP  (base 17, size 25)
 *===========================================================================*/
typedef struct
{
    uint16_t test_mode;              /* Test mode (0=normal, 1=test)           */
    uint16_t out_uv;                 /* Output UV level (V × 10, def 1800)    */
    uint16_t out_ov;                 /* Output OV level (V × 10, def 2800)    */
    uint16_t out_uv_delay;           /* Output UV trip delay (ms, def 100)     */
    uint16_t out_ov_delay;           /* Output OV trip delay (ms, def 100)     */
    uint16_t out_ok_voltage;         /* Output OK level (V × 10, def 2300)    */
    uint16_t out_ok_delay;           /* Output OK confirm delay (ms, def 100) */
    uint16_t out_voltage_ref;        /* Output voltage reference (V × 10)     */
    uint16_t bypass_uv;              /* Bypass UV level (V × 10, def 1800)    */
    uint16_t bypass_ov;              /* Bypass OV level (V × 10, def 2800)    */
    uint16_t bypass_freq_min;        /* Bypass freq min (Hz × 10, def 450)    */
    uint16_t bypass_freq_max;        /* Bypass freq max (Hz × 10, def 550)    */
    uint16_t bypass_uv_delay;        /* Bypass UV trip delay (ms, def 100)     */
    uint16_t bypass_ov_delay;        /* Bypass OV trip delay (ms, def 100)     */
    uint16_t bypass_freq_delay;      /* Bypass freq trip delay (ms, def 100)   */
    uint16_t bypass_fail_delay;      /* Bypass fail confirm delay (ms, def 100)*/
    uint16_t bypass_ok_voltage;      /* Bypass OK level (V × 10, def 2300)    */
    uint16_t bypass_ok_delay;        /* Bypass OK confirm delay (ms, def 100) */
    uint16_t ss_con_on_v;            /* SS contactor ON voltage (V × 10)      */
    uint16_t res1;
    uint16_t res2;
    uint16_t res3;
    uint16_t res4;
    uint16_t res5;
    uint16_t res6;
} MbInvUser_t;

/*============================================================================
 * INVERTER CALIBRATION GROUP  (base 400, size 36)
 * Cal factors: Physical = Raw × 0.001  (1000 = 1.000 = nominal)
 * Max values : Physical = Raw × 0.1   (same scale as measurement)
 *===========================================================================*/
typedef struct
{
    uint16_t out_v_u_cal;       /* Output voltage U cal (× 0.001)             */
    uint16_t out_v_v_cal;
    uint16_t out_v_w_cal;
    uint16_t out_i_u_cal;       /* Output current U cal (× 0.001)             */
    uint16_t out_i_v_cal;
    uint16_t out_i_w_cal;
    uint16_t out_kw_u_cal;      /* Output kW U cal (× 0.001)                  */
    uint16_t out_kw_v_cal;
    uint16_t out_kw_w_cal;
    uint16_t inv_v_u_cal;       /* Inverter voltage U cal (× 0.001)           */
    uint16_t inv_v_v_cal;
    uint16_t inv_v_w_cal;
    uint16_t inv_i_u_cal;       /* Inverter current U cal (× 0.001)           */
    uint16_t inv_i_v_cal;
    uint16_t inv_i_w_cal;
    uint16_t bypass_v_r_cal;    /* Bypass voltage R cal (× 0.001)             */
    uint16_t bypass_v_y_cal;
    uint16_t bypass_v_b_cal;
    uint16_t dc_v_pos_cal;      /* DC positive rail cal (× 0.001)             */
    uint16_t dc_v_neg_cal;      /* DC negative rail cal (× 0.001)             */
    uint16_t out_v_max;         /* Output voltage full-scale (V × 10)         */
    uint16_t out_i_max;         /* Output current full-scale (A × 10)         */
    uint16_t inv_v_max;         /* Inverter voltage full-scale (V × 10)       */
    uint16_t inv_i_max;         /* Inverter current full-scale (A × 10)       */
    uint16_t bypass_v_max;      /* Bypass voltage full-scale (V × 10)         */
    uint16_t dc_v_pos_max;      /* DC positive rail full-scale (V × 10)       */
    uint16_t dc_v_neg_max;      /* DC negative rail full-scale (V × 10)       */
    int16_t  delta_i_u;         /* Delta current U trim (signed × 0.1)        */
    int16_t  delta_i_v;
    int16_t  delta_i_w;
    uint16_t res1;
    uint16_t res2;
    uint16_t res3;
    uint16_t res4;
    uint16_t res5;
    uint16_t res6;
} MbInvCal_t;

/*============================================================================
 * INVERTER OFFSET CALIBRATION GROUP  (base 500, size 26)
 * All fields are signed int16_t.  Physical = Raw × 0.1
 * e.g. raw -50 → -5.0 V offset;  raw +30 → +3.0 A offset
 *===========================================================================*/
typedef struct
{
    int16_t out_v_u_off;      /* Output voltage U ADC offset (×0.1)          */
    int16_t out_v_v_off;
    int16_t out_v_w_off;
    int16_t out_i_u_off;      /* Output current U ADC offset (×0.1)          */
    int16_t out_i_v_off;
    int16_t out_i_w_off;
    int16_t inv_v_u_off;      /* Inverter voltage U ADC offset (×0.1)        */
    int16_t inv_v_v_off;
    int16_t inv_v_w_off;
    int16_t inv_i_u_off;      /* Inverter current U ADC offset (×0.1)        */
    int16_t inv_i_v_off;
    int16_t inv_i_w_off;
    int16_t bypass_v_r_off;   /* Bypass voltage R ADC offset (×0.1)          */
    int16_t bypass_v_y_off;
    int16_t bypass_v_b_off;
    int16_t dc_v_pos_off;     /* DC positive rail ADC offset (×0.1)          */
    int16_t dc_v_neg_off;     /* DC negative rail ADC offset (×0.1)          */
    int16_t bypass_i_r_off;   /* Bypass current R ADC offset (×0.1)          */
    int16_t bypass_i_y_off;
    int16_t bypass_i_b_off;
    int16_t delta_i_u_off;    /* Delta current U ADC offset (×0.1)           */
    int16_t delta_i_v_off;
    int16_t delta_i_w_off;
    int16_t res1;
    int16_t res2;
    int16_t res3;
} MbInvOffCal_t;

/*============================================================================
 * INVERTER ALARM AND TRIP SETTINGS GROUP  (base 600, size 31)
 * Register 617 is auto_offset_cal.  Writing 1 starts inverter ADC offset
 * capture; CPU2 stores the captured offsets in the 500-series offset-cal group.
 *===========================================================================*/
typedef struct
{
    uint16_t dc_ok_level;            /* DC OK confirm level, TOTAL bus (V × 10) */
    uint16_t dc_ov_level;            /* DC OV trip level, PER-CAPACITOR (V × 10)
                                       * -- e.g. 4250 for a 425.0V/cap trip,
                                       * matching UPS_Inv_P65x's dcovlevel
                                       * convention directly (no halving). */
    uint16_t dc_ov_delay;            /* DC OV trip delay (ms)                  */
    uint16_t dc_uv_level;            /* DC UV trip level, PER-CAPACITOR (V × 10)
                                       * -- same convention as dc_ov_level above. */
    uint16_t dc_uv_delay;            /* DC UV trip delay (ms)                  */
    uint16_t overload_110_time;      /* Overload 110% time limit (s × 10)     */
    uint16_t overload_125_time;      /* Overload 125% time limit (s × 10)     */
    uint16_t overload_150_time;      /* Overload 150% time limit (s × 10)     */
    uint16_t ot_trip_level;          /* Over-temperature trip level (°C × 10) */
    uint16_t ot_alarm_level;         /* Over-temperature alarm level (°C × 10)*/
    uint16_t ot_trip_delay;          /* Over-temperature trip delay (ms)       */
    uint16_t oc_delay;               /* Over-current trip delay (ms)           */
    uint16_t rev_pwr_trip_limit;     /* Reverse power trip limit (kW × 10)    */
    uint16_t rev_pwr_trip_delay;     /* Reverse power trip delay (ms)          */
    uint16_t dsat_disable;           /* DSAT disable (0=enabled, 1=disabled)  */
    uint16_t dsat_level;             /* DSAT detection level (V × 10)         */
    uint16_t dsat_delay;             /* DSAT confirmation delay (ms)           */
    uint16_t auto_offset_cal;        /* Trigger auto ADC offset cal (0/1)     */
    uint16_t bypass_phase_rev_en;    /* Allow transfer on phase reversal (0/1)*/
    uint16_t r1;
    uint16_t r2;
    uint16_t r3;
    uint16_t r4;
    uint16_t r5;
    uint16_t r6;
    uint16_t r7;
    uint16_t r8;
    uint16_t r9;
    uint16_t r10;
    uint16_t r11;
    uint16_t r12;
} MbInvAlarm_t;

/*============================================================================
 * INVERTER HARMONIC SELECTION GROUP  (base 135, size 16)
 * 1 = enable injection of that harmonic order
 *===========================================================================*/
typedef struct
{
    uint16_t harm_3rd;
    uint16_t harm_5th;
    uint16_t harm_7th;
    uint16_t harm_9th;
    uint16_t harm_11th;
    uint16_t harm_13th;
    uint16_t harm_15th;
    uint16_t harm_17th;
    uint16_t r1;
    uint16_t r2;
    uint16_t r3;
    uint16_t r4;
    uint16_t r5;
    uint16_t r6;
    uint16_t r7;
    uint16_t r8;
} MbInvHarm_t;

/*============================================================================
 * OPERATING MODE SELECTION GROUP  (base 191, size 10)
 * Inverter operating modes – one-hot: only one should be 1 at a time
 *===========================================================================*/
typedef struct
{
    uint16_t open_loop;         /* Open loop (test) mode                      */
    uint16_t stand_alone;       /* Stand-alone (island) mode                  */
    uint16_t grid_tied;         /* Grid-tied (PQ) mode                        */
    uint16_t dg_mode;           /* Diesel generator support mode              */
    uint16_t di_mode;           /* DI (diesel input) mode                     */
    uint16_t smart_di_mode;     /* Smart DI mode                              */
    uint16_t dc_balancer;       /* DC balancer mode                           */
    uint16_t r1;
    uint16_t parallel_unit_id;  /* This unit's ID (0,1,2...) within a parallel
                                  * group -- staggers slave-to-master sync
                                  * promotion so only one unit self-promotes.
                                  * 0 = default / not configured.             */
    uint16_t res4;
} MbOpMode_t;

/*============================================================================
 * INVERTER EXPERT PARAMETER GROUP  (base 1000, size 36)
 * Fields marked (signed) use int16_t; positive-only fields use uint16_t.
 *===========================================================================*/
typedef struct
{
    uint16_t sw_freq_inv;            /* Switching freq – inverter (Hz, direct)*/
    uint16_t sampling_freq;          /* Control sampling freq (Hz, direct)    */
    uint16_t dead_band;              /* Gate dead-band (ns, direct)           */
    int16_t  reactive_pwr_ref;       /* Reactive power ref (kVAr × 10, signed)*/
    int16_t  active_pwr_ref;         /* Active power ref (kW × 10, signed)    */
    uint16_t slew_rate;              /* Voltage reference slew rate (V/s × 10)*/
    int16_t  g_vff;                  /* Voltage feed-forward gain (×0.001)    */
    int16_t  g_hc;                   /* Harmonic compensator gain (×0.001)    */
    int16_t  g_vref;                 /* Voltage reference scaling (×0.001)    */
    int16_t  g_delta_i;              /* Delta-current injector gain (×0.001)  */
    int16_t  g_iff;                  /* Current feed-forward gain (×0.001)    */
    int16_t  g_iz;                   /* Zero-sequence current gain (×0.001)   */
    int16_t  g_invc;                 /* Inverter controller gain (×0.001)     */
    int16_t  filter_vdc_ff;          /* VDC FF filter time constant (×0.001)  */
    int16_t  inst_curr_loop_gain;    /* Instantaneous current loop gain (×0.001)*/
    int16_t  g_vdc;                  /* DC bus voltage regulator gain (×0.001)*/
    uint16_t dc_voltage_ref;         /* DC bus voltage reference (V × 10)     */
    uint16_t rated_current;          /* Inverter rated current (A × 10)       */
    uint16_t peak_curr_limit;        /* Peak current limit (A × 10)           */
    uint16_t inv_voltage_ref;        /* Inverter output voltage ref (V × 10)  */
    int16_t  offset_phase1;          /* Phase 1 angle offset (×0.001, signed) */
    int16_t  offset_phase2;          /* Phase 2 angle offset (×0.001, signed) */
    int16_t  offset_phase3;          /* Phase 3 angle offset (×0.001, signed) */
    int16_t  offset_gain;            /* Offset injection gain (×0.001, signed)*/
    uint16_t retransfer_v_diff;      /* Retransfer max voltage diff (V × 10)  */
    uint16_t retransfer_overlap_dly; /* Retransfer overlap delay (ms)          */
    uint16_t sync_freq_diff;         /* Max sync frequency difference (Hz×10) */
    uint16_t transfer_delay;         /* Pre-transfer synchronisation time (ms) */
    int16_t  sync_phase;             /* Sync phase target (deg × 10, signed)  */
    uint16_t sync_phase_lock_range;  /* Sync phase lock band (deg × 10)       */
    int16_t  line_drop_comp;         /* Line drop compensation gain (×0.001)  */
    uint16_t async_transfer_delay;   /* Async (fast) transfer delay (ms)       */
    uint16_t res5;
    uint16_t res6;
    uint16_t dac_a_select;           /* DACA diagnostic selector (0..24)      */
    uint16_t dac_c_select;           /* DACC diagnostic selector (0..24)      */
} MbInvExpert_t;

/*============================================================================
 * RECTIFIER NOMINAL GROUP  (base 237, size 14)
 *===========================================================================*/
typedef struct
{
    uint16_t nominal_input_v;        /* Nominal input voltage (V × 10)        */
    uint16_t modbus_id;              /* Rectifier Modbus slave ID (direct)    */
    uint16_t rect_frequency;         /* Rectifier input frequency (Hz × 10)  */
    uint16_t nominal_kw;             /* Nominal input power (kW × 10)         */
    uint16_t nominal_kva;            /* Nominal input apparent power (kVA×10) */
    uint16_t r4;
    uint16_t r6;
    uint16_t r7;
    uint16_t r8;
    uint16_t r9;
    uint16_t r10;
    uint16_t r11;
    uint16_t r12;
    uint16_t r13;
} MbRectNominal_t;

/*============================================================================
 * RECTIFIER USER GROUP  (base 251, size 38)
 *===========================================================================*/
typedef struct
{
    uint16_t test_mode;
    uint16_t batt_ah;                /* Battery capacity (Ah, direct)          */
    uint16_t batt_type;              /* Battery type code (direct)             */
    uint16_t no_of_cells;            /* Number of cells in series (direct)     */
    uint16_t batt_float_v;           /* Float charge voltage (V × 10)          */
    uint16_t batt_boost_v;           /* Boost charge voltage (V × 10)          */
    uint16_t batt_ext_boost_v;       /* Extended boost voltage (V × 10)        */
    uint16_t batt_chg_current;       /* Charge current limit (A × 10)          */
    uint16_t batt_low_trip_v;        /* Battery low trip voltage (V × 10)      */
    uint16_t batt_low_pre_alarm_v;   /* Battery low pre-alarm voltage (V × 10) */
    uint16_t batt_nominal_v;         /* Battery nominal voltage (V × 10)       */
    uint16_t batt_temp_comp;         /* Temp compensation (mV/cell/°C × 10)   */
    uint16_t batt_low_level_delay;   /* Battery low level trip delay (ms)       */
    uint16_t boost_charge_time;      /* Boost charge duration (min × 10)       */
    uint16_t batt_high_trip_delay;   /* Battery high voltage trip delay (ms)    */
    uint16_t batt_ok_level_delay;    /* Battery OK level confirm delay (ms)     */
    uint16_t input_uv;               /* Input UV threshold (V × 10)            */
    uint16_t input_ov;               /* Input OV threshold (V × 10)            */
    uint16_t input_freq_min;         /* Input frequency min (Hz × 10)          */
    uint16_t input_freq_max;         /* Input frequency max (Hz × 10)          */
    uint16_t input_uv_delay;         /* Input UV trip delay (ms)               */
    uint16_t input_ov_delay;         /* Input OV trip delay (ms)               */
    uint16_t input_freq_delay;       /* Input frequency trip delay (ms)        */
    uint16_t input_fail_delay;       /* Input fail confirm delay (ms)          */
    uint16_t input_ok_v;             /* Input OK confirm voltage (V × 10)      */
    uint16_t input_ok_delay;         /* Input OK confirm delay (ms)            */
    uint16_t fast_mains_fail_level;  /* Fast mains fail detect level (V × 10)  */
    uint16_t fast_mains_fail_delay;  /* Fast mains fail confirm delay (ms)     */
    uint16_t ss_con_on_v;            /* SS contactor engage voltage (V × 10)   */
    uint16_t fast_mains_ov_level;    /* Fast mains OV detect level (V × 10)    */
    uint16_t batt_ov;                /* Battery OV trip voltage (V × 10)       */
    uint16_t batt_test_dchg_pwr;     /* Battery test discharge power (kW × 10) */
    uint16_t batt_test_dod_pct;      /* Battery test DoD (% × 10)              */
    uint16_t walk_in_time;           /* Rectifier walk-in ramp time (ms)       */
    uint16_t batt_capacity_pct;      /* Estimated battery capacity (% × 10)    */
    uint16_t batt_temp_sensor_en;    /* Battery temperature sensor (0/1)       */
    uint16_t r1;
    uint16_t r2;
} MbRectUser_t;

/*============================================================================
 * RECTIFIER CALIBRATION GROUP  (base 289, size 38)
 *===========================================================================*/
typedef struct
{
    uint16_t input_i_r_cal;
    uint16_t input_i_y_cal;
    uint16_t input_i_b_cal;
    uint16_t input_v_r_cal;
    uint16_t input_v_y_cal;
    uint16_t input_v_b_cal;
    uint16_t input_kw_r_cal;
    uint16_t input_kw_y_cal;
    uint16_t input_kw_b_cal;
    uint16_t batt_v_pos_cal;
    uint16_t batt_v_neg_cal;
    uint16_t batt_i_chg_pos_cal;
    uint16_t batt_i_dchg_pos_cal;
    uint16_t batt_i_chg_neg_cal;
    uint16_t batt_i_dchg_neg_cal;
    uint16_t dc_v_pos_cal;
    uint16_t dc_v_neg_cal;
    uint16_t rect_bridge_i_r_cal;
    uint16_t rect_bridge_i_y_cal;
    uint16_t rect_bridge_i_b_cal;
    uint16_t boost1_bridge_i_cal;
    uint16_t boost2_bridge_i_cal;
    uint16_t input_i_max;            /* Input current full-scale (A × 10)      */
    uint16_t input_v_max;            /* Input voltage full-scale (V × 10)      */
    uint16_t input_kw_max;           /* Input kW full-scale (kW × 10)          */
    uint16_t batt_v_max;
    uint16_t batt_i_chg_pos_max;
    uint16_t batt_i_dchg_pos_max;
    uint16_t batt_i_chg_neg_max;
    uint16_t batt_i_dchg_neg_max;
    uint16_t dc_v_pos_max;
    uint16_t dc_v_neg_max;
    uint16_t rect_bridge_i_max;
    uint16_t boost1_bridge_i_max;
    uint16_t boost2_bridge_i_max;
    uint16_t res1;
    uint16_t res2;
    uint16_t res3;
} MbRectCal_t;

/*============================================================================
 * RECTIFIER ADC OFFSET CALIBRATION GROUP  (base 1400, size 23)
 * All fields are signed int16_t.  Physical = Raw × 0.1
 *===========================================================================*/
typedef struct
{
    int16_t input_i_r_off;        /* Input current R ADC offset (×0.1)       */
    int16_t input_i_y_off;
    int16_t input_i_b_off;
    int16_t input_v_r_off;        /* Input voltage R ADC offset (×0.1)       */
    int16_t input_v_y_off;
    int16_t input_v_b_off;
    int16_t batt_i_pos_off;       /* Battery current positive ADC offset      */
    int16_t batt_i_neg_off;       /* Battery current negative ADC offset      */
    int16_t batt_v_pos_off;       /* Battery voltage positive ADC offset      */
    int16_t batt_v_neg_off;       /* Battery voltage negative ADC offset      */
    int16_t dc_v_pos_off;         /* DC positive rail ADC offset (×0.1)      */
    int16_t dc_v_neg_off;         /* DC negative rail ADC offset (×0.1)      */
    int16_t rect_bridge_i_r_off;  /* Rectifier bridge current R offset        */
    int16_t rect_bridge_i_y_off;
    int16_t rect_bridge_i_b_off;
    int16_t boost1_bridge_i_off;  /* Boost 1 bridge current offset            */
    int16_t boost2_bridge_i_off;  /* Boost 2 bridge current offset            */
    int16_t res1;
    int16_t res2;
    int16_t res3;
    int16_t res4;
    int16_t res5;
    int16_t res6;
} MbRectAdcCal_t;

/*============================================================================
 * RECTIFIER ALARM AND TRIP SETTINGS GROUP  (base 1500, size 29)
 *===========================================================================*/
typedef struct
{
    uint16_t dc_ov_level;            /* DC OV trip level, PER-CAPACITOR (V × 10) */
    uint16_t dc_ov_delay;
    uint16_t walk_in_time;
    uint16_t overload_125_time;
    uint16_t overload_150_time;
    uint16_t ot_trip_level;
    uint16_t ot_alarm_level;
    uint16_t ot_delay;
    uint16_t oc_delay;
    uint16_t precharge_holdoff_dly;
    uint16_t rev_pwr_trip_limit;
    uint16_t rev_pwr_trip_delay;
    uint16_t dsat_enable;
    uint16_t dsat_level;
    uint16_t dsat_delay;
    uint16_t boost_ot_trip_level;
    uint16_t boost_ot_alarm_level;
    uint16_t auto_offset_cal;
    uint16_t power_import_limit;
    uint16_t power_export_limit;
    uint16_t r1;
    uint16_t r2;
    uint16_t r3;
    uint16_t r4;
    uint16_t r5;
    uint16_t r6;
    uint16_t r7;
    uint16_t r8;
    uint16_t r9;
} MbRectAlarm_t;

/*============================================================================
 * RECTIFIER HARMONIC SELECTION GROUP  (base 379, size 16)
 *===========================================================================*/
typedef struct
{
    uint16_t harm_3rd;
    uint16_t harm_5th;
    uint16_t harm_7th;
    uint16_t harm_9th;
    uint16_t harm_11th;
    uint16_t harm_13th;
    uint16_t harm_15th;
    uint16_t harm_17th;
    uint16_t r1;
    uint16_t r2;
    uint16_t r3;
    uint16_t r4;
    uint16_t r5;
    uint16_t r6;
    uint16_t r7;
    uint16_t r8;
} MbRectHarm_t;

/*============================================================================
 * RECTIFIER OPERATING MODE SELECTION GROUP  (base 465, size 8)
 *===========================================================================*/
typedef struct
{
    uint16_t open_loop;
    uint16_t dg_mode;
    uint16_t export_power_mode;
    uint16_t res2;
    uint16_t res3;
    uint16_t res4;
    uint16_t res5;
    uint16_t res6;
} MbRectOpMode_t;

/*============================================================================
 * RECTIFIER EXPERT PARAMETER GROUP  (base 1900, size 33)
 * Fields marked (signed) use int16_t; positive-only fields use uint16_t.
 *===========================================================================*/
typedef struct
{
    uint16_t sw_freq_rect;           /* Rectifier switching freq (Hz, direct) */
    uint16_t sw_freq_charger;        /* Charger switching freq (Hz, direct)   */
    uint16_t sw_freq_booster;        /* Booster switching freq (Hz, direct)   */
    uint16_t sampling_freq;          /* Control sampling freq (Hz, direct)    */
    uint16_t dead_band;              /* Gate dead-band (ns, direct)           */
    int16_t  reactive_pwr_ref;       /* Reactive power ref (kVAr × 10, signed)*/
    int16_t  active_pwr_ref;         /* Active power ref (kW × 10, signed)    */
    uint16_t peak_curr_limit;        /* Rectifier peak current limit (A × 10) */
    uint16_t boost_peak_curr_limit;  /* Boost peak current limit (A × 10)     */
    uint16_t dc_voltage_ref;         /* DC bus voltage reference (V × 10)     */
    uint16_t boost_voltage_ref;      /* Boost output voltage reference (V×10) */
    uint16_t buck_to_boost_v;        /* DC voltage: BUCK → BOOST switch (V×10)*/
    uint16_t boost_to_buck_v;        /* DC voltage: BOOST → BUCK switch (V×10)*/
    uint16_t rated_current;          /* Rectifier rated current (A × 10)      */
    int16_t  g_hc;                   /* Harmonic compensator gain (×0.001)    */
    int16_t  g_recc;                 /* Rectifier controller gain (×0.001)    */
    int16_t  g_vff;                  /* Voltage feed-forward gain (×0.001)    */
    int16_t  g_iz;                   /* Zero-sequence current gain (×0.001)   */
    uint16_t rect_curr_ref_limit;    /* Rectifier current ref limit (A × 10)  */
    int16_t  rect_rev_pwr_threshold; /* Reverse power threshold (kW×10, signed)*/
    uint16_t rect_rev_pwr_trip_dly;  /* Reverse power trip delay (ms)          */
    uint16_t r2;
    uint16_t r3;
    uint16_t r4;
    uint16_t r5;
    uint16_t r6;
    uint16_t r7;
    uint16_t r8;
    uint16_t r9;
    uint16_t r10;
    uint16_t r11;
    uint16_t r12;
    uint16_t r13;
} MbRectExpert_t;

/*============================================================================
 * HOLDING REGISTER GLOBAL VARIABLES
 *
 * Each group is a plain struct — no padding, no union.  Only the active fields
 * in each block consume RAM.  The gap between the end of a struct and the next
 * 100-register block boundary is never allocated; MB_RegPtr() returns NULL for
 * those addresses and the Modbus handlers treat them as 0 (read) / ignored (write).
 *
 * FRAM on-disk format is unchanged (2000 × 2 bytes): MB_RegPtr() is used during
 * serialization so padding slots are written as 0x0000 and discarded on load.
 *
 * Defined in modbus_rtu.c; declared extern here for use in fram.c / main_cpu2.c.
 *
 * RAM saved vs. the old MbParams_t union: ~1549 words (3 KB).
 *===========================================================================*/
extern MbIdentity_t    g_mb_identity;      /* Block  0 –   3 words */
extern MbVersion_t     g_mb_version;       /* Block  1 –   4 words */
extern MbInvNominal_t  g_mb_inv_nominal;   /* Block  2 –  10 words */
extern MbInvUser_t     g_mb_inv_user;      /* Block  3 –  25 words */
extern MbInvCal_t      g_mb_inv_cal;       /* Block  4 –  36 words */
extern MbInvOffCal_t   g_mb_inv_off_cal;   /* Block  5 –  26 words */
extern MbInvAlarm_t    g_mb_inv_alarm;     /* Block  6 –  31 words */
extern MbInvHarm_t     g_mb_inv_harm;      /* Block  7 –  16 words */
extern MbInvPid_t      g_mb_inv_pid;       /* Block  8 –  20 words */
extern MbOpMode_t      g_mb_op_mode;       /* Block  9 –  10 words */
extern MbInvExpert_t   g_mb_inv_expert;    /* Block 10 –  36 words */
extern MbRectNominal_t g_mb_rect_nominal;  /* Block 11 –  14 words */
extern MbRectUser_t    g_mb_rect_user;     /* Block 12 –  38 words */
extern MbRectCal_t     g_mb_rect_cal;      /* Block 13 –  38 words */
extern MbRectAdcCal_t  g_mb_rect_adc_cal;  /* Block 14 –  23 words */
extern MbRectAlarm_t   g_mb_rect_alarm;    /* Block 15 –  29 words */
extern MbRectHarm_t    g_mb_rect_harm;     /* Block 16 –  16 words */
extern MbRectPid_t     g_mb_rect_pid;      /* Block 17 –  35 words */
extern MbRectOpMode_t  g_mb_rect_op_mode;  /* Block 18 –   8 words */
extern MbRectExpert_t  g_mb_rect_expert;   /* Block 19 –  33 words */

/*============================================================================
 * MB_RegPtr() — translate a Modbus holding register address (0–1999) to a
 * pointer to the corresponding uint16_t field in one of the group structs.
 * Returns NULL for addresses that fall in the unused gap between a group
 * struct's last field and the end of its 100-register block.
 *
 * On C28x: sizeof returns word count, uint16_t* arithmetic is word-based,
 * so (uint16_t*)&g_mb_xxx + off correctly addresses the off-th register.
 *===========================================================================*/
extern uint16_t *MB_RegPtr(uint16_t addr);

/*============================================================================
 * COMPILE-TIME SIZE CHECKS
 * On C2000 (TMS320F28x): CHAR_BIT = 16, sizeof(uint16_t) == 1.
 * Guarded so host-tool IntelliSense (CHAR_BIT=8) does not fail.
 *===========================================================================*/
#ifdef __TMS320C28XX__
#define MB_STATIC_ASSERT(cond, tag) \
    typedef char mb_sa_##tag[((cond) != 0) ? 1 : -1]

MB_STATIC_ASSERT(sizeof(MbIdentity_t)    ==  3U, identity);
MB_STATIC_ASSERT(sizeof(MbVersion_t)     ==  4U, version);
MB_STATIC_ASSERT(sizeof(MbInvNominal_t)  == 10U, inv_nominal);
MB_STATIC_ASSERT(sizeof(MbInvUser_t)     == 25U, inv_user);
MB_STATIC_ASSERT(sizeof(MbInvCal_t)      == 36U, inv_cal);
MB_STATIC_ASSERT(sizeof(MbInvOffCal_t)   == 26U, inv_off_cal);
MB_STATIC_ASSERT(sizeof(MbInvAlarm_t)    == 31U, inv_alarm);
MB_STATIC_ASSERT(sizeof(MbInvHarm_t)     == 16U, inv_harm);
MB_STATIC_ASSERT(sizeof(MbPidLoop_t)     ==  5U, pid_loop);   /* 5×int16     */
MB_STATIC_ASSERT(sizeof(MbInvPid_t)      == 20U, inv_pid);    /* 4×5         */
MB_STATIC_ASSERT(sizeof(MbRectPid_t)     == 35U, rect_pid);   /* 7×5         */
MB_STATIC_ASSERT(sizeof(MbOpMode_t)      == 10U, op_mode);
MB_STATIC_ASSERT(sizeof(MbInvExpert_t)   == 36U, inv_expert);
MB_STATIC_ASSERT(sizeof(MbRectNominal_t) == 14U, rect_nominal);
MB_STATIC_ASSERT(sizeof(MbRectUser_t)    == 38U, rect_user);
MB_STATIC_ASSERT(sizeof(MbRectCal_t)     == 38U, rect_cal);
MB_STATIC_ASSERT(sizeof(MbRectAdcCal_t)  == 23U, rect_adc_cal);
MB_STATIC_ASSERT(sizeof(MbRectAlarm_t)   == 29U, rect_alarm);
MB_STATIC_ASSERT(sizeof(MbRectHarm_t)    == 16U, rect_harm);
MB_STATIC_ASSERT(sizeof(MbRectOpMode_t)  ==  8U, rect_op_mode);
MB_STATIC_ASSERT(sizeof(MbRectExpert_t)  == 33U, rect_expert);

#undef MB_STATIC_ASSERT
#endif /* __TMS320C28XX__ */

/*============================================================================
 * METERING INPUT REGISTERS  (Modbus FC04 – read-only from master)
 *
 * Registers 0x0000–0x0017 (0–23) match the existing modbus_rtu.c layout
 * exactly and must not be reordered (backward compatibility).
 * Registers 0x0018–0x0040 (24–64) are extensions.
 *
 * Total: 65 input registers (0x0000–0x0040).
 *
 * Scale conventions:
 *   Voltage (V)    : × 10   (e.g. 2300 = 230.0 V)
 *   Current (A)    : × 10   (signed for ibatt, batt_power)
 *   Power (kW/kVA) : × 100  (e.g. 3300 = 33.00 kW)
 *   Freq (Hz)      : × 100  (e.g. 5000 = 50.00 Hz)
 *   Percent (%)    : × 10
 *   PF             : × 1000 (e.g. 950 = 0.950)
 *   Temp (°C)      : × 10
 *   Other          : direct
 *===========================================================================*/
#define MB_METER_TOTAL_REGS     97U

typedef struct
{
    /*--- Existing registers (0–23): DO NOT reorder ---*/
    uint16_t seq_state;           /* [0]  Sequencer state (SequencerState_t)   */
    uint16_t cpu1_fault_lo;       /* [1]  CPU1 fault flags bits 15:0           */
    uint16_t cpu1_fault_hi;       /* [2]  CPU1 fault flags bits 31:16          */
    uint16_t cpu2_fault_lo;       /* [3]  CPU2 fault flags bits 15:0           */
    uint16_t vout_u_rms;          /* [4]  Output voltage U RMS (V × 10)        */
    uint16_t vout_v_rms;          /* [5]  Output voltage V RMS                 */
    uint16_t vout_w_rms;          /* [6]  Output voltage W RMS                 */
    uint16_t iout_u_rms;          /* [7]  Output current U RMS (A × 10)        */
    uint16_t iout_v_rms;          /* [8]  Output current V RMS                 */
    uint16_t iout_w_rms;          /* [9]  Output current W RMS                 */
    uint16_t vin_r_rms;           /* [10] Input voltage R RMS (V × 10)         */
    uint16_t vin_y_rms;           /* [11] Input voltage Y RMS                  */
    uint16_t vin_b_rms;           /* [12] Input voltage B RMS                  */
    uint16_t vdc_total;           /* [13] DC bus total (V × 10)                */
    uint16_t vbatt;               /* [14] Battery voltage (V × 10)             */
    uint16_t ibatt;               /* [15] Battery current (A × 10, signed)     */
    uint16_t batt_soc_pct;        /* [16] Battery SOC (% × 10)                 */
    uint16_t pout_total_kW;       /* [17] Total output active power (kW x 100) */
    uint16_t sout_total_kVA;      /* [18] Total apparent power (kVA × 100)     */
    uint16_t pout_pf;             /* [19] Output power factor (x 1000)         */
    uint16_t pout_load_pct;       /* [20] Output load (% × 10)                 */
    uint16_t input_freq_hz;       /* [21] Input frequency (Hz x 100)           */
    uint16_t temp_max;            /* [22] Maximum temperature (°C × 10)        */
    uint16_t temp_max_ch;         /* [23] Max temperature channel index        */

    /*--- Extended registers (24–64) ---*/
    uint16_t cpu1_status_lo;      /* [24] CPU1 status flags bits 15:0          */
    uint16_t cpu1_status_hi;      /* [25] CPU1 status flags bits 31:16         */
    uint16_t pwm_enable;          /* [26] PWM enables (b0=inv,b1=rect,b2=bb,b3=dcbal) */
    uint16_t vout_avg_rms;        /* [27] Output average phase voltage (V × 10)*/
    uint16_t vout_unbal_pct;      /* [28] Output voltage unbalance (% × 10)   */
    uint16_t vin_avg_rms;         /* [29] Input average phase voltage (V × 10) */
    uint16_t vbypass_r_rms;       /* [30] Bypass voltage R RMS (V × 10)        */
    uint16_t vbypass_y_rms;       /* [31] Bypass voltage Y RMS                 */
    uint16_t vbypass_b_rms;       /* [32] Bypass voltage B RMS                 */
    uint16_t vdc_pos;             /* [33] DC positive rail (V × 10)            */
    uint16_t vdc_neg;             /* [34] DC negative rail (V × 10)            */
    uint16_t batt_power_kW;       /* [35] Battery power (kW × 100, signed)     */
    uint16_t iout_avg_rms;        /* [36] Output average phase current (A × 10)*/
    uint16_t iin_r_rms;           /* [37] Input current R RMS (A × 10)         */
    uint16_t iin_y_rms;           /* [38] Input current Y RMS                  */
    uint16_t iin_b_rms;           /* [39] Input current B RMS                  */
    uint16_t pout_u_kW;           /* [40] Output active power U (kW x 100)     */
    uint16_t pout_v_kW;           /* [41] Output active power V (kW x 100)     */
    uint16_t pout_w_kW;           /* [42] Output active power W (kW x 100)     */
    uint16_t qout_total_kVAR;     /* [43] Total reactive power (kVAR × 100)    */
    uint16_t pin_total_kW;        /* [44] Total input active power (kW x 100)  */
    uint16_t efficiency_pct;      /* [45] UPS efficiency (% × 10)              */
    uint16_t output_freq_hz;      /* [46] Output frequency (Hz × 100)          */
    uint16_t bypass_freq_hz;      /* [47] Bypass frequency (Hz × 100)          */
    uint16_t temp_ch[16];         /* [48–63] Temperature channels 0–15 (°C×10)*/
    uint16_t reserved_0040;       /* [64] Reserved, spreadsheet gap at 0x0040  */
    uint16_t ibypass_r_rms;       /* [65] Bypass current R RMS (A x 10)        */
    uint16_t ibypass_y_rms;       /* [66] Bypass current Y RMS                 */
    uint16_t ibypass_b_rms;       /* [67] Bypass current B RMS                 */
    uint16_t vinv_u_rms;          /* [68] Inverter voltage U RMS (V x 10)      */
    uint16_t vinv_v_rms;          /* [69] Inverter voltage V RMS               */
    uint16_t vinv_w_rms;          /* [70] Inverter voltage W RMS               */
    uint16_t ibridge_inv_u_rms;   /* [71] Inverter bridge current U RMS        */
    uint16_t ibridge_inv_v_rms;   /* [72] Inverter bridge current V RMS        */
    uint16_t ibridge_inv_w_rms;   /* [73] Inverter bridge current W RMS        */
    uint16_t ibridge_rect_r_rms;  /* [74] Rectifier bridge current R RMS       */
    uint16_t ibridge_rect_y_rms;  /* [75] Rectifier bridge current Y RMS       */
    uint16_t ibridge_rect_b_rms;  /* [76] Rectifier bridge current B RMS       */
    uint16_t cpu1_utilization;    /* [77] CPU1 utilization (% x 10)            */
    uint16_t cpu2_utilization;    /* [78] CPU2 utilization (% x 10)            */
    uint16_t cla_utilization;     /* [79] CLA utilization (% x 10)             */

    /*--- Extended fault word (80-81): fault_flags above is a full 32-bit
     * word; new CPU1 fault bits (CPU1_FAULT2_*) go in fault_flags_ext ---*/
    uint16_t cpu1_fault_lo2;      /* [80] CPU1 extended fault bits 15:0        */
    uint16_t cpu1_fault_hi2;      /* [81] CPU1 extended fault bits 31:16       */

    /*--- Line-to-line voltage (82-87) -- NEW, matches ref's .vllRms, only
     * mains/output (sine_bypass/sine_inv/sine_rec don't populate it) ---*/
    uint16_t vin_ry_vll_rms;      /* [82] Mains R-Y line voltage (V x 10)      */
    uint16_t vin_yb_vll_rms;      /* [83] Mains Y-B line voltage (V x 10)      */
    uint16_t vin_br_vll_rms;      /* [84] Mains B-R line voltage (V x 10)      */
    uint16_t vout_uv_vll_rms;     /* [85] Output U-V line voltage (V x 10)     */
    uint16_t vout_vw_vll_rms;     /* [86] Output V-W line voltage (V x 10)     */
    uint16_t vout_wu_vll_rms;     /* [87] Output W-U line voltage (V x 10)     */

    /*--- Per-phase power/power factor (88-96) -- NEW, matches ref's
     * ACTUAL_VALS.Input_KW_*ph/Input_PF_*ph/Output_PF_*ph ---------------*/
    uint16_t pin_r_kW;            /* [88] Input active power R (kW x 100)      */
    uint16_t pin_y_kW;            /* [89] Input active power Y (kW x 100)      */
    uint16_t pin_b_kW;            /* [90] Input active power B (kW x 100)      */
    uint16_t pin_r_pf;            /* [91] Input power factor R (x 1000)        */
    uint16_t pin_y_pf;            /* [92] Input power factor Y (x 1000)        */
    uint16_t pin_b_pf;            /* [93] Input power factor B (x 1000)        */
    uint16_t pout_u_pf;           /* [94] Output power factor U (x 1000)       */
    uint16_t pout_v_pf;           /* [95] Output power factor V (x 1000)       */
    uint16_t pout_w_pf;           /* [96] Output power factor W (x 1000)       */
} MbMeterRegs_t;

#ifdef __TMS320C28XX__
typedef char mb_sa_meter[(sizeof(MbMeterRegs_t) == MB_METER_TOTAL_REGS) ? 1 : -1];
#endif

#endif /* MODBUS_REGS_H */
