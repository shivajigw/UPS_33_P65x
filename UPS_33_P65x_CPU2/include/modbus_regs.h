/*******************************************************************************
 * modbus_regs.h
 * UPS_33_P65x  –  Advanced Settings Modbus Holding Register Map
 *
 * Source: adv_setting_modbus.csv
 * Parameter holding registers: 591 (0x0000 – 0x024E).
 * Sequence command registers remain at 1997 – 1999 for compatibility.
 * Addresses 591 – 1996 are reserved (read 0, writes ignored).
 *
 * Register address layout – compact groups with fixed reserve gaps:
 *   Identity, Version, Inv Harm, Inv PID, Rect Harm and Rect PID have no
 *   trailing reserve. Every other group has 10 trailing reserved registers.
 *   Reserved registers read as 0 and writes are silently ignored.
 *
 *   Base  Group             Active  Reserve
 *      0  Identity               3        0
 *      3  Version                4        0
 *      7  Inv Nominal           10       10
 *     27  Inv User              25       10
 *     62  Inv Cal               36       10
 *    108  Inv Off Cal           26       10
 *    144  Inv Alarm             31       10
 *    185  Inv Harm              16        0
 *    201  Inv PID               20        0
 *    221  Op Mode               10       10
 *    241  Inv Expert            36       10
 *    287  Rect Nominal          14       10
 *    311  Rect User             38       10
 *    359  Rect Cal              38       10
 *    407  Rect ADC Cal          23       10
 *    440  Rect Alarm            29       10
 *    479  Rect Harm             16        0
 *    495  Rect PID              35        0
 *    530  Rect Op Mode           8       10
 *    548  Rect Expert           33       10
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
 *   g_mb_inv_user.out_uv = 1800U;
 *   g_mb_inv_pid.op_v_pos_iq.kp = 1000;  // = 1.000
 *
 * This file is identical in CPU1 and CPU2 projects.
 ******************************************************************************/
#ifndef MODBUS_REGS_H
#define MODBUS_REGS_H

#include <stdint.h>

/*============================================================================
 * REGISTER GROUP BASE ADDRESSES  (compact layout)
 * The six compact groups have no trailing gap; all others reserve 10.
 *===========================================================================*/
#define MB_GROUP_RESERVE         10U  /* Trailing gap for non-compact groups   */

#define MB_BASE_IDENTITY          0U
#define MB_BASE_VERSION           3U
#define MB_BASE_INV_NOMINAL       7U
#define MB_REG_INV_MODBUS_ID    (MB_BASE_INV_NOMINAL + 4U)
#define MB_BASE_INV_USER         27U
#define MB_BASE_INV_CAL          62U
#define MB_BASE_INV_OFF_CAL     108U
#define MB_BASE_INV_ALARM       144U
#define MB_REG_INV_AUTO_OFFSET_CAL  (MB_BASE_INV_ALARM  + 17U)
#define MB_REG_RECT_AUTO_OFFSET_CAL (MB_BASE_RECT_ALARM + 17U)
#define MB_BASE_INV_HARM        185U
#define MB_BASE_INV_PID         201U
#define MB_BASE_OP_MODE         221U
#define MB_BASE_INV_EXPERT      241U
#define MB_REG_DACA_SELECT     (MB_BASE_INV_EXPERT + 34U)
#define MB_REG_DACC_SELECT     (MB_BASE_INV_EXPERT + 35U)
#define MB_BASE_RECT_NOMINAL    287U
#define MB_BASE_RECT_USER       311U
#define MB_BASE_RECT_CAL        359U
#define MB_BASE_RECT_ADC_CAL    407U
#define MB_BASE_RECT_ALARM      440U
#define MB_BASE_RECT_HARM       479U
#define MB_BASE_RECT_PID        495U
/* RECT_PID grew from 35 to 40 words (added boost_v loop) -- every base
 * after it shifts by +5. */
#define MB_BASE_RECT_OP_MODE    535U
#define MB_BASE_RECT_EXPERT     553U
#define MB_PARAM_REGS           591U  /* Parameters plus all reserve gaps      */
#define MB_REG_RUN_CMD         1997U
#define MB_REG_BYPASS_CMD      1998U
#define MB_REG_RESET_CMD       1999U
#define MB_TOTAL_REGS          2000U  /* Includes compatibility command range  */
#define MB_COIL_CMD_ON         0x0100U /* Common SCIA/SCIB UPS ON command       */
#define MB_COIL_CMD_OFF        0x0101U /* Common SCIA/SCIB UPS OFF command      */
#define MB_COIL_CMD_RESET      0x0102U /* Common SCIA/SCIB fault-reset command  */
#define MB_COIL_ON_VALUE       0xFF00U
#define MB_COIL_OFF_VALUE      0x0000U
#define MB_RTC_BASE            3000U  /* DS1390 binary RTC window             */
#define MB_RTC_REG_COUNT       8U     /* sec, min, hr, day, date, month, year, command/status */
#define MB_HOLD_TOTAL_REGS     (MB_RTC_BASE + MB_RTC_REG_COUNT)

/* Diagnostic DAC selectors (holding registers 275/276).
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
    DAC_DIAG_RECT_BRIDGE_I_R_A  = 24U, /* +/-200 A */
    DAC_DIAG_RECT_IQ_A          = 25U, /* +/-200 A -- q-axis current feedback,
                                         * to check polarity on a scope same
                                         * way as DAC_DIAG_RECT_ID_A (d-axis) */
    /* Raw PI_Step() outputs (PICtrl_t.output), +/-1.0 modulation-index pu --
     * distinct from the reference/feedback/error channels above, which
     * show what feeds INTO a PI, not what comes OUT of it; and distinct
     * from DAC_DIAG_RECT_MOD_R/DAC_DIAG_INV_MOD_U, which show the FINAL
     * modulation after feedforward/damping/midpoint/harmonic terms are
     * also combined in. Added to isolate a PI's own contribution from
     * everything added to it downstream. */
    DAC_DIAG_RECT_ID_PI_OUT         = 26U, /* +/-1.0 -- rectifier id_pi.output  */
    DAC_DIAG_RECT_IQ_PI_OUT         = 27U, /* +/-1.0 -- rectifier iq_pi.output  */
    DAC_DIAG_RECT_VDC_PI_OUT        = 28U, /* +/-1.0 -- rectifier vdc_pi.output */
    /* Inverter: gi_id_pi/gi_iq_pi (grid-export current loop) and
     * gv_pos_id_pi/gv_pos_iq_pi/gv_neg_id_pi/gv_neg_iq_pi (standalone
     * voltage loop, pos/neg sequence) are the only inverter PI controllers
     * actually invoked in Inverter_Step() -- vu_pi/vv_pi/vw_pi/iu_pi/
     * iv_pi/iw_pi are dead code (never called), so no channel was added
     * for those. */
    DAC_DIAG_INV_GI_ID_PI_OUT       = 29U, /* +/-1.0 -- inverter gi_id_pi.output */
    DAC_DIAG_INV_GI_IQ_PI_OUT       = 30U, /* +/-1.0 -- inverter gi_iq_pi.output */
    DAC_DIAG_INV_GV_POS_ID_PI_OUT   = 31U, /* +/-1.0 -- inverter gv_pos_id_pi.output */
    DAC_DIAG_INV_GV_POS_IQ_PI_OUT   = 32U, /* +/-1.0 -- inverter gv_pos_iq_pi.output */
    DAC_DIAG_INV_GV_NEG_ID_PI_OUT   = 33U, /* +/-1.0 -- inverter gv_neg_id_pi.output */
    DAC_DIAG_INV_GV_NEG_IQ_PI_OUT   = 34U  /* +/-1.0 -- inverter gv_neg_iq_pi.output */
} DacDiagSelect_t;

#define DAC_DIAG_SELECT_MAX DAC_DIAG_INV_GV_NEG_IQ_PI_OUT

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
 * RECTIFIER PID REGISTER STRUCT  (base MB_BASE_RECT_PID, 40 Modbus registers)
 * 8 loops: 4 current (pos/neg × iq/id) + DC voltage + batt voltage + batt I
 * + boost/discharge DC-bus voltage (buck-boost's vdc_pi -- previously
 * compile-time-only, no Modbus path existed for it at all).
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
    MbPidLoop_t boost_v;       /* Boost/discharge DC-bus voltage loop (vdc_pi) */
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
    MbPidLoopF_t boost_v;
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
 * INVERTER USER GROUP  (base 27, size 25)
 *===========================================================================*/
typedef struct
{
    uint16_t test_mode;              /* Test mode (0=normal, 1=test)           */
    uint16_t out_uv;                 /* Output UV level (V × 10, def 1800)    */
    uint16_t out_ov;                 /* Output OV level (V × 10, def 2800)    */
    uint16_t out_uv_delay;           /* Output UV trip delay (ms, def 100)     */
    uint16_t out_ov_delay;           /* Output OV trip delay (ms, def 100)     */
    uint16_t out_ok_voltage;         /* Output OK level (V × 10, def 2300)    */
    uint16_t out_ok_delay;           /* Output OK confirm delay (ms, def 1000)*/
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
 * INVERTER CALIBRATION GROUP  (base 62, size 36)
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
 * INVERTER OFFSET CALIBRATION GROUP  (base 108, size 26)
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
 * INVERTER ALARM AND TRIP SETTINGS GROUP  (base 144, size 31)
 * MB_REG_INV_AUTO_OFFSET_CAL starts inverter ADC offset capture.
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
 * INVERTER HARMONIC SELECTION GROUP  (base 185, size 16)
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
    uint16_t harm_mu; /* Learning rate all orders (x0.001, default 100) */
    uint16_t r2;
    uint16_t r3;
    uint16_t r4;
    uint16_t r5;
    uint16_t r6;
    uint16_t r7;
    uint16_t r8;
} MbInvHarm_t;

/*============================================================================
 * OPERATING MODE SELECTION GROUP  (base 221, size 10)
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
 * INVERTER EXPERT PARAMETER GROUP  (base 241, size 36)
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
    uint16_t dac_a_select;           /* DACA diagnostic selector (0..34)      */
    uint16_t dac_c_select;           /* DACC diagnostic selector (0..34)      */
} MbInvExpert_t;

/*============================================================================
 * RECTIFIER NOMINAL GROUP  (base 287, size 14)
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
 * RECTIFIER USER GROUP  (base 311, size 38)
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
    /* Does NOT force any BB mode -- normal operation already charges the
     * battery (buck) whenever the rectifier is running, which is all a
     * buck bench test needs. Only disables non-latched, battery-voltage-
     * based trips (the OV check in CPU1's BuckBoost_Step()) so a bench
     * test without a real battery connected doesn't spuriously fault. Lets
     * pulses and the buck output voltage be checked directly (e.g. while
     * slowly ramping the input DC voltage). */
    uint16_t buck_test_mode;         /* 0=normal, 1=disable battery OV trip    */
    uint16_t r2;
} MbRectUser_t;

/*============================================================================
 * RECTIFIER CALIBRATION GROUP  (base 359, size 38)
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
 * RECTIFIER ADC OFFSET CALIBRATION GROUP  (base 407, size 23)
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
 * RECTIFIER ALARM AND TRIP SETTINGS GROUP  (base 440, size 29)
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
    uint16_t overload_102_time; /* 102-110% overload time (s x10, default 36000) */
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
 * RECTIFIER HARMONIC SELECTION GROUP  (base 479, size 16)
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
    uint16_t harm_mu; /* Learning rate all orders (x0.001, default 100) */
    uint16_t r2;
    uint16_t r3;
    uint16_t r4;
    uint16_t r5;
    uint16_t r6;
    uint16_t r7;
    uint16_t r8;
} MbRectHarm_t;

/*============================================================================
 * RECTIFIER OPERATING MODE SELECTION GROUP  (base 530, size 8)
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
 * RECTIFIER EXPERT PARAMETER GROUP  (base 548, size 33)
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
    /* Signed (V × 10): ref's RecAdvSetting.c reads this straight from a
     * plain `int DCVoltRef` with no lower-bound/sign check at all (only an
     * upper clamp on the derived pu value), so a negative DC bus reference
     * is a deliberately allowed value there, not an oversight. */
    int16_t  dc_voltage_ref;         /* DC bus voltage reference (V × 10, signed) */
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
 * Each group is a plain struct — no padding union.  Trailing reserve gaps are
 * not allocated; MB_RegPtr() returns NULL and the protocol treats them as
 * zero on read and silently ignores writes.
 *
 * FRAM stores MB_PARAM_REGS words.  Reserve gaps serialize as 0x0000.
 *
 * Defined in modbus_rtu.c; declared extern here for use in fram.c / main_cpu2.c.
 *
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
extern MbRectPid_t     g_mb_rect_pid;      /* Block 17 –  40 words */
extern MbRectOpMode_t  g_mb_rect_op_mode;  /* Block 18 –   8 words */
extern MbRectExpert_t  g_mb_rect_expert;   /* Block 19 –  33 words */

/*============================================================================
 * MB_RegPtr() — translate a compact parameter register address to a
 * pointer to the corresponding uint16_t field in one of the group structs.
 * Returns NULL for addresses in a trailing reserve gap or outside the map.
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
MB_STATIC_ASSERT(sizeof(MbRectPid_t)     == 40U, rect_pid);   /* 8×5         */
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
 * Total: 140 input registers (0x0000-0x008B). Registers 106-139 form a
 * state-machine diagnostic extension and should be read as a second FC04
 * request because the Modbus maximum is 125 registers per request.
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
#define MB_METER_TOTAL_REGS     144U

typedef enum
{
    MB_SEQ_REASON_NONE = 0U,
    MB_SEQ_REASON_INIT_COMPLETE = 1U,
    MB_SEQ_REASON_OPERATOR_START = 2U,
    MB_SEQ_REASON_RECTIFIER_READY = 3U,
    MB_SEQ_REASON_DC_BUS_SETTLED = 4U,
    MB_SEQ_REASON_INVERTER_READY = 5U,
    MB_SEQ_REASON_GRID_LOST = 6U,
    MB_SEQ_REASON_GRID_RESTORED = 7U,
    MB_SEQ_REASON_BYPASS_REQUEST = 8U,
    MB_SEQ_REASON_TRANSFER_COMPLETE = 9U,
    MB_SEQ_REASON_TRANSFER_TIMEOUT = 10U,
    MB_SEQ_REASON_BATTERY_LOW = 11U,
    MB_SEQ_REASON_BATTERY_CRITICAL = 12U,
    MB_SEQ_REASON_BATTERY_RECOVERED = 13U,
    MB_SEQ_REASON_OPERATOR_STOP = 14U,
    MB_SEQ_REASON_SHUTDOWN_COMPLETE = 15U,
    MB_SEQ_REASON_FAULT = 16U,
    MB_SEQ_REASON_FAULT_RESET = 17U,
    MB_SEQ_REASON_UNKNOWN = 18U
} MbSeqTransitionReason_t;

typedef enum
{
    MB_SYS_MODE_INITIALIZING = 0U,
    MB_SYS_MODE_STANDBY      = 1U,
    MB_SYS_MODE_STARTING     = 2U,
    MB_SYS_MODE_ONLINE       = 3U,
    MB_SYS_MODE_BATTERY      = 4U,
    MB_SYS_MODE_BYPASS       = 5U,
    MB_SYS_MODE_XFER_TO_INV  = 6U,
    MB_SYS_MODE_XFER_TO_BYP  = 7U,
    MB_SYS_MODE_BATTERY_LOW  = 8U,
    MB_SYS_MODE_SHUTDOWN     = 9U,
    MB_SYS_MODE_FAULT        = 10U
} MbSystemOperatingMode_t;

typedef enum
{
    MB_CFG_MODE_INVALID     = 0U,
    MB_CFG_MODE_OPEN_LOOP   = 1U,
    MB_CFG_MODE_STAND_ALONE = 2U,
    MB_CFG_MODE_GRID_TIED   = 3U,
    MB_CFG_MODE_DG          = 4U,
    MB_CFG_MODE_DI          = 5U,
    MB_CFG_MODE_SMART_DI    = 6U,
    MB_CFG_MODE_DC_BALANCER = 7U
} MbConfiguredOperatingMode_t;

#define MB_CFG_MODE_FLAG_OPEN_LOOP    (1U << 0)
#define MB_CFG_MODE_FLAG_STAND_ALONE  (1U << 1)
#define MB_CFG_MODE_FLAG_GRID_TIED    (1U << 2)
#define MB_CFG_MODE_FLAG_DG           (1U << 3)
#define MB_CFG_MODE_FLAG_DI           (1U << 4)
#define MB_CFG_MODE_FLAG_SMART_DI     (1U << 5)
#define MB_CFG_MODE_FLAG_DC_BALANCER  (1U << 6)

/* Input register 64: compact winding over-temperature fault summary.
 * Bit positions match CPU1_FAULT2_WOUND_OT_* so legacy HMI clients whose
 * read window ends at register 64 can see these extended faults. */
#define MB_WOUND_OT_BB          (1U << 0)
#define MB_WOUND_OT_INV         (1U << 1)
#define MB_WOUND_OT_DCBAL       (1U << 2)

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
    int16_t  pout_total_kW;       /* [17] Total output active power (kW x 100, signed) */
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
    int16_t  pout_u_kW;           /* [40] Output active power U (kW x 100, signed) */
    int16_t  pout_v_kW;           /* [41] Output active power V (kW x 100, signed) */
    int16_t  pout_w_kW;           /* [42] Output active power W (kW x 100, signed) */
    uint16_t qout_total_kVAR;     /* [43] Total reactive power (kVAR × 100)    */
    int16_t  pin_total_kW;        /* [44] Total input active power (kW x 100, signed) */
    uint16_t efficiency_pct;      /* [45] UPS efficiency (% × 10)              */
    uint16_t output_freq_hz;      /* [46] Output frequency (Hz × 100)          */
    uint16_t bypass_freq_hz;      /* [47] Bypass frequency (Hz × 100)          */
    uint16_t temp_ch[16];         /* [48–63] Temperature channels 0–15 (°C×10)*/
    uint16_t winding_ot_faults;   /* [64] b0=BB, b1=inverter, b2=DC-balancer OT*/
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
    int16_t  pin_r_kW;            /* [88] Input active power R (kW x 100, signed) */
    int16_t  pin_y_kW;            /* [89] Input active power Y (kW x 100, signed) */
    int16_t  pin_b_kW;            /* [90] Input active power B (kW x 100, signed) */
    uint16_t pin_r_pf;            /* [91] Input power factor R (x 1000)        */
    uint16_t pin_y_pf;            /* [92] Input power factor Y (x 1000)        */
    uint16_t pin_b_pf;            /* [93] Input power factor B (x 1000)        */
    uint16_t pout_u_pf;           /* [94] Output power factor U (x 1000)       */
    uint16_t pout_v_pf;           /* [95] Output power factor V (x 1000)       */
    uint16_t pout_w_pf;           /* [96] Output power factor W (x 1000)       */

    /*--- Temporary read-only FRAM boot diagnostics (97-100) -------------*/
    uint16_t fram_load_status;     /* [97] 1=valid,2=SPI,3=format,5=ID,6=defaults */
    uint16_t fram_last_magic;      /* [98] Header magic read during boot       */
    uint16_t fram_stored_crc;      /* [99] Reserved; always zero               */
    uint16_t fram_computed_crc;    /* [100] Reserved; always zero              */

    /*--- CPU1 buck-boost live diagnostics (101-105) ----------------------*/
    uint16_t bb_debug_flags;       /* [101] Test/enabled/mode/hardware state   */
    uint16_t bb_epwm15_cmpa;       /* [102] EPWM15 CMPA                        */
    uint16_t bb_epwm15_tzflg;      /* [103] EPWM15 TZFLG                       */
    uint16_t bb_gpio38_level;      /* [104] BB_BLOCK GPIO38 readback           */
    uint16_t cpu1_fw_marker;       /* [105] Expected 0xBB26                    */

    /*--- Complete state-machine diagnostics (106-136) -------------------*/
    uint16_t system_operating_mode; /* [106] MbSystemOperatingMode_t           */
    uint16_t configured_mode;       /* [107] MbConfiguredOperatingMode_t       */
    uint16_t configured_mode_flags; /* [108] MB_CFG_MODE_FLAG_* raw mask       */
    uint16_t seq_previous_state;    /* [109] Previous SequencerState_t         */
    uint16_t seq_state_time_lo;     /* [110] Time in current state, ms low     */
    uint16_t seq_state_time_hi;     /* [111] Time in current state, ms high    */
    uint16_t rect_seq_state;        /* [112] RectSeqState_t                    */
    uint16_t rect_timer_lo;         /* [113] Rectifier state timer, ms low     */
    uint16_t rect_timer_hi;         /* [114] Rectifier state timer, ms high    */
    uint16_t rect_grid_ok_lo;       /* [115] Grid qualification timer, ms low  */
    uint16_t rect_grid_ok_hi;       /* [116] Grid qualification timer, ms high */
    uint16_t rect_seq_flags;        /* [117] b0 enable,b1 SS open,b2 main open,
                                     *       b3 precharge OK,b4 retry,b5 fail */
    uint16_t stsw_state;            /* [118] StswState_t                       */
    uint16_t bypass_state;          /* [119] BypassState_t                     */
    uint16_t bypass_hold_reason;    /* [120] BypassHoldReason_t                */
    uint16_t stsw_flags;            /* [121] b0 transfer OK,b1 GPIO,b2 output,
                                     *       b3 bypass,b4 held,b5 tracking    */
    int16_t  stsw_sync_error;       /* [122] Transfer sync error, V x 10       */
    uint16_t transfer_count_ms;     /* [123] Bypass transfer counter           */
    uint16_t retransfer_count_ms;   /* [124] Bypass retransfer counter         */
    uint16_t overlap_ms;            /* [125] Make-before-break overlap counter */
    uint16_t wait_bus_count_ms;     /* [126] Parallel bus wait counter         */
    uint16_t bb_mode;               /* [127] BbMode_t                          */
    uint16_t bb_hw_state;           /* [128] BbHwState_t                       */
    uint16_t bb_charge_phase;       /* [129] BbChargePhase_t                   */
    uint16_t protection_state;      /* [130] ProtState_t                       */
    uint16_t parallel_sync_state;   /* [131] 0=freq acquire, 1=phase lock      */
    uint16_t parallel_sync_flags;   /* [132] b0 locked,b1 cable,b2 carrier     */
    uint16_t cpu2_fault_hi;         /* [133] CPU2 fault flags bits 31:16       */
    uint16_t cpu1_status_lo2;       /* [134] CPU1 ext status bits 15:0         */
    uint16_t cpu1_status_hi2;       /* [135] CPU1 ext status bits 31:16        */
    uint16_t rect_qualifier_flags;  /* [136] b0 input OK,b1 PLL sync OK        */
    uint16_t seq_transition_reason; /* [137] MbSeqTransitionReason_t           */
    uint16_t trip_reason_lo;        /* [138] Latched HMI_TRIP_REASON_* bits 15:0 */
    uint16_t trip_reason_hi;        /* [139] Latched HMI_TRIP_REASON_* bits 31:16*/

    /*--- Live per-stage CBC event counts (140-142) -- decay to 0 every
     * 500 ms regardless of trip state (Prot_CheckCbcExcessive()); a
     * steady nonzero reading means events are actively recurring, not a
     * one-time latch. See that function's own header comment for how the
     * inverter/rectifier limits are derived from oc_delay_ms. ---*/
    uint16_t cbc_inv_count;         /* [140] Inverter CBC event count          */
    uint16_t cbc_rect_count;        /* [141] Rectifier CBC event count         */
    uint16_t cbc_bb_count;          /* [142] Buck-boost CBC event count        */

    /*--- Buck-boost bridge current (143) -- single combined sensor, distinct
     * from ibatt (battery terminal current) ---*/
    int16_t  ibridge_bb;            /* [143] BB bridge current (A x 10, signed)*/
} MbMeterRegs_t;

#ifdef __TMS320C28XX__
typedef char mb_sa_meter[(sizeof(MbMeterRegs_t) == MB_METER_TOTAL_REGS) ? 1 : -1];
#endif

#endif /* MODBUS_REGS_H */
