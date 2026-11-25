/*******************************************************************************
 * cla_shared.h
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * CPU ↔ CLA shared data structures and message RAM declarations.
 *
 * CLA Task 1 (triggers at 2×Fsw from ADCA INT1):
 *   - Reads all ADC results into CpuAdcShadow_t
 *   - Checks DC bus fast OV (ADCA10 vs threshold)
 *   - Monitors CPU1 and CPU2 heartbeat counters
 *   - Sets flags in ClaToCpu_t for CPU to act on
 *
 * CLA Task 8 (init task, runs once at startup):
 *   - Initialises CLA-side state variables
 *
 * All structures placed in RAMLS0-LS2 (configured CPU+CLA1 by CLA_Init).
 * Keep sizes below 6 KB total for LS0-LS2.
 ******************************************************************************/
#ifndef CLA_SHARED_H
#define CLA_SHARED_H

#include <stdint.h>

/*============================================================================
 * BASIC VECTOR TYPES  (reused by control modules)
 *===========================================================================*/

/** 3-phase natural-frame vector (a, b, c) */
typedef struct
{
    float a;
    float b;
    float c;
} Vec3ph_t;

/** α-β stationary frame vector (Clarke transform output) */
typedef struct
{
    float alpha;
    float beta;
} VecAlBe_t;

/** d-q rotating frame vector (Park transform output) */
typedef struct
{
    float d;
    float q;
} VecDQ_t;

/*============================================================================
 * PI CONTROLLER
 *===========================================================================*/
typedef struct
{
    float   kp;             /* Proportional gain                              */
    float   ki;             /* Integral gain (ki = Kp / Ti, per-sample)       */
    float   out_min;        /* Output clamp minimum                           */
    float   out_max;        /* Output clamp maximum                           */
    float   integrator;     /* Integrator state                               */
    float   output;         /* Controller output                              */
    uint16_t sat_flag;      /* Non-zero when saturated (anti-windup active)   */
    uint16_t _pad;
} PICtrl_t;

/*============================================================================
 * ADC SHADOW – all UPS ADC channels (written by CLA Task1 or CPU ISR)
 * Channel assignments match hardware DSP connections CSV.
 *===========================================================================*/
typedef struct
{
    /* --- Inverter filter inductor delta-currents (ADCA6/B6/C6) ----------- */
    float   delta_i_u_A;        /* ADCA6  pin 57 – Delta Current U phase (A) */
    float   delta_i_v_A;        /* ADCB6  pin 55 – Delta Current V phase (A) */
    float   delta_i_w_A;        /* ADCC6  pin 27 – Delta Current W phase (A) */

    /* --- GPIO15 low: total output voltages post-filter (C4/B0/C0) -------- */
    float   vout_u_V;           /* ADCC4  pin 29 – Output Voltage U phase (V) */
    float   vout_v_V;           /* ADCB0  pin 46 – Output Voltage V phase (V) */
    float   vout_w_V;           /* ADCC0  pin 22 – Output Voltage W phase (V) */

    /* --- Output currents (ADCA2/B2/C2) ----------------------------------- */
    float   iout_u_A;           /* ADCA2  pin 41 – Output Current U phase (A) */
    float   iout_v_A;           /* ADCB2  pin 48 – Output Current V phase (A) */
    float   iout_w_A;           /* ADCC2  pin 31 – Output Current W phase (A) */

    /* --- Input (rectifier) currents (ADCA3/B3/C3) ------------------------ */
    float   iin_r_A;            /* ADCA3  pin 40 – Input Current R phase (A)  */
    float   iin_y_A;            /* ADCB3  pin 49 – Input Current Y phase (A)  */
    float   iin_b_A;            /* ADCC3  pin 30 – Input Current B phase (A)  */

    /* --- Battery current (ADCA4) ----------------------------------------- */
    float   ibatt_A;            /* ADCA4  pin 39 – Battery Current-1 (A)      */

    /* --- Inverter mid-point voltages (ADCA5/B5/C5) ----------------------- */
    float   vinv_u_V;           /* ADCA5  pin 38 – Inverter Voltage U (V)     */
    float   vinv_v_V;           /* ADCB5  pin 65 – Inverter Voltage V (V)     */
    float   vinv_w_V;           /* ADCC5  pin 28 – Inverter Voltage W (V)     */

    /* --- GPIO15 high: bypass voltages on C4/B0/C0 ------------------------ */
    float   vbypass_r_V;        /* ADCC4  pin 29 – Bypass Voltage R phase (V) */
    float   vbypass_y_V;        /* ADCB0  pin 46 – Bypass Voltage Y phase (V) */
    float   vbypass_b_V;        /* ADCC0  pin 22 – Bypass Voltage B phase (V) */

    /* --- GPIO15 high: bypass currents on A1/A15/C1 ----------------------- */
    float   ibypass_r_A;        /* ADCA1  pin 42 – Bypass Current R phase (A) */
    float   ibypass_y_A;        /* ADCA15 pin 45 – Bypass Current Y phase (A) */
    float   ibypass_b_A;        /* ADCC1  pin 23 – Bypass Current B phase (A) */

    /* --- Inverter bridge currents (ADCA7/B7/C7) CMPSS-9/7/11 ----------- */
    float   ibridge_inv_u_A;    /* ADCA7  pin 58 – Inv Bridge Current U (A)   */
    float   ibridge_inv_v_A;    /* ADCB7  pin 56 – Inv Bridge Current V (A)   */
    float   ibridge_inv_w_A;    /* ADCC7  pin 26 – Inv Bridge Current W (A)   */

    /* --- Rectifier bridge currents (ADCA8/B8/C8) CMPSS-8/2/10 ---------- */
    float   ibridge_rect_r_A;   /* ADCA8  pin 59 – Rect Bridge Current R (A)  */
    float   ibridge_rect_y_A;   /* ADCB8  pin 66 – Rect Bridge Current Y (A)  */
    float   ibridge_rect_b_A;   /* ADCC8  pin 25 – Rect Bridge Current B (A)  */

    /* --- Input voltages (ADCA9/B9/C9) ------------------------------------ */
    float   vin_r_V;            /* ADCA9  pin 60 – Input Voltage R phase (V)  */
    float   vin_y_V;            /* ADCB9  pin 67 – Input Voltage Y phase (V)  */
    float   vin_b_V;            /* ADCC9  pin 24 – Input Voltage B phase (V)  */

    /* --- DC Bus voltages (ADCA10/B10) ------------------------------------ */
    float   vdc_pos_V;          /* ADCA10 pin 62 – DC Bus Positive (V)  CMPSS-8 */
    float   vdc_neg_V;          /* ADCB10 pin 61 – DC Bus Negative (V)         */
    float   vdc_total_V;        /* Computed: vdc_pos_V + |vdc_neg_V|           */
    float   vdc_midpoint_V;     /* Computed: vdc_pos_V - DC_BUS_NOM_V/2        */

    /* --- Battery voltage (ADCA11) ---------------------------------------- */
    float   vbatt_V;            /* ADCA11 pin 63 – Battery Voltage Positive (V)*/

    /* --- DC Balance bridge current (ADCA14) CMPSS-4 ---------------------- */
    float   ibridge_dcbal_A;    /* ADCA14 pin 44 – DC Balance Bridge Current   */

    /* --- Buck-Boost bridge current (ADCB4) CMPSS-5 ---------------------- */
    float   ibridge_bb_A;       /* ADCB4  pin 64 – Buck/Boost_1 Current (A)   */

    /* --- Temperature MUX (ADCB11) ---------------------------------------- */
    float   temp_mux_V;         /* ADCB11 pin 51 – Temp MUX ADC voltage (V)   */

    /* --- GPIO15 low: mux spare inputs ------------------------------------ */
    float   spare_adca1_V;      /* ADCA1  pin 42 – Spare 1                    */
    float   spare_adca15_V;     /* ADCA15 pin 45 – Spare 2                    */
    float   spare_adcc1_V;      /* ADCC1  pin 23 – Spare 3                    */

    /* --- Raw ADC counts (kept for CMPSS threshold programming) ----------- */
    uint16_t raw_vdc_pos_cnt;   /* ADCA10 raw count for fast OV compare        */
    uint16_t _pad[1];
} CpuAdcShadow_t;

/*============================================================================
 * CPU → CLA MESSAGE  (CPU writes, CLA reads)
 * Placed in section "CpuToClaMsg" → RAMLS0LS1LS2
 *===========================================================================*/
typedef struct
{
    /* Reference values for CLA monitoring                                    */
    float    vdc_ref_V;             /* Current DC bus reference (V)           */
    float    sw_freq_hz;            /* Current switching frequency (Hz)       */
    float    dc_ov_fast_thresh_V;   /* Fast DC OV threshold (default 900 V)   */

    /* Heartbeat counters – CPU1 increments cpu1_hb, CPU2 IPC increments cpu2_hb */
    uint16_t cpu1_heartbeat_count;  /* CPU1 increments every 1 ms task        */
    uint16_t cpu2_heartbeat_count;  /* CPU2 heartbeat received via IPC        */

    /* CLA task enable flags                                                   */
    uint16_t enable_dc_ov_check;    /* 1 = CLA checks DC OV each tick         */
    uint16_t enable_cpu_watchdog;   /* 1 = CLA monitors CPU1+CPU2 heartbeats  */

    uint16_t _pad[2];
} CpuToCla_t;

/*============================================================================
 * CLA → CPU MESSAGE  (CLA writes, CPU reads)
 * Placed in section "ClaToCpuMsg" → RAMLS0LS1LS2
 *===========================================================================*/
typedef struct
{
    /* Fast DC OV (set by CLA Task1, cleared by CPU after action)             */
    uint16_t dc_ov_fast_flag;       /* Non-zero = fast DC OV detected         */
    uint16_t dc_ov_fast_count;      /* Consecutive over-threshold count       */

    /* Watchdog status                                                         */
    uint16_t cpu1_ok;               /* 1 = CPU1 heartbeat OK                  */
    uint16_t cpu2_ok;               /* 1 = CPU2 heartbeat OK                  */
    uint16_t wdg_trip_flag;         /* 1 = watchdog tripped (stop system)     */

    /* CLA execution counters (for CPU debug monitoring)                       */
    uint32_t cla_task1_count;       /* Total CLA Task1 executions             */
    uint32_t cla_wdg_miss_count;    /* Heartbeat miss events                  */

    /* CLA Task1 execution time measured with CPUTIMER2 (CPU ticks per call)  */
    uint32_t cla_exec_cycles;       /* Last CLA Task1 execution time (cycles) */

    uint16_t _pad[1];
} ClaToCpu_t;

/*============================================================================
 * EXTERN DECLARATIONS (storage is defined in main_cpu1.c)
 *===========================================================================*/
extern volatile CpuToCla_t  CpuToClaData;
extern volatile ClaToCpu_t  ClaToCpuData;

extern CpuAdcShadow_t g_adc_shadow;

#endif /* CLA_SHARED_H */
