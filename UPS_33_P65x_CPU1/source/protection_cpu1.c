/*******************************************************************************
 * protection_cpu1.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * Fast hardware and software protection logic on CPU1.
 *
 * Protection layers:
 *   1. Hardware CMPSS (fastest, < 1 µs): OC and DC OV → CBC/OST trip zone
 *   2. CLA Task1 (2×Fsw ≈ 62–125 µs): Fast DC OV check, CPU watchdog
 *   3. ISR_EPWM1 at 2×Fsw (62–125 µs): Slow DC OV, OC soft-confirm
 *   4. ISR_CPUTIMER0 at 1 ms: DSAT polling, CBC count monitoring
 *
 * DSAT (Desaturation detection):
 *   GPIO45  (pin115): DI - DSAT Rectifier Phase R - active low (0 = fault)
 *   GPIO133 (pin118): DI - DSAT Rectifier Phase Y
 *   GPIO49  (pin93):  DI - DSAT Rectifier Phase B
 *   GPIO39  (pin86):  DI - DSAT Inverter Phase U
 *   GPIO73  (pin140): DI - DSAT Inverter Phase V
 *   GPIO78  (pin145): DI - DSAT Inverter Phase W
 *   GPIO80  (pin148): DSAT Buck/Boost
 *   GPIO65  (pin111): DSAT DC Balancer
 *
 * Protection state machine:
 *   PROT_IDLE → PROT_ARMED → PROT_TRIPPED → PROT_LOCKOUT → PROT_RESET
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/cla_shared.h"
#include "../include/ipc_shared.h"
#include "../include/ups_control.h"
#include <string.h>

/* External fault flag (shared across CPU1 modules) */
extern volatile uint32_t g_cpu1_fault_flags;
extern volatile uint32_t g_cpu1_fault_flags_ext;
extern volatile uint16_t g_cbc_trip_count;
extern volatile uint16_t g_dc_ov_slow_count;

/* External IPC structures */
extern volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;
extern volatile Cpu2ToCpu1_t Cpu2ToCpu1Data;

/* External ADC shadow */
extern CpuAdcShadow_t g_adc_shadow;

/* External controller instances (defined in main_cpu1.c) */
extern RectifierCtrl_t g_rect;
extern InverterCtrl_t g_inv;
extern BuckBoostCtrl_t g_bb;
extern DcBalancerCtrl_t g_dcbal;
extern FanCtrl_t      g_fan;

/* Test-mode whitelist: only OV, OT, OC, overload and parameter-enabled DSAT
 * faults may stop a stage.  Extended CPU1 faults are winding-temperature
 * faults, so all currently defined extended bits remain allowed. */
#define CPU1_TEST_ALLOWED_FAULTS \
    (CPU1_FAULT_DC_OV_FAST | CPU1_FAULT_DC_OV_SLOW | \
     CPU1_FAULT_INV_OC | CPU1_FAULT_RECT_OC | CPU1_FAULT_BB_OC | \
     CPU1_FAULT_DCBAL_OC | CPU1_FAULT_DSAT_LOCAL_MASK | \
     CPU1_FAULT_CBC_EXCESSIVE | CPU1_FAULT_WOUND_OT_RECT | \
     CPU1_FAULT_OUT_OV | CPU1_FAULT_INV_OL | CPU1_FAULT_INV_OT | \
     CPU1_FAULT_STSW_OT | CPU1_FAULT_RECT_OL | CPU1_FAULT_RECT_OT)

static inline uint16_t Prot_IsTestMode(void)
{
    return (uint16_t)((Cpu2ToCpu1Data.inv_test_mode == 1U) ||
                      (Cpu2ToCpu1Data.rect_test_mode == 1U));
}

/*============================================================================
 * PROTECTION STATE
 *===========================================================================*/
typedef enum
{
    PROT_IDLE    = 0,
    PROT_ARMED   = 1,
    PROT_TRIPPED = 2,
    PROT_LOCKOUT = 3
} ProtState_t;

static ProtState_t s_prot_state = PROT_IDLE;

/* DC OV fast: EMA-filtered (alpha=0.9, fixed) max(vdc_pos_V, vdc_neg_V),
 * compared every ISR_EPWM1 call -- see Prot_CheckDcOvFast() below.         */
static float s_dc_ov_fast_filt_V = 0.0f;

/* DC OV slow: ONE counter per set, driven by max(vdc_pos_V, vdc_neg_V) --
 * not two independent per-rail counters. Using the max of the two rails
 * every tick means a sustained overvoltage condition still accumulates
 * continuously even if which rail is instantaneously higher alternates
 * (e.g. due to ripple/imbalance); two separate per-rail counters could
 * each keep resetting without either ever reaching the limit even though
 * the bus was continuously over threshold. Two fully independent sets run
 * every call: this one (inverter + buck-boost, shared) and the rectifier's
 * own set below -- not a mutually-exclusive selection.                        */
static uint16_t s_dc_ov_slow_count     = 0U;
static uint16_t s_dc_ov_slow_limit     = (uint16_t)OVERVOLT_DC_SLOW_CYCLES;
/* Rectifier's own slow DC OV set -- separate threshold (s_adv.rect_dc_ov_percap_V)
 * and separate delay from the inverter+BB set above.                          */
static uint16_t s_rect_dc_ov_slow_count = 0U;
static uint16_t s_rect_dc_ov_slow_limit = (uint16_t)OVERVOLT_DC_SLOW_CYCLES;
static uint16_t s_dc_uv_count          = 0U;
static uint16_t s_dc_uv_limit          = (uint16_t)OVERVOLT_DC_SLOW_CYCLES;
/* Inverter-only DC UV (Prot_CheckInverterDcUv(), below) -- separate
 * recovery-side confirm counter and latch, since this is independent of
 * the Prot_TripAll()/Prot_Reset() state machine. */
static uint16_t s_dc_uv_ok_count       = 0U;
static uint16_t s_inv_dcuv_latched     = 0U;

/*============================================================================
 * ADVANCED PROTECTION PARAMETERS
 * Defaults loaded from system_params.h; overridden by Prot_UpdateAdvParams()
 * when CPU2 sends IPC_FLAG_CPU2_PARAM_UPDATE.
 *===========================================================================*/
typedef struct
{
    /* DC bus thresholds (per capacitor, V) */
    float    dc_ok_total_V;
    float    dc_ov_percap_V;
    float    dc_uv_percap_V;
    /* Output voltage thresholds (V peak) */
    float    out_uv_V;
    float    out_ov_V;
    float    out_ok_V;          /* Re-arm level after UV/OV clears              */
    uint16_t out_uv_delay_ms;
    uint16_t out_ov_delay_ms;
    uint16_t out_ok_delay_ms;
    /* Bypass voltage thresholds (V peak) */
    float    byp_uv_V;
    float    byp_ov_V;
    float    byp_ok_V;
    float    byp_freq_min_hz;
    float    byp_freq_max_hz;
    uint16_t byp_uv_delay_ms;
    uint16_t byp_ov_delay_ms;
    uint16_t byp_freq_delay_ms;
    uint16_t byp_fail_delay_ms;
    uint16_t byp_ok_delay_ms;
    /* Temperature thresholds (°C) */
    float    ot_trip_C;
    float    ot_alarm_C;
    uint16_t ot_trip_delay_ms;
    /* Overload trip times (s) */
    float    ol_110_time_s;
    float    ol_125_time_s;
    float    ol_150_time_s;
    /* Rated output current per phase (A) for % load calculation */
    float    rated_current_A;
    /* DSAT disable flags */
    uint16_t dsat_inv_disable;
    float    dsat_inv_level_V;
    uint16_t dsat_inv_delay_ms;
    uint16_t inv_oc_delay_ms;
    uint16_t dsat_rect_disable;
    /* Rectifier-side thresholds */
    float    rect_dc_ov_percap_V;
    float    rect_ot_trip_C;
    float    rect_ot_alarm_C;
    float    rect_ol_125_time_s;
    float    rect_ol_150_time_s;
    float    rect_ol_102_time_s;     /* D2: 102–110 % band trip time (default 3600 s) */
    float    rect_rated_current_A;
    float    rect_rev_pwr_thresh_kW;
    uint16_t rect_rev_pwr_trip_ms;
    /* D6: DC earth fault framework */
    float    dc_earth_thresh_V;      /* Earth fault threshold (V); 0=disabled */
    uint16_t dc_earth_enable;        /* 1=monitoring enabled */
} ProtAdvParams_t;

static ProtAdvParams_t s_adv;   /* Zero-initialised; defaults set in Prot_Init() */

/* Output UV/OV detection counters and state (counts in ms ticks) */
static uint16_t  s_out_uv_count     = 0U;
static uint16_t  s_out_ov_count     = 0U;
static uint16_t  s_out_ok_count     = 0U;
static uint16_t  s_out_uv_latched   = 0U;   /* 1 = UV trip condition active    */
static uint16_t  s_out_ov_latched   = 0U;
static uint16_t  s_byp_uv_count     = 0U;
static uint16_t  s_byp_ov_count     = 0U;
static uint16_t  s_byp_freq_count   = 0U;
static uint16_t  s_byp_fail_count   = 0U;
static uint16_t  s_byp_ok_count     = 0U;
static uint32_t  s_uv_startup_ms    = 0UL;  /* Time since inverter enabled (ms) */
static uint16_t  s_uv_armed         = 0U;   /* 1 = startup inhibit expired      */

/* Overtemperature counters (counts at 100 ms tick) */
static uint16_t  s_ot_trip_count    = 0U;   /* Counts toward 10 × 100 ms trip  */
static uint16_t  s_ot_stsw_count   = 0U;

/* Overload counters (counts at 100 ms tick) */
static uint16_t  s_ol_110_count     = 0U;
static uint16_t  s_ol_125_count     = 0U;
static uint16_t  s_ol_150_count     = 0U;
static uint16_t  s_rect_ot_trip_count = 0U;
static uint16_t  s_rect_ol_125_count  = 0U;
static uint16_t  s_rect_ol_150_count  = 0U;
static uint16_t  s_rect_ol_102_count  = 0U;  /* D2: 102–110 % band counter */
static uint32_t  s_dc_earth_count     = 0UL; /* D6: DC earth fault debounce */
static uint16_t  s_rect_rev_pwr_count = 0U;
static uint16_t  s_rect_imbal_count   = 0U;
static uint16_t  s_inv_oc_soft_count  = 0U;
static uint16_t  s_rect_oc_soft_count = 0U;
static uint16_t  s_cbc_inv_count      = 0U;
static uint16_t  s_cbc_rect_count     = 0U;
static uint16_t  s_cbc_bb_count       = 0U;
static uint16_t  s_cbc_dcbal_count    = 0U;
static uint16_t  s_dsat_inv_u_count   = 0U;
static uint16_t  s_dsat_inv_v_count   = 0U;
static uint16_t  s_dsat_inv_w_count   = 0U;
/* CPU1 starts before CPU2 has finished loading the saved FRAM image. Do not
 * evaluate the user-disableable DSAT inputs against compile-time defaults
 * during that window, or an active input can latch a trip before the saved
 * disable setting arrives. */
static uint16_t  s_dsat_params_valid  = 0U;

/*============================================================================
 * Prot_Init()
 *===========================================================================*/
void Prot_Init(void)
{
    s_prot_state           = PROT_ARMED;
    g_cpu1_fault_flags     = 0UL;
    s_dc_ov_slow_count     = 0U;
    s_dc_ov_slow_limit     = (uint16_t)OVERVOLT_DC_SLOW_CYCLES;
    s_rect_dc_ov_slow_count = 0U;
    s_rect_dc_ov_slow_limit = (uint16_t)OVERVOLT_DC_SLOW_CYCLES;
    s_dc_uv_count          = 0U;
    s_dc_uv_limit          = (uint16_t)OVERVOLT_DC_SLOW_CYCLES;
    s_dc_uv_ok_count       = 0U;
    s_inv_dcuv_latched     = 0U;
    Cpu1ToCpu2Data.status_flags &= ~CPU1_STATUS_INV_DC_UV_TRIP;

    /* Load compile-time defaults into advanced params.
     * CPU2 will override these via Prot_UpdateAdvParams() after boot. */
    memset(&s_adv, 0, sizeof(s_adv));
    s_adv.dc_ok_total_V     = 650.0f;
    s_adv.dc_ov_percap_V    = (float)OVERVOLT_DC_SLOW_V;
    s_adv.dc_uv_percap_V    = (float)UNDERVOLT_DC_V;
    s_adv.out_uv_V          = (float)OUTPUT_UV_TRIP_V;
    s_adv.out_ov_V          = (float)OUTPUT_OV_TRIP_V;
    s_adv.out_ok_V          = (float)OUTPUT_UV_TRIP_V + 10.0f;
    s_adv.out_uv_delay_ms   = 500U;
    s_adv.out_ov_delay_ms   = 100U;
    s_adv.out_ok_delay_ms   = 1000U;
    s_adv.byp_uv_V          = (float)OUTPUT_UV_TRIP_V;
    s_adv.byp_ov_V          = (float)OUTPUT_OV_TRIP_V;
    s_adv.byp_ok_V          = (float)OUTPUT_UV_TRIP_V + 10.0f;
    s_adv.byp_freq_min_hz   = 45.0f;
    s_adv.byp_freq_max_hz   = 55.0f;
    s_adv.byp_uv_delay_ms   = 100U;
    s_adv.byp_ov_delay_ms   = 100U;
    s_adv.byp_freq_delay_ms = 100U;
    s_adv.byp_fail_delay_ms = 100U;
    s_adv.byp_ok_delay_ms   = 100U;
    s_adv.ot_trip_C         = (float)OT_IGBT_TRIP_C;
    s_adv.ot_alarm_C        = (float)OT_IGBT_WARN_C;
    s_adv.ot_trip_delay_ms  = 1000U;
    /* D2: stepped IDMT — 102 %→1 h, 111 %→10 min, 126 %→1 min */
    s_adv.ol_110_time_s     = 3600.0f;  /* 102–110 % band: 1 hour     */
    s_adv.ol_125_time_s     =  600.0f;  /* 111–125 % band: 10 minutes */
    s_adv.ol_150_time_s     =   60.0f;  /* 126–150 % band: 1 minute   */
    s_adv.rated_current_A   = (float)UPS_RATED_CURRENT_A;
    s_adv.dsat_inv_disable  = 0U;
    s_adv.dsat_inv_level_V  = 0.0f;
    s_adv.dsat_inv_delay_ms = 1U;
    s_adv.inv_oc_delay_ms   = 50U;
    s_adv.dsat_rect_disable = 0U;
    s_adv.rect_dc_ov_percap_V  = (float)OVERVOLT_DC_SLOW_V;
    s_adv.rect_ot_trip_C       = (float)OT_IGBT_TRIP_C;
    s_adv.rect_ot_alarm_C      = (float)OT_IGBT_WARN_C;
    s_adv.rect_ol_102_time_s   = 3600.0f; /* D2: 102–110 % band: 1 hour     */
    s_adv.rect_ol_125_time_s   =  600.0f; /* D2: 111–125 % band: 10 minutes */
    s_adv.rect_ol_150_time_s   =   60.0f; /* D2: 126–150 % band: 1 minute   */
    s_adv.rect_rated_current_A = (float)UPS_RATED_CURRENT_A;
    s_adv.rect_rev_pwr_thresh_kW = 3.3f;
    s_adv.rect_rev_pwr_trip_ms = 500U;

    /* Reset detection counters */
    s_out_uv_count   = 0U;  s_out_ov_count   = 0U;  s_out_ok_count = 0U;
    s_out_uv_latched = 0U;  s_out_ov_latched = 0U;
    s_byp_uv_count   = 0U;  s_byp_ov_count   = 0U;  s_byp_freq_count = 0U;
    s_byp_fail_count = 0U;  s_byp_ok_count   = 0U;
    s_uv_startup_ms  = 0UL; s_uv_armed       = 0U;
    s_ot_trip_count  = 0U;  s_ot_stsw_count  = 0U;
    s_ol_110_count   = 0U;  s_ol_125_count   = 0U;  s_ol_150_count = 0U;
    s_rect_ot_trip_count = 0U;
    s_rect_ol_125_count  = 0U;
    s_rect_ol_150_count  = 0U;
    s_rect_ol_102_count  = 0U;
    s_dc_earth_count     = 0UL;
    s_rect_rev_pwr_count = 0U;
    s_rect_imbal_count   = 0U;
    s_inv_oc_soft_count  = 0U;
    s_rect_oc_soft_count = 0U;
    s_cbc_inv_count      = 0U;
    s_cbc_rect_count     = 0U;
    s_cbc_bb_count       = 0U;
    s_cbc_dcbal_count    = 0U;
    s_dsat_inv_u_count   = 0U;
    s_dsat_inv_v_count   = 0U;
    s_dsat_inv_w_count   = 0U;
    s_dsat_params_valid  = 0U;
}

/*============================================================================
 * Prot_TripAll()
 * Immediately force all PWM outputs to safe state and latch fault.
 * Called from any ISR or CLA result check.
 *===========================================================================*/
void Prot_TripAll(uint32_t fault, uint32_t fault_ext)
{
#if BENCH_DISABLE_ALL_FAULTS
    (void)fault;
    (void)fault_ext;
    return;
#endif

    if((Prot_IsTestMode() != 0U) &&
       ((fault != 0UL) || (fault_ext != 0UL)))
    {
        fault &= CPU1_TEST_ALLOWED_FAULTS;
        fault_ext &= CPU1_FAULT2_STAGE_LOCAL_MASK;
        if((fault == 0UL) && (fault_ext == 0UL)) { return; }
    }

    /* 1. Force all PWM one-shot trip (atomic, runs from RAMD0 ramfunc)      */
    PWM_ForceOST();

    /* 2. Assert all block signals (gate driver disable) */
    GPIO_writePin(RECT_BLOCK, 0U);   /* Rectifier PWM gate disable (pin112) */
    GPIO_writePin(INV_BLOCK, 0U);    /* Inverter PWM gate disable (pin1) */
    GPIO_writePin(BB_BLOCK, 1U);     /* BB Block     (pin85)  */
    GPIO_writePin(DCBAL_BLOCK, 1U);  /* DCBal Block  (pin79)  */

    /* 2b. Output contactor (GPIO34) and bypass STSW (GPIO17/48) are CPU2-
     * owned now (gpio_setup_cpu2.c) -- this core can no longer write them
     * directly here. The equivalent uniform-open-on-any-fault guarantee
     * added earlier this session now comes from the fault relay instead:
     * fault below is latched into g_cpu1_fault_flags and relayed via
     * Cpu1ToCpu2Data.fault_flags (step 4 below); Seq_Step()'s consolidated
     * fault check (sequencer.c) drives the overall CPU2 sequencer to
     * SEQ_FAULT on any nonzero cpu1 fault flags, and bypass_sequencer.c's
     * own SEQ_FAULT guard then opens both. Total added latency is one
     * CPU1 telemetry tick plus one CPU2 tick (~1-2 ms) -- negligible next
     * to the contactors' own 30-40 ms physical operate time. */

    /* 3. Latch fault flags */
    g_cpu1_fault_flags     |= fault;
    g_cpu1_fault_flags_ext |= fault_ext;

    /* 4. Update IPC telemetry fault flags for CPU2 */
    Cpu1ToCpu2Data.fault_flags     = g_cpu1_fault_flags;
    Cpu1ToCpu2Data.fault_flags_ext = g_cpu1_fault_flags_ext;
    IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU1_FAULT);

    /* 5. Transition to tripped state */
    s_prot_state = PROT_TRIPPED;
}

/*============================================================================
 * Prot_TripStageLocal()
 * A bridge DSAT or stage winding-temperature fault is local to the bridge
 * which asserted it. Stop that stage, latch/report its fault, and leave all
 * unrelated PWM stages and the global protection state armed.
 *===========================================================================*/
static void Prot_TripStageLocal(uint32_t fault, uint32_t fault_ext)
{
#if BENCH_DISABLE_ALL_FAULTS
    (void)fault;
    (void)fault_ext;
    return;
#endif

    if(Prot_IsTestMode() != 0U)
    {
        fault &= CPU1_TEST_ALLOWED_FAULTS;
        fault_ext &= CPU1_FAULT2_STAGE_LOCAL_MASK;
    }

    if((fault == 0UL) && (fault_ext == 0UL))
    {
        return;
    }

    uint16_t newly_latched = (((g_cpu1_fault_flags & fault) == 0UL) &&
                              ((g_cpu1_fault_flags_ext & fault_ext) == 0UL)) ? 1U : 0U;

    if((fault & CPU1_FAULT_RECT_LOCAL_MASK) != 0UL)
    {
        Rectifier_Disable(&g_rect);
    }
    else if(((fault & CPU1_FAULT_INV_LOCAL_MASK) != 0UL) ||
            ((fault_ext & CPU1_FAULT2_WOUND_OT_INV) != 0UL))
    {
        Inverter_Disable(&g_inv);
    }
    else if(((fault & CPU1_FAULT_BB_LOCAL_MASK) != 0UL) ||
            ((fault_ext & CPU1_FAULT2_WOUND_OT_BB) != 0UL))
    {
        BuckBoost_Disable(&g_bb);
    }
    else if((fault & CPU1_FAULT_DCBAL_LOCAL_MASK) != 0UL)
    {
        DcBalancer_Disable(&g_dcbal);
    }
    else if((fault_ext & CPU1_FAULT2_WOUND_OT_DCBAL) != 0UL)
    {
        DcBalancer_Disable(&g_dcbal);
    }

    g_cpu1_fault_flags |= fault;
    g_cpu1_fault_flags_ext |= fault_ext;
    Cpu1ToCpu2Data.fault_flags     = g_cpu1_fault_flags;
    Cpu1ToCpu2Data.fault_flags_ext = g_cpu1_fault_flags_ext;

    if(newly_latched != 0U)
    {
        IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU1_FAULT);
    }
}

/*============================================================================
 * Prot_Reset()
 * Clear latched faults and re-arm protection (called by sequencer after safe
 * conditions verified by CPU2). Does NOT re-enable PWM outputs.
 *===========================================================================*/
void Prot_Reset(void)
{
    if((s_prot_state != PROT_TRIPPED) &&
       (s_prot_state != PROT_LOCKOUT) &&
       ((g_cpu1_fault_flags & CPU1_FAULT_STAGE_LOCAL_MASK) == 0UL) &&
       ((g_cpu1_fault_flags_ext & CPU1_FAULT2_STAGE_LOCAL_MASK) == 0UL))
    {
        return;   /* Nothing globally or locally latched                      */
    }

    /* Clear EPWM one-shot trip flags (does NOT re-enable outputs) */
    PWM_ClearOST();

    /* Clear CMPSS latch flags -- both halves on every bridge-current module
     * (see adc_setup.c CMPSS_Setup(): all 8 now have an active low
     * comparator too, not just CMPSS8). */
    CMPSS_clearFilterLatchHigh(CMPSS2_BASE);
    CMPSS_clearFilterLatchLow(CMPSS2_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS4_BASE);
    CMPSS_clearFilterLatchLow(CMPSS4_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS5_BASE);
    CMPSS_clearFilterLatchLow(CMPSS5_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS7_BASE);
    CMPSS_clearFilterLatchLow(CMPSS7_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS8_BASE);
    CMPSS_clearFilterLatchLow(CMPSS8_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS9_BASE);
    CMPSS_clearFilterLatchLow(CMPSS9_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS10_BASE);
    CMPSS_clearFilterLatchLow(CMPSS10_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS11_BASE);
    CMPSS_clearFilterLatchLow(CMPSS11_BASE);

    g_cpu1_fault_flags     = 0UL;
    g_cpu1_fault_flags_ext = 0UL;
    s_dc_ov_slow_count     = 0U;
    s_rect_dc_ov_slow_count = 0U;
    s_dc_uv_count          = 0U;
    g_cbc_trip_count       = 0U;
    s_inv_oc_soft_count    = 0U;
    s_rect_oc_soft_count   = 0U;
    s_cbc_inv_count        = 0U;
    s_cbc_rect_count       = 0U;
    s_cbc_bb_count         = 0U;
    s_cbc_dcbal_count      = 0U;
    s_byp_uv_count         = 0U;
    s_byp_ov_count         = 0U;
    s_byp_freq_count       = 0U;
    s_byp_fail_count       = 0U;
    s_byp_ok_count         = 0U;
    s_dsat_inv_u_count     = 0U;
    s_dsat_inv_v_count     = 0U;
    s_dsat_inv_w_count     = 0U;
    s_prot_state           = PROT_ARMED;
}

/*============================================================================
 * Prot_CheckDsat()
 * Poll DSAT GPIO inputs in ISR_CPUTIMER0 (1 ms).
 * DSAT signals are active-low (0 = desaturation fault detected).
 * Qualification filter (GPIO_QUAL_3SAMPLE) already applied in gpio_setup.c.
 *===========================================================================*/
void Prot_CheckDsat(void)
{
    uint16_t inv_dsat_delay_ms;

    if(s_prot_state != PROT_ARMED) { return; }

    /* Rectifier DSAT (active low) — skipped if disabled via Modbus */
    if(s_dsat_params_valid && !s_adv.dsat_rect_disable)
    {
        if(!GPIO_readPin(DSAT_RECT_R_PHASE)) { Prot_TripStageLocal(CPU1_FAULT_DSAT_RECT_R, 0UL); }
        if(!GPIO_readPin(DSAT_RECT_Y_PHASE)) { Prot_TripStageLocal(CPU1_FAULT_DSAT_RECT_Y, 0UL); }
        if(!GPIO_readPin(DSAT_RECT_B_PHASE)) { Prot_TripStageLocal(CPU1_FAULT_DSAT_RECT_B, 0UL); }
    }

    /* Inverter DSAT — skipped if disabled via Modbus */
    if(s_dsat_params_valid && !s_adv.dsat_inv_disable)
    {
        inv_dsat_delay_ms = s_adv.dsat_inv_delay_ms;
        if(inv_dsat_delay_ms == 0U) { inv_dsat_delay_ms = 1U; }

        if(!GPIO_readPin(DI_DSAT_INV_U_PHASE))
        {
            if(++s_dsat_inv_u_count >= inv_dsat_delay_ms)
            {
                s_dsat_inv_u_count = 0U;
                Prot_TripStageLocal(CPU1_FAULT_DSAT_INV_U, 0UL);
            }
        }
        else { s_dsat_inv_u_count = 0U; }

        if(!GPIO_readPin(DI_DSAT_INV_V_PHASE))
        {
            if(++s_dsat_inv_v_count >= inv_dsat_delay_ms)
            {
                s_dsat_inv_v_count = 0U;
                Prot_TripStageLocal(CPU1_FAULT_DSAT_INV_V, 0UL);
            }
        }
        else { s_dsat_inv_v_count = 0U; }

        if(!GPIO_readPin(DI_DSAT_INV_W_PHASE))
        {
            if(++s_dsat_inv_w_count >= inv_dsat_delay_ms)
            {
                s_dsat_inv_w_count = 0U;
                Prot_TripStageLocal(CPU1_FAULT_DSAT_INV_W, 0UL);
            }
        }
        else { s_dsat_inv_w_count = 0U; }
    }
    else
    {
        s_dsat_inv_u_count = 0U;
        s_dsat_inv_v_count = 0U;
        s_dsat_inv_w_count = 0U;
    }

    /* Buck/Boost DSAT (no separate disable, always checked) */
    if(!GPIO_readPin(80U))  { Prot_TripStageLocal(CPU1_FAULT_DSAT_BB, 0UL); }

    /* DC Balancer DSAT */
    if(!GPIO_readPin(65U))  { Prot_TripStageLocal(CPU1_FAULT_DSAT_DCBAL, 0UL); }
}

/*============================================================================
 * Prot_CheckDcOvFast()
 * Called in ISR_EPWM1 every call (2×Fsw double-update or 1×Fsw single-
 * update), same rate CLA Task1 previously ran this check at. Moved to
 * plain CPU1 code per explicit instruction (CLA usage to be decided
 * later) -- reuses the already-updated g_adc_shadow.vdc_pos_V/vdc_neg_V
 * instead of reading ADCA10/ADCB10 raw registers directly, since CPU1 has
 * that shadow and CLA did not. Per-cap tripping uses ONE path driven by
 * max(vdc_pos_V, vdc_neg_V), not two independent per-rail paths: EMA-
 * filter (alpha=0.9, fixed) the max of the two rails, then trip on a
 * single filtered sample over OVERVOLT_DC_FAST_V (fixed threshold, fixed
 * delay -- not Modbus-settable, unlike the slow check below). Runs
 * unconditionally, not gated on s_prot_state (matching the original's
 * always-on CpuToClaData.enable_dc_ov_check). Trips rectifier, inverter,
 * AND buck-boost together via Prot_TripAll()'s unconditional scope.
 *===========================================================================*/
#if 0 /* Duplicate implementation retained only for source history. */
void Prot_CheckDcOvFast(void)
{
    float dc_max_v = (g_adc_shadow.vdc_pos_V > g_adc_shadow.vdc_neg_V) ?
                      g_adc_shadow.vdc_pos_V : g_adc_shadow.vdc_neg_V;

    s_dc_ov_fast_filt_V = (s_dc_ov_fast_filt_V - dc_max_v) * 0.9f + dc_max_v;

    if(s_dc_ov_fast_filt_V > (float)OVERVOLT_DC_FAST_V)
    {
        Prot_TripAll(CPU1_FAULT_DC_OV_FAST, 0UL);
    }
}
#endif

/*============================================================================
 * Prot_CheckDcOvFast()
 * Called in ISR_EPWM1 every call (2×Fsw double-update or 1×Fsw single-
 * update), same rate CLA Task1 previously ran this check at. Moved to
 * plain CPU1 code per explicit instruction (CLA usage to be decided
 * later) -- reuses the already-updated g_adc_shadow.vdc_pos_V/vdc_neg_V
 * instead of reading ADCA10/ADCB10 raw registers directly, since CPU1 has
 * that shadow and CLA did not. Per-cap tripping uses ONE path driven by
 * max(vdc_pos_V, vdc_neg_V), not two independent per-rail paths: EMA-
 * filter (alpha=0.9, fixed) the max of the two rails, then trip on a
 * single filtered sample over OVERVOLT_DC_FAST_V (fixed threshold, fixed
 * delay -- not Modbus-settable, unlike the slow check below). Runs
 * unconditionally, not gated on s_prot_state (matching the original's
 * always-on CpuToClaData.enable_dc_ov_check). Trips rectifier, inverter,
 * AND buck-boost together via Prot_TripAll()'s unconditional scope.
 *===========================================================================*/
void Prot_CheckDcOvFast(void)
{
    float dc_max_v = (g_adc_shadow.vdc_pos_V > g_adc_shadow.vdc_neg_V) ?
                      g_adc_shadow.vdc_pos_V : g_adc_shadow.vdc_neg_V;

    s_dc_ov_fast_filt_V = (s_dc_ov_fast_filt_V - dc_max_v) * 0.9f + dc_max_v;

    if(s_dc_ov_fast_filt_V > (float)OVERVOLT_DC_FAST_V)
    {
        Prot_TripAll(CPU1_FAULT_DC_OV_FAST, 0UL);
    }
}

/*============================================================================
 * Prot_CheckDcOvSlow()
 * Called in ISR_EPWM1 every call (2×Fsw double-update or 1×Fsw single-
 * update -- see PWM_IsSingleUpdateMode()).
 * Per-capacitor slow DC OV, TWO fully independent sets, both always
 * evaluated (not a mutually-exclusive selection): inverter+buck-boost
 * (shared threshold/delay, s_adv.dc_ov_percap_V / s_dc_ov_slow_limit) and
 * rectifier's own (s_adv.rect_dc_ov_percap_V / s_rect_dc_ov_slow_limit).
 * Both threshold and delay are Modbus-settable per set -- see
 * Prot_UpdateAdvParams(). Each set uses ONE counter driven by
 * max(vdc_pos_V, vdc_neg_V), not two independent per-rail counters --
 * a sustained overvoltage condition must accumulate continuously even if
 * which rail is instantaneously higher alternates (ripple/imbalance);
 * separate per-rail counters could each keep resetting without either
 * reaching the limit despite the bus being continuously over threshold.
 *
 * DC undervoltage moved out to Prot_CheckInverterDcUv() (below) -- unlike
 * OV, UV trips only the inverter and self-recovers, not a Prot_TripAll().
 *===========================================================================*/
void Prot_CheckDcOvSlow(void)
{
    float dc_ov_max_V;

    /* TEST_MODE=1 is the explicit unpowered bench path. Qualify the DC bus
     * so CPU1 status and CPU2 sequencing agree and the inverter can start
     * without a real precharged bus. Normal mode remains measurement-based. */
    g_rect.dc_bus_ok = ((g_inv.test_mode == 1U) ||
                        (g_adc_shadow.vdc_total_V >= s_adv.dc_ok_total_V)) ? 1U : 0U;
    if(s_prot_state != PROT_ARMED) { return; }

    dc_ov_max_V = (g_adc_shadow.vdc_pos_V > g_adc_shadow.vdc_neg_V) ?
                  g_adc_shadow.vdc_pos_V : g_adc_shadow.vdc_neg_V;

    /* --- Inverter + buck-boost (shared) set ------------------------------- */
    if(dc_ov_max_V > s_adv.dc_ov_percap_V)
    {
        s_dc_ov_slow_count++;
        if(s_dc_ov_slow_count >= s_dc_ov_slow_limit)
        {
            s_dc_ov_slow_count = 0U;
            Prot_TripAll(CPU1_FAULT_DC_OV_SLOW, 0UL);
            return;
        }
    }
    else
    {
        s_dc_ov_slow_count = 0U;
    }

    /* --- Rectifier's own set, independent threshold and delay ------------- */
    if(dc_ov_max_V > s_adv.rect_dc_ov_percap_V)
    {
        s_rect_dc_ov_slow_count++;
        if(s_rect_dc_ov_slow_count >= s_rect_dc_ov_slow_limit)
        {
            s_rect_dc_ov_slow_count = 0U;
            Prot_TripAll(CPU1_FAULT_DC_OV_SLOW, 0UL);
            return;
        }
    }
    else
    {
        s_rect_dc_ov_slow_count = 0U;
    }
}

/*============================================================================
 * Prot_CheckInverterDcUv()
 * Called in ISR_EPWM1, right after Prot_CheckDcOvSlow() (same rate).
 *
 * DC bus undervoltage trips only the inverter, and auto-recovers once the
 * bus comes back up -- mirrors UPS_Inv_P65x's check_dc_bus()/
 * check_inv_trip(), where FW1.Inv_DCUV is deliberately excluded from the
 * sticky FW1.Inv_Fault latch. Rectifier/BB/DcBal are untouched throughout,
 * so the rectifier keeps trying to recharge the bus.
 *
 * Deliberately NOT routed through g_cpu1_fault_flags/Prot_TripAll(): this
 * session's sequencing restructure made CPU2's Seq_Step() treat *any*
 * nonzero cpu1 fault_flags as a reason to drive the whole sequencer to
 * SEQ_FAULT (-> cmd_emergency_stop -> Prot_TripAll(0,0) back on CPU1,
 * tripping everything within ~1-2 ms) -- exactly the all-stages trip this
 * function exists to avoid. Status-only via CPU1_STATUS_INV_DC_UV_TRIP,
 * which Seq_Step() never looks at.
 *===========================================================================*/
static uint16_t Cpu2WantsInverterRunning(void)
{
    /* Mirrors the enable-group ApplyCpu2StageState() (main_cpu1.c) already
     * uses for the same decision -- keep the two in sync if either changes. */
    switch((Cpu2SeqState_t)Cpu2ToCpu1Data.seq_state)
    {
        case CPU2_SEQ_INV_STARTING:
        case CPU2_SEQ_NORMAL:
        case CPU2_SEQ_XFER_TO_INV:
        case CPU2_SEQ_XFER_TO_BYP:
        case CPU2_SEQ_BATT_LOW:
        case CPU2_SEQ_BATT_MODE:
            return 1U;
        default:
            return 0U;
    }
}

void Prot_CheckInverterDcUv(void)
{
#if BENCH_DISABLE_ALL_FAULTS
    return;
#endif

    if(g_inv.test_mode == 1U)
    {
        s_dc_uv_count = 0U;
        s_dc_uv_ok_count = 0U;
        s_inv_dcuv_latched = 0U;
        Cpu1ToCpu2Data.status_flags &= ~CPU1_STATUS_INV_DC_UV_TRIP;
        return;
    }

    /* Ignore while the bus hasn't even charged yet (startup) */
    if(g_adc_shadow.vdc_pos_V <= 25.0f && g_adc_shadow.vdc_neg_V <= 25.0f)
    {
        s_dc_uv_count    = 0U;
        s_dc_uv_ok_count = 0U;
        return;
    }

    if(g_adc_shadow.vdc_pos_V < s_adv.dc_uv_percap_V ||
       g_adc_shadow.vdc_neg_V < s_adv.dc_uv_percap_V)
    {
        s_dc_uv_ok_count = 0U;
        if(++s_dc_uv_count >= s_dc_uv_limit)
        {
            s_dc_uv_count = 0U;
            if(!s_inv_dcuv_latched)
            {
                s_inv_dcuv_latched = 1U;
                Cpu1ToCpu2Data.status_flags |= CPU1_STATUS_INV_DC_UV_TRIP;
                if(g_inv.enabled) { Inverter_Disable(&g_inv); }
            }
        }
        return;
    }
    s_dc_uv_count = 0U;

    if(s_inv_dcuv_latched)
    {
        float recover_V = s_adv.dc_uv_percap_V + DC_UV_RECOVERY_MARGIN_V;
        if(g_adc_shadow.vdc_pos_V >= recover_V && g_adc_shadow.vdc_neg_V >= recover_V)
        {
            if(++s_dc_uv_ok_count >= s_dc_uv_limit)
            {
                s_dc_uv_ok_count    = 0U;
                s_inv_dcuv_latched  = 0U;
                Cpu1ToCpu2Data.status_flags &= ~CPU1_STATUS_INV_DC_UV_TRIP;
                if(!g_inv.enabled && (s_prot_state == PROT_ARMED) &&
                   Cpu2WantsInverterRunning())
                {
                    Inverter_Enable(&g_inv);
                }
            }
        }
        else
        {
            s_dc_uv_ok_count = 0U;
        }
    }
}

/*============================================================================
 * Prot_CheckOcSoft()
 * Called in ISR_EPWM1 every call (2×Fsw double-update or 1×Fsw single-
 * update -- see PWM_IsSingleUpdateMode()).
 * After a CMPSS hardware CBC trip, confirm in software before escalating to
 * a hard latched fault (e.g., if CBC trips excessively → escalate to OST).
 *===========================================================================*/
void Prot_CheckOcSoft(void)
{
    /* Check if any CMPSS is currently tripped (DACH latched) */
    uint16_t cmpss_trip = 0U;
    uint16_t inv_cmpss_trip = 0U;
    uint16_t rect_cmpss_trip = 0U;
    uint16_t bb_cmpss_trip = 0U;
    uint16_t dcbal_cmpss_trip = 0U;

#define CMPSS_FILTER_TRIP_MASK (CMPSS_STS_HI_FILTOUT | CMPSS_STS_LO_FILTOUT)
    if(CMPSS_getStatus(CMPSS9_BASE)  & CMPSS_FILTER_TRIP_MASK) { cmpss_trip = 1U; inv_cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS7_BASE)  & CMPSS_FILTER_TRIP_MASK) { cmpss_trip = 1U; inv_cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS11_BASE) & CMPSS_FILTER_TRIP_MASK) { cmpss_trip = 1U; inv_cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS8_BASE)  & CMPSS_FILTER_TRIP_MASK) { cmpss_trip = 1U; rect_cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS2_BASE)  & CMPSS_FILTER_TRIP_MASK) { cmpss_trip = 1U; rect_cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS10_BASE) & CMPSS_FILTER_TRIP_MASK) { cmpss_trip = 1U; rect_cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS5_BASE)  & CMPSS_FILTER_TRIP_MASK) { cmpss_trip = 1U; bb_cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS4_BASE)  & CMPSS_FILTER_TRIP_MASK) { cmpss_trip = 1U; dcbal_cmpss_trip = 1U; }
#undef CMPSS_FILTER_TRIP_MASK

    if(cmpss_trip)
    {
        if(g_cbc_trip_count < 0xFFFFU) { g_cbc_trip_count++; }
        /* CBC trip count checked in ISR_CPUTIMER0 (1 ms)                    */
    }
    if(inv_cmpss_trip && s_cbc_inv_count < 0xFFFFU) { s_cbc_inv_count++; }
    if(rect_cmpss_trip && s_cbc_rect_count < 0xFFFFU) { s_cbc_rect_count++; }
    if(bb_cmpss_trip && s_cbc_bb_count < 0xFFFFU) { s_cbc_bb_count++; }
    if(dcbal_cmpss_trip && s_cbc_dcbal_count < 0xFFFFU) { s_cbc_dcbal_count++; }

    if(inv_cmpss_trip && (s_adv.inv_oc_delay_ms > 0U))
    {
        /* Convert ms to ISR_EPWM1 ticks at the LIVE rate (2×Fsw or 1×Fsw,
         * see PWM_GetIsrRateHz()) -- this function runs every ISR_EPWM1
         * call, so the compiled-in SAMP_FREQ_DEFAULT_HZ is only correct at
         * the default Fsw in double-update mode. */
        uint32_t inv_oc_limit = (uint32_t)s_adv.inv_oc_delay_ms *
                                (PWM_GetIsrRateHz() / 1000U);
        if(inv_oc_limit == 0U) { inv_oc_limit = 1U; }

        s_inv_oc_soft_count++;
        if((uint32_t)s_inv_oc_soft_count >= inv_oc_limit)
        {
            s_inv_oc_soft_count = 0U;
            Prot_TripStageLocal(CPU1_FAULT_INV_OC, 0UL);
            return;
        }
    }
    else
    {
        s_inv_oc_soft_count = 0U;
    }

    if(rect_cmpss_trip && (g_rect.oc_delay_ms > 0U))
    {
        /* See the inv_oc_limit comment above -- same live-rate conversion. */
        uint32_t rect_oc_limit = (uint32_t)g_rect.oc_delay_ms *
                                 (PWM_GetIsrRateHz() / 1000U);
        if(rect_oc_limit == 0U) { rect_oc_limit = 1U; }

        s_rect_oc_soft_count++;
        if((uint32_t)s_rect_oc_soft_count >= rect_oc_limit)
        {
            s_rect_oc_soft_count = 0U;
            Prot_TripStageLocal(CPU1_FAULT_RECT_OC, 0UL);
        }
    }
    else
    {
        s_rect_oc_soft_count = 0U;
    }
}

/* Escalate repeated hardware CBC events only on the converter whose CMPSS
 * source produced them. The generic counter remains available for status. */
void Prot_CheckCbcExcessive(void)
{
    if(s_cbc_inv_count > CBC_TRIP_COUNT_MAX)
    {
        s_cbc_inv_count = 0U;
        Prot_TripStageLocal(CPU1_FAULT_INV_OC, 0UL);
    }
    if(s_cbc_rect_count > CBC_TRIP_COUNT_MAX)
    {
        s_cbc_rect_count = 0U;
        Prot_TripStageLocal(CPU1_FAULT_RECT_OC, 0UL);
    }
    if(s_cbc_bb_count > CBC_TRIP_COUNT_MAX)
    {
        s_cbc_bb_count = 0U;
        Prot_TripStageLocal(CPU1_FAULT_BB_OC, 0UL);
    }
    if(s_cbc_dcbal_count > CBC_TRIP_COUNT_MAX)
    {
        s_cbc_dcbal_count = 0U;
        Prot_TripStageLocal(CPU1_FAULT_DCBAL_OC, 0UL);
    }
}

/*============================================================================
 * Prot_CheckSlowInputs()
 * Called every 1 ms from ISR_CPUTIMER0.
 * Debounces digital protection inputs with active-low or active-high logic.
 * Latches fault via Prot_TripAll() on confirmed assertion.
 *
 * Inputs:
 *   GPIO91 – EPO (Emergency Power Off), active-high, debounce 100 ms
 *   GPIO76 – Rectifier winding OT (NTC comparator), active-low, debounce 500 ms
 *   GPIO40 – Fan 1 fail (active-low), debounce 1000 ms
 *   GPIO224 – Fan 2 (BB fan) fail (active-low), debounce 1000 ms
 *===========================================================================*/

/* Module-static debounce counters (ms ticks) */
static uint32_t s_epo_count       = 0UL;
static uint32_t s_wound_ot_count  = 0UL;
static uint32_t s_inv_wound_ot_count = 0UL;
static uint32_t s_bb_wound_ot_count = 0UL;
static uint32_t s_fan1_count      = 0UL;
static uint32_t s_fan2_count      = 0UL;

void Prot_CheckSlowInputs(void)
{
    if(s_prot_state != PROT_ARMED) { return; }

    /* --- EPO: GPIO91 active-high ----------------------------------------- */
    if(GPIO_readPin(PROT_EPO_GPIO))
    {
        s_epo_count++;
        if(s_epo_count >= RECT_EPO_DEBOUNCE_MS)
        {
            s_epo_count = 0UL;
            Prot_TripAll(CPU1_FAULT_EPO, 0UL);
            return;
        }
    }
    else
    {
        s_epo_count = 0UL;
    }

    /* --- Rectifier winding OT: GPIO76 active-low ------------------------- */
    if(!GPIO_readPin(PROT_WOUND_OT_GPIO))
    {
        s_wound_ot_count++;
        if(s_wound_ot_count >= RECT_WOUND_OT_DEBOUNCE_MS)
        {
            s_wound_ot_count = 0UL;
            Prot_TripStageLocal(CPU1_FAULT_WOUND_OT_RECT, 0UL);
        }
    }
    else
    {
        s_wound_ot_count = 0UL;
    }

    /* --- Inverter winding OT: GPIO77 active-low -------------------------- */
    if(!GPIO_readPin(INV_WOUND_OT_GPIO))
    {
        s_inv_wound_ot_count++;
        if(s_inv_wound_ot_count >= RECT_WOUND_OT_DEBOUNCE_MS)
        {
            s_inv_wound_ot_count = 0UL;
            Prot_TripStageLocal(0UL, CPU1_FAULT2_WOUND_OT_INV);
        }
    }
    else
    {
        s_inv_wound_ot_count = 0UL;
    }

    /* --- Buck-boost winding OT: GPIO99 active-low -------------------------
     * Matches UPS_Rect_P65x's FW1.BB_Wound_Comp_OT check. fault_flags
     * (32 bits) is full, so this uses the extended fault word instead --
     * CPU1_FAULT2_WOUND_OT_BB, visible to the HMI via
     * Cpu1ToCpu2Data.fault_flags_ext / Modbus cpu1_fault_lo2.             */
    if(!GPIO_readPin(BB_WOUND_OT_GPIO))
    {
        s_bb_wound_ot_count++;
        if(s_bb_wound_ot_count >= RECT_WOUND_OT_DEBOUNCE_MS)
        {
            s_bb_wound_ot_count = 0UL;
            Prot_TripStageLocal(0UL, CPU1_FAULT2_WOUND_OT_BB);
        }
    }
    else
    {
        s_bb_wound_ot_count = 0UL;
    }

    /* --- Fan 1 fail: GPIO40 active-low, 1000 ms debounce ----------------- */
    if(!GPIO_readPin(FAN1_FAIL_GPIO))
    {
        s_fan1_count++;
        if(s_fan1_count >= 1000UL)
        {
            s_fan1_count = 0UL;
            Prot_TripStageLocal(CPU1_FAULT_FAN_FAIL_1, 0UL);
        }
    }
    else
    {
        s_fan1_count = 0UL;
    }

    /* --- Fan 2 / BB fan fail: GPIO224 active-low, 1000 ms debounce ------- */
    if(!GPIO_readPin(FAN2_FAIL_GPIO))
    {
        s_fan2_count++;
        if(s_fan2_count >= 1000UL)
        {
            s_fan2_count = 0UL;
            Prot_TripStageLocal(CPU1_FAULT_FAN_FAIL_BB, 0UL);
        }
    }
    else
    {
        s_fan2_count = 0UL;
    }
}

/*============================================================================
 * Prot_UpdateAdvParams()
 * Called from ISR_CPUTIMER0 on IPC_FLAG_CPU2_PARAM_UPDATE.
 * Copies Modbus-settable thresholds from the IPC payload into s_adv.
 * Only non-zero values are applied; a zero means "use default" (prevents
 * an uninitialised payload from zeroing active trip thresholds).
 *===========================================================================*/
void Prot_UpdateAdvParams(const volatile Cpu2ToCpu1_t *par)
{
    if(par->inv_dc_ok_level_V > 0.0f)
        s_adv.dc_ok_total_V    = par->inv_dc_ok_level_V;
    if(par->inv_dc_ov_level_V > 0.0f)
        s_adv.dc_ov_percap_V   = par->inv_dc_ov_level_V;
    if(par->inv_dc_uv_level_V > 0.0f)
        s_adv.dc_uv_percap_V   = par->inv_dc_uv_level_V;

    if(par->inv_out_uv_V > 0.0f)        s_adv.out_uv_V        = par->inv_out_uv_V;
    if(par->inv_out_ov_V > 0.0f)        s_adv.out_ov_V        = par->inv_out_ov_V;
    if(par->inv_out_ok_V > 0.0f)        s_adv.out_ok_V        = par->inv_out_ok_V;
    if(par->inv_out_uv_delay_ms)        s_adv.out_uv_delay_ms = par->inv_out_uv_delay_ms;
    if(par->inv_out_ov_delay_ms)        s_adv.out_ov_delay_ms = par->inv_out_ov_delay_ms;
    if(par->inv_out_ok_delay_ms)        s_adv.out_ok_delay_ms = par->inv_out_ok_delay_ms;

    if(par->inv_byp_uv_V > 0.0f)        s_adv.byp_uv_V        = par->inv_byp_uv_V;
    if(par->inv_byp_ov_V > 0.0f)        s_adv.byp_ov_V        = par->inv_byp_ov_V;
    if(par->inv_byp_ok_V > 0.0f)        s_adv.byp_ok_V        = par->inv_byp_ok_V;
    if(par->inv_byp_freq_min_hz > 0.0f) s_adv.byp_freq_min_hz = par->inv_byp_freq_min_hz;
    if(par->inv_byp_freq_max_hz > 0.0f) s_adv.byp_freq_max_hz = par->inv_byp_freq_max_hz;
    if(par->inv_byp_uv_delay_ms)        s_adv.byp_uv_delay_ms = par->inv_byp_uv_delay_ms;
    if(par->inv_byp_ov_delay_ms)        s_adv.byp_ov_delay_ms = par->inv_byp_ov_delay_ms;
    if(par->inv_byp_freq_delay_ms)      s_adv.byp_freq_delay_ms = par->inv_byp_freq_delay_ms;
    if(par->inv_byp_fail_delay_ms)      s_adv.byp_fail_delay_ms = par->inv_byp_fail_delay_ms;
    if(par->inv_byp_ok_delay_ms)        s_adv.byp_ok_delay_ms = par->inv_byp_ok_delay_ms;

    if(par->inv_ot_trip_level_C > 0.0f)     s_adv.ot_trip_C  = par->inv_ot_trip_level_C;
    if(par->inv_ot_alarm_level_C > 0.0f)    s_adv.ot_alarm_C = par->inv_ot_alarm_level_C;
    if(par->inv_ot_trip_delay_ms > 0U)      s_adv.ot_trip_delay_ms = par->inv_ot_trip_delay_ms;

    if(par->inv_overload_110_time_s > 0.0f) s_adv.ol_110_time_s = par->inv_overload_110_time_s;
    if(par->inv_overload_125_time_s > 0.0f) s_adv.ol_125_time_s = par->inv_overload_125_time_s;
    if(par->inv_overload_150_time_s > 0.0f) s_adv.ol_150_time_s = par->inv_overload_150_time_s;

    if(par->inv_rated_current_A > 0.0f)     s_adv.rated_current_A = par->inv_rated_current_A;
    if(par->rect_dc_ov_level_V > 0.0f)      s_adv.rect_dc_ov_percap_V  = par->rect_dc_ov_level_V;
    if(par->rect_ot_trip_level_C > 0.0f)    s_adv.rect_ot_trip_C       = par->rect_ot_trip_level_C;
    if(par->rect_ot_alarm_level_C > 0.0f)   s_adv.rect_ot_alarm_C      = par->rect_ot_alarm_level_C;
    if(par->rect_overload_125_time_s > 0.0f) s_adv.rect_ol_125_time_s  = par->rect_overload_125_time_s;
    if(par->rect_overload_150_time_s > 0.0f) s_adv.rect_ol_150_time_s  = par->rect_overload_150_time_s;
    if(par->rect_overload_102_time_s > 0.0f) s_adv.rect_ol_102_time_s  = par->rect_overload_102_time_s;
    if(par->rect_rated_current_A > 0.0f)    s_adv.rect_rated_current_A = par->rect_rated_current_A;
    if(par->rect_rev_pwr_thresh_kW > 0.0f)  s_adv.rect_rev_pwr_thresh_kW = par->rect_rev_pwr_thresh_kW;
    if(par->rect_rev_pwr_trip_ms > 0U)      s_adv.rect_rev_pwr_trip_ms = par->rect_rev_pwr_trip_ms;

    /* CMPSS hardware OC trip DAC thresholds -- matches ref's HAL_setupCMPSS(
     * base, trip_limit, max_sense): the same user-settable peak-current-limit
     * value already used as the software current-loop clamp (Rectifier_
     * ApplyParams()/BuckBoost_ApplyParams()) also reprograms the hardware
     * comparator trip point here, live, same as every other field above. */
    if(par->rect_peak_curr_limit_A > 0.0f)
    {
        CMPSS_SetOcThreshold(CMPSS2_BASE,  par->rect_peak_curr_limit_A, RECT_BRIDGE_CURR_FULLSCALE_A);
        CMPSS_SetOcThreshold(CMPSS8_BASE,  par->rect_peak_curr_limit_A, RECT_BRIDGE_CURR_FULLSCALE_A);
        CMPSS_SetOcThreshold(CMPSS10_BASE, par->rect_peak_curr_limit_A, RECT_BRIDGE_CURR_FULLSCALE_A);
    }
    if(par->inv_peak_curr_limit_A > 0.0f)
    {
        CMPSS_SetOcThreshold(CMPSS7_BASE,  par->inv_peak_curr_limit_A, INV_BRIDGE_CURR_FULLSCALE_A);
        CMPSS_SetOcThreshold(CMPSS9_BASE,  par->inv_peak_curr_limit_A, INV_BRIDGE_CURR_FULLSCALE_A);
        CMPSS_SetOcThreshold(CMPSS11_BASE, par->inv_peak_curr_limit_A, INV_BRIDGE_CURR_FULLSCALE_A);
    }
    if(par->boost_peak_curr_limit_A > 0.0f)
    {
        CMPSS_SetOcThreshold(CMPSS5_BASE,  par->boost_peak_curr_limit_A, BB_BRIDGE_CURR_FULLSCALE_A);
    }

    s_adv.dsat_inv_disable  = (par->inv_dsat_disable != 0U) ? 1U : 0U;
    if(par->inv_dsat_level_V > 0.0f)        s_adv.dsat_inv_level_V = par->inv_dsat_level_V;
    if(par->inv_dsat_delay_ms > 0U)         s_adv.dsat_inv_delay_ms = par->inv_dsat_delay_ms;
    if(par->inv_oc_delay_ms > 0U)           s_adv.inv_oc_delay_ms = par->inv_oc_delay_ms;
    s_adv.dsat_rect_disable = (par->rect_dsat_disable != 0U) ? 1U : 0U;
    s_dsat_params_valid     = 1U;

    /* A disabled input must not leave behind a DSAT fault generated before
     * its saved setting reached CPU1 (the normal boot-time race). Remove
     * only the disabled stage's DSAT bits. If they were the sole trip cause,
     * re-arm protection; PWM and gate enables remain sequencer-controlled. */
    {
        uint32_t disabled_dsat_faults = 0UL;

        if(s_adv.dsat_inv_disable)
        {
            disabled_dsat_faults |= CPU1_FAULT_DSAT_INV_U |
                                    CPU1_FAULT_DSAT_INV_V |
                                    CPU1_FAULT_DSAT_INV_W;
            s_dsat_inv_u_count = 0U;
            s_dsat_inv_v_count = 0U;
            s_dsat_inv_w_count = 0U;
        }
        if(s_adv.dsat_rect_disable)
        {
            disabled_dsat_faults |= CPU1_FAULT_DSAT_RECT_R |
                                    CPU1_FAULT_DSAT_RECT_Y |
                                    CPU1_FAULT_DSAT_RECT_B;
        }

        if((g_cpu1_fault_flags & disabled_dsat_faults) != 0UL)
        {
            g_cpu1_fault_flags &= ~disabled_dsat_faults;

            if((g_cpu1_fault_flags == 0UL) &&
               (g_cpu1_fault_flags_ext == 0UL) &&
               (s_prot_state != PROT_ARMED))
            {
                Prot_Reset();
            }

            Cpu1ToCpu2Data.fault_flags     = g_cpu1_fault_flags;
            Cpu1ToCpu2Data.fault_flags_ext = g_cpu1_fault_flags_ext;
            IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU1_FAULT);
        }
    }

    /* Entering Test Mode removes previously latched, non-whitelisted faults.
     * DSAT remains subject to the disable parameters handled above. */
    if((par->inv_test_mode == 1U) || (par->rect_test_mode == 1U))
    {
        uint32_t old_faults = g_cpu1_fault_flags;
        uint32_t old_faults_ext = g_cpu1_fault_flags_ext;

        g_cpu1_fault_flags &= CPU1_TEST_ALLOWED_FAULTS;
        g_cpu1_fault_flags_ext &= CPU1_FAULT2_STAGE_LOCAL_MASK;
        Cpu1ToCpu2Data.status_flags &=
            ~(CPU1_STATUS_INV_DC_UV_TRIP | CPU1_STATUS_OUT_UV);

        if((old_faults != g_cpu1_fault_flags) ||
           (old_faults_ext != g_cpu1_fault_flags_ext))
        {
            Cpu1ToCpu2Data.fault_flags = g_cpu1_fault_flags;
            Cpu1ToCpu2Data.fault_flags_ext = g_cpu1_fault_flags_ext;
            IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU1_FAULT);
        }
    }

    /* Update slow DC OV cycle limit from ms delay setting.
     * Convert ms delay to ISR_EPWM1 ticks at the LIVE rate (PWM_GetIsrRateHz(),
     * 2×Fsw or 1×Fsw) -- Prot_CheckDcOvSlow() runs every ISR_EPWM1 call, so
     * the compiled-in SAMP_FREQ_DEFAULT_HZ was only correct at the default
     * Fsw in double-update mode. Fsw itself only changes across a control-
     * supply reset, so the rate read here stays valid until the next one. */
    {
        uint32_t isr_rate_hz = PWM_GetIsrRateHz();
        if(par->inv_dc_ov_delay_ms)
        {
            s_dc_ov_slow_limit = (uint16_t)(par->inv_dc_ov_delay_ms *
                                  (isr_rate_hz / 1000U));
            if(s_dc_ov_slow_limit == 0U) { s_dc_ov_slow_limit = 1U; }
        }
        if(par->inv_dc_uv_delay_ms)
        {
            s_dc_uv_limit = (uint16_t)(par->inv_dc_uv_delay_ms *
                             (isr_rate_hz / 1000U));
            if(s_dc_uv_limit == 0U) { s_dc_uv_limit = 1U; }
        }
        if(par->rect_dc_ov_delay_ms)
        {
            s_rect_dc_ov_slow_limit = (uint16_t)(par->rect_dc_ov_delay_ms *
                                       (isr_rate_hz / 1000U));
            if(s_rect_dc_ov_slow_limit == 0U) { s_rect_dc_ov_slow_limit = 1U; }
        }
    }
}

/*============================================================================
 * Prot_CheckOutputVoltage()
 * Called every 1 ms from ISR_CPUTIMER0 while inverter is running.
 *
 * Compares the decaying-peak voltages (updated by Inverter_Step at 2×Fsw)
 * against Modbus-settable UV/OV thresholds with confirmation delays.
 *
 * UV startup inhibit: UV trips are blocked for 10 s after the inverter is
 * enabled (matches UPS_Inv_P65x UV_Delay_UP / UV_Enable_Flag logic) to
 * prevent false trips during soft-start ramp.
 *
 * On confirmed UV or OV: calls Prot_TripAll() and updates Cpu1ToCpu2Data
 * status_flags so that CPU2 sequencer sees the event.
 *===========================================================================*/
void Prot_CheckOutputVoltage(void)
{
    uint32_t stat;
    float pu, pv, pw;

    if(s_prot_state != PROT_ARMED) { return; }
    if(!g_inv.enabled)
    {
        /* Inverter off: reset startup inhibit and detection counters */
        s_uv_startup_ms  = 0UL;
        s_uv_armed       = 0U;
        s_out_uv_count   = 0U;
        s_out_ov_count   = 0U;
        s_out_ok_count   = 0U;
        s_out_uv_latched = 0U;
        s_out_ov_latched = 0U;
        return;
    }
    /* Advance UV startup inhibit counter (10 s before UV is armed) */
    if(!s_uv_armed)
    {
        s_uv_startup_ms++;
        if(s_uv_startup_ms >= 10000UL) { s_uv_armed = 1U; }
    }

    pu = g_inv.vout_peak_u_V;
    pv = g_inv.vout_peak_v_V;
    pw = g_inv.vout_peak_w_V;
    stat = Cpu1ToCpu2Data.status_flags;

    /* --- Overvoltage: ANY phase above OV threshold ----------------------- */
    if(pu > s_adv.out_ov_V || pv > s_adv.out_ov_V || pw > s_adv.out_ov_V)
    {
        s_out_ov_count++;
        s_out_ok_count = 0U;
        if(s_out_ov_count >= s_adv.out_ov_delay_ms)
        {
            s_out_ov_latched = 1U;
            stat |= CPU1_STATUS_OUT_OV;
            Cpu1ToCpu2Data.status_flags = stat;
            Prot_TripStageLocal(CPU1_FAULT_OUT_OV, 0UL);
            return;
        }
    }
    else
    {
        s_out_ov_count = 0U;
    }

    /* --- Undervoltage: ANY phase below UV threshold (armed after 10 s) --- */
    if((g_inv.test_mode != 1U) && s_uv_armed)
    {
        if(pu < s_adv.out_uv_V || pv < s_adv.out_uv_V || pw < s_adv.out_uv_V)
        {
            s_out_uv_count++;
            s_out_ok_count = 0U;
            if(s_out_uv_count >= s_adv.out_uv_delay_ms)
            {
                s_out_uv_latched = 1U;
                stat |= CPU1_STATUS_OUT_UV;
                Cpu1ToCpu2Data.status_flags = stat;
                Prot_TripStageLocal(CPU1_FAULT_OUT_UV, 0UL);
                return;
            }
        }
        else
        {
            s_out_uv_count = 0U;
        }
    }
    else if(g_inv.test_mode == 1U)
    {
        s_out_uv_count = 0U;
        s_out_uv_latched = 0U;
        stat &= ~CPU1_STATUS_OUT_UV;
        Cpu1ToCpu2Data.status_flags = stat;
    }

    /* --- OK (re-arm): ALL phases above OK level, clear status flags ------- */
    if(pu >= s_adv.out_ok_V && pv >= s_adv.out_ok_V && pw >= s_adv.out_ok_V)
    {
        if(s_out_uv_latched || s_out_ov_latched)
        {
            s_out_ok_count++;
            if(s_out_ok_count >= s_adv.out_ok_delay_ms)
            {
                s_out_uv_latched = 0U;
                s_out_ov_latched = 0U;
                s_out_ok_count   = 0U;
                stat &= ~(CPU1_STATUS_OUT_UV | CPU1_STATUS_OUT_OV);
                Cpu1ToCpu2Data.status_flags = stat;
            }
        }
    }
    else
    {
        s_out_ok_count = 0U;
    }
}

/*============================================================================
 * Prot_CheckBypassVoltage()
 * Called every 1 ms from ISR_CPUTIMER0.
 *
 * Sets CPU1_STATUS_BYP_ON / CPU1_STATUS_BYP_UV / CPU1_STATUS_BYP_OV in
 * Cpu1ToCpu2Data.status_flags.  Does NOT call Prot_TripAll() — the CPU2
 * sequencer decides whether to transfer to bypass based on these flags.
 *
 * BYP_ON:  ALL 3 bypass phases within [byp_ok_V, byp_ov_V]
 * BYP_UV:  ANY phase below byp_uv_V
 * BYP_OV:  ANY phase above byp_ov_V
 *===========================================================================*/
void Prot_CheckBypassVoltage(void)
{
    float pr, py, pb, freq;
    uint32_t stat;
    uint16_t byp_uv_delay_ms;
    uint16_t byp_ov_delay_ms;
    uint16_t byp_freq_delay_ms;
    uint16_t byp_fail_delay_ms;
    uint16_t byp_ok_delay_ms;

    pr = g_inv.vbyp_peak_r_V;
    py = g_inv.vbyp_peak_y_V;
    pb = g_inv.vbyp_peak_b_V;
    freq = g_inv.bypass_freq_hz;

    byp_uv_delay_ms = s_adv.byp_uv_delay_ms;
    byp_ov_delay_ms = s_adv.byp_ov_delay_ms;
    byp_freq_delay_ms = s_adv.byp_freq_delay_ms;
    byp_fail_delay_ms = s_adv.byp_fail_delay_ms;
    byp_ok_delay_ms = s_adv.byp_ok_delay_ms;
    if(byp_uv_delay_ms == 0U) { byp_uv_delay_ms = 1U; }
    if(byp_ov_delay_ms == 0U) { byp_ov_delay_ms = 1U; }
    if(byp_freq_delay_ms == 0U) { byp_freq_delay_ms = 1U; }
    if(byp_fail_delay_ms == 0U) { byp_fail_delay_ms = 1U; }
    if(byp_ok_delay_ms == 0U) { byp_ok_delay_ms = 1U; }

    stat = Cpu1ToCpu2Data.status_flags;
    stat &= ~(CPU1_STATUS_BYP_ON | CPU1_STATUS_BYP_UV |
              CPU1_STATUS_BYP_OV | CPU1_STATUS_BYP_FREQ |
              CPU1_STATUS_BYP_FAIL);

    if((pr <= 10.0f) && (py <= 10.0f) && (pb <= 10.0f))
    {
        if(++s_byp_fail_count >= byp_fail_delay_ms)
        {
            stat |= CPU1_STATUS_BYP_FAIL;
        }
    }
    else { s_byp_fail_count = 0U; }

    if(pr > s_adv.byp_ov_V || py > s_adv.byp_ov_V || pb > s_adv.byp_ov_V)
    {
        if(++s_byp_ov_count >= byp_ov_delay_ms)
        {
            stat |= CPU1_STATUS_BYP_OV;
        }
    }
    else { s_byp_ov_count = 0U; }

    if((pr < s_adv.byp_uv_V) || (py < s_adv.byp_uv_V) || (pb < s_adv.byp_uv_V))
    {
        if(++s_byp_uv_count >= byp_uv_delay_ms)
        {
            stat |= CPU1_STATUS_BYP_UV;
        }
    }
    else { s_byp_uv_count = 0U; }

    if((freq < s_adv.byp_freq_min_hz) || (freq > s_adv.byp_freq_max_hz))
    {
        if(++s_byp_freq_count >= byp_freq_delay_ms)
        {
            stat |= CPU1_STATUS_BYP_FREQ;
        }
    }
    else { s_byp_freq_count = 0U; }

    if((pr >= s_adv.byp_ok_V) && (py >= s_adv.byp_ok_V) && (pb >= s_adv.byp_ok_V) &&
       (pr <= s_adv.byp_ov_V) && (py <= s_adv.byp_ov_V) && (pb <= s_adv.byp_ov_V) &&
       (freq >= s_adv.byp_freq_min_hz) && (freq <= s_adv.byp_freq_max_hz))
    {
        if(++s_byp_ok_count >= byp_ok_delay_ms)
        {
            stat |= CPU1_STATUS_BYP_ON;
        }
    }
    else
    {
        s_byp_ok_count = 0U;
    }

    Cpu1ToCpu2Data.status_flags = stat;
}

void Prot_CheckRectifier(void)
{
    uint32_t stat;
    float i_r, i_y, i_b, i_max, i_min, load_pct;
    stat = Cpu1ToCpu2Data.status_flags;
    if(s_prot_state != PROT_ARMED || !g_rect.enabled)
    {
        s_rect_rev_pwr_count = 0U;
        s_rect_imbal_count   = 0U;
        Cpu1ToCpu2Data.status_flags = stat & ~CPU1_STATUS_REV_PWR;
        return;
    }
    if((s_adv.rect_rev_pwr_thresh_kW > 0.0f) &&
       (g_rect.active_power_kW < -s_adv.rect_rev_pwr_thresh_kW))
    {
        stat |= CPU1_STATUS_REV_PWR;
        if(s_rect_rev_pwr_count < 0xFFFFU) { s_rect_rev_pwr_count++; }
        if(s_rect_rev_pwr_count >= s_adv.rect_rev_pwr_trip_ms)
        {
            Cpu1ToCpu2Data.status_flags = stat;
            Prot_TripStageLocal(CPU1_FAULT_RECT_REV_PWR, 0UL);
            return;
        }
    }
    else
    {
        s_rect_rev_pwr_count = 0U;
        if(g_rect.active_power_kW >= 0.0f)
        {
            stat &= ~CPU1_STATUS_REV_PWR;
        }
    }
    i_r = g_adc_shadow.iin_r_A; if(i_r < 0.0f) { i_r = -i_r; }
    i_y = g_adc_shadow.iin_y_A; if(i_y < 0.0f) { i_y = -i_y; }
    i_b = g_adc_shadow.iin_b_A; if(i_b < 0.0f) { i_b = -i_b; }
    i_max = i_r; i_min = i_r;
    if(i_y > i_max) { i_max = i_y; } if(i_y < i_min) { i_min = i_y; }
    if(i_b > i_max) { i_max = i_b; } if(i_b < i_min) { i_min = i_b; }
    load_pct = 0.0f;
    if(s_adv.rect_rated_current_A > 0.0f)
    {
        load_pct = (i_max / s_adv.rect_rated_current_A) * 100.0f;
    }
    if((load_pct > 30.0f) && (i_max > 0.0f) && ((i_max - i_min) > (i_max * 0.5f)))
    {
        if(s_rect_imbal_count < 0xFFFFU) { s_rect_imbal_count++; }
        if(s_rect_imbal_count >= 500U)
        {
            Cpu1ToCpu2Data.status_flags = stat;
            Prot_TripStageLocal(CPU1_FAULT_RECT_CUR_IMBAL, 0UL);
            return;
        }
    }
    else
    {
        s_rect_imbal_count = 0U;
    }
    Cpu1ToCpu2Data.status_flags = stat;
}

/*============================================================================
 * Prot_CheckOvertemp()
 * Called every 100 ms from ISR_CPUTIMER0 (÷100 of 1 ms tick).
 *
 * Finds the maximum IGBT temperature across inverter U/V/W phases and the
 * static switch channels (from g_fan.temp_C[]).
 *
 * Alarm:  max > s_adv.ot_alarm_C → set CPU1_STATUS_INV_OT_ALARM (non-latching)
 * Trip:   max > s_adv.ot_trip_C for 10 consecutive 100 ms ticks (1 s delay)
 *         → call Prot_TripAll(CPU1_FAULT_INV_OT)
 * STSW:   s_adv.ot_trip_C applies equally to STSW channels
 *         → Prot_TripAll(CPU1_FAULT_STSW_OT) on 10-tick confirmation
 *===========================================================================*/
void Prot_CheckOvertemp(void)
{
    float max_igbt, max_stsw;
    uint32_t stat;
    uint16_t ot_trip_limit;

    if(s_prot_state != PROT_ARMED) { return; }

    /* Max inverter IGBT temperature */
    max_igbt = g_fan.temp_C[TMUX_INV_R_TEMP];
    if(g_fan.temp_C[TMUX_INV_Y_TEMP] > max_igbt)
        max_igbt = g_fan.temp_C[TMUX_INV_Y_TEMP];
    if(g_fan.temp_C[TMUX_INV_B_TEMP] > max_igbt)
        max_igbt = g_fan.temp_C[TMUX_INV_B_TEMP];

    /* Max static switch temperature */
    max_stsw = g_fan.temp_C[TMUX_STSW_TEMP1];
    if(g_fan.temp_C[TMUX_STSW_TEMP2] > max_stsw)
        max_stsw = g_fan.temp_C[TMUX_STSW_TEMP2];

    stat = Cpu1ToCpu2Data.status_flags;
    ot_trip_limit = (uint16_t)(s_adv.ot_trip_delay_ms / 100U);
    if(ot_trip_limit == 0U) { ot_trip_limit = 1U; }

    /* --- Inverter IGBT OT alarm / trip ------------------------------------ */
    if(max_igbt >= s_adv.ot_alarm_C)
    {
        stat |= CPU1_STATUS_INV_OT_ALARM;
    }
    else
    {
        stat &= ~CPU1_STATUS_INV_OT_ALARM;
        s_ot_trip_count = 0U;   /* Reset trip counter when below alarm level   */
    }

    if(max_igbt >= s_adv.ot_trip_C)
    {
        s_ot_trip_count++;
        if(s_ot_trip_count >= ot_trip_limit)
        {
            s_ot_trip_count = 0U;
            stat |= CPU1_STATUS_INV_OT_ALARM;
            Cpu1ToCpu2Data.status_flags = stat;
            Prot_TripStageLocal(CPU1_FAULT_INV_OT, 0UL);
            return;
        }
    }
    else
    {
        s_ot_trip_count = 0U;
    }

    /* --- Static switch OT alarm / trip ------------------------------------ */
    if(max_stsw >= s_adv.ot_alarm_C)
    {
        stat |= CPU1_STATUS_STSW_OT_ALARM;
    }
    else
    {
        stat &= ~CPU1_STATUS_STSW_OT_ALARM;
        s_ot_stsw_count = 0U;
    }

    if(max_stsw >= s_adv.ot_trip_C)
    {
        s_ot_stsw_count++;
        if(s_ot_stsw_count >= ot_trip_limit)
        {
            s_ot_stsw_count = 0U;
            stat |= CPU1_STATUS_STSW_OT_ALARM;
            Cpu1ToCpu2Data.status_flags = stat;
            Prot_TripAll(CPU1_FAULT_STSW_OT, 0UL);
            return;
        }
    }
    else
    {
        s_ot_stsw_count = 0U;
    }

    Cpu1ToCpu2Data.status_flags = stat;
}

/*============================================================================
 * Prot_CheckOverload()
 * Called every 100 ms from ISR_CPUTIMER0 (÷100 of 1 ms tick).
 *
 * Calculates % load from peak output phase current vs rated current.
 * Three independent timers implement the stepped IDMT overload characteristic:
 *   D2:  102 % → trip after ol_110_time_s  (default 3600 s = 1 h)
 *        111 % → trip after ol_125_time_s  (default  600 s = 10 min)
 *        126 % → trip after ol_150_time_s  (default   60 s = 1 min)
 * Each level uses its own independent timer; higher tiers are checked first.
 * Setting CPU1_STATUS_INV_OL_ALARM when any timer > 50% of trip time.
 *===========================================================================*/
void Prot_CheckOverload(void)
{
    float load_pct;
    uint16_t ol_110_limit, ol_125_limit, ol_150_limit;
    uint32_t stat;

    if(s_prot_state != PROT_ARMED || !g_inv.enabled)
    {
        s_ol_110_count = 0U;
        s_ol_125_count = 0U;
        s_ol_150_count = 0U;
        return;
    }

    /* Percent load: peak output phase current / rated × 100
     * g_fan.iout_max_A is set by FanCtrl_UpdateDuty (same 100 ms tick) or
     * can be computed here directly from ADC shadow. Use the cached value. */
    load_pct = (g_fan.iout_max_A / s_adv.rated_current_A) * 100.0f;

    /* Convert trip times (s) to 100 ms tick counts */
    ol_110_limit = (uint16_t)(s_adv.ol_110_time_s * 10.0f);
    ol_125_limit = (uint16_t)(s_adv.ol_125_time_s * 10.0f);
    ol_150_limit = (uint16_t)(s_adv.ol_150_time_s * 10.0f);
    if(ol_110_limit == 0U) { ol_110_limit = 1U; }
    if(ol_125_limit == 0U) { ol_125_limit = 1U; }
    if(ol_150_limit == 0U) { ol_150_limit = 1U; }

    stat = Cpu1ToCpu2Data.status_flags;

    /* --- D2: 126 % level (1-minute band) ---------------------------------- */
    if(load_pct >= 126.0f)
    {
        s_ol_150_count++;
        if(s_ol_150_count >= ol_150_limit)
        {
            s_ol_150_count = 0U;
            stat |= CPU1_STATUS_INV_OL_ALARM;
            Cpu1ToCpu2Data.status_flags = stat;
            Prot_TripStageLocal(CPU1_FAULT_INV_OL, 0UL);
            return;
        }
    }
    else
    {
        s_ol_150_count = 0U;
    }

    /* --- D2: 111 % level (10-minute band) --------------------------------- */
    if(load_pct >= 111.0f)
    {
        s_ol_125_count++;
        if(s_ol_125_count >= ol_125_limit)
        {
            s_ol_125_count = 0U;
            stat |= CPU1_STATUS_INV_OL_ALARM;
            Cpu1ToCpu2Data.status_flags = stat;
            Prot_TripStageLocal(CPU1_FAULT_INV_OL, 0UL);
            return;
        }
    }
    else
    {
        s_ol_125_count = 0U;
    }

    /* --- D2: 102 % level (1-hour band) ------------------------------------ */
    if(load_pct >= 102.0f)
    {
        s_ol_110_count++;
        /* Set alarm when half-way to trip time */
        if(s_ol_110_count >= ol_110_limit / 2U)
        {
            stat |= CPU1_STATUS_INV_OL_ALARM;
        }
        if(s_ol_110_count >= ol_110_limit)
        {
            s_ol_110_count = 0U;
            Cpu1ToCpu2Data.status_flags = stat;
            Prot_TripStageLocal(CPU1_FAULT_INV_OL, 0UL);
            return;
        }
    }
    else
    {
        s_ol_110_count = 0U;
        if(load_pct < 100.0f)
        {
            /* Below 100 %: clear alarm flag and all counters */
            stat &= ~CPU1_STATUS_INV_OL_ALARM;
        }
    }

    Cpu1ToCpu2Data.status_flags = stat;
}

void Prot_CheckRectifierSlow(void)
{
    float rect_temp;
    float i_r, i_y, i_b, i_max, load_pct;
    uint16_t rect_ot_limit;
    uint16_t rect_ol_125_limit;
    uint16_t rect_ol_150_limit;

    if(s_prot_state != PROT_ARMED || !g_rect.enabled)
    {
        s_rect_ot_trip_count = 0U;
        s_rect_ol_125_count  = 0U;
        s_rect_ol_150_count  = 0U;
        s_rect_ol_102_count  = 0U;
        return;
    }

    rect_temp = g_fan.temp_C[TMUX_RECT_R_TEMP];
    if(g_fan.temp_C[TMUX_RECT_Y_TEMP] > rect_temp) { rect_temp = g_fan.temp_C[TMUX_RECT_Y_TEMP]; }
    if(g_fan.temp_C[TMUX_RECT_B_TEMP] > rect_temp) { rect_temp = g_fan.temp_C[TMUX_RECT_B_TEMP]; }

    rect_ot_limit = 10U;
    if(Cpu2ToCpu1Data.rect_ot_delay_ms > 0U)
    {
        rect_ot_limit = (uint16_t)(Cpu2ToCpu1Data.rect_ot_delay_ms / 100U);
        if(rect_ot_limit == 0U) { rect_ot_limit = 1U; }
    }

    if(rect_temp >= s_adv.rect_ot_trip_C)
    {
        s_rect_ot_trip_count++;
        if(s_rect_ot_trip_count >= rect_ot_limit)
        {
            s_rect_ot_trip_count = 0U;
            Prot_TripStageLocal(CPU1_FAULT_RECT_OT, 0UL);
            return;
        }
    }
    else
    {
        s_rect_ot_trip_count = 0U;
    }

    i_r = g_adc_shadow.iin_r_A; if(i_r < 0.0f) { i_r = -i_r; }
    i_y = g_adc_shadow.iin_y_A; if(i_y < 0.0f) { i_y = -i_y; }
    i_b = g_adc_shadow.iin_b_A; if(i_b < 0.0f) { i_b = -i_b; }
    i_max = i_r;
    if(i_y > i_max) { i_max = i_y; }
    if(i_b > i_max) { i_max = i_b; }

    load_pct = 0.0f;
    if(s_adv.rect_rated_current_A > 0.0f)
    {
        load_pct = (i_max / s_adv.rect_rated_current_A) * 100.0f;
    }

    rect_ol_125_limit = (uint16_t)(s_adv.rect_ol_125_time_s * 10.0f);
    rect_ol_150_limit = (uint16_t)(s_adv.rect_ol_150_time_s * 10.0f);
    if(rect_ol_125_limit == 0U) { rect_ol_125_limit = 1U; }
    if(rect_ol_150_limit == 0U) { rect_ol_150_limit = 1U; }

    /* --- D2: 126 % level (1-minute band) ---------------------------------- */
    if(load_pct >= 126.0f)
    {
        s_rect_ol_150_count++;
        if(s_rect_ol_150_count >= rect_ol_150_limit)
        {
            s_rect_ol_150_count = 0U;
            Prot_TripStageLocal(CPU1_FAULT_RECT_OL, 0UL);
            return;
        }
    }
    else
    {
        s_rect_ol_150_count = 0U;
    }

    /* --- D2: 111 % level (10-minute band) --------------------------------- */
    if(load_pct >= 111.0f)
    {
        s_rect_ol_125_count++;
        if(s_rect_ol_125_count >= rect_ol_125_limit)
        {
            s_rect_ol_125_count = 0U;
            Prot_TripStageLocal(CPU1_FAULT_RECT_OL, 0UL);
            return;
        }
    }
    else
    {
        s_rect_ol_125_count = 0U;
    }

    /* --- D2: 102 % level (1-hour band) ------------------------------------ */
    {
        uint16_t rect_ol_102_limit = (uint16_t)(s_adv.rect_ol_102_time_s * 10.0f);
        if(rect_ol_102_limit == 0U) { rect_ol_102_limit = 1U; }
        if(load_pct >= 102.0f)
        {
            s_rect_ol_102_count++;
            if(s_rect_ol_102_count >= rect_ol_102_limit)
            {
                s_rect_ol_102_count = 0U;
                Prot_TripStageLocal(CPU1_FAULT_RECT_OL, 0UL);
                return;
            }
        }
        else
        {
            s_rect_ol_102_count = 0U;
        }
    }
}


/*============================================================================
 * Prot_CheckDcEarth() - DC Earth Fault Framework (D6)
 * Called every 100 ms from ISR_CPUTIMER0.
 * Monitoring infrastructure stub. Hardware input not yet assigned.
 * When hardware (ADC channel or GPIO comparator) is available:
 *   - Read leakage voltage / current
 *   - Compare against dc_earth_thresh_V
 *   - Debounce using s_dc_earth_count and set CPU1_STATUS_DC_EARTH_FAULT
 * Currently: clears the status bit unconditionally (no hardware connected).
 *===========================================================================*/
void Prot_CheckDcEarth(void)
{
    uint32_t stat = Cpu1ToCpu2Data.status_flags;
    /* TODO: read earth fault ADC / GPIO when hardware is connected */
    /* For now: ensure flag is cleared */
    s_dc_earth_count = 0UL;
    stat &= ~CPU1_STATUS_DC_EARTH_FAULT;
    Cpu1ToCpu2Data.status_flags = stat;
}
