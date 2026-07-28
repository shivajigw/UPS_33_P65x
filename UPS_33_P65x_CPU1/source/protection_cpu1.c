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
 *   GPIO45  (pin115): DSAT Rectifier R     – active low (0 = fault)
 *   GPIO133 (pin118): DSAT Rectifier Y
 *   GPIO49  (pin93):  DSAT Rectifier B
 *   GPIO39  (pin86):  DSAT Inverter U
 *   GPIO73  (pin140): DSAT Inverter V
 *   GPIO78  (pin145): DSAT Inverter W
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
extern FanCtrl_t      g_fan;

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

/* DC OV slow: per-capacitor counters (positive rail and negative rail).
 * Trip fires when either counter reaches the limit.                           */
static uint16_t s_dc_ov_slow_pos_count = 0U;   /* Positive rail (vdc_pos_V)  */
static uint16_t s_dc_ov_slow_neg_count = 0U;   /* Negative rail (vdc_neg_V)  */
static uint16_t s_dc_ov_slow_limit     = (uint16_t)OVERVOLT_DC_SLOW_CYCLES;

/*============================================================================
 * ADVANCED PROTECTION PARAMETERS
 * Defaults loaded from system_params.h; overridden by Prot_UpdateAdvParams()
 * when CPU2 sends IPC_FLAG_CPU2_PARAM_UPDATE.
 *===========================================================================*/
typedef struct
{
    /* DC bus thresholds (per capacitor, V) */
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
    /* Temperature thresholds (°C) */
    float    ot_trip_C;
    float    ot_alarm_C;
    /* Overload trip times (s) */
    float    ol_110_time_s;
    float    ol_125_time_s;
    float    ol_150_time_s;
    /* Rated output current per phase (A) for % load calculation */
    float    rated_current_A;
    /* DSAT disable flags */
    uint16_t dsat_inv_disable;
    uint16_t dsat_rect_disable;
    /* Rectifier-side thresholds */
    float    rect_dc_ov_percap_V;
    float    rect_ot_trip_C;
    float    rect_ot_alarm_C;
    float    rect_ol_125_time_s;
    float    rect_ol_150_time_s;
    float    rect_rated_current_A;
    float    rect_rev_pwr_thresh_kW;
    uint16_t rect_rev_pwr_trip_ms;
} ProtAdvParams_t;

static ProtAdvParams_t s_adv;   /* Zero-initialised; defaults set in Prot_Init() */

/* Output UV/OV detection counters and state (counts in ms ticks) */
static uint16_t  s_out_uv_count     = 0U;
static uint16_t  s_out_ov_count     = 0U;
static uint16_t  s_out_ok_count     = 0U;
static uint16_t  s_out_uv_latched   = 0U;   /* 1 = UV trip condition active    */
static uint16_t  s_out_ov_latched   = 0U;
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
static uint16_t  s_rect_rev_pwr_count = 0U;
static uint16_t  s_rect_imbal_count   = 0U;
static uint16_t  s_rect_oc_soft_count = 0U;

/*============================================================================
 * Prot_Init()
 *===========================================================================*/
void Prot_Init(void)
{
    s_prot_state           = PROT_ARMED;
    g_cpu1_fault_flags     = 0UL;
    s_dc_ov_slow_pos_count = 0U;
    s_dc_ov_slow_neg_count = 0U;
    s_dc_ov_slow_limit     = (uint16_t)OVERVOLT_DC_SLOW_CYCLES;

    /* Load compile-time defaults into advanced params.
     * CPU2 will override these via Prot_UpdateAdvParams() after boot. */
    memset(&s_adv, 0, sizeof(s_adv));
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
    s_adv.ot_trip_C         = (float)OT_IGBT_TRIP_C;
    s_adv.ot_alarm_C        = (float)OT_IGBT_WARN_C;
    s_adv.ol_110_time_s     = 60.0f;
    s_adv.ol_125_time_s     = 10.0f;
    s_adv.ol_150_time_s     =  2.0f;
    s_adv.rated_current_A   = (float)UPS_RATED_CURRENT_A;
    s_adv.dsat_inv_disable  = 0U;
    s_adv.dsat_rect_disable = 0U;
    s_adv.rect_dc_ov_percap_V  = (float)OVERVOLT_DC_SLOW_V;
    s_adv.rect_ot_trip_C       = (float)OT_IGBT_TRIP_C;
    s_adv.rect_ot_alarm_C      = (float)OT_IGBT_WARN_C;
    s_adv.rect_ol_125_time_s   = 10.0f;
    s_adv.rect_ol_150_time_s   = 2.0f;
    s_adv.rect_rated_current_A = (float)UPS_RATED_CURRENT_A;
    s_adv.rect_rev_pwr_thresh_kW = 3.3f;
    s_adv.rect_rev_pwr_trip_ms = 500U;

    /* Reset detection counters */
    s_out_uv_count   = 0U;  s_out_ov_count   = 0U;  s_out_ok_count = 0U;
    s_out_uv_latched = 0U;  s_out_ov_latched = 0U;
    s_uv_startup_ms  = 0UL; s_uv_armed       = 0U;
    s_ot_trip_count  = 0U;  s_ot_stsw_count  = 0U;
    s_ol_110_count   = 0U;  s_ol_125_count   = 0U;  s_ol_150_count = 0U;
    s_rect_ot_trip_count = 0U;
    s_rect_ol_125_count  = 0U;
    s_rect_ol_150_count  = 0U;
    s_rect_rev_pwr_count = 0U;
    s_rect_imbal_count   = 0U;
    s_rect_oc_soft_count = 0U;
}

/*============================================================================
 * Prot_TripAll()
 * Immediately force all PWM outputs to safe state and latch fault.
 * Called from any ISR or CLA result check.
 *===========================================================================*/
void Prot_TripAll(uint32_t fault)
{
    /* 1. Force all PWM one-shot trip (atomic, runs from RAMD0 ramfunc)      */
    PWM_ForceOST();

    /* 2. Assert all block signals (gate driver disable) */
    GPIO_writePin(66U, 1U);   /* Rect Block   (pin112) */
    GPIO_writePin(10U, 1U);   /* Inv Block    (pin1)   */
    GPIO_writePin(38U, 1U);   /* BB Block     (pin85)  */
    GPIO_writePin(30U, 1U);   /* DCBal Block  (pin79)  */

    /* 3. Latch fault flags */
    g_cpu1_fault_flags |= fault;

    /* 4. Update IPC telemetry fault flags for CPU2 */
    Cpu1ToCpu2Data.fault_flags = g_cpu1_fault_flags;
    IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU1_FAULT);

    /* 5. Transition to tripped state */
    s_prot_state = PROT_TRIPPED;
}

/*============================================================================
 * Prot_Reset()
 * Clear latched faults and re-arm protection (called by sequencer after safe
 * conditions verified by CPU2). Does NOT re-enable PWM outputs.
 *===========================================================================*/
void Prot_Reset(void)
{
    if(s_prot_state != PROT_TRIPPED && s_prot_state != PROT_LOCKOUT)
    {
        return;   /* Only reset from tripped/lockout state                    */
    }

    /* Clear EPWM one-shot trip flags (does NOT re-enable outputs) */
    PWM_ClearOST();

    /* Clear CMPSS latch flags */
    CMPSS_clearFilterLatchHigh(CMPSS2_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS4_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS5_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS7_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS8_BASE);
    CMPSS_clearFilterLatchLow(CMPSS8_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS9_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS10_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS11_BASE);

    g_cpu1_fault_flags     = 0UL;
    s_dc_ov_slow_pos_count = 0U;
    s_dc_ov_slow_neg_count = 0U;
    g_cbc_trip_count       = 0U;
    s_rect_oc_soft_count   = 0U;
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
    if(s_prot_state != PROT_ARMED) { return; }

    /* Rectifier DSAT (active low) — skipped if disabled via Modbus */
    if(!s_adv.dsat_rect_disable)
    {
        if(!GPIO_readPin(45U))  { Prot_TripAll(CPU1_FAULT_DSAT_RECT_R); return; }
        if(!GPIO_readPin(133U)) { Prot_TripAll(CPU1_FAULT_DSAT_RECT_Y); return; }
        if(!GPIO_readPin(49U))  { Prot_TripAll(CPU1_FAULT_DSAT_RECT_B); return; }
    }

    /* Inverter DSAT — skipped if disabled via Modbus */
    if(!s_adv.dsat_inv_disable)
    {
        if(!GPIO_readPin(39U))  { Prot_TripAll(CPU1_FAULT_DSAT_INV_U); return; }
        if(!GPIO_readPin(73U))  { Prot_TripAll(CPU1_FAULT_DSAT_INV_V); return; }
        if(!GPIO_readPin(78U))  { Prot_TripAll(CPU1_FAULT_DSAT_INV_W); return; }
    }

    /* Buck/Boost DSAT (no separate disable, always checked) */
    if(!GPIO_readPin(80U))  { Prot_TripAll(CPU1_FAULT_DSAT_BB); return; }

    /* DC Balancer DSAT */
    if(!GPIO_readPin(65U))  { Prot_TripAll(CPU1_FAULT_DSAT_DCBAL); return; }
}

/*============================================================================
 * Prot_CheckDcOvSlow()
 * Called in ISR_EPWM1 at 2×Fsw.
 * Per-capacitor slow DC OV (OVERVOLT_DC_SLOW_V = 425 V per cap,
 * OVERVOLT_DC_SLOW_CYCLES ticks at 2×Fsw rate).
 * Checks vdc_pos_V and vdc_neg_V independently with separate counters.
 * Trips on either capacitor alone — detects bulk OV and rail imbalance.
 * Modbus-settable threshold and delay remain available via CPU2 command.
 *===========================================================================*/
void Prot_CheckDcOvSlow(void)
{
    if(s_prot_state != PROT_ARMED) { return; }

    float dc_ov_limit = g_rect.enabled ? s_adv.rect_dc_ov_percap_V : s_adv.dc_ov_percap_V;

    /* --- Positive rail capacitor ----------------------------------------- */
    if(g_adc_shadow.vdc_pos_V > dc_ov_limit)
    {
        s_dc_ov_slow_pos_count++;
        if(s_dc_ov_slow_pos_count >= s_dc_ov_slow_limit)
        {
            s_dc_ov_slow_pos_count = 0U;
            Prot_TripAll(CPU1_FAULT_DC_OV_SLOW);
            return;
        }
    }
    else
    {
        s_dc_ov_slow_pos_count = 0U;
    }

    /* --- Negative rail capacitor (magnitude, read as positive value) ------ */
    if(g_adc_shadow.vdc_neg_V > dc_ov_limit)
    {
        s_dc_ov_slow_neg_count++;
        if(s_dc_ov_slow_neg_count >= s_dc_ov_slow_limit)
        {
            s_dc_ov_slow_neg_count = 0U;
            Prot_TripAll(CPU1_FAULT_DC_OV_SLOW);
            return;
        }
    }
    else
    {
        s_dc_ov_slow_neg_count = 0U;
    }

    /* --- DC undervoltage – per capacitor, OR logic (ignore at startup) ---- */
    if(g_adc_shadow.vdc_pos_V > 25.0f || g_adc_shadow.vdc_neg_V > 25.0f)
    {
        if(g_adc_shadow.vdc_pos_V < s_adv.dc_uv_percap_V ||
           g_adc_shadow.vdc_neg_V < s_adv.dc_uv_percap_V)
        {
            Prot_TripAll(CPU1_FAULT_DC_UV);
        }
    }
}

/*============================================================================
 * Prot_CheckOcSoft()
 * Called in ISR_EPWM1 at 2×Fsw.
 * After a CMPSS hardware CBC trip, confirm in software before escalating to
 * a hard latched fault (e.g., if CBC trips excessively → escalate to OST).
 *===========================================================================*/
void Prot_CheckOcSoft(void)
{
    /* Check if any CMPSS is currently tripped (DACH latched) */
    uint16_t cmpss_trip = 0U;
    uint16_t rect_cmpss_trip = 0U;

    if(CMPSS_getStatus(CMPSS9_BASE)  & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS7_BASE)  & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS11_BASE) & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS8_BASE)  & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; rect_cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS2_BASE)  & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; rect_cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS10_BASE) & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; rect_cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS5_BASE)  & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS4_BASE)  & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; }

    if(cmpss_trip)
    {
        g_cbc_trip_count++;
        /* CBC trip count checked in ISR_CPUTIMER0 (1 ms)                    */
    }

    if(rect_cmpss_trip && (g_rect.oc_delay_ms > 0U))
    {
        uint32_t rect_oc_limit = (uint32_t)g_rect.oc_delay_ms *
                                 ((uint32_t)SAMP_FREQ_DEFAULT_HZ / 1000U);
        if(rect_oc_limit == 0U) { rect_oc_limit = 1U; }

        s_rect_oc_soft_count++;
        if((uint32_t)s_rect_oc_soft_count >= rect_oc_limit)
        {
            s_rect_oc_soft_count = 0U;
            Prot_TripAll(CPU1_FAULT_RECT_OC);
        }
    }
    else
    {
        s_rect_oc_soft_count = 0U;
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
            Prot_TripAll(CPU1_FAULT_EPO);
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
            Prot_TripAll(CPU1_FAULT_WOUND_OT_RECT);
            return;
        }
    }
    else
    {
        s_wound_ot_count = 0UL;
    }

    /* --- Fan 1 fail: GPIO40 active-low, 1000 ms debounce ----------------- */
    if(!GPIO_readPin(FAN1_FAIL_GPIO))
    {
        s_fan1_count++;
        if(s_fan1_count >= 1000UL)
        {
            s_fan1_count = 0UL;
            Prot_TripAll(CPU1_FAULT_FAN_FAIL_1);
            return;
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
            Prot_TripAll(CPU1_FAULT_FAN_FAIL_BB);
            return;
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
    if(par->inv_dc_ov_level_V > 0.0f)
        s_adv.dc_ov_percap_V   = par->inv_dc_ov_level_V;
    if(par->inv_dc_uv_level_V > 0.0f)
        s_adv.dc_uv_percap_V   = par->inv_dc_uv_level_V;

    if(par->inv_out_uv_V > 0.0f)  s_adv.out_uv_V        = par->inv_out_uv_V;
    if(par->inv_out_ov_V > 0.0f)  s_adv.out_ov_V        = par->inv_out_ov_V;
    if(par->inv_out_ok_V > 0.0f)  s_adv.out_ok_V        = par->inv_out_ok_V;
    if(par->inv_out_uv_delay_ms)   s_adv.out_uv_delay_ms = par->inv_out_uv_delay_ms;
    if(par->inv_out_ov_delay_ms)   s_adv.out_ov_delay_ms = par->inv_out_ov_delay_ms;
    if(par->inv_out_ok_delay_ms)   s_adv.out_ok_delay_ms = par->inv_out_ok_delay_ms;

    if(par->inv_byp_uv_V > 0.0f)  s_adv.byp_uv_V        = par->inv_byp_uv_V;
    if(par->inv_byp_ov_V > 0.0f)  s_adv.byp_ov_V        = par->inv_byp_ov_V;
    if(par->inv_byp_ok_V > 0.0f)  s_adv.byp_ok_V        = par->inv_byp_ok_V;

    if(par->inv_ot_trip_level_C > 0.0f)   s_adv.ot_trip_C  = par->inv_ot_trip_level_C;
    if(par->inv_ot_alarm_level_C > 0.0f)  s_adv.ot_alarm_C = par->inv_ot_alarm_level_C;

    if(par->inv_overload_110_time_s > 0.0f) s_adv.ol_110_time_s = par->inv_overload_110_time_s;
    if(par->inv_overload_125_time_s > 0.0f) s_adv.ol_125_time_s = par->inv_overload_125_time_s;
    if(par->inv_overload_150_time_s > 0.0f) s_adv.ol_150_time_s = par->inv_overload_150_time_s;

    if(par->inv_rated_current_A > 0.0f) s_adv.rated_current_A = par->inv_rated_current_A;
    if(par->rect_dc_ov_level_V > 0.0f)      s_adv.rect_dc_ov_percap_V  = par->rect_dc_ov_level_V;
    if(par->rect_ot_trip_level_C > 0.0f)    s_adv.rect_ot_trip_C       = par->rect_ot_trip_level_C;
    if(par->rect_ot_alarm_level_C > 0.0f)   s_adv.rect_ot_alarm_C      = par->rect_ot_alarm_level_C;
    if(par->rect_overload_125_time_s > 0.0f) s_adv.rect_ol_125_time_s  = par->rect_overload_125_time_s;
    if(par->rect_overload_150_time_s > 0.0f) s_adv.rect_ol_150_time_s  = par->rect_overload_150_time_s;
    if(par->rect_rated_current_A > 0.0f)    s_adv.rect_rated_current_A = par->rect_rated_current_A;
    if(par->rect_rev_pwr_thresh_kW > 0.0f)  s_adv.rect_rev_pwr_thresh_kW = par->rect_rev_pwr_thresh_kW;
    if(par->rect_rev_pwr_trip_ms > 0U)      s_adv.rect_rev_pwr_trip_ms = par->rect_rev_pwr_trip_ms;

    s_adv.dsat_inv_disable  = par->inv_dsat_disable;
    s_adv.dsat_rect_disable = par->rect_dsat_disable;

    /* Update slow DC OV cycle limit from ms delay setting */
    if(par->inv_dc_ov_delay_ms)
    {
        /* Convert ms delay to 2×Fsw ticks (approximate at default Fsw) */
        s_dc_ov_slow_limit = (uint16_t)(par->inv_dc_ov_delay_ms *
                              (SAMP_FREQ_DEFAULT_HZ / 1000U));
        if(s_dc_ov_slow_limit == 0U) { s_dc_ov_slow_limit = 1U; }
    }
    if(par->rect_dc_ov_delay_ms)
    {
        s_dc_ov_slow_limit = (uint16_t)(par->rect_dc_ov_delay_ms *
                              (SAMP_FREQ_DEFAULT_HZ / 1000U));
        if(s_dc_ov_slow_limit == 0U) { s_dc_ov_slow_limit = 1U; }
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
            Prot_TripAll(CPU1_FAULT_OUT_OV);
            return;
        }
    }
    else
    {
        s_out_ov_count = 0U;
    }

    /* --- Undervoltage: ANY phase below UV threshold (armed after 10 s) --- */
    if(s_uv_armed)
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
                Prot_TripAll(CPU1_FAULT_OUT_UV);
                return;
            }
        }
        else
        {
            s_out_uv_count = 0U;
        }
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
    float pr, py, pb;
    uint32_t stat;

    pr = g_inv.vbyp_peak_r_V;
    py = g_inv.vbyp_peak_y_V;
    pb = g_inv.vbyp_peak_b_V;

    stat = Cpu1ToCpu2Data.status_flags;
    stat &= ~(CPU1_STATUS_BYP_ON | CPU1_STATUS_BYP_UV | CPU1_STATUS_BYP_OV);

    if(pr > s_adv.byp_ov_V || py > s_adv.byp_ov_V || pb > s_adv.byp_ov_V)
    {
        stat |= CPU1_STATUS_BYP_OV;
    }
    else if(pr < s_adv.byp_uv_V || py < s_adv.byp_uv_V || pb < s_adv.byp_uv_V)
    {
        stat |= CPU1_STATUS_BYP_UV;
    }
    else if(pr >= s_adv.byp_ok_V && py >= s_adv.byp_ok_V && pb >= s_adv.byp_ok_V)
    {
        stat |= CPU1_STATUS_BYP_ON;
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
            Prot_TripAll(CPU1_FAULT_RECT_REV_PWR);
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
            Prot_TripAll(CPU1_FAULT_RECT_CUR_IMBAL);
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
        if(s_ot_trip_count >= 10U)   /* 10 × 100 ms = 1 s confirmation         */
        {
            s_ot_trip_count = 0U;
            stat |= CPU1_STATUS_INV_OT_ALARM;
            Cpu1ToCpu2Data.status_flags = stat;
            Prot_TripAll(CPU1_FAULT_INV_OT);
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
        if(s_ot_stsw_count >= 10U)
        {
            s_ot_stsw_count = 0U;
            stat |= CPU1_STATUS_STSW_OT_ALARM;
            Cpu1ToCpu2Data.status_flags = stat;
            Prot_TripAll(CPU1_FAULT_STSW_OT);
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
 * Three independent timers implement the IDMT overload characteristic:
 *   110 % → trip after ol_110_time_s  (default 60 s)
 *   125 % → trip after ol_125_time_s  (default 10 s)
 *   150 % → trip after ol_150_time_s  (default  2 s)
 * Each higher level also advances its own timer (they are independent).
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

    /* --- 150 % level ------------------------------------------------------ */
    if(load_pct >= 150.0f)
    {
        s_ol_150_count++;
        if(s_ol_150_count >= ol_150_limit)
        {
            s_ol_150_count = 0U;
            stat |= CPU1_STATUS_INV_OL_ALARM;
            Cpu1ToCpu2Data.status_flags = stat;
            Prot_TripAll(CPU1_FAULT_INV_OL);
            return;
        }
    }
    else
    {
        s_ol_150_count = 0U;
    }

    /* --- 125 % level ------------------------------------------------------ */
    if(load_pct >= 125.0f)
    {
        s_ol_125_count++;
        if(s_ol_125_count >= ol_125_limit)
        {
            s_ol_125_count = 0U;
            stat |= CPU1_STATUS_INV_OL_ALARM;
            Cpu1ToCpu2Data.status_flags = stat;
            Prot_TripAll(CPU1_FAULT_INV_OL);
            return;
        }
    }
    else
    {
        s_ol_125_count = 0U;
    }

    /* --- 110 % level ------------------------------------------------------ */
    if(load_pct >= 110.0f)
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
            Prot_TripAll(CPU1_FAULT_INV_OL);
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
            Prot_TripAll(CPU1_FAULT_RECT_OT);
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

    if(load_pct >= 150.0f)
    {
        s_rect_ol_150_count++;
        if(s_rect_ol_150_count >= rect_ol_150_limit)
        {
            s_rect_ol_150_count = 0U;
            Prot_TripAll(CPU1_FAULT_RECT_OL);
            return;
        }
    }
    else
    {
        s_rect_ol_150_count = 0U;
    }

    if(load_pct >= 125.0f)
    {
        s_rect_ol_125_count++;
        if(s_rect_ol_125_count >= rect_ol_125_limit)
        {
            s_rect_ol_125_count = 0U;
            Prot_TripAll(CPU1_FAULT_RECT_OL);
            return;
        }
    }
    else
    {
        s_rect_ol_125_count = 0U;
    }
}
