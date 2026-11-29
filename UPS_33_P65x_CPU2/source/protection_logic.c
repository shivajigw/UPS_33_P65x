/*******************************************************************************
 * protection_logic.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * Software protection logic on CPU2 (slow, parameter-based).
 *
 * CPU2 monitors:
 *   - Input over/under voltage (RMS, per phase)
 *   - Output over/under voltage (RMS, per phase)
 *   - Output overload (% of rated kVA)
 *   - Over-temperature (all 16 MUX channels via g_meter.temp_c[])
 *   - Battery low voltage / over-voltage
 *   - CPU1 IPC communications loss (watchdog)
 *
 * On detection, CPU2 sets a fault flag bit and commands sequencer to FAULT
 * state via the cmd structure. CPU1 executes the hardware trip.
 *
 * CPU2 fault flag bits (separate from CPU1 hardware faults):
 *===========================================================================*/

#include "../include/F28P65x_Device.h"
#include "../include/ups_metering.h"
#include "../include/ipc_shared.h"
#include "../include/modbus_regs.h"
#include <string.h>
#include <math.h>

/* CPU2 fault flags (bit definitions) */
#define CPU2_FAULT_INPUT_OV         (1UL << 0)
#define CPU2_FAULT_INPUT_UV         (1UL << 1)
#define CPU2_FAULT_OUTPUT_OV        (1UL << 2)
#define CPU2_FAULT_OUTPUT_UV        (1UL << 3)
#define CPU2_FAULT_OVERLOAD         (1UL << 4)
#define CPU2_FAULT_OVER_TEMP        (1UL << 5)
#define CPU2_FAULT_BATT_OV          (1UL << 6)
#define CPU2_FAULT_BATT_UV          (1UL << 7)
#define CPU2_FAULT_CPU1_COMMS       (1UL << 8)
#define CPU2_FAULT_DC_OV            (1UL << 9)
#define CPU2_FAULT_DC_UV            (1UL << 10)

/* Protection thresholds (RMS values, CPU2 checks slower than CPU1 hardware) */
#define PROT_DC_OV_V                850.0f   /* Total DC bus OV (V)          */
#define PROT_DC_UV_V                550.0f   /* Total DC bus UV (V)          */
#define PROT_INPUT_OV_RMS_V         270.0f   /* Input phase RMS OV (V)       */
#define PROT_INPUT_UV_RMS_V         165.0f   /* Input phase RMS UV (V)       */
#define PROT_OUTPUT_OV_RMS_V        255.0f   /* Output phase RMS OV (V)      */
#define PROT_OUTPUT_UV_RMS_V        185.0f   /* Output phase RMS UV (V)      */
#define PROT_OT_IGBT_C              85.0f    /* IGBT over-temperature (°C)   */
#define PROT_OT_AMBIENT_C           55.0f    /* Ambient OT (°C)              */
#define PROT_BATT_OV_V              560.0f
#define PROT_BATT_UV_V              390.0f

/* Confirmation counters (multiple consecutive 1ms ticks required to trip)   */
#define PROT_OV_CONFIRM_MS          100U     /* 100 ms for voltage OV/UV      */
#define PROT_OL_CONFIRM_MS          60000U   /* 60 s overload before trip     */
#define PROT_OT_CONFIRM_MS          5000U    /* 5 s OT confirmation           */

static uint16_t s_input_ov_count   = 0U;
static uint16_t s_input_uv_count   = 0U;
static uint16_t s_fast_mains_fail_count = 0U;
static uint16_t s_fast_mains_ov_count   = 0U;
static uint16_t s_dc_ov_count      = 0U;
static uint16_t s_dc_uv_count      = 0U;
static uint16_t s_output_ov_count  = 0U;
static uint16_t s_output_uv_count  = 0U;
static uint32_t s_overload_110_count = 0UL;
static uint32_t s_overload_125_count = 0UL;
static uint32_t s_overload_150_count = 0UL;
static uint32_t s_ot_count         = 0UL;
static uint16_t s_batt_ov_count    = 0U;
static uint16_t s_batt_uv_count    = 0U;

/* ============================================================================
 * ProtLogic_Init()
 * ========================================================================== */
void ProtLogic_Init(void)
{
    s_input_ov_count  = 0U;
    s_input_uv_count  = 0U;
    s_fast_mains_fail_count = 0U;
    s_fast_mains_ov_count   = 0U;
    s_dc_ov_count     = 0U;
    s_dc_uv_count     = 0U;
    s_output_ov_count = 0U;
    s_output_uv_count = 0U;
    s_overload_110_count = 0UL;
    s_overload_125_count = 0UL;
    s_overload_150_count = 0UL;
    s_ot_count        = 0UL;
    s_batt_ov_count   = 0U;
    s_batt_uv_count   = 0U;
}

/* ============================================================================
 * ProtLogic_Step()  –  Called from ISR_CPU2_TIMER0 every 1 ms
 * ========================================================================== */
void ProtLogic_Step(const MeteringData_t *m,
                    const Cpu1ToCpu2_t   *cpu1,
                    uint32_t             *fault_flags_out)
{
    uint32_t faults = 0UL;
    float dc_ov_V = (float)g_mb_inv_alarm.dc_ov_level * 0.1f;
    float dc_uv_V = (float)g_mb_inv_alarm.dc_uv_level * 0.1f;
    float input_ov_rms_V = (float)g_mb_rect_user.input_ov * 0.1f;
    float input_uv_rms_V = (float)g_mb_rect_user.input_uv * 0.1f;
    float batt_ov_V = (float)g_mb_rect_user.batt_ov * 0.1f;
    float batt_uv_V = (float)g_mb_rect_user.batt_low_trip_v * 0.1f;
    float ot_trip_C = (float)g_mb_inv_alarm.ot_trip_level * 0.1f;
    float output_ov_rms_V = (float)g_mb_inv_user.out_ov * 0.1f;
    float output_uv_rms_V = (float)g_mb_inv_user.out_uv * 0.1f;
    uint16_t input_ov_delay_ms = g_mb_rect_user.input_ov_delay;
    uint16_t input_uv_delay_ms = g_mb_rect_user.input_uv_delay;
    /* Fast mains-fail/OV thresholds are compared against an instantaneous
     * peak (Clarke-magnitude) quantity below, not an RMS average -- convert
     * the RMS-volts register to peak volts here, once. */
    float fast_mains_fail_peak_V = (float)g_mb_rect_user.fast_mains_fail_level * 0.1f * RMS_TO_PEAK_F32;
    float fast_mains_ov_peak_V = (float)g_mb_rect_user.fast_mains_ov_level * 0.1f * RMS_TO_PEAK_F32;
    uint16_t fast_mains_fail_delay_ms = g_mb_rect_user.fast_mains_fail_delay;
    uint16_t dc_ov_delay_ms = g_mb_inv_alarm.dc_ov_delay;
    uint16_t dc_uv_delay_ms = g_mb_inv_alarm.dc_uv_delay;
    uint32_t overload_110_delay_ms = (uint32_t)g_mb_inv_alarm.overload_110_time * 100UL;
    uint32_t overload_125_delay_ms = (uint32_t)g_mb_inv_alarm.overload_125_time * 100UL;
    uint32_t overload_150_delay_ms = (uint32_t)g_mb_inv_alarm.overload_150_time * 100UL;
    uint32_t ot_trip_delay_ms = (uint32_t)g_mb_inv_alarm.ot_trip_delay;
    uint16_t output_ov_delay_ms = g_mb_inv_user.out_ov_delay;
    uint16_t output_uv_delay_ms = g_mb_inv_user.out_uv_delay;
    uint16_t batt_ov_delay_ms = g_mb_rect_user.batt_high_trip_delay;
    uint16_t batt_uv_delay_ms = g_mb_rect_user.batt_low_level_delay;

    if(dc_ov_V <= 0.0f) { dc_ov_V = PROT_DC_OV_V; }
    if(dc_uv_V <= 0.0f) { dc_uv_V = PROT_DC_UV_V; }
    if(input_ov_rms_V <= 0.0f) { input_ov_rms_V = PROT_INPUT_OV_RMS_V; }
    if(input_uv_rms_V <= 0.0f) { input_uv_rms_V = PROT_INPUT_UV_RMS_V; }
    if(batt_ov_V <= 0.0f) { batt_ov_V = PROT_BATT_OV_V; }
    if(batt_uv_V <= 0.0f) { batt_uv_V = PROT_BATT_UV_V; }
    if(ot_trip_C <= 0.0f) { ot_trip_C = PROT_OT_IGBT_C; }
    if(output_ov_rms_V <= 0.0f) { output_ov_rms_V = PROT_OUTPUT_OV_RMS_V; }
    if(output_uv_rms_V <= 0.0f) { output_uv_rms_V = PROT_OUTPUT_UV_RMS_V; }
    if(dc_ov_delay_ms == 0U) { dc_ov_delay_ms = PROT_OV_CONFIRM_MS; }
    if(dc_uv_delay_ms == 0U) { dc_uv_delay_ms = PROT_OV_CONFIRM_MS; }
    if(input_ov_delay_ms == 0U) { input_ov_delay_ms = PROT_OV_CONFIRM_MS; }
    if(input_uv_delay_ms == 0U) { input_uv_delay_ms = PROT_OV_CONFIRM_MS; }
    if(fast_mains_fail_delay_ms == 0U) { fast_mains_fail_delay_ms = 1U; }
    if(fast_mains_fail_peak_V <= 0.0f) { fast_mains_fail_peak_V = input_uv_rms_V * RMS_TO_PEAK_F32; }
    if(fast_mains_ov_peak_V <= 0.0f) { fast_mains_ov_peak_V = input_ov_rms_V * RMS_TO_PEAK_F32; }
    if(overload_110_delay_ms == 0UL) { overload_110_delay_ms = PROT_OL_CONFIRM_MS; }
    if(overload_125_delay_ms == 0UL) { overload_125_delay_ms = PROT_OL_CONFIRM_MS; }
    if(overload_150_delay_ms == 0UL) { overload_150_delay_ms = PROT_OL_CONFIRM_MS; }
    if(ot_trip_delay_ms == 0UL) { ot_trip_delay_ms = PROT_OT_CONFIRM_MS; }
    if(output_ov_delay_ms == 0U) { output_ov_delay_ms = PROT_OV_CONFIRM_MS; }
    if(output_uv_delay_ms == 0U) { output_uv_delay_ms = PROT_OV_CONFIRM_MS; }
    if(batt_ov_delay_ms == 0U) { batt_ov_delay_ms = PROT_OV_CONFIRM_MS; }
    if(batt_uv_delay_ms == 0U) { batt_uv_delay_ms = PROT_OV_CONFIRM_MS; }

    /* -------------------------------------------------------------------
     * DC bus monitoring
     * ------------------------------------------------------------------ */
    if(m->vdc_total_V > dc_ov_V)
    {
        if(++s_dc_ov_count >= dc_ov_delay_ms)
        {
            faults |= CPU2_FAULT_DC_OV;
            s_dc_ov_count = 0U;
        }
    }
    else { s_dc_ov_count = 0U; }

    if(m->vdc_total_V < dc_uv_V && m->vdc_total_V > 10.0f)
    {
        if(++s_dc_uv_count >= dc_uv_delay_ms)
        {
            faults |= CPU2_FAULT_DC_UV;
            s_dc_uv_count = 0U;
        }
    }
    else { s_dc_uv_count = 0U; }

    /* -------------------------------------------------------------------
     * Fast mains fail/OV -- instantaneous Clarke (alpha-beta) magnitude of
     * cpu1->vin_r_V/vin_y_V/vin_b_V (relayed every CPU1 telemetry tick,
     * genuinely instantaneous -- not m->vin_*_rms_V, which is a full
     * 50Hz-cycle block RMS average, ~20ms old by the time it updates).
     * For a balanced, undistorted 3-phase input this magnitude is
     * constant at every instant, so no filtering is needed -- mirrors
     * UPS_Rect_P65x's check_fast_grid_fail() (instantaneous sample + light
     * IIR + short confirm delay), just without needing the IIR since this
     * quantity doesn't have check_fast_grid_fail()'s rectified-average
     * ripple. Formula copied verbatim from rectifier_ctrl.c's vin_ab_V/
     * input_peak_V (CPU1) so the scale matches that proven implementation.
     *
     * Computed unconditionally (not gated on cpu1->pwm_rect_enabled) so
     * detection is already "hot" the instant the rectifier starts -- no
     * cold-start blind spot. Only the resulting fault report stays gated
     * on pwm_rect_enabled, unchanged from before (don't flag an input
     * fault while the rectifier is deliberately not running). */
    {
        float vin_alpha = (2.0f/3.0f)*(cpu1->vin_r_V - 0.5f*cpu1->vin_y_V - 0.5f*cpu1->vin_b_V);
        float vin_beta  = (2.0f/3.0f)*(cpu1->vin_y_V - cpu1->vin_b_V);
        float vin_peak_V = sqrtf(vin_alpha*vin_alpha + vin_beta*vin_beta);

        if(vin_peak_V < fast_mains_fail_peak_V)
        {
            if(++s_fast_mains_fail_count >= fast_mains_fail_delay_ms)
            {
                if(cpu1->pwm_rect_enabled) { faults |= CPU2_FAULT_INPUT_UV; }
                s_fast_mains_fail_count = 0U;
            }
        }
        else { s_fast_mains_fail_count = 0U; }

        if(vin_peak_V > fast_mains_ov_peak_V)
        {
            if(++s_fast_mains_ov_count >= fast_mains_fail_delay_ms)
            {
                if(cpu1->pwm_rect_enabled) { faults |= CPU2_FAULT_INPUT_OV; }
                s_fast_mains_ov_count = 0U;
            }
        }
        else { s_fast_mains_ov_count = 0U; }
    }

    /* -------------------------------------------------------------------
     * Slow input voltage monitoring (RMS, only checked when rectifier
     * running) -- separate, pre-existing, longer-delay layer; unchanged.
     * ------------------------------------------------------------------ */
    if(cpu1->pwm_rect_enabled)
    {
        /* Over-voltage (any phase) */
        if(m->vin_r_rms_V > input_ov_rms_V ||
           m->vin_y_rms_V > input_ov_rms_V ||
           m->vin_b_rms_V > input_ov_rms_V)
        {
            if(++s_input_ov_count >= input_ov_delay_ms)
            {
                faults |= CPU2_FAULT_INPUT_OV;
                s_input_ov_count = 0U;
            }
        }
        else { s_input_ov_count = 0U; }

        /* Under-voltage (all three phases) */
        if(m->vin_r_rms_V < input_uv_rms_V &&
           m->vin_y_rms_V < input_uv_rms_V &&
           m->vin_b_rms_V < input_uv_rms_V)
        {
            if(++s_input_uv_count >= input_uv_delay_ms)
            {
                faults |= CPU2_FAULT_INPUT_UV;
                s_input_uv_count = 0U;
            }
        }
        else { s_input_uv_count = 0U; }

    }

    /* -------------------------------------------------------------------
     * Output voltage monitoring (check when inverter on output)
     * ------------------------------------------------------------------ */
    if(cpu1->pwm_inv_enabled)
    {
        /* Over-voltage (any phase) */
        if(m->vout_u_rms_V > output_ov_rms_V ||
           m->vout_v_rms_V > output_ov_rms_V ||
           m->vout_w_rms_V > output_ov_rms_V)
        {
            if(++s_output_ov_count >= output_ov_delay_ms)
            {
                faults |= CPU2_FAULT_OUTPUT_OV;
                s_output_ov_count = 0U;
            }
        }
        else { s_output_ov_count = 0U; }

        /* Under-voltage (all phases) */
        if(m->vout_u_rms_V < output_uv_rms_V &&
           m->vout_v_rms_V < output_uv_rms_V &&
           m->vout_w_rms_V < output_uv_rms_V &&
           m->vout_avg_rms_V > 10.0f)   /* Ignore at startup */
        {
            if(++s_output_uv_count >= output_uv_delay_ms)
            {
                faults |= CPU2_FAULT_OUTPUT_UV;
                s_output_uv_count = 0U;
            }
        }
        else { s_output_uv_count = 0U; }
    }

    /* -------------------------------------------------------------------
     * Overload detection
     * ------------------------------------------------------------------ */
    if(m->pout_load_pct >= 150.0f)
    {
        s_overload_150_count++;
        if(s_overload_150_count >= overload_150_delay_ms)
        {
            faults |= CPU2_FAULT_OVERLOAD;
            s_overload_150_count = 0UL;
        }
    }
    else { s_overload_150_count = 0UL; }

    if(m->pout_load_pct >= 125.0f)
    {
        s_overload_125_count++;
        if(s_overload_125_count >= overload_125_delay_ms)
        {
            faults |= CPU2_FAULT_OVERLOAD;
            s_overload_125_count = 0UL;
        }
    }
    else { s_overload_125_count = 0UL; }

    if(m->pout_load_pct >= 110.0f)
    {
        s_overload_110_count++;
        if(s_overload_110_count >= overload_110_delay_ms)
        {
            faults |= CPU2_FAULT_OVERLOAD;
            s_overload_110_count = 0UL;
        }
    }
    else { s_overload_110_count = 0UL; }

    /* -------------------------------------------------------------------
     * Over-temperature (all 16 MUX channels)
     * ------------------------------------------------------------------ */
    {
        float tmax = 0.0f;
        uint16_t ch;
        for(ch = 0U; ch < 16U; ch++)
        {
            if(m->temp_c[ch] > tmax) { tmax = m->temp_c[ch]; }
        }
        if(tmax > ot_trip_C)
        {
            s_ot_count++;
            if(s_ot_count >= ot_trip_delay_ms)
            {
                faults |= CPU2_FAULT_OVER_TEMP;
                s_ot_count = 0UL;
            }
        }
        else { s_ot_count = 0UL; }
    }

    /* -------------------------------------------------------------------
     * Battery over/under voltage -- confirm-delay debounced, same pattern
     * as every other check above (was previously trip-on-a-single-sample,
     * unlike the rest of this function; batt_low_level_delay already had
     * a real FRAM default (5000 ms) but was never actually read anywhere).
     * ------------------------------------------------------------------ */
    if(m->vbatt_V > batt_ov_V)
    {
        if(++s_batt_ov_count >= batt_ov_delay_ms)
        {
            faults |= CPU2_FAULT_BATT_OV;
            s_batt_ov_count = 0U;
        }
    }
    else { s_batt_ov_count = 0U; }

    if(m->vbatt_V < batt_uv_V && m->vbatt_V > 10.0f)
    {
        if(++s_batt_uv_count >= batt_uv_delay_ms)
        {
            faults |= CPU2_FAULT_BATT_UV;
            s_batt_uv_count = 0U;
        }
    }
    else { s_batt_uv_count = 0U; }

    /* -------------------------------------------------------------------
     * CPU1 comms loss (set by main_cpu2.c watchdog)
     * ------------------------------------------------------------------ */
    extern volatile uint16_t g_cpu1_comms_ok;
    if(!g_cpu1_comms_ok) { faults |= CPU2_FAULT_CPU1_COMMS; }

    *fault_flags_out = faults;
}
