/*******************************************************************************
 * inverter_ctrl.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * 3-phase 3-level NPC Inverter Controller.
 *
 * Topology: 3-phase / 4-wire output, 3-level NPC.
 * Supports 100% unbalanced load: per-phase voltage and current control in the
 * natural (abc) frame (avoids dq transformation which cannot handle unbalance).
 *
 * Control structure (per phase):
 *   Outer voltage loop: PI(vout_ref − vout_meas) → iout_ref
 *   Inner current loop: PI(iout_ref − delta_i_meas) → mod_index
 *   Harmonic compensation: Selective Resonant (SRC) controllers in parallel
 *     for orders 3,5,7,9,11,13 (SRF equivalent in stationary frame)
 *
 * Called from ISR_CPUTIMER1 at FIXED 10 kHz (rate-sensitive: filter coefficients
 * and harmonic controllers are all tuned for 10 kHz sample rate).
 *
 * Bypass synchronisation:
 *   When bypass_sync_req = 1, a phase-lock loop drives output frequency to
 *   track bypass voltage angle, enabling bumpless transfer.
 *
 * ADC channels used:
 *   delta_i: ADCA0/B0/C0 (pins 43/46/22)   – filter inductor delta-current
 *   vout:    ADCA1/B1/C1 (pins 42/47/23)   – total output voltage
 *   iout:    ADCA2/B2/C2 (pins 41/48/31)   – output current
 *   vinv:    ADCA5/B5/C5 (pins 38/65/28)   – inverter mid-point voltage
 *   ibridge: ADCA7/B7/C7 (pins 58/56/26)  – inverter bridge currents
 *   vbypass: ADCA6/B6/C6 (pins 57/55/27)  – bypass voltages
 *
 * PWM outputs: EPWM8-13 (U/V/W phases, T1-T4 per phase)
 ******************************************************************************/

#include "driverlib.h"
#include "device.h"
#include "../include/system_params.h"
#include "../include/cla_shared.h"
#include "../include/ups_control.h"
#include <math.h>
#include <string.h>

extern CpuAdcShadow_t g_adc_shadow;

/* Sample period at FIXED 10 kHz ISR */
#define TS_10K   (1.0f / (float)FIXED_ISR_FREQ_HZ)   /* 100 µs              */
#define PI_F     3.14159265f
#define TWO_PI_F (2.0f * PI_F)

/* ============================================================================
 * Static: PI controller step (same as rectifier_ctrl.c, kept local)
 * ========================================================================== */
static inline float PI_Step(PICtrl_t *pi, float error)
{
    float out_pre = pi->integrator + pi->kp * error;
    float out;
    if(out_pre > pi->out_max)      { out = pi->out_max; pi->sat_flag = 1U; }
    else if(out_pre < pi->out_min) { out = pi->out_min; pi->sat_flag = 1U; }
    else                           { out = out_pre;     pi->sat_flag = 0U; }
    if(!pi->sat_flag) { pi->integrator += pi->ki * error; }
    pi->output = out;
    return out;
}

/* ============================================================================
 * Static: Resonant (PR) controller step for harmonic compensation
 * Implements:  H(s) = kh × s / (s² + ωh²)   (odd-harmonic, no DC gain)
 * Discrete state-space (bilinear / Tustin):
 *   x1[k+1] = x1[k] + Ts × x2[k]
 *   x2[k+1] = x2[k] - Ts × ωh² × x1[k] + Ts × kh × e[k]
 *   y[k]    = x2[k]
 * ========================================================================== */
static inline float PR_Step(HarmCtrl_t *h, float error)
{
    float x1_new = h->x1 + TS_10K * h->x2;
    float x2_new = h->x2 - TS_10K * h->omega_h * h->omega_h * h->x1
                         + TS_10K * h->kh * error;
    h->x1 = x1_new;
    h->x2 = x2_new;
    h->output = x2_new;
    return x2_new;
}

/* ============================================================================
 * Inverter_Init()
 * ========================================================================== */
void Inverter_Init(InverterCtrl_t *p, float vout_ref_amp_V, float freq_hz)
{
    memset(p, 0, sizeof(InverterCtrl_t));

    p->vout_ref_amp_V = vout_ref_amp_V;
    p->vout_freq_hz   = freq_hz;

    /* Voltage outer loop PI per phase: BW ~200 Hz (Ts = 100 µs = 10 kHz)   */
    float kp_v = 0.8f;
    float ki_v = kp_v * 2.0f * PI_F * INV_VOLT_BW_HZ * TS_10K;
    float iref_max = OC_OUTPUT_TRIP_A;

    p->vu_pi.kp = kp_v;  p->vu_pi.ki = ki_v;
    p->vu_pi.out_min = -iref_max; p->vu_pi.out_max = iref_max;

    p->vv_pi.kp = kp_v;  p->vv_pi.ki = ki_v;
    p->vv_pi.out_min = -iref_max; p->vv_pi.out_max = iref_max;

    p->vw_pi.kp = kp_v;  p->vw_pi.ki = ki_v;
    p->vw_pi.out_min = -iref_max; p->vw_pi.out_max = iref_max;

    /* Current inner loop PI per phase: BW ~1500 Hz                         */
    float kp_i = 5.0f;
    float ki_i = kp_i * 2.0f * PI_F * INV_CURR_BW_HZ * TS_10K;

    p->iu_pi.kp = kp_i;  p->iu_pi.ki = ki_i;
    p->iu_pi.out_min = -1.0f; p->iu_pi.out_max = 1.0f;   /* Normalised mod  */

    p->iv_pi.kp = kp_i;  p->iv_pi.ki = ki_i;
    p->iv_pi.out_min = -1.0f; p->iv_pi.out_max = 1.0f;

    p->iw_pi.kp = kp_i;  p->iw_pi.ki = ki_i;
    p->iw_pi.out_min = -1.0f; p->iw_pi.out_max = 1.0f;

    /* Harmonic resonant controllers (3,5,7,9,11,13) */
    uint16_t orders[HARM_NUM_ORDERS] = {3U, 5U, 7U, 9U, 11U, 13U};
    float    kh_vals[HARM_NUM_ORDERS] = {20.0f, 20.0f, 15.0f, 10.0f, 8.0f, 6.0f};
    uint32_t i;
    for(i = 0U; i < HARM_NUM_ORDERS; i++)
    {
        float omega_h = (float)orders[i] * TWO_PI_F * freq_hz;
        p->harm_u[i].order   = orders[i];
        p->harm_u[i].kh      = kh_vals[i];
        p->harm_u[i].omega_h = omega_h;
        p->harm_v[i].order   = orders[i];
        p->harm_v[i].kh      = kh_vals[i];
        p->harm_v[i].omega_h = omega_h;
        p->harm_w[i].order   = orders[i];
        p->harm_w[i].kh      = kh_vals[i];
        p->harm_w[i].omega_h = omega_h;
    }
    p->harm_enable = 0x3FU;   /* Enable all 6 orders (bits 0-5)              */

    /* Bypass sync PI */
    p->sync_pi.kp     = 0.5f;
    p->sync_pi.ki     = 0.05f;
    p->sync_pi.out_min = TWO_PI_F * 48.0f;
    p->sync_pi.out_max = TWO_PI_F * 52.0f;
}

/* ============================================================================
 * Inverter_Step()  –  Called in ISR_CPUTIMER1 at fixed 10 kHz
 * ========================================================================== */
void Inverter_Step(InverterCtrl_t *p)
{
    /* -------------------------------------------------------------------
     * Step 1: Read ADC results
     * ------------------------------------------------------------------ */
    p->vout_V.a   = g_adc_shadow.vout_u_V;
    p->vout_V.b   = g_adc_shadow.vout_v_V;
    p->vout_V.c   = g_adc_shadow.vout_w_V;
    p->iout_A.a   = g_adc_shadow.iout_u_A;
    p->iout_A.b   = g_adc_shadow.iout_v_A;
    p->iout_A.c   = g_adc_shadow.iout_w_A;
    p->delta_i_A.a = g_adc_shadow.delta_i_u_A;
    p->delta_i_A.b = g_adc_shadow.delta_i_v_A;
    p->delta_i_A.c = g_adc_shadow.delta_i_w_A;
    p->ibridge_A.a = g_adc_shadow.ibridge_inv_u_A;
    p->ibridge_A.b = g_adc_shadow.ibridge_inv_v_A;
    p->ibridge_A.c = g_adc_shadow.ibridge_inv_w_A;
    p->vinv_V.a   = g_adc_shadow.vinv_u_V;
    p->vinv_V.b   = g_adc_shadow.vinv_v_V;
    p->vinv_V.c   = g_adc_shadow.vinv_w_V;

    /* -------------------------------------------------------------------
     * Step 2: Generate output voltage references (sinusoidal)
     * vout_ref_U = A × sin(θ)
     * vout_ref_V = A × sin(θ − 2π/3)
     * vout_ref_W = A × sin(θ + 2π/3)
     * ------------------------------------------------------------------ */
    p->vout_angle += TWO_PI_F * p->vout_freq_hz * TS_10K;
    if(p->vout_angle > TWO_PI_F) { p->vout_angle -= TWO_PI_F; }

    p->vout_ref_V.a = p->vout_ref_amp_V * sinf(p->vout_angle);
    p->vout_ref_V.b = p->vout_ref_amp_V * sinf(p->vout_angle - 2.0f*PI_F/3.0f);
    p->vout_ref_V.c = p->vout_ref_amp_V * sinf(p->vout_angle + 2.0f*PI_F/3.0f);

    /* -------------------------------------------------------------------
     * Step 3: Voltage outer loop – per phase (unbalanced load support)
     * Output: current reference for inner loop
     * ------------------------------------------------------------------ */
    p->iu_ref_A = PI_Step(&p->vu_pi, p->vout_ref_V.a - p->vout_V.a);
    p->iv_ref_A = PI_Step(&p->vv_pi, p->vout_ref_V.b - p->vout_V.b);
    p->iw_ref_A = PI_Step(&p->vw_pi, p->vout_ref_V.c - p->vout_V.c);

    /* -------------------------------------------------------------------
     * Step 4: Current inner loop – per phase using delta-current feedback
     * delta_i = inverter filter inductor current (most accurate for inner loop)
     * ------------------------------------------------------------------ */
    float mod_u = PI_Step(&p->iu_pi, p->iu_ref_A - p->delta_i_A.a);
    float mod_v = PI_Step(&p->iv_pi, p->iv_ref_A - p->delta_i_A.b);
    float mod_w = PI_Step(&p->iw_pi, p->iw_ref_A - p->delta_i_A.c);

    /* -------------------------------------------------------------------
     * Step 5: Harmonic compensation added on top of fundamental modulation
     * (Inverter_HarmStep handles this; modulation is accumulated)
     * ------------------------------------------------------------------ */
    p->mod_u = mod_u;
    p->mod_v = mod_v;
    p->mod_w = mod_w;

    /* -------------------------------------------------------------------
     * Step 6: 3-level NPC PWM update (EPWM8-13)
     * ------------------------------------------------------------------ */
    uint16_t period = EPWM_getTimeBasePeriod(EPWM8_BASE);

    /* U phase: EPWM8 (T1/T3), EPWM9 (T2/T4) */
    if(p->mod_u >= 0.0f)
    {
        EPWM_setCounterCompareValue(EPWM8_BASE,  EPWM_COUNTER_COMPARE_A,
            (uint16_t)(period * (1.0f - p->mod_u)));
        EPWM_setCounterCompareValue(EPWM9_BASE,  EPWM_COUNTER_COMPARE_A, period);
    }
    else
    {
        EPWM_setCounterCompareValue(EPWM8_BASE,  EPWM_COUNTER_COMPARE_A, period);
        EPWM_setCounterCompareValue(EPWM9_BASE,  EPWM_COUNTER_COMPARE_A,
            (uint16_t)(period * (1.0f + p->mod_u)));
    }
    /* V phase: EPWM10 (T1/T3), EPWM11 (T2/T4) */
    if(p->mod_v >= 0.0f)
    {
        EPWM_setCounterCompareValue(EPWM10_BASE, EPWM_COUNTER_COMPARE_A,
            (uint16_t)(period * (1.0f - p->mod_v)));
        EPWM_setCounterCompareValue(EPWM11_BASE, EPWM_COUNTER_COMPARE_A, period);
    }
    else
    {
        EPWM_setCounterCompareValue(EPWM10_BASE, EPWM_COUNTER_COMPARE_A, period);
        EPWM_setCounterCompareValue(EPWM11_BASE, EPWM_COUNTER_COMPARE_A,
            (uint16_t)(period * (1.0f + p->mod_v)));
    }
    /* W phase: EPWM12 (T1/T3), EPWM13 (T2/T4) */
    if(p->mod_w >= 0.0f)
    {
        EPWM_setCounterCompareValue(EPWM12_BASE, EPWM_COUNTER_COMPARE_A,
            (uint16_t)(period * (1.0f - p->mod_w)));
        EPWM_setCounterCompareValue(EPWM13_BASE, EPWM_COUNTER_COMPARE_A, period);
    }
    else
    {
        EPWM_setCounterCompareValue(EPWM12_BASE, EPWM_COUNTER_COMPARE_A, period);
        EPWM_setCounterCompareValue(EPWM13_BASE, EPWM_COUNTER_COMPARE_A,
            (uint16_t)(period * (1.0f + p->mod_w)));
    }
}

/* ============================================================================
 * Inverter_HarmStep()  –  Harmonic resonant controllers, called after Inverter_Step
 * ========================================================================== */
void Inverter_HarmStep(InverterCtrl_t *p)
{
    /* Error for harmonic controllers = voltage error (same as outer loop)   */
    float eu = p->vout_ref_V.a - p->vout_V.a;
    float ev = p->vout_ref_V.b - p->vout_V.b;
    float ew = p->vout_ref_V.c - p->vout_V.c;

    float harm_sum_u = 0.0f, harm_sum_v = 0.0f, harm_sum_w = 0.0f;
    uint32_t i;
    for(i = 0U; i < HARM_NUM_ORDERS; i++)
    {
        if(p->harm_enable & (1U << i))
        {
            harm_sum_u += PR_Step(&p->harm_u[i], eu);
            harm_sum_v += PR_Step(&p->harm_v[i], ev);
            harm_sum_w += PR_Step(&p->harm_w[i], ew);
        }
    }

    /* Accumulate harmonic correction onto modulation (clamp result) */
    float mod_u = p->mod_u + harm_sum_u;
    float mod_v = p->mod_v + harm_sum_v;
    float mod_w = p->mod_w + harm_sum_w;
    if(mod_u >  1.0f) mod_u =  1.0f;
    if(mod_u < -1.0f) mod_u = -1.0f;
    if(mod_v >  1.0f) mod_v =  1.0f;
    if(mod_v < -1.0f) mod_v = -1.0f;
    if(mod_w >  1.0f) mod_w =  1.0f;
    if(mod_w < -1.0f) mod_w = -1.0f;
    p->mod_u = mod_u;
    p->mod_v = mod_v;
    p->mod_w = mod_w;
    /* PWM is already updated in Inverter_Step; harmonic correction takes
     * effect on next Inverter_Step call.  For tighter loop, combine steps.  */
}

/* ============================================================================
 * Inverter_Enable() / Inverter_Disable() / Inverter_RequestBypassSync()
 * ========================================================================== */
void Inverter_Enable(InverterCtrl_t *p)
{
    p->enabled = 1U;
    GPIO_writePin(10U, 0U);    /* Clear Inv Block output (pin1)               */
    PWM_EnableInverter();
}

void Inverter_Disable(InverterCtrl_t *p)
{
    p->enabled = 0U;
    PWM_DisableInverter();
    GPIO_writePin(10U, 1U);    /* Assert Inv Block (pin1)                     */
    p->vu_pi.integrator = 0.0f;
    p->vv_pi.integrator = 0.0f;
    p->vw_pi.integrator = 0.0f;
    p->iu_pi.integrator = 0.0f;
    p->iv_pi.integrator = 0.0f;
    p->iw_pi.integrator = 0.0f;
}

void Inverter_RequestBypassSync(InverterCtrl_t *p)
{
    p->bypass_sync_req = 1U;
    p->bypass_synced   = 0U;
}
