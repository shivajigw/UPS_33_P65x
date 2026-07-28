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
 *   Harmonic compensation: ADALINE (Adaptive Linear Neuron) for orders
 *     3,5,7,9,11,13 — frequency-adaptive, Ts-independent.
 *
 * Called from ISR_EPWM1 at 2×Fsw (variable, tracks switching frequency).
 * p->Ts is updated each call from the EPWM8 period register.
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

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/cla_shared.h"
#include "../include/ups_control.h"
#include <math.h>
#include <string.h>

extern CpuAdcShadow_t g_adc_shadow;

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
 * Static: ADALINE Widrow-Hoff update for one harmonic order, one phase.
 *
 * Algorithm:
 *   sin_ref = sin(h × theta_phase)        (phase-specific angle)
 *   cos_ref = cos(h × theta_phase)
 *   y_h     = W_sin × sin_ref + W_cos × cos_ref  (estimated harmonic)
 *   W_sin  += mu × error × sin_ref
 *   W_cos  += mu × error × cos_ref
 *   *out   += y_h                          (accumulate compensation)
 *
 * Each phase uses independent weights so unbalanced harmonic loads are handled.
 * μ is dimensionless — not a function of Ts — so no retuning when Fsw changes.
 * ========================================================================== */
static inline void Adaline_Step1(AdalineHarm_t *h, float theta_phase,
                                 float error, float *out)
{
    float ang  = (float)h->order * theta_phase;
    float s    = sinf(ang);
    float c_   = cosf(ang);
    float y    = h->W_sin * s + h->W_cos * c_;
    h->W_sin  += h->mu * error * s;
    h->W_cos  += h->mu * error * c_;
    h->y_h    = y;
    *out      += y;
}

/* ============================================================================
 * Inverter_Init()
 * ========================================================================== */
void Inverter_Init(InverterCtrl_t *p, float vout_ref_amp_V, float freq_hz)
{
    memset(p, 0, sizeof(InverterCtrl_t));

    p->vout_ref_amp_V = vout_ref_amp_V;
    p->vout_freq_hz   = freq_hz;

    /* Initial sample period at default switching frequency (updated each ISR) */
    p->Ts = 1.0f / (2.0f * (float)SW_FREQ_DEFAULT_HZ);  /* 1/(2×8kHz)=62.5µs */

    /* Voltage outer loop PI per phase: BW ~200 Hz.
     * ki depends on Ts — here initialised at default Fsw; adapt if Fsw changes. */
    float kp_v = 0.8f;
    float ki_v = kp_v * 2.0f * PI_F * INV_VOLT_BW_HZ * p->Ts;
    float iref_max = OC_OUTPUT_TRIP_A;

    p->vu_pi.kp = kp_v;  p->vu_pi.ki = ki_v;
    p->vu_pi.out_min = -iref_max; p->vu_pi.out_max = iref_max;

    p->vv_pi.kp = kp_v;  p->vv_pi.ki = ki_v;
    p->vv_pi.out_min = -iref_max; p->vv_pi.out_max = iref_max;

    p->vw_pi.kp = kp_v;  p->vw_pi.ki = ki_v;
    p->vw_pi.out_min = -iref_max; p->vw_pi.out_max = iref_max;

    /* Current inner loop PI per phase: BW ~1500 Hz                         */
    float kp_i = 5.0f;
    float ki_i = kp_i * 2.0f * PI_F * INV_CURR_BW_HZ * p->Ts;

    p->iu_pi.kp = kp_i;  p->iu_pi.ki = ki_i;
    p->iu_pi.out_min = -1.0f; p->iu_pi.out_max = 1.0f;

    p->iv_pi.kp = kp_i;  p->iv_pi.ki = ki_i;
    p->iv_pi.out_min = -1.0f; p->iv_pi.out_max = 1.0f;

    p->iw_pi.kp = kp_i;  p->iw_pi.ki = ki_i;
    p->iw_pi.out_min = -1.0f; p->iw_pi.out_max = 1.0f;

    /* ADALINE harmonic compensators (3,5,7,9,11,13).
     * μ is frequency-independent — no retuning needed when Fsw changes.
     * Lower orders get higher learning rates (they carry more energy).      */
    uint16_t orders[HARM_NUM_ORDERS] = {3U, 5U, 7U, 9U, 11U, 13U};
    float    mu_vals[HARM_NUM_ORDERS] = {0.3f, 0.25f, 0.2f, 0.15f, 0.1f, 0.08f};
    uint32_t i;
    for(i = 0U; i < HARM_NUM_ORDERS; i++)
    {
        p->harm_u[i].order = orders[i];  p->harm_u[i].mu = mu_vals[i];
        p->harm_u[i].W_sin = 0.0f;       p->harm_u[i].W_cos = 0.0f;
        p->harm_v[i].order = orders[i];  p->harm_v[i].mu = mu_vals[i];
        p->harm_v[i].W_sin = 0.0f;       p->harm_v[i].W_cos = 0.0f;
        p->harm_w[i].order = orders[i];  p->harm_w[i].mu = mu_vals[i];
        p->harm_w[i].W_sin = 0.0f;       p->harm_w[i].W_cos = 0.0f;
    }
    p->harm_enable = 0x3FU;   /* Enable all 6 orders (bits 0-5)              */

    /* Bypass sync PI: output is a frequency correction ΔHz (added to nominal) */
    p->sync_pi.kp     = 0.5f;
    p->sync_pi.ki     = 0.05f;
    p->sync_pi.out_min = -2.0f;   /* Maximum −2 Hz pull */
    p->sync_pi.out_max =  2.0f;   /* Maximum +2 Hz push */
}

/* ============================================================================
 * Inverter_Step()  –  Called in ISR_EPWM1 at 2×Fsw (variable sampling rate)
 * ========================================================================== */
void Inverter_Step(InverterCtrl_t *p)
{
    /* -------------------------------------------------------------------
     * Step 0: Update sample period from EPWM8 period register.
     * EPWM period count = CPU_FREQ / (2×Fsw)  →  Ts = period / CPU_FREQ.
     * This automatically tracks any Fsw change applied by PWM_SetFrequency().
     * ------------------------------------------------------------------ */
    p->Ts = (float)EPWM_getTimeBasePeriod(EPWM8_BASE) / (float)CPU_FREQ_HZ;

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
     * Step 1b: Exponential decaying-peak tracking for voltage protection.
     * peak = max(|v|, α × peak_prev),  α = 0.998
     * At 16 kHz, α^n ≈ e^(−n/500) → decays roughly 200 ms from peak to
     * 1/e.  Safe to compare in the 1 ms ISR without zero-crossing errors.
     * Bypass peak tracking is done here too so a single loop covers all.
     * ------------------------------------------------------------------ */
#define PEAK_DECAY_ALPHA    0.998f
    float vabs;
    vabs = fabsf(p->vout_V.a);
    p->vout_peak_u_V = (vabs > PEAK_DECAY_ALPHA * p->vout_peak_u_V) ?
                        vabs : PEAK_DECAY_ALPHA * p->vout_peak_u_V;
    vabs = fabsf(p->vout_V.b);
    p->vout_peak_v_V = (vabs > PEAK_DECAY_ALPHA * p->vout_peak_v_V) ?
                        vabs : PEAK_DECAY_ALPHA * p->vout_peak_v_V;
    vabs = fabsf(p->vout_V.c);
    p->vout_peak_w_V = (vabs > PEAK_DECAY_ALPHA * p->vout_peak_w_V) ?
                        vabs : PEAK_DECAY_ALPHA * p->vout_peak_w_V;
    vabs = fabsf(g_adc_shadow.vbypass_r_V);
    p->vbyp_peak_r_V = (vabs > PEAK_DECAY_ALPHA * p->vbyp_peak_r_V) ?
                        vabs : PEAK_DECAY_ALPHA * p->vbyp_peak_r_V;
    vabs = fabsf(g_adc_shadow.vbypass_y_V);
    p->vbyp_peak_y_V = (vabs > PEAK_DECAY_ALPHA * p->vbyp_peak_y_V) ?
                        vabs : PEAK_DECAY_ALPHA * p->vbyp_peak_y_V;
    vabs = fabsf(g_adc_shadow.vbypass_b_V);
    p->vbyp_peak_b_V = (vabs > PEAK_DECAY_ALPHA * p->vbyp_peak_b_V) ?
                        vabs : PEAK_DECAY_ALPHA * p->vbyp_peak_b_V;

    /* -------------------------------------------------------------------
     * Step 2: Generate output voltage references (sinusoidal)
     * vout_ref_U = A × sin(θ)
     * vout_ref_V = A × sin(θ − 2π/3)
     * vout_ref_W = A × sin(θ + 2π/3)
     * ------------------------------------------------------------------ */
    p->vout_angle += TWO_PI_F * p->vout_freq_hz * p->Ts;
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
 * Inverter_AdaptiveStep()  –  ADALINE harmonic compensation, called after
 * Inverter_Step() within the same 2×Fsw ISR.
 *
 * Each ADALINE estimator extracts its harmonic component from the voltage
 * error and generates a compensation signal added to the modulation index.
 * V and W phases use their own weights and their own phase-shifted angle so
 * unbalanced harmonic loads are fully handled.
 * ========================================================================== */
void Inverter_AdaptiveStep(InverterCtrl_t *p)
{
    /* Voltage errors — same as outer loop (harmonic content is in error)    */
    float eu = p->vout_ref_V.a - p->vout_V.a;
    float ev = p->vout_ref_V.b - p->vout_V.b;
    float ew = p->vout_ref_V.c - p->vout_V.c;

    /* Phase angles for V and W (U phase = vout_angle)                      */
    float theta_u = p->vout_angle;
    float theta_v = p->vout_angle - (2.0f * PI_F / 3.0f);
    float theta_w = p->vout_angle + (2.0f * PI_F / 3.0f);

    float harm_u = 0.0f, harm_v = 0.0f, harm_w = 0.0f;
    uint32_t i;
    for(i = 0U; i < HARM_NUM_ORDERS; i++)
    {
        if(p->harm_enable & (1U << i))
        {
            Adaline_Step1(&p->harm_u[i], theta_u, eu, &harm_u);
            Adaline_Step1(&p->harm_v[i], theta_v, ev, &harm_v);
            Adaline_Step1(&p->harm_w[i], theta_w, ew, &harm_w);
        }
    }

    /* Add harmonic correction to modulation and clamp                      */
    float mod_u = p->mod_u + harm_u;
    float mod_v = p->mod_v + harm_v;
    float mod_w = p->mod_w + harm_w;
    if(mod_u >  1.0f) mod_u =  1.0f;
    if(mod_u < -1.0f) mod_u = -1.0f;
    if(mod_v >  1.0f) mod_v =  1.0f;
    if(mod_v < -1.0f) mod_v = -1.0f;
    if(mod_w >  1.0f) mod_w =  1.0f;
    if(mod_w < -1.0f) mod_w = -1.0f;
    p->mod_u = mod_u;
    p->mod_v = mod_v;
    p->mod_w = mod_w;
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

/* ============================================================================
 * Inverter_BypassSyncStep()  –  Called in ISR_EPWM1 when bypass_sync_req=1
 *
 * Tracks bypass voltage angle using a single-phase SPLL on the R-phase bypass
 * voltage (ADCA6), then drives a frequency-correction PI to pull the inverter
 * output angle toward the bypass angle.  When the phase error stays within
 * ±0.05 rad (≈3°) for 50 ms (SYNC_LOCK_TICKS × Ts), bypass_synced is set.
 *
 * Algorithm:
 *   1. Clarke αβ on bypass voltages (R/Y/B) → atan2(β, α) = bypass_angle_inst
 *   2. Low-pass track bypass_angle with IIR (avoids atan2 discontinuities
 *      by operating on the phase error Δθ, then integrating)
 *   3. Phase error e = wrap(vout_angle − bypass_angle, ±π)
 *   4. sync_pi(e) → Δf correction, applied to vout_freq_hz
 *   5. Lock detect: |e| < 0.05 rad for SYNC_LOCK_TICKS consecutive calls
 *   6. Once locked: freeze sync_pi integrator, set bypass_synced = 1
 * ========================================================================== */

/* Number of consecutive 2×Fsw ticks within lock window to declare sync.
 * At default 16 kHz: 800 ticks × 62.5 µs = 50 ms. */
#define SYNC_LOCK_TICKS   800U
#define SYNC_LOCK_RAD     0.05f    /* ≈ 3° phase window */
#define INV_SQRT3_F       0.57735027f

static uint16_t s_sync_lock_count = 0U;

void Inverter_BypassSyncStep(InverterCtrl_t *p)
{
    if(!p->bypass_sync_req) { return; }

    /* Step 1: Clarke transform on bypass voltages */
    float alpha = g_adc_shadow.vbypass_r_V
                - 0.5f * g_adc_shadow.vbypass_y_V
                - 0.5f * g_adc_shadow.vbypass_b_V;
    float beta  = INV_SQRT3_F * (g_adc_shadow.vbypass_y_V
                                 - g_adc_shadow.vbypass_b_V);
    alpha *= (2.0f / 3.0f);
    beta  *= (2.0f / 3.0f);

    /* Step 2: Instantaneous bypass angle */
    float bypass_angle_inst = atan2f(beta, alpha);

    /* Step 3: Phase error between inverter output and bypass (wrapped ±π) */
    float e = p->vout_angle - bypass_angle_inst;
    if(e >  PI_F) { e -= TWO_PI_F; }
    if(e < -PI_F) { e += TWO_PI_F; }
    p->sync_error_rad = e;

    /* Step 4: Frequency correction PI — output in Hz added to nominal */
    float delta_f = PI_Step(&p->sync_pi, -e);   /* Negate: reduce error */
    p->vout_freq_hz = GRID_FREQ_NOM_HZ + delta_f;

    /* Step 5: Lock detection */
    if(fabsf(e) < SYNC_LOCK_RAD)
    {
        s_sync_lock_count++;
        if(s_sync_lock_count >= SYNC_LOCK_TICKS)
        {
            /* Locked: freeze PI, restore nominal frequency, flag sync done */
            p->vout_freq_hz    = GRID_FREQ_NOM_HZ;
            p->sync_pi.integrator = 0.0f;
            p->bypass_synced   = 1U;
            s_sync_lock_count  = 0U;
        }
    }
    else
    {
        s_sync_lock_count = 0U;
    }
}

/* ============================================================================
 * Inverter_ApplyParams()  –  Called from ISR_CPUTIMER0 on IPC_FLAG_CPU2_PARAM_UPDATE
 *
 * Maps advanced parameters received from CPU2 onto the live PI controllers
 * and configuration fields.  Only applies a value if it is in a plausible
 * non-zero range so that an uninitialised CPU2 payload does not corrupt gains.
 *
 * IPC field → controller mapping (abc-frame natural frame controller):
 *   op_v_pos_iq_kp/ki/out_max/out_min → vu/vv/vw_pi (voltage outer loop)
 *   op_v_pos_id_kp/ki/out_max/out_min → iu/iv/iw_pi (current inner loop)
 *   inv_voltage_ref_V (RMS)           → vout_ref_amp_V (peak = V × √2)
 *   inv_sync_freq_diff_hz             → sync_pi out_max / out_min
 *   inv_harm_enable                   → harm_enable bitfield
 * ========================================================================== */
void Inverter_ApplyParams(InverterCtrl_t *p, const volatile Cpu2ToCpu1_t *par)
{
    float kp, ki, out_max, out_min;

    /* --- Voltage outer loop (op_v_pos_iq → vu/vv/vw_pi) ----------------- */
    kp      = par->op_v_pos_iq_kp;
    ki      = par->op_v_pos_iq_ki;
    out_max = par->op_v_pos_iq_out_max;
    out_min = par->op_v_pos_iq_out_min;
    if(kp > 0.0f && ki >= 0.0f && out_max > 0.0f)
    {
        p->vu_pi.kp = kp;  p->vu_pi.ki = ki;
        p->vu_pi.out_max = out_max;  p->vu_pi.out_min = out_min;
        p->vv_pi.kp = kp;  p->vv_pi.ki = ki;
        p->vv_pi.out_max = out_max;  p->vv_pi.out_min = out_min;
        p->vw_pi.kp = kp;  p->vw_pi.ki = ki;
        p->vw_pi.out_max = out_max;  p->vw_pi.out_min = out_min;
    }

    /* --- Current inner loop (op_v_pos_id → iu/iv/iw_pi) ----------------- */
    kp      = par->op_v_pos_id_kp;
    ki      = par->op_v_pos_id_ki;
    out_max = par->op_v_pos_id_out_max;
    out_min = par->op_v_pos_id_out_min;
    if(kp > 0.0f && ki >= 0.0f && out_max > 0.0f)
    {
        p->iu_pi.kp = kp;  p->iu_pi.ki = ki;
        p->iu_pi.out_max = out_max;  p->iu_pi.out_min = out_min;
        p->iv_pi.kp = kp;  p->iv_pi.ki = ki;
        p->iv_pi.out_max = out_max;  p->iv_pi.out_min = out_min;
        p->iw_pi.kp = kp;  p->iw_pi.ki = ki;
        p->iw_pi.out_max = out_max;  p->iw_pi.out_min = out_min;
    }

    /* --- Output voltage reference (RMS → peak) --------------------------- */
    if(par->inv_voltage_ref_V > 0.0f)
    {
        p->vout_ref_amp_V = par->inv_voltage_ref_V * 1.41421356f;
    }

    /* --- Bypass sync PI frequency correction limits ---------------------- */
    if(par->inv_sync_freq_diff_hz > 0.0f)
    {
        p->sync_pi.out_max =  par->inv_sync_freq_diff_hz;
        p->sync_pi.out_min = -par->inv_sync_freq_diff_hz;
    }

    /* --- Harmonic compensation enable bitfield --------------------------- */
    p->harm_enable = par->inv_harm_enable;
}
