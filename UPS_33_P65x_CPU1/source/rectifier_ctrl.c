/*******************************************************************************
 * rectifier_ctrl.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * 3-phase 3-level NPC Rectifier Controller.
 *
 * Topology: 3-phase / 3-wire active front end, 3-level NPC.
 * Each phase: T1/T3 (outer) and T2/T4 (inner) IGBT pairs.
 *
 * Control structure:
 *   SPLL → grid angle θ
 *   Voltage outer loop (DC bus): vdc_error → id_ref (d-axis = active power)
 *   Current inner loop (dq): (id_ref, iq_ref=0) → voltage cmd (vd_cmd, vq_cmd)
 *   Inverse Park → αβ → inverse Clarke → 3-phase mod indices → PWM
 *   ADALINE harmonic compensation: per-phase abc current reference adjustment
 *     to reduce input current THD for orders 3,5,7,11,13.
 *
 * Called from ISR_EPWM1 at Fsw (every 2nd 2×Fsw ISR call, via divider).
 * DC bus outer loop (Rectifier_VdcStep) also runs at Fsw in ISR_EPWM1.
 * Ts_sw is computed at runtime from EPWM1 period register.
 *
 * Variable DC Bus:
 *   When vdc_variable_mode = 1, vdc_ref_V tracks input voltage peak × ratio.
 *   This allows reducing DC bus at low input voltage for better efficiency.
 *   Range: DC_BUS_MIN_V to DC_BUS_MAX_V. Modbus-selectable.
 *
 * ADC channels used:
 *   vin_r: ADCA9 (pin60), vin_y: ADCB9 (pin67), vin_b: ADCC9 (pin24)
 *   iin_r: ADCA3 (pin40), iin_y: ADCB3 (pin49), iin_b: ADCC3 (pin30)
 *   ibridge_r: ADCA8 (pin59), ibridge_y: ADCB8 (pin66), ibridge_b: ADCC8 (pin25)
 *   vdc_pos: ADCA10 (pin62), vdc_neg: ADCB10 (pin61)
 *
 * PWM outputs: EPWM1-5 (R/Y phases), EPWM14 (B phase)
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/cla_shared.h"
#include "../include/ups_control.h"
#include <math.h>
#include <string.h>

/* External ADC shadow (written by CLA Task1) */
extern CpuAdcShadow_t g_adc_shadow;
/* B9: Direct access to inverter output current (replaces CAN feedforward) */
extern InverterCtrl_t g_inv;

#define PI_F     3.14159265f
#define TWO_PI_F (2.0f * PI_F)

/* ============================================================================
 * Static: ADALINE harmonic estimator — one order, one phase (same as inverter)
 * Matches UPS_Inv_P65x/UPS_Rect_P65x's harmonic_controller() exactly:
 *
 *   sin_dly[0]/cos_dly[0] = sin(h×θ)/cos(h×θ)     -- current-sample basis
 *   W_sin += mu × error × sin_dly[3]              -- 3-sample-delayed basis
 *   W_cos += mu × error × cos_dly[3]
 *   W_sin, W_cos clamped to ±lim (anti-windup)
 *   y_h = W_sin×sin_dly[0] + W_cos×cos_dly[0]     -- output uses CURRENT basis
 *   shift sin_dly/cos_dly registers
 *
 * θ is the SAME shared base angle for all 3 phases of a given order (not a
 * per-phase ±120°-shifted angle) -- see inverter_ctrl.c's Adaline_Step1 for
 * why this is mathematically sufficient.
 * ========================================================================== */
static inline void Adaline_Step1(AdalineHarm_t *h, float theta,
                                 float error, float *out)
{
    float ang = (float)h->order * theta;
    h->sin_dly[0] = sinf(ang);
    h->cos_dly[0] = cosf(ang);

    h->W_sin += h->mu * error * h->sin_dly[3];
    if(h->W_sin >  h->lim) { h->W_sin =  h->lim; }
    if(h->W_sin < -h->lim) { h->W_sin = -h->lim; }

    h->W_cos += h->mu * error * h->cos_dly[3];
    if(h->W_cos >  h->lim) { h->W_cos =  h->lim; }
    if(h->W_cos < -h->lim) { h->W_cos = -h->lim; }

    h->y_h  = h->W_sin * h->sin_dly[0] + h->W_cos * h->cos_dly[0];
    *out   += h->y_h;

    h->sin_dly[3] = h->sin_dly[2]; h->sin_dly[2] = h->sin_dly[1]; h->sin_dly[1] = h->sin_dly[0];
    h->cos_dly[3] = h->cos_dly[2]; h->cos_dly[2] = h->cos_dly[1]; h->cos_dly[1] = h->cos_dly[0];
}

/* ============================================================================
 * Static helper: PI controller step with anti-windup (back-calculation)
 * ========================================================================== */
static inline float PI_Step(PICtrl_t *pi, float error)
{
    float out_pre = pi->integrator + pi->kp * error;
    float out;
    if(out_pre > pi->out_max)
    {
        out          = pi->out_max;
        pi->sat_flag = 1U;
    }
    else if(out_pre < pi->out_min)
    {
        out          = pi->out_min;
        pi->sat_flag = 1U;
    }
    else
    {
        out          = out_pre;
        pi->sat_flag = 0U;
    }
    /* Integrate only when not saturated (simple clamping anti-windup) */
    if(!pi->sat_flag)
    {
        pi->integrator += pi->ki * error;
    }
    pi->output = out;
    return out;
}

static void ABC_To_DQ_Pos_Rect(const Vec3ph_t *abc, float sin_t, float cos_t, VecDQ_t *dq)
{
    float alpha = (2.0f * abc->a - abc->b - abc->c) / 3.0f;
    float beta  = (abc->b - abc->c) * 0.57735027f;
    dq->d = alpha * cos_t + beta * sin_t;
    dq->q = -alpha * sin_t + beta * cos_t;
}

static void ABC_To_DQ_Neg_Rect(const Vec3ph_t *abc, float sin_t, float cos_t, VecDQ_t *dq)
{
    float alpha = (2.0f * abc->a - abc->b - abc->c) / 3.0f;
    float beta  = (abc->b - abc->c) * 0.57735027f;
    dq->d = alpha * cos_t - beta * sin_t;
    dq->q = alpha * sin_t + beta * cos_t;
}

static void DQ_PosNeg_To_ABC_Rect(const VecDQ_t *pos, const VecDQ_t *neg,
                                  float sin_t, float cos_t, Vec3ph_t *abc)
{
    float alpha_p = pos->d * cos_t - pos->q * sin_t;
    float beta_p  = pos->d * sin_t + pos->q * cos_t;
    float alpha_n = neg->d * cos_t + neg->q * sin_t;
    float beta_n  = -neg->d * sin_t + neg->q * cos_t;
    float alpha = alpha_p + alpha_n;
    float beta  = beta_p + beta_n;

    abc->a = alpha;
    abc->b = -0.5f * alpha + 0.8660254f * beta;
    abc->c = -0.5f * alpha - 0.8660254f * beta;
}

static uint32_t RectMsToTicks(uint16_t delay_ms)
{
    uint32_t ticks;
    if(delay_ms == 0U) { return 1UL; }
    ticks = (uint32_t)delay_ms * ((uint32_t)SAMP_FREQ_DEFAULT_HZ / 1000UL);
    return (ticks == 0UL) ? 1UL : ticks;
}

/* ============================================================================
 * Rectifier_Init()
 * ========================================================================== */
void Rectifier_Init(RectifierCtrl_t *p, float vdc_ref_V)
{
    memset(p, 0, sizeof(RectifierCtrl_t));

    p->vdc_ref_V       = vdc_ref_V;
    p->vdc_variable_mode = 0U;    /* Fixed DC bus by default                  */
    p->input_uv_V      = (float)INPUT_UV_TRIP_V;
    p->input_ov_V      = (float)INPUT_OV_TRIP_V;
    /* Broad by default (matches the SPLL's 45-65 Hz clamp below) so EITHER
     * a 50 Hz or 60 Hz grid can qualify on first acquisition --
     * Rectifier_DetectGridNominal() narrows this to a tight +-1 Hz window
     * around whichever nominal gets classified, unless input_freq_min/max
     * have been set to a custom value via Modbus. */
    p->input_freq_min_hz = 45.0f;
    p->input_freq_max_hz = 65.0f;
    p->input_freq_window_custom = 0U;
    p->input_ok_V      = (float)INPUT_UV_TRIP_V + 10.0f;
    p->input_ok_delay_ms = 5000U;
    p->input_fail_delay_ms = 100U;
    p->fast_mains_fail_V = (float)INPUT_UV_TRIP_V;
    p->fast_mains_fail_delay_ms = 1U;
    p->fast_mains_ov_V = (float)INPUT_OV_TRIP_V;
    p->vff_gain        = 1.0f;
    p->vff_target      = 1.0f;   /* B4: ramp target initialised to same value  */
    p->dvdt_ff_gain    = 0.0f;   /* B1: disabled until set via params          */
    p->vbus_dvdt_deadband_V = 5.0f; /* B1: 5 V deadband before integrator decay*/
    p->harm_gain       = 1.0f;
    p->ctrl_gain       = 1.0f;
    p->zero_seq_gain   = 0.0f;
    p->curr_ref_limit_A = (float)OC_INPUT_TRIP_A;
    p->rated_current_A = (float)UPS_RATED_CURRENT_A;
    p->power_import_limit_kW = (float)UPS_RATED_POWER_KVA;
    p->power_export_limit_kW = 3.3f;
    p->rev_pwr_thresh_kW = 3.3f;
    p->rev_pwr_trip_ms = 500U;
    p->walkin_time_ms  = 200U;
    p->oc_delay_ms     = 50U;
    p->vdc_vin_ratio   = 1.35f;   /* Diode bridge ratio: Vdc ≈ 1.35 × VLL    */

    /* DC bus voltage outer PI: BW ~20 Hz, now runs at Fsw (not 1ms).
     * ki rescaled: ki_1ms × (Ts_sw / Ts_1ms) = 0.005 × (1/8000)/(1/1000)
     *            = 0.005 × 0.125 = 0.000625                                 */
    p->vdc_pi.kp      = 1.3f;
    p->vdc_pi.ki      = 0.004f;
    p->vdc_pi.out_min = -0.97f;
    p->vdc_pi.out_max =  0.97f;

    /* Walk-in limiter: reset to 0 on init; ramps up in Rectifier_VdcStep() */
    p->id_walkin_limit_A = 0.0f;

    /* Active damping gain: bridge current × ginvc injected into modulation   */
    p->ginvc = RECT_DAMPING_GAIN;

    /* d-axis current PI (active power): BW ~1 kHz at Fsw                    */
    /* Kp = L × ωc / Vdc_nom; Ki = R × ωc / Vdc_nom  (TODO: tune per LCL)  */
    p->id_pi.kp      = 0.6f;
    p->id_pi.ki      = 0.01f;
    p->id_pi.out_min = -0.6f;
    p->id_pi.out_max =  0.6f;

    /* q-axis current PI (reactive power, unity PF target) */
    p->iq_pi.kp      = 0.6f;
    p->iq_pi.ki      = 0.01f;
    p->iq_pi.out_min = -0.8f;
    p->iq_pi.out_max =  0.8f;
    p->id_neg_pi.kp = 0.3f;  p->id_neg_pi.ki = 0.003f;
    p->id_neg_pi.out_min = -0.4f; p->id_neg_pi.out_max = 0.4f;
    p->iq_neg_pi = p->id_neg_pi;

    /* SPLL: TI's SPLL_3PH_SRF library, matching UPS_Rect_P65x's actual PLL
     * (spll_3ph_srf.h, isr.c's SPLL_3PH_SRF_init/lpf_coeff) -- not a
     * hand-rolled PI. Ref calls it at ISR1_FREQUENCY_HZ = 2×PWM_SWITCHING_
     * FREQ_HZ (undivided); our Rectifier_SenseGrid() runs at Fsw (the
     * run_rect_this_call divider in ISR_EPWM1 halves it in double-update
     * mode) -- a different call rate, so ref's literal b0/b1 can't be
     * reused verbatim (same coefficients at half the call rate would give
     * half ref's intended integral gain). Re-derived for our rate via the
     * standard bilinear-PI mapping (Kp=(b0-b1)/2, Ki=(b0+b1)/Ts):
     *   Kp_ref = (333.807 - (-333.674))/2          = 333.7405
     *   Ki_ref = (333.807 + (-333.674))/(1/12800)  = 1702.4
     * then re-applied at our Ts = 1/SW_FREQ_DEFAULT_HZ (1/6400):
     *   b0 = Kp_ref + Ki_ref×Ts/2, b1 = -Kp_ref + Ki_ref×Ts/2
     * Rectifier_RescaleGains() further rescales Ki's contribution for any
     * other Fsw, same as every other gain in this file. Grid range
     * (45-65 Hz) is enforced separately by the existing input_ok/grid_locked
     * frequency-window check below, not by this library (it has no such
     * clamp -- see Rectifier_DetectGridNominal() for how 50/60 Hz auto-
     * sensing now works without it). */
    SPLL_3PH_SRF_init(GRID_FREQ_NOM_HZ, 1.0f / (float)SW_FREQ_DEFAULT_HZ, &p->spll_lib);
    p->spll_lib.lpf_coeff.b0 =  333.8735f;
    p->spll_lib.lpf_coeff.b1 = -333.6075f;
    p->filtered_pll_q  = 0.0f;
    p->sync_ok         = 0U;
    p->sync_ok_count   = 0UL;
    p->spll_omega      = TWO_PI_F * GRID_FREQ_NOM_HZ;
    p->grid_freq_nom_hz = GRID_FREQ_NOM_HZ;  /* Default until auto-detected */

    /* ADALINE harmonic current compensator slots — active: 3,5,7,11,13.
     * lim_vals: per-order weight clamp, matching UPS_Rect_P65x's
     * harmonic_controller() call-site limits for orders 3,5,7 (0.5,0.3,0.2);
     * orders 9/11/13 aren't in ref so they reuse the 7th-order limit as a
     * conservative floor.                                                   */
    uint16_t orders[HARM_NUM_ORDERS]   = {3U, 5U, 7U, 9U, 11U, 13U};
    float    mu_vals[HARM_NUM_ORDERS]  = {0.25f, 0.2f, 0.15f, 0.1f, 0.08f, 0.06f};
    float    lim_vals[HARM_NUM_ORDERS] = {0.5f, 0.3f, 0.2f, 0.2f, 0.2f, 0.2f};
    uint32_t i;
    for(i = 0U; i < HARM_NUM_ORDERS; i++)
    {
        p->harm_r[i].order = orders[i];  p->harm_r[i].mu = mu_vals[i];  p->harm_r[i].lim = lim_vals[i];
        p->harm_r[i].W_sin = 0.0f;       p->harm_r[i].W_cos = 0.0f;
        p->harm_y[i].order = orders[i];  p->harm_y[i].mu = mu_vals[i];  p->harm_y[i].lim = lim_vals[i];
        p->harm_y[i].W_sin = 0.0f;       p->harm_y[i].W_cos = 0.0f;
        p->harm_b[i].order = orders[i];  p->harm_b[i].mu = mu_vals[i];  p->harm_b[i].lim = lim_vals[i];
        p->harm_b[i].W_sin = 0.0f;       p->harm_b[i].W_cos = 0.0f;
    }
    p->harm_enable = HARM_ENABLE_MASK_DEFAULT;
}

/* ============================================================================
 * Rectifier_RescaleGains()
 * Rectifier_Init() sets vdc_pi/id_pi/iq_pi/spll_lib.lpf_coeff as literal
 * constants correct at Ts = 1/SW_FREQ_DEFAULT_HZ (Rectifier_SenseGrid/Step
 * run once per Fsw cycle). Those constants are only ever set once, at boot
 * -- but a custom Fsw is applied later (PWM_SetRectifierTiming(),
 * main_cpu1.c), after Rectifier_Init() has already run, so they'd otherwise
 * stay frozen at the default-Fsw tuning forever. Call this once, right
 * after PWM_SetRectifierTiming() actually changes Fsw, to rescale every
 * affected gain by (Ts_new/Ts_default) -- preserves today's tuning exactly
 * at the compiled default (ratio = 1) and scales it proportionally at any
 * other Fsw, keeping the same effective closed-loop bandwidth. Does not
 * touch kp (a per-call proportional gain, not Ts-dependent) or any Modbus-
 * settable parameter (Rectifier_ApplyParams() owns those).
 * ========================================================================== */
void Rectifier_RescaleGains(RectifierCtrl_t *p)
{
    float ts_default = 1.0f / (float)SW_FREQ_DEFAULT_HZ;
    float ts_new = 2.0f * (float)EPWM_getTimeBasePeriod(EPWM1_BASE)
                        / (float)CPU_FREQ_HZ;
    float ratio = ts_new / ts_default;

    p->vdc_pi.ki    *= ratio;
    p->id_pi.ki     *= ratio;
    p->iq_pi.ki     *= ratio;
    p->id_neg_pi.ki *= ratio;
    p->iq_neg_pi.ki *= ratio;

    /* SPLL loop filter: b0-b1 = 2×Kp (Ts-independent, unchanged);
     * b0+b1 = Ki×Ts (rescales by `ratio`, same as every ki field above). */
    {
        float d = p->spll_lib.lpf_coeff.b0 - p->spll_lib.lpf_coeff.b1;
        float s = (p->spll_lib.lpf_coeff.b0 + p->spll_lib.lpf_coeff.b1) * ratio;
        p->spll_lib.lpf_coeff.b0 = (d + s) * 0.5f;
        p->spll_lib.lpf_coeff.b1 = (s - d) * 0.5f;
        p->spll_lib.delta_t      = ts_new;
    }
}

/* ============================================================================
 * Rectifier_SenseGrid()  –  Called in ISR_EPWM1 at Fsw, UNCONDITIONALLY
 * (regardless of g_rect.enabled).
 *
 * Pure sensing/detection -- ADC read, SPLL, phase-reversal detection,
 * variable-DC-bus-ref tracking, input-window/input_ok detection. No PWM
 * writes, no current-loop integrators, so it's safe to run continuously
 * even while PWM is hardware-blocked (PWM_DisableRectifier()'s trip-zone
 * force in Rectifier_Disable() is the actual safety gate, independent of
 * this).
 *
 * Must run regardless of enabled: input_ok (set here) is what
 * RECT_SEQ_WAIT_GRID (rect_sequencer.c, CPU2) waits on to ever call
 * Rectifier_Enable() in the first place -- gating this behind `enabled`
 * created a circular dependency where the rectifier could never start at
 * all (detection never runs until enabled, enabled never happens until
 * detection runs). Matches UPS_Rect_P65x's runISR1(), which runs
 * readCurrentAndVoltageSignals()/runTransformOnSensedSignals()
 * unconditionally every tick -- REC_PWM_ON only forces an
 * EPWM_forceTripZoneEvent() (hardware PWM block), never skips detection.
 * ========================================================================== */
void Rectifier_SenseGrid(RectifierCtrl_t *p)
{
    /* -------------------------------------------------------------------
     * Step 1: Read ADC results from shadow (written by CLA Task1 at 2×Fsw)
     * ------------------------------------------------------------------ */
    p->vin_V.a   = g_adc_shadow.vin_r_V;
    p->vin_V.b   = g_adc_shadow.vin_y_V;
    p->vin_V.c   = g_adc_shadow.vin_b_V;
    p->iin_A.a   = g_adc_shadow.iin_r_A;
    p->iin_A.b   = g_adc_shadow.iin_y_A;
    p->iin_A.c   = g_adc_shadow.iin_b_A;
    p->ibridge_A.a = g_adc_shadow.ibridge_rect_r_A;
    p->ibridge_A.b = g_adc_shadow.ibridge_rect_y_A;
    p->ibridge_A.c = g_adc_shadow.ibridge_rect_b_A;
    p->vdc_meas_V  = g_adc_shadow.vdc_total_V;

    /* -------------------------------------------------------------------
     * Step 2: SPLL – Software Phase-Locked Loop (SRF-PLL on input voltage)
     * Clarke: αβ = (a − 0.5b − 0.5c, √3/2(b−c)) × 2/3
     * Park:  d = α cosθ + β sinθ;  q = −α sinθ + β cosθ
     * Error signal: v_q (should be 0 when locked)
     * TI's SPLL_3PH_SRF library owns the loop filter + VCO/integration,
     * matching UPS_Rect_P65x's actual PLL exactly (see Rectifier_Init()).
     * ------------------------------------------------------------------ */
    float inv_sqrt3 = 0.57735027f;
    p->vin_ab_V.alpha = (2.0f/3.0f)*(p->vin_V.a - 0.5f*p->vin_V.b - 0.5f*p->vin_V.c);
    p->vin_ab_V.beta  = (2.0f/3.0f)*(inv_sqrt3*(p->vin_V.b - p->vin_V.c))*1.7320508f;

    p->spll_sin = sinf(p->spll_angle);
    p->spll_cos = cosf(p->spll_angle);

    ABC_To_DQ_Pos_Rect(&p->vin_V, p->spll_sin, p->spll_cos, &p->vin_dq_V);

    /* Keep delta_t tracking the live Fsw every tick (old code recomputed
     * ts_sw fresh every call too) -- Rectifier_RescaleGains() handles the
     * b0/b1 coefficient rescale itself, a separate, infrequent operation. */
    p->spll_lib.delta_t = 2.0f * (float)EPWM_getTimeBasePeriod(EPWM1_BASE)
                                / (float)CPU_FREQ_HZ;

    /* The TI SRF-PLL loop-filter coefficients are tuned for a per-unit
     * voltage error (the reference firmware also feeds its sensed-pu q
     * component).  vin_dq_V is deliberately kept in physical volts for the
     * rectifier control calculations, so normalize only the PLL input here.
     * Feeding volts directly made the loop correction roughly 339 times too
     * large and caused spll_freq_hz to jump through arbitrary values. */
    {
        float pll_q_pu = p->vin_dq_V.q / GRID_VOLTAGE_PEAK_V;
        SPLL_3PH_SRF_run(pll_q_pu, &p->spll_lib);

        /* Sync qualification uses the same per-unit q error as the reference
         * design; its 0.003 threshold is therefore meaningful again. */
        p->filtered_pll_q = (p->filtered_pll_q - pll_q_pu) * 0.99f + pll_q_pu;
    }
    p->spll_angle   = p->spll_lib.theta[1];
    p->spll_freq_hz = p->spll_lib.fo;
    p->spll_omega   = p->spll_freq_hz * (2.0f * 3.14159265f);

    /* Lock confirmation (ref's SW1.Sync_ok, sm_rec.c) -- ADDITIONAL to
     * input_ok/grid_locked below (the existing frequency-window check),
     * not a replacement. EMAVG_MACRO: out = (out-in)×0.99 + in. */
    if(fabsf(p->filtered_pll_q) < 0.003f)
    {
        p->sync_ok_count++;
        if(p->sync_ok_count >= RectMsToTicks(1000U))
        {
            p->sync_ok_count = 0UL;
            p->sync_ok       = 1U;
        }
    }
    else
    {
        p->sync_ok_count = 0UL;
        p->sync_ok       = 0U;
    }

    /* -------------------------------------------------------------------
     * D3: Grid phase reversal detection — atan2 of input αβ vector
     * Normal sequence: angle advances (delta > 0 each Fsw call).
     * Reversed sequence: angle retreats (delta < 0 consistently).
     * Asymmetric counter: +100 to confirm (12.5 ms @ 8 kHz), −300 to clear.
     * ------------------------------------------------------------------ */
    {
        static float s_vin_theta_prev = 0.0f;
        float theta_inst = atan2f(p->vin_ab_V.beta, p->vin_ab_V.alpha);
        float delta = theta_inst - s_vin_theta_prev;
        if(delta >  PI_F) { delta -= TWO_PI_F; }
        if(delta < -PI_F) { delta += TWO_PI_F; }
        s_vin_theta_prev = theta_inst;
        /* Normal: delta > 0 (advancing). Reversed: delta < 0 */
        if(delta < -0.02f && delta > -1.0f) {
            if(p->input_phase_rev_count < 100) { p->input_phase_rev_count++; }
        } else if(delta > 0.02f) {
            if(p->input_phase_rev_count > -300) { p->input_phase_rev_count--; }
        }
        if(p->input_phase_rev_count >= 100)  { p->input_phase_reversed = 1U; }
        if(p->input_phase_rev_count <= -300) { p->input_phase_reversed = 0U; }
    }

    /* Lock detection is parameterised through the acceptable input window. */
    p->grid_locked = ((p->spll_freq_hz >= p->input_freq_min_hz) &&
                      (p->spll_freq_hz <= p->input_freq_max_hz)) ? 1U : 0U;

    /* -------------------------------------------------------------------
     * Step 3: Variable DC bus reference tracking
     * ------------------------------------------------------------------ */
    if(p->vdc_variable_mode)
    {
        /* Compute input voltage peak from αβ magnitude */
        float vin_peak = sqrtf(p->vin_ab_V.alpha * p->vin_ab_V.alpha +
                               p->vin_ab_V.beta  * p->vin_ab_V.beta);
        float vdc_variable = p->vdc_vin_ratio * vin_peak;
        /* Clamp to allowed range */
        if(vdc_variable < (float)DC_BUS_MIN_V) { vdc_variable = (float)DC_BUS_MIN_V; }
        if(vdc_variable > (float)DC_BUS_MAX_V) { vdc_variable = (float)DC_BUS_MAX_V; }
        p->vdc_ref_V = vdc_variable;
    }
    /* Fast mains-fail/OV detection (fast_mains_fail_V/fast_mains_ov_V)
     * moved to CPU2's protection_logic.c -- protection/measurement
     * decisions belong there, and RectSeq_Step() (the only consumer of
     * rect_input_ok) already lives on CPU2 too, so there's no structural
     * reason this needs to run on CPU1 and be relayed back. A severe
     * mains loss now reaches CPU2_FAULT_INPUT_UV/OV directly (genuinely
     * fast there now, not RMS-averaged) and trips the whole system via
     * Seq_Step()'s consolidated fault check -- superseding whatever this
     * sequencer-local flag was doing anyway. Only the slower window
     * check below (in_window/ok_window) stays here, narrower in scope:
     * it just gates RectSeq_Step()'s precharge start/continue decision,
     * not a system-wide trip. */
    p->input_peak_V = sqrtf(p->vin_ab_V.alpha * p->vin_ab_V.alpha +
                            p->vin_ab_V.beta  * p->vin_ab_V.beta);
    {
        uint16_t in_window = (p->grid_locked &&
                              (p->input_peak_V >= p->input_uv_V) &&
                              (p->input_peak_V <= p->input_ov_V)) ? 1U : 0U;
        uint16_t ok_window = (p->grid_locked &&
                              (p->input_peak_V >= p->input_ok_V) &&
                              (p->input_peak_V <= p->input_ov_V)) ? 1U : 0U;

        if(!in_window)
        {
            p->input_fail_count++;
            if(p->input_fail_count >= RectMsToTicks(p->input_fail_delay_ms))
            {
                p->input_ok = 0U;
                p->input_ok_count = 0UL;
            }
        }
        else
        {
            p->input_fail_count = 0UL;
        }

        if(ok_window)
        {
            p->input_ok_count++;
            if(p->input_ok_count >= RectMsToTicks(p->input_ok_delay_ms))
            {
                p->input_ok = 1U;
            }
        }
        else
        {
            p->input_ok_count = 0UL;
        }

        /* test_mode==1: forced bench start -- force input_ok regardless of
         * the detection above (ref UPS_Rect_P65x TEST_MODE's
         * SW1.Input_Fail=0/Input_Volt.UV_Flag=0/OK_Flag=1 override). Only
         * skips input qualification -- RECT_SEQ_PRECHARGE still requires
         * the DC bus to actually charge. */
        if(p->test_mode == 1U)
        {
            p->input_ok          = 1U;
            p->input_fail_count  = 0UL;
        }
    }
}

/* ============================================================================
 * Rectifier_Step()  –  Called in ISR_EPWM1 at Fsw, only while g_rect.enabled.
 * Current-loop control + PWM writes. Assumes Rectifier_SenseGrid() has
 * already run this tick (vin_V/iin_A/vdc_meas_V/spll_sin/spll_cos/
 * input_ok/grid_locked etc. are fresh).
 * ========================================================================== */
void Rectifier_Step(RectifierCtrl_t *p)
{
    float inv_sqrt3 = 0.57735027f;

    /* -------------------------------------------------------------------
     * Step 4: Clarke + Park on input current, then EMAVG filter (α=0.9)
     * EMAVG: filtered += 0.1 × (raw − filtered)
     * At Fsw=8kHz: BW ≈ 0.1×8000/(2π) ≈ 127 Hz — attenuates switching ripple.
     * ------------------------------------------------------------------ */
    p->iin_ab_A.alpha = (2.0f/3.0f)*(p->iin_A.a - 0.5f*p->iin_A.b - 0.5f*p->iin_A.c);
    p->iin_ab_A.beta  = (2.0f/3.0f)*(inv_sqrt3*(p->iin_A.b - p->iin_A.c))*1.7320508f;

    ABC_To_DQ_Pos_Rect(&p->iin_A, p->spll_sin, p->spll_cos, &p->iin_dq_A);
    ABC_To_DQ_Neg_Rect(&p->iin_A, p->spll_sin, p->spll_cos, &p->iin_dq_neg_A);
    ABC_To_DQ_Neg_Rect(&p->vin_V, p->spll_sin, p->spll_cos, &p->vin_dq_neg_V);

    p->iin_filt_d += 0.1f * (p->iin_dq_A.d - p->iin_filt_d);
    p->iin_filt_q += 0.1f * (p->iin_dq_A.q - p->iin_filt_q);
    p->iin_neg_filt_d += 0.01f * (p->iin_dq_neg_A.d - p->iin_neg_filt_d);
    p->iin_neg_filt_q += 0.01f * (p->iin_dq_neg_A.q - p->iin_neg_filt_q);

    /* -------------------------------------------------------------------
     * Step 5: Inner current loop (dq)
     * id_ref comes from outer DC bus loop (Rectifier_VdcStep, runs at Fsw)
     * B3: iq_ref from ramped reactive power reference (default 0 = unity PF)
     * Use EMAVG-filtered dq currents to reject switching ripple.
     * Feed-forward: add vd/vq to decouple (cross-coupling terms ωL·iq, ωL·id)
     * ------------------------------------------------------------------ */
    {
        /* B3: Reactive power reference ramp (0.0001 pu/sample) */
#define Q_RECT_RAMP_RATE  0.0001f
        if(p->rect_q_ref_pu < p->rect_q_ref_target_pu)
        {
            p->rect_q_ref_pu += Q_RECT_RAMP_RATE;
            if(p->rect_q_ref_pu > p->rect_q_ref_target_pu)
            {
                p->rect_q_ref_pu = p->rect_q_ref_target_pu;
            }
        }
        else if(p->rect_q_ref_pu > p->rect_q_ref_target_pu)
        {
            p->rect_q_ref_pu -= Q_RECT_RAMP_RATE;
            if(p->rect_q_ref_pu < p->rect_q_ref_target_pu)
            {
                p->rect_q_ref_pu = p->rect_q_ref_target_pu;
            }
        }
        p->iq_ref_A = p->rect_q_ref_pu * p->rated_current_A;

        /* DC midpoint balance correction added to iq reference */
        float iq_bias_limit = 0.25f * p->rated_current_A;
        float dc_imbalance_V = g_adc_shadow.vdc_pos_V - g_adc_shadow.vdc_neg_V;
        if((p->zero_seq_gain > 0.0f) &&
           (p->rated_current_A > 0.0f) &&
           (p->vdc_meas_V > 50.0f))
        {
            float iq_seq = p->zero_seq_gain *
                           (dc_imbalance_V / p->vdc_meas_V) *
                           p->rated_current_A;
            if(iq_seq > iq_bias_limit)  { iq_seq = iq_bias_limit; }
            if(iq_seq < -iq_bias_limit) { iq_seq = -iq_bias_limit; }
            p->iq_ref_A += iq_seq;
        }
    }

    p->id_neg_ref_A = 0.0f;
    p->iq_neg_ref_A = 0.0f;

    float id_err = (p->id_ref_A - p->iin_filt_d) / (float)INPUT_CURR_FULLSCALE_A;
    float iq_err = (p->iq_ref_A - p->iin_filt_q) / (float)INPUT_CURR_FULLSCALE_A;
    float id_neg_err = (p->id_neg_ref_A - p->iin_neg_filt_d) / (float)INPUT_CURR_FULLSCALE_A;
    float iq_neg_err = (p->iq_neg_ref_A - p->iin_neg_filt_q) / (float)INPUT_CURR_FULLSCALE_A;

    /* B4: VFF gain soft ramp (0.0001 pu/sample) */
#define VFF_RECT_RAMP_RATE  0.0001f
    if(p->vff_gain < p->vff_target)
    {
        p->vff_gain += VFF_RECT_RAMP_RATE;
        if(p->vff_gain > p->vff_target) { p->vff_gain = p->vff_target; }
    }
    else if(p->vff_gain > p->vff_target)
    {
        p->vff_gain -= VFF_RECT_RAMP_RATE;
        if(p->vff_gain < p->vff_target) { p->vff_gain = p->vff_target; }
    }

    /* Feed-forward voltage (grid voltage in dq, normalised to Vdc/2)        */
    if(p->vdc_meas_V > 50.0f)
    {
        p->ff_vd_V = p->vff_gain * (p->vin_dq_V.d / (p->vdc_meas_V * 0.5f));
        p->ff_vq_V = p->vff_gain * (p->vin_dq_V.q / (p->vdc_meas_V * 0.5f));
    }
    else
    {
        p->ff_vd_V = 0.0f;
        p->ff_vq_V = 0.0f;
    }

    if(p->open_loop)
    {
        /* No mains/DC power is present during the bench pulse check. Generate
         * a clean, balanced three-phase command at the free-running nominal
         * SPLL angle. Normalize physical grid peak voltage to one half of the
         * nominal NPC bus and retain a little modulation headroom. */
        float mod_amp = (float)GRID_VOLTAGE_PEAK_V / (0.5f * (float)DC_BUS_NOM_V);
        if(mod_amp > 0.90f) { mod_amp = 0.90f; }
        p->mod_dq.d = mod_amp;
        p->mod_dq.q = 0.0f;
        p->mod_neg_dq.d = 0.0f;
        p->mod_neg_dq.q = 0.0f;
    }
    else
    {
        p->mod_dq.d = (p->ctrl_gain * PI_Step(&p->id_pi, id_err)) + p->ff_vd_V;
        p->mod_dq.q = (p->ctrl_gain * PI_Step(&p->iq_pi, iq_err)) + p->ff_vq_V;
        p->mod_neg_dq.d = p->ctrl_gain * PI_Step(&p->id_neg_pi, id_neg_err);
        p->mod_neg_dq.q = p->ctrl_gain * PI_Step(&p->iq_neg_pi, iq_neg_err);
    }
    p->active_power_kW = 0.0015f *
        ((p->vin_dq_V.d * p->iin_filt_d) + (p->vin_dq_V.q * p->iin_filt_q));

    /* -------------------------------------------------------------------
     * Step 6: Inverse Park → αβ modulation
     * ------------------------------------------------------------------ */
    DQ_PosNeg_To_ABC_Rect(&p->mod_dq, &p->mod_neg_dq, p->spll_sin, p->spll_cos, &p->mod_3ph);
    p->mod_r = p->mod_3ph.a;
    p->mod_y = p->mod_3ph.b;
    p->mod_b = p->mod_3ph.c;

    p->mod_r += p->ginvc * p->ibridge_A.a;
    p->mod_y += p->ginvc * p->ibridge_A.b;
    p->mod_b += p->ginvc * p->ibridge_A.c;

    /* Clamp modulation to [−1, +1] */
    if(p->mod_r >  1.0f) p->mod_r =  1.0f;
    if(p->mod_r < -1.0f) p->mod_r = -1.0f;
    if(p->mod_y >  1.0f) p->mod_y =  1.0f;
    if(p->mod_y < -1.0f) p->mod_y = -1.0f;
    if(p->mod_b >  1.0f) p->mod_b =  1.0f;
    if(p->mod_b < -1.0f) p->mod_b = -1.0f;

    /* -------------------------------------------------------------------
     * Step 8: Write PWM compare values (3-level NPC modulation).
     *
     * Matches ref's actual mechanism (UPS_Rect_P65x device_init.h's
     * HAL_updatePWMDuty() -- the same shared HAL function already ported
     * for the inverter, byte-identical in structure): the inactive leg is
     * disabled via an explicit Action-Qualifier continuous software force
     * (AQCSFRC = 0x09: A forced LOW, B forced HIGH), not by pinning its
     * compare value to a boundary. CMPA is the HALF-period-scaled,
     * magnitude-only duty, written to BOTH legs of a pair every call --
     * harmless on the forced leg, whose output is statically overridden
     * regardless of its own CMPA.
     * ------------------------------------------------------------------ */
    uint16_t period = EPWM_getTimeBasePeriod(EPWM1_BASE);

    uint16_t duty_r_ticks = (uint16_t)((float)period * 0.5f * fabsf(p->mod_r));
    uint16_t duty_y_ticks = (uint16_t)((float)period * 0.5f * fabsf(p->mod_y));
    uint16_t duty_b_ticks = (uint16_t)((float)period * 0.5f * fabsf(p->mod_b));

    /* Rectifier R phase (EPWM1: T1/T3, EPWM2: T2/T4) */
    if(p->mod_r > 0.0f)
    {
        EPWM_setActionQualifierContSWForceAction(EPWM2_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
        EPWM_setActionQualifierContSWForceAction(EPWM2_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_HIGH);
        EPWM_setActionQualifierContSWForceAction(EPWM1_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
        EPWM_setActionQualifierContSWForceAction(EPWM1_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
    }
    else
    {
        EPWM_setActionQualifierContSWForceAction(EPWM1_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
        EPWM_setActionQualifierContSWForceAction(EPWM1_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_HIGH);
        EPWM_setActionQualifierContSWForceAction(EPWM2_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
        EPWM_setActionQualifierContSWForceAction(EPWM2_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
    }
    EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A, duty_r_ticks);
    EPWM_setCounterCompareValue(EPWM2_BASE, EPWM_COUNTER_COMPARE_A, duty_r_ticks);

    /* Rectifier Y phase (EPWM3: T1/T3, EPWM4: T2/T4) */
    if(p->mod_y > 0.0f)
    {
        EPWM_setActionQualifierContSWForceAction(EPWM4_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
        EPWM_setActionQualifierContSWForceAction(EPWM4_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_HIGH);
        EPWM_setActionQualifierContSWForceAction(EPWM3_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
        EPWM_setActionQualifierContSWForceAction(EPWM3_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
    }
    else
    {
        EPWM_setActionQualifierContSWForceAction(EPWM3_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
        EPWM_setActionQualifierContSWForceAction(EPWM3_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_HIGH);
        EPWM_setActionQualifierContSWForceAction(EPWM4_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
        EPWM_setActionQualifierContSWForceAction(EPWM4_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
    }
    EPWM_setCounterCompareValue(EPWM3_BASE, EPWM_COUNTER_COMPARE_A, duty_y_ticks);
    EPWM_setCounterCompareValue(EPWM4_BASE, EPWM_COUNTER_COMPARE_A, duty_y_ticks);

    /* Rectifier B phase (EPWM5: T1/T3, EPWM14: T2/T4) */
    if(p->mod_b > 0.0f)
    {
        EPWM_setActionQualifierContSWForceAction(EPWM14_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
        EPWM_setActionQualifierContSWForceAction(EPWM14_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_HIGH);
        EPWM_setActionQualifierContSWForceAction(EPWM5_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
        EPWM_setActionQualifierContSWForceAction(EPWM5_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
    }
    else
    {
        EPWM_setActionQualifierContSWForceAction(EPWM5_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
        EPWM_setActionQualifierContSWForceAction(EPWM5_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_HIGH);
        EPWM_setActionQualifierContSWForceAction(EPWM14_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
        EPWM_setActionQualifierContSWForceAction(EPWM14_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
    }
    EPWM_setCounterCompareValue(EPWM5_BASE, EPWM_COUNTER_COMPARE_A, duty_b_ticks);
    EPWM_setCounterCompareValue(EPWM14_BASE, EPWM_COUNTER_COMPARE_A, duty_b_ticks);
}

/* ============================================================================
 * Rectifier_AdaptiveStep()  –  ADALINE harmonic current compensation.
 * Called from ISR_EPWM1 at Fsw, after Rectifier_Step().
 *
 * Estimates per-phase harmonic content in the current tracking error and
 * injects a compensation signal into the modulation indices, reducing input
 * current THD. Matches UPS_Rect_P65x's harmonic_controller() call pattern:
 * all three phases share the SAME base angle (p->spll_angle, matching ref's
 * single angleSPLL_radians) for a given harmonic order's trig basis -- only
 * the per-phase error input differs.
 * ========================================================================== */
void Rectifier_AdaptiveStep(RectifierCtrl_t *p)
{
    if(p->open_loop) { return; }
    if((p->harm_enable & HARM_ENABLE_MASK_DEFAULT) == 0U) { return; }

    /* sin(spll_angle ± 2π/3) via angle-shift identity from spll_sin/spll_cos
     * (already computed by the SPLL) -- used only for the sinusoidal
     * current reference below, not for the harmonic basis. */
    float sr = p->spll_sin, cr = p->spll_cos;
    float sy = -0.5f*sr - 0.8660254f*cr;   /* sin(spll_angle - 2π/3) */
    float sb = -0.5f*sr + 0.8660254f*cr;   /* sin(spll_angle + 2π/3) */

    /* Error: measured abc current minus sinusoidal reference (id_ref mapped).
     * cos(θ+π/2) = -sin(θ), so this reuses sy/sb above instead of its own
     * cosf() call. */
    float er = p->iin_A.a - p->id_ref_A * cr;
    float ey = p->iin_A.b - p->id_ref_A * (-sy);
    float eb = p->iin_A.c - p->id_ref_A * (-sb);

    float harm_r = 0.0f, harm_y = 0.0f, harm_b = 0.0f;
    uint32_t i;
    for(i = 0U; i < HARM_NUM_ORDERS; i++)
    {
        if(p->harm_enable & (1U << i))
        {
            Adaline_Step1(&p->harm_r[i], p->spll_angle, er, &harm_r);
            Adaline_Step1(&p->harm_y[i], p->spll_angle, ey, &harm_y);
            Adaline_Step1(&p->harm_b[i], p->spll_angle, eb, &harm_b);
        }
    }

    /* Add harmonic correction and clamp modulation                         */
    float mod_r = p->mod_r - (p->harm_gain * harm_r);
    float mod_y = p->mod_y - (p->harm_gain * harm_y);
    float mod_b = p->mod_b - (p->harm_gain * harm_b);
    if(mod_r >  1.0f) mod_r =  1.0f; if(mod_r < -1.0f) mod_r = -1.0f;
    if(mod_y >  1.0f) mod_y =  1.0f; if(mod_y < -1.0f) mod_y = -1.0f;
    if(mod_b >  1.0f) mod_b =  1.0f; if(mod_b < -1.0f) mod_b = -1.0f;
    p->mod_r = mod_r;
    p->mod_y = mod_y;
    p->mod_b = mod_b;
}

/* ============================================================================
 * Rectifier_VdcStep()  –  Called in ISR_EPWM1 at Fsw (inside s_rect_div block)
 * Outer DC bus voltage PI loop.
 * Computes id_ref_A (d-axis active current demand) from the DC bus error.
 * Runs at Fsw for tighter DC bus regulation (BW ≈ 20 Hz).
 *
 * Walk-in limiter: id_walkin_limit_A ramps from 0 at RECT_WALKIN_STEP_A per
 * Fsw tick (≈200 ms to full OC_INPUT_TRIP_A at 8 kHz).  Prevents inrush from
 * tripping CMPSS CBC on rectifier enable.
 * ========================================================================== */
void Rectifier_VdcStep(RectifierCtrl_t *p)
{
    if(!p->enabled) { p->id_ref_A = 0.0f; p->dvdt_ff = 0.0f; return; }

    p->vdc_meas_V = g_adc_shadow.vdc_total_V;

    /* B1: DC bus dV/dt feedforward ---------------------------------------- */
    float dvBus_dt = p->vdc_meas_V - p->vdc_prev_V;
    p->vdc_prev_V = p->vdc_meas_V;
    p->dvdt_ff = p->dvdt_ff_gain * dvBus_dt / (float)DCBUS_POS_FULLSCALE_V;

    float vdc_err = p->vdc_ref_V - p->vdc_meas_V;
    float vdc_err_pu = vdc_err / (float)DCBUS_POS_FULLSCALE_V;

    /* B1: Decay integrator when bus is rising but still below reference.     *
     * Prevents integrator wind-up fighting the dV/dt transient.             */
    if((vdc_err > p->vbus_dvdt_deadband_V) && (dvBus_dt > 0.0f))
    {
        p->vdc_pi.integrator *= 0.95f;
    }

    /* PI step — output is clamped by the parameterised current limits.      */
    p->id_ref_A = (PI_Step(&p->vdc_pi, vdc_err_pu) - p->dvdt_ff) *
                  (float)INPUT_CURR_FULLSCALE_A;

    {
        float curr_limit = p->curr_ref_limit_A;
        float import_limit_A = curr_limit;
        float export_limit_A = curr_limit;
        float ts_sw = 2.0f * (float)EPWM_getTimeBasePeriod(EPWM1_BASE)
                           / (float)CPU_FREQ_HZ;
        float walk_step = curr_limit;
        float power_vd = fabsf(p->vin_dq_V.d);

        if(curr_limit <= 0.0f) { curr_limit = (float)OC_INPUT_TRIP_A; }

        import_limit_A = curr_limit;
        export_limit_A = curr_limit;
        if(power_vd < 10.0f) { power_vd = 10.0f; }
        if(p->power_import_limit_kW > 0.0f)
        {
            float limit = (p->power_import_limit_kW * 1000.0f) / (1.5f * power_vd);
            if(limit < import_limit_A) { import_limit_A = limit; }
        }
        if(p->power_export_limit_kW > 0.0f)
        {
            float limit = (p->power_export_limit_kW * 1000.0f) / (1.5f * power_vd);
            if(limit < export_limit_A) { export_limit_A = limit; }
        }

        if(p->walkin_time_ms > 0U)
        {
            walk_step = (import_limit_A * ts_sw * 1000.0f) / (float)p->walkin_time_ms;
            if(walk_step < 0.001f) { walk_step = 0.001f; }
        }

        if(p->id_walkin_limit_A < import_limit_A)
        {
            p->id_walkin_limit_A += walk_step;
            if(p->id_walkin_limit_A > import_limit_A)
            {
                p->id_walkin_limit_A = import_limit_A;
            }
        }

        if(p->id_ref_A > import_limit_A)  { p->id_ref_A = import_limit_A; }
        if(p->id_ref_A < -export_limit_A) { p->id_ref_A = -export_limit_A; }
    }

    /* B9: Inverter output current feedforward (direct variable, replaces CAN) *
     * Anticipates DC bus load from inverter output; vin_dq_V.d uses previous  *
     * sample (updated in Rectifier_Step which runs after VdcStep).             */
    if(p->dc_ff_gain > 0.0f)
    {
        float vin_d = p->vin_dq_V.d;
        if(vin_d < 50.0f) { vin_d = 50.0f; }  /* Guard divide-by-zero / low Vin */
        float id_ff_A = g_inv.filt_iout_pos_d * p->dc_ff_gain
                        * GRID_VOLTAGE_PEAK_V / vin_d;
        p->id_ref_A += id_ff_A;
    }

    /* Clamp id_ref to walk-in limit (positive current only on startup)        */
    if(p->id_ref_A > p->id_walkin_limit_A)
    {
        p->id_ref_A = p->id_walkin_limit_A;
    }
}

/* ============================================================================
 * Rectifier_SetVdcRef()
 * ========================================================================== */
void Rectifier_SetVdcRef(RectifierCtrl_t *p, float vdc_ref_V)
{
    if(vdc_ref_V >= (float)DC_BUS_MIN_V && vdc_ref_V <= (float)DC_BUS_MAX_V)
    {
        p->vdc_ref_V = vdc_ref_V;
    }
}

/* ============================================================================
 * Rectifier_DetectGridNominal()
 * 50/60 Hz auto-sensing. By the time this is called, input_ok's frequency-
 * window check (p->input_freq_min_hz/max_hz, see Rectifier_Init()) has
 * already held true for the sequencer's grid-qualify duration, so
 * p->spll_freq_hz is a settled estimate. 55 Hz is the midpoint between the
 * two standards. Snaps to a tight +-1 Hz window unless the technician has
 * already set a custom window via Modbus (input_freq_window_custom).
 * ========================================================================== */
void Rectifier_DetectGridNominal(RectifierCtrl_t *p)
{
    float nom = (p->spll_freq_hz >= 55.0f) ? 60.0f : 50.0f;
    p->grid_freq_nom_hz = nom;

    if(!p->input_freq_window_custom)
    {
        p->input_freq_min_hz = nom - 1.0f;
        p->input_freq_max_hz = nom + 1.0f;
    }
}

void Rectifier_ApplyParams(RectifierCtrl_t *p,
                           const volatile Cpu2ToCpu1_t *par)
{
    if(par->rect_dc_voltage_ref_V >= (float)DC_BUS_MIN_V &&
       par->rect_dc_voltage_ref_V <= (float)DC_BUS_MAX_V)
    {
        p->vdc_ref_V = par->rect_dc_voltage_ref_V;
    }
    if(par->rect_g_vff > 0.0f)             { p->vff_target = par->rect_g_vff; } /* B4: ramp to new target */
    if(par->rect_g_hc > 0.0f)              { p->harm_gain = par->rect_g_hc; }
    if(par->rect_g_recc > 0.0f)            { p->ctrl_gain = par->rect_g_recc; }
    if(par->rect_g_iz > 0.0f)              { p->zero_seq_gain = par->rect_g_iz; }
    if(par->rect_curr_ref_limit_A > 0.0f)  { p->curr_ref_limit_A = par->rect_curr_ref_limit_A; }
    if(par->rect_rated_current_A > 0.0f)   { p->rated_current_A = par->rect_rated_current_A; }
    if(par->rect_power_import_kW > 0.0f)   { p->power_import_limit_kW = par->rect_power_import_kW; }
    if(par->rect_power_export_kW > 0.0f)   { p->power_export_limit_kW = par->rect_power_export_kW; }
    if(par->rect_rev_pwr_thresh_kW > 0.0f) { p->rev_pwr_thresh_kW = par->rect_rev_pwr_thresh_kW; }
    if(par->rect_rev_pwr_trip_ms > 0U)     { p->rev_pwr_trip_ms = par->rect_rev_pwr_trip_ms; }
    if(par->rect_walk_in_time_ms > 0U)     { p->walkin_time_ms = par->rect_walk_in_time_ms; }
    if(par->rect_oc_delay_ms > 0U)         { p->oc_delay_ms = par->rect_oc_delay_ms; }
    if(par->input_uv_V > 0.0f)             { p->input_uv_V = par->input_uv_V; }
    if(par->input_ov_V > 0.0f)             { p->input_ov_V = par->input_ov_V; }
    if(par->input_freq_min_hz > 0.0f)
    {
        p->input_freq_min_hz = par->input_freq_min_hz;
        p->input_freq_window_custom = 1U;  /* Technician override -- stop
                                             * auto-detection from touching it */
    }
    if(par->input_freq_max_hz > 0.0f)
    {
        p->input_freq_max_hz = par->input_freq_max_hz;
        p->input_freq_window_custom = 1U;
    }
    if(par->input_ok_V > 0.0f)             { p->input_ok_V = par->input_ok_V; }
    if(par->input_ok_delay_ms > 0U)        { p->input_ok_delay_ms = par->input_ok_delay_ms; }
    if(par->input_fail_delay_ms > 0U)      { p->input_fail_delay_ms = par->input_fail_delay_ms; }
    /* par->fast_mains_fail_V/fast_mains_fail_delay_ms/fast_mains_ov_V are no
     * longer consumed here -- that detection moved to CPU2's
     * protection_logic.c (see the comment above the removed fast-fail
     * blocks in this file). CPU2 still relays these 3 fields (harmless,
     * just unused on this end now). */
    p->harm_enable = par->rect_harm_enable & HARM_ENABLE_MASK_DEFAULT;

    /* test_mode: unconditional -- 0 is a valid, meaningful value, unlike
     * the ">0 means apply" params above. See RectifierCtrl_t's own
     * comment (ups_control.h) and Rectifier_Step()/BuckBoost_Step(). */
    p->test_mode = par->rect_test_mode;
    p->open_loop = par->rect_open_loop;

    /* --- E_mu: Uniform ADALINE learning rate for all harmonic orders ------ */
    if(par->rect_harm_mu > 0.0f && par->rect_harm_mu < 1.0f)
    {
        uint16_t i;
        for(i = 0U; i < HARM_NUM_ORDERS; i++)
        {
            p->harm_r[i].mu = par->rect_harm_mu;
            p->harm_y[i].mu = par->rect_harm_mu;
            p->harm_b[i].mu = par->rect_harm_mu;
        }
    }

    if(par->ip_i_pos_id_kp > 0.0f) { p->id_pi.kp = par->ip_i_pos_id_kp; }
    if(par->ip_i_pos_id_ki > 0.0f) { p->id_pi.ki = par->ip_i_pos_id_ki; }
    if(par->ip_i_pos_id_out_min || par->ip_i_pos_id_out_max)
    {
        p->id_pi.out_min = par->ip_i_pos_id_out_min;
        p->id_pi.out_max = par->ip_i_pos_id_out_max;
    }
    if(par->ip_i_pos_iq_kp > 0.0f) { p->iq_pi.kp = par->ip_i_pos_iq_kp; }
    if(par->ip_i_pos_iq_ki > 0.0f) { p->iq_pi.ki = par->ip_i_pos_iq_ki; }
    if(par->ip_i_pos_iq_out_min || par->ip_i_pos_iq_out_max)
    {
        p->iq_pi.out_min = par->ip_i_pos_iq_out_min;
        p->iq_pi.out_max = par->ip_i_pos_iq_out_max;
    }
    if(par->ip_i_neg_id_kp > 0.0f) { p->id_neg_pi.kp = par->ip_i_neg_id_kp; }
    if(par->ip_i_neg_id_ki > 0.0f) { p->id_neg_pi.ki = par->ip_i_neg_id_ki; }
    if(par->ip_i_neg_id_out_min || par->ip_i_neg_id_out_max)
    {
        p->id_neg_pi.out_min = par->ip_i_neg_id_out_min;
        p->id_neg_pi.out_max = par->ip_i_neg_id_out_max;
    }
    if(par->ip_i_neg_iq_kp > 0.0f) { p->iq_neg_pi.kp = par->ip_i_neg_iq_kp; }
    if(par->ip_i_neg_iq_ki > 0.0f) { p->iq_neg_pi.ki = par->ip_i_neg_iq_ki; }
    if(par->ip_i_neg_iq_out_min || par->ip_i_neg_iq_out_max)
    {
        p->iq_neg_pi.out_min = par->ip_i_neg_iq_out_min;
        p->iq_neg_pi.out_max = par->ip_i_neg_iq_out_max;
    }
    if(par->dc_v_kp > 0.0f) { p->vdc_pi.kp = par->dc_v_kp; }
    if(par->dc_v_ki > 0.0f) { p->vdc_pi.ki = par->dc_v_ki; }
    if(par->dc_v_out_min || par->dc_v_out_max)
    {
        p->vdc_pi.out_min = par->dc_v_out_min;
        p->vdc_pi.out_max = par->dc_v_out_max;
    }

    /* rect_ss_con_on_v_V/rect_precharge_holdoff_ms used to update the
     * rectifier precharge sequencer's config here -- that sequencer is now
     * CPU2-side (rect_sequencer.c there) and reads its own Modbus-held
     * ss_con_on_v/precharge_holdoff_dly directly, no relay needed. */
}

/* ============================================================================
 * Rectifier_Enable() / Rectifier_Disable()
 * ========================================================================== */
void Rectifier_Enable(RectifierCtrl_t *p)
{
    p->id_walkin_limit_A = 0.0f;  /* Reset walk-in ramp on each enable        */
    p->iin_filt_d        = 0.0f;  /* Reset EMAVG filter state                 */
    p->iin_filt_q        = 0.0f;
    p->vdc_prev_V        = p->vdc_meas_V;  /* B1: prevent derivative spike    */
    p->dvdt_ff           = 0.0f;           /* B1: clear feedforward state      */
    p->input_phase_rev_count = 0;          /* D3: reset phase reversal counter */
    p->input_phase_reversed  = 0U;         /* D3: clear phase reversal flag    */
    p->enabled = 1U;
    /* Reference UPS_Rect_P65x REC_ON_PIN polarity: high enables the
     * external PWM gate, low blocks it. */
    GPIO_writePin(RECT_BLOCK, 1U);
    PWM_EnableRectifier();
}

void Rectifier_Disable(RectifierCtrl_t *p)
{
    p->enabled = 0U;
    p->input_ok = 0U;
    p->active_power_kW = 0.0f;
    PWM_DisableRectifier();
    GPIO_writePin(RECT_BLOCK, 0U);   /* Disable external PWM gate (pin112) */
    /* Reset integrators */
    p->id_pi.integrator = 0.0f;
    p->iq_pi.integrator = 0.0f;
    p->vdc_pi.integrator = 0.0f;
}
