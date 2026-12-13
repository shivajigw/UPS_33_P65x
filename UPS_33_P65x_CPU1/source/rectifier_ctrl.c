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

/* UPS_Rect_P65x user_settings.h: #define SYNC_ANGLE (0.02f*PI*2.0f) -- a
 * fixed angle advance/retard applied ONLY to the modulation-generating
 * inverse Park (ref's sine_new/cosine_new, isr.h's New_Angle), not to any
 * feedback DQ transform. Ported as the identical literal value: it isn't
 * derived from any Ts formula in ref's own source, so there's no Ts-
 * dependent rescaling to carry over here. */
#define SYNC_ANGLE (0.02f * TWO_PI_F)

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

/* Converts a millisecond delay into a tick count for the Fsw-rate counters
 * in Rectifier_SenseGrid() (sync_ok_count/input_ok_count/input_fail_count).
 * Previously used SAMP_FREQ_DEFAULT_HZ (2xFsw, the full double-update ISR
 * rate) -- but Rectifier_SenseGrid() is only called once per Fsw cycle
 * (s_rect_div halves the ISR rate in main_cpu1.c), so every one of these
 * ms-based delays took ~2x as long in real time as configured (e.g. a
 * configured 1000 ms sync_ok confirm took ~2 s). Uses the LIVE Fsw (not a
 * compiled default) via EPWM_getTimeBasePeriod, matching the ts_sw pattern
 * already used elsewhere in this file (Rectifier_VdcStep, Rectifier_
 * RescaleGains) -- so a runtime PWM_SetRectifierTiming() change is
 * reflected immediately, not just at the compiled default rate. */
static uint32_t RectMsToTicks(uint16_t delay_ms)
{
    uint32_t ticks;
    float ts_sw;
    if(delay_ms == 0U) { return 1UL; }
    ts_sw = 2.0f * (float)EPWM_getTimeBasePeriod(EPWM1_BASE) / (float)CPU_FREQ_HZ;
    ticks = (uint32_t)(((float)delay_ms / 1000.0f) / ts_sw);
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
    /* B1: ref's K_DVDT_FF defaults to 100.0 (active from boot, not disabled)
     * -- applied here to dvBus_dt_pu at ref's own 2xFsw loop rate. Our
     * Rectifier_VdcStep() runs at 1xFsw (half ref's rate, s_rect_div in
     * main_cpu1.c), so dvBus_dt_pu per our sample is ~2x ref's per-sample
     * delta for the same real-world dV/dt; gain halved to match ref's
     * intended feedforward strength, same reasoning as the PI ki rescale
     * above. */
    p->dvdt_ff_gain    = 50.0f;
    /* Ref's VBUS_DVDT_DEADBAND = 0.02 pu * DCBUS_POS_FULLSCALE_V(630V) = 12.6 V */
    p->vbus_dvdt_deadband_V = 12.6f;
    /* Ref: GHC = -(G_HC*0.01f) -- stored negative (see Rectifier_
     * ApplyParams()'s rect_g_hc comment). Default register value gives
     * ref's GHC ~ -1.0, so the compiled default here matches that sign,
     * not +1.0. */
    p->harm_gain       = -1.0f;
    p->zero_seq_gain   = 0.0f;
    /* B9: ref's dc_ff_gain defaults to 1.0 (active from boot via CAN); this
     * was left at the struct-zero default (0.0, feedforward silently off)
     * before -- matches ref now. */
    p->dc_ff_gain      = 1.0f;
    p->curr_ref_limit_A = (float)OC_INPUT_TRIP_A;
    p->rated_current_A = (float)UPS_RATED_CURRENT_A;
    p->power_import_limit_kW = (float)UPS_RATED_POWER_KVA;
    p->power_export_limit_kW = 3.3f;
    p->rev_pwr_thresh_kW = 3.3f;
    p->rev_pwr_trip_ms = 500U;
    p->walkin_time_ms  = 200U;
    p->oc_delay_ms     = 50U;
    /* Compiled fallback matches the previous fixed RECT_BRIDGE_CURR_FULLSCALE_A
     * constant -- unchanged behavior until recalibrated via Modbus for this
     * board's actual current transducer rating. */
    p->bridge_curr_fullscale_A = RECT_BRIDGE_CURR_FULLSCALE_A;
    p->input_v_fullscale_V = INPUT_VOLT_FULLSCALE_V;
    p->dc_v_fullscale_V    = DCBUS_POS_FULLSCALE_V;
    p->vdc_vin_ratio   = 1.35f;   /* Diode bridge ratio: Vdc ≈ 1.35 × VLL    */

    /* DC bus voltage outer PI, and both current PIs below: kp is ref's
     * UPS_Rect_P65x value as-is (not Ts-dependent). ki is ref's value
     * doubled -- ref runs its control ISR at 2x the switching frequency
     * (ISR1_FREQUENCY_HZ = PWM_SWITCHING_FREQ_HZ * 2, both sides deployed
     * at 5250 Hz), while Rectifier_Step() here runs at exactly 1x Fsw
     * (s_rect_div in main_cpu1.c halves the call rate in double-update
     * mode specifically to hold this). Half the update rate means twice
     * the Ts, so ki must double to preserve ref's tuned integral
     * bandwidth: ki_ours = ki_ref * (Ts_ours / Ts_ref) = ki_ref * 2.
     * Ref's active GV_PI_KI is 0.01 (app_settings.h) -- a stale, long
     * commented-out 0.004 sits next to it in ref's own source, which is
     * what this file's ki=0.004 had been carried over from before. */
    p->vdc_pi.kp      = 1.3f;
    p->vdc_pi.ki      = 0.02f;   /* ref GV_PI_KI 0.01 x 2 */
    p->vdc_pi.out_min = -0.97f;
    p->vdc_pi.out_max =  0.97f;

    /* Walk-in limiter: reset to 0 on init; ramps up in Rectifier_VdcStep() */
    p->id_walkin_limit_A = 0.0f;

    /* Active damping gain: bridge current × ginvc injected into modulation   */
    p->ginvc = RECT_DAMPING_GAIN;

    /* NPC midpoint-balance PI (ref's gv_mid_control, app_settings.h
     * GV_MID_PI_KP/KI/MAX/MIN = 0.2 / 0.003 / ±0.025). ki doubled vs ref's
     * 0.003, same Fsw-vs-2xFsw reasoning as every other ki in this file. */
    p->mid_pi.kp      = 0.2f;
    p->mid_pi.ki      = 0.006f;   /* ref GV_MID_PI_KI 0.003 x 2 */
    p->mid_pi.out_min = -0.025f;
    p->mid_pi.out_max =  0.025f;

    /* d-axis current PI (active power). ki doubled vs ref's GI_PI_KI=0.01,
     * same reasoning as vdc_pi above. */
    p->id_pi.kp      = 0.6f;
    p->id_pi.ki      = 0.02f;   /* ref GI_PI_KI 0.01 x 2 */
    p->id_pi.out_min = -0.6f;
    p->id_pi.out_max =  0.6f;

    /* q-axis current PI (reactive power, unity PF target) */
    p->iq_pi.kp      = 0.6f;
    p->iq_pi.ki      = 0.02f;   /* ref GI_PI_KI 0.01 x 2 */
    p->iq_pi.out_min = -0.8f;
    p->iq_pi.out_max =  0.8f;
    /* Negative-sequence d/q current PI. ki doubled vs ref's GI_N_PI_KI=0.003. */
    p->id_neg_pi.kp = 0.3f;  p->id_neg_pi.ki = 0.006f;   /* ref GI_N_PI_KI 0.003 x 2 */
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
    p->spll_freq_hz_filt = GRID_FREQ_NOM_HZ;  /* Avoid ramping from 0 at boot */

    /* ADALINE harmonic current compensator slots — active: 3,5,7,11,13.
     * lim_vals: per-order weight clamp, matching UPS_Rect_P65x's
     * harmonic_controller() call-site limits for orders 3,5,7 (0.5,0.3,0.2);
     * orders 9/11/13 aren't in ref so they reuse the 7th-order limit as a
     * conservative floor.                                                   */
    uint16_t orders[HARM_NUM_ORDERS]   = {3U, 5U, 7U, 9U, 11U, 13U};
    float    lim_vals[HARM_NUM_ORDERS] = {0.5f, 0.3f, 0.2f, 0.2f, 0.2f, 0.2f};
    uint32_t i;
    for(i = 0U; i < HARM_NUM_ORDERS; i++)
    {
        /* mu=0.03 matches ref's hardcoded ANN_PHx_{3,5,7}.gain (set every
         * tick in run_control_loops(), not Modbus-settable there) -- this
         * port's mu was 0.1, tuned (apparently) against an amps-scale
         * error signal; now that the input is pu-scale (matching ref, see
         * Rectifier_AdaptiveStep()), ref's own gain value is the correct
         * starting point. Still Modbus-tunable via rect_harm_mu. */
        p->harm_r[i].order = orders[i];  p->harm_r[i].mu = 0.03f;  p->harm_r[i].lim = lim_vals[i];
        p->harm_r[i].W_sin = 0.0f;       p->harm_r[i].W_cos = 0.0f;
        p->harm_y[i].order = orders[i];  p->harm_y[i].mu = 0.03f;  p->harm_y[i].lim = lim_vals[i];
        p->harm_y[i].W_sin = 0.0f;       p->harm_y[i].W_cos = 0.0f;
        p->harm_b[i].order = orders[i];  p->harm_b[i].mu = 0.03f;  p->harm_b[i].lim = lim_vals[i];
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
    p->mid_pi.ki    *= ratio;

    /* dvdt_ff_gain multiplies a per-sample volts delta (dvBus_dt), which
     * itself scales UP with Ts for the same real-world dV/dt rate -- the
     * opposite direction from ki above, so this divides by ratio instead
     * of multiplying, to keep the feedforward's real-world strength
     * constant across any Fsw. */
    p->dvdt_ff_gain /= ratio;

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
    /* beta must end up as (2/3)*(sqrt(3)/2)*(b-c) = (b-c)/sqrt(3) -- matching
     * ABC_To_DQ_Pos_Rect/ABC_To_DQ_Neg_Rect's own (already-correct) Clarke
     * transform above in this file. The previous "(2/3)*(inv_sqrt3*(b-c))*
     * 1.7320508f" had inv_sqrt3 (1/sqrt3) and 1.7320508 (sqrt3) cancel each
     * other out exactly, silently collapsing it to (2/3)*(b-c) -- ~15.5%
     * too large relative to alpha, so sqrt(alpha^2+beta^2) (input_peak_V)
     * stopped being the constant peak magnitude a correctly-scaled Clarke
     * pair gives for a balanced sinusoid and oscillated at 2x line
     * frequency instead -- corrupting vdc_variable_mode's DC bus tracking
     * and the input UV/OV window checks that read input_peak_V. */
    p->vin_ab_V.alpha = (2.0f/3.0f)*(p->vin_V.a - 0.5f*p->vin_V.b - 0.5f*p->vin_V.c);
    p->vin_ab_V.beta  = (p->vin_V.b - p->vin_V.c) * 0.57735027f;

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
    /* Filtered copy for grid_locked/DetectGridNominal() -- see field
     * comment in ups_control.h. Same 0.99/0.01 EMA as filtered_pll_q. */
    p->spll_freq_hz_filt = (p->spll_freq_hz_filt - p->spll_freq_hz) * 0.99f + p->spll_freq_hz;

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

    /* Modulation angle sync correction -- matches ref's New_Angle = Reverse_
     * phase ? (angleSPLL_radians - SYNC_ANGLE) : (angleSPLL_radians + SYNC_
     * ANGLE), then sine_new/cosine_new from that. Only the final inverse-
     * Park that builds mod_r/y/b uses this; every other DQ transform above
     * stays on the raw spll_sin/spll_cos. */
    {
        float mod_angle = (p->input_phase_reversed != 0U) ?
                           (p->spll_angle - SYNC_ANGLE) : (p->spll_angle + SYNC_ANGLE);
        if(mod_angle < 0.0f)     { mod_angle += TWO_PI_F; }
        if(mod_angle > TWO_PI_F) { mod_angle -= TWO_PI_F; }
        p->mod_sin = sinf(mod_angle);
        p->mod_cos = cosf(mod_angle);
    }

    /* Lock detection is parameterised through the acceptable input window.
     * Uses the filtered frequency (see field comment) -- the raw value is
     * noisy enough tick-to-tick to flap grid_locked even with a genuinely
     * good lock. */
    p->grid_locked = ((p->spll_freq_hz_filt >= p->input_freq_min_hz) &&
                      (p->spll_freq_hz_filt <= p->input_freq_max_hz)) ? 1U : 0U;

    /* -------------------------------------------------------------------
     * Step 3: Variable DC bus reference tracking
     * ------------------------------------------------------------------ */
    if(p->vdc_variable_mode)
    {
        /* Compute input voltage peak from αβ magnitude */
        float vin_peak = sqrtf(p->vin_ab_V.alpha * p->vin_ab_V.alpha +
                               p->vin_ab_V.beta  * p->vin_ab_V.beta);
        float vdc_variable = p->vdc_vin_ratio * vin_peak;
        /* Clamp to allowed range -- DC_BUS_MIN_V doesn't apply in test_mode,
         * same reasoning as the Modbus setpoint clamp in ApplyParams(): lets
         * this tracking mode follow AC voltage all the way down while
         * bench-testing from a variac. DC_BUS_MAX_V stays a hard ceiling. */
        if((vdc_variable < (float)DC_BUS_MIN_V) && (p->test_mode != 1U))
        {
            vdc_variable = (float)DC_BUS_MIN_V;
        }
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
     * Step 4: Clarke + Park on input current (kept for active_power_kW --
     * ref's own activePower_pu uses the RAW iInput_dq0_pos, not the
     * filtered/bridge-sourced variable below) and on bridge current, then
     * EMAVG filter the bridge current for the current loop.
     * EMAVG: filtered += 0.1 × (raw − filtered)
     * At Fsw=8kHz: BW ≈ 0.1×8000/(2π) ≈ 127 Hz — attenuates switching ripple.
     * ------------------------------------------------------------------ */
    p->iin_ab_A.alpha = (2.0f/3.0f)*(p->iin_A.a - 0.5f*p->iin_A.b - 0.5f*p->iin_A.c);
    p->iin_ab_A.beta  = (p->iin_A.b - p->iin_A.c) * inv_sqrt3;

    ABC_To_DQ_Pos_Rect(&p->iin_A, p->spll_sin, p->spll_cos, &p->iin_dq_A);
    ABC_To_DQ_Neg_Rect(&p->vin_V, p->spll_sin, p->spll_cos, &p->vin_dq_neg_V);

    /* Current-loop feedback: ref's isr.h filterAndCheckForBusOverVoltage()
     * assigns filtered_iInput_pos_d/q (the variable gi_id_out/gi_iq_out
     * actually run against) FROM iRec_dq0_pos/neg -- bridge current, not
     * iInput_dq0_pos/neg -- despite the misleading "iInput" name, with
     * ref's own "//iRec_dq0_pos" comment confirming this is deliberate.
     * This port previously fed the main loop from iin_dq_A (true grid
     * input current) instead -- bridge current has fundamentally
     * different dynamics (direct switching-node current, not filtered
     * through the line inductor), so tuning/stability assumptions built
     * against the wrong one would be wrong. Renamed to ibridge_* (not
     * iin_*) specifically so this port doesn't repeat ref's own
     * confusing naming mistake. neg-sequence coefficient matches ref's
     * 0.995 (15 ms filter) in that same function, not the pos-sequence
     * 0.9 this port had been using for both. */
    ABC_To_DQ_Pos_Rect(&p->ibridge_A, p->spll_sin, p->spll_cos, &p->ibridge_dq_A);
    ABC_To_DQ_Neg_Rect(&p->ibridge_A, p->spll_sin, p->spll_cos, &p->ibridge_dq_neg_A);

    /* Hardware CBC/CMPSS is already correctly per-phase isolated at the
     * EPWM/XBAR level (R->TRIPIN1/CMPSS8, Y->TRIPIN6/CMPSS2, B->TRIPIN7/
     * CMPSS10, pwm_setup.c) -- a cycle-by-cycle trip on one phase forces
     * only that phase's own two EPWM modules. But the CURRENT CONTROL
     * LOOP is dq-domain: ibridge_A.a/b/c all feed the SAME Clarke/Park
     * transform into one shared id/iq, and mod_dq gets inverse-transformed
     * back out to ALL THREE phases below -- so a momentarily-abnormal
     * reading on just the tripped phase (its bridge current during the
     * forced-off window isn't representative of normal operation) would
     * otherwise propagate into the other two phases' modulation through
     * that shared transform, even though the hardware itself never
     * touched their gates. Freeze the shared filtered feedback for this
     * one tick -- reuse the previous value instead of blending in this
     * tick's reading -- whenever any rectifier phase's own CBC flag is
     * currently set, so the corrupted sample never enters the loop that
     * feeds all three phases. Self-clears automatically next tick once
     * the hardware's own CBC pulse-clear (at counter zero) has run. */
    if(!((EPWM_getTripZoneFlagStatus(EPWM1_BASE)  & EPWM_TZ_FLAG_DCAEVT2) ||
         (EPWM_getTripZoneFlagStatus(EPWM2_BASE)  & EPWM_TZ_FLAG_DCAEVT2) ||
         (EPWM_getTripZoneFlagStatus(EPWM3_BASE)  & EPWM_TZ_FLAG_DCAEVT2) ||
         (EPWM_getTripZoneFlagStatus(EPWM4_BASE)  & EPWM_TZ_FLAG_DCAEVT2) ||
         (EPWM_getTripZoneFlagStatus(EPWM5_BASE)  & EPWM_TZ_FLAG_DCAEVT2) ||
         (EPWM_getTripZoneFlagStatus(EPWM14_BASE) & EPWM_TZ_FLAG_DCAEVT2)))
    {
        p->ibridge_filt_d += 0.1f * (p->ibridge_dq_A.d - p->ibridge_filt_d);
        p->ibridge_filt_q += 0.1f * (p->ibridge_dq_A.q - p->ibridge_filt_q);
        p->ibridge_neg_filt_d += 0.005f * (p->ibridge_dq_neg_A.d - p->ibridge_neg_filt_d);
        p->ibridge_neg_filt_q += 0.005f * (p->ibridge_dq_neg_A.q - p->ibridge_neg_filt_q);
    }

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

        /* Mirrors Rectifier_VdcStep()'s own id_ref_A=0 clamp when disabled.
         * Step()/AdaptiveStep() now run every Fsw tick unconditionally (see
         * main_cpu1.c) so the control loop keeps tracking continuously
         * through a fault/disable instead of freezing mod_r/y/b at
         * whatever they were the instant of the trip -- matching ref's
         * run_control_loops(), which also runs unconditionally and relies
         * on the walk-in/current-limit references (not a frozen loop) to
         * keep the output safe. id_ref_A already gets this treatment in
         * VdcStep(); iq_ref_A needs the same here since it is computed in
         * this function, not there. */
        if(!p->enabled) { p->iq_ref_A = 0.0f; }
    }

    p->id_neg_ref_A = 0.0f;
    p->iq_neg_ref_A = 0.0f;

    /* Feedback is bridge current (ibridge_filt_d/q), not input current --
     * see Step 4 above. Kept the same INPUT_CURR_FULLSCALE_A pu base ref
     * itself uses here (ref doesn't rescale when its filtered_iInput_pos_d
     * is actually iRec-sourced either -- same Kp/Ki, same clamp constants,
     * regardless of which raw channel feeds it), so the already ref-
     * matched id_pi/iq_pi/id_neg_pi/iq_neg_pi gains stay valid unchanged. */
    float id_err = (p->id_ref_A - p->ibridge_filt_d) / (float)INPUT_CURR_FULLSCALE_A;
    float iq_err = (p->iq_ref_A - p->ibridge_filt_q) / (float)INPUT_CURR_FULLSCALE_A;
    float id_neg_err = (p->id_neg_ref_A - p->ibridge_neg_filt_d) / (float)INPUT_CURR_FULLSCALE_A;
    float iq_neg_err = (p->iq_neg_ref_A - p->ibridge_neg_filt_q) / (float)INPUT_CURR_FULLSCALE_A;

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

    /* Feed-forward voltage. Ref's isr.h:
     *   filtered_vInput_pos_d = EMAVG_MACRO(vInput_dq0_pos.d, ..., 0.98); // 4 ms
     *   vdInv_pu = gi_id_out - filtered_vInput_pos_d*GVFF;
     * -- a FIXED-scale relationship (GVFF alone), no division by the live
     * bus voltage anywhere. This port previously divided by
     * (vdc_meas_V*0.5f) every tick -- since ref's own "pu" is relative to
     * a FIXED calibration constant (VINPUT_MAX_SENSE_VOLTS), not a live
     * measurement, dividing by the live vdc_meas_V instead doesn't
     * reproduce that: it makes the feedforward's effective strength
     * change with the bus voltage itself (weaker as the bus sags,
     * stronger as it rises), continuously moving the baseline id_pi has
     * to trim around instead of giving it the fixed one ref's tuning
     * (e.g. GVFF~1.8, id_pi +-0.6) assumes. Fixed by filtering vin_dq_V.d/q
     * the same way ref does (matching filtered_vInput_pos_d/q exactly)
     * and dividing by a FIXED nominal half-bus voltage (DC_BUS_NOM_V*0.5)
     * instead of the live measurement -- this port's equivalent of ref's
     * fixed calibration-constant pu base, since this file works in
     * physical volts rather than ref's raw-ADC pu throughout. */
    p->filtered_vin_pos_d_V += 0.02f * (p->vin_dq_V.d - p->filtered_vin_pos_d_V);
    p->filtered_vin_pos_q_V += 0.02f * (p->vin_dq_V.q - p->filtered_vin_pos_q_V);
    p->ff_vd_V = p->vff_gain * (p->filtered_vin_pos_d_V / (0.5f * (float)DC_BUS_NOM_V));
    p->ff_vq_V = p->vff_gain * (p->filtered_vin_pos_q_V / (0.5f * (float)DC_BUS_NOM_V));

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
        /* Ref's isr.h: vdInv_pu = gi_id_out - filtered_vInput_pos_d*GVFF
         * (subtracted) -- NOT added. ff_vd_V/ff_vq_V are the dominant term
         * here (vff_gain defaults to 1.0, PI output is the small trim), so
         * the sign of this term sets the overall phase of the bridge
         * reference relative to the sensed grid voltage: with the SAME
         * forward-Park convention confirmed matching ref's ABC_DQ0_POS_run
         * exactly (d = alpha*cos + beta*sin) and the SAME inverse-Park
         * convention matching ref's DQ0_ABC_run exactly, adding this term
         * instead of subtracting it flips the bridge reference's dominant
         * component to the opposite sign of the sensed grid voltage --
         * i.e. the modulation comes out 180 deg phase-shifted from ref's. */
        /* No gain multiplies gi_id_out/gi_iq_out/gi_n_id_out/gi_n_iq_out in
         * ref's run_control_loops() -- vdInv_pu = gi_id_out - filtered_
         * vInput_pos_d*GVFF, vdInv_n_pu = gi_n_id_out, used as-is. This
         * port previously scaled all four PI outputs by ctrl_gain (fed
         * from Modbus rect_g_recc/"G_RecC") -- but ref's G_RecC doesn't
         * feed any such scaler on the rectifier board; it feeds GINVC (see
         * the ginvc assignment in Rectifier_ApplyParams()) -- confirmed via
         * RecAdvSetting.c: "GINVC = Repu.Rexps.G_RecC*0.01f". ref reuses
         * the identical GINVC variable name on both the rectifier and
         * inverter boards (fed from G_RecC and G_InvC respectively) only
         * because they're separate single-board projects with no risk of
         * collision -- in this merged port, G_RecC's actual role (the
         * bridge-current active-damping gain) stays with ginvc. */
        p->mod_dq.d = PI_Step(&p->id_pi, id_err) - p->ff_vd_V;
        p->mod_dq.q = PI_Step(&p->iq_pi, iq_err) - p->ff_vq_V;
        p->mod_neg_dq.d = PI_Step(&p->id_neg_pi, id_neg_err);
        p->mod_neg_dq.q = PI_Step(&p->iq_neg_pi, iq_neg_err);

        /* TEMPORARY DIAGNOSTIC (remove once the 3-phase imbalance is root-
         * caused): still run id_neg_pi/iq_neg_pi above so their integrators
         * don't go stale, but don't let the result reach the modulation --
         * isolates whether the negative-sequence injection is the source of
         * the unequal-amplitude/non-120 deg output seen in closed loop. */
        p->mod_neg_dq.d = 0.0f;
        p->mod_neg_dq.q = 0.0f;
    }
    /* Matches ref's activePower_pu = vInput_dq0_pos.d*iInput_dq0_pos.d + ...
     * -- the RAW (unfiltered) input-current Park output, not a filtered
     * value, and genuinely iInput (grid current), not iRec (bridge). */
    p->active_power_kW = 0.0015f *
        ((p->vin_dq_V.d * p->iin_dq_A.d) + (p->vin_dq_V.q * p->iin_dq_A.q));

    /* NPC midpoint (DC bus pos/neg) balance -- ref's gv_mid_control PI on
     * Delta_V_Mid_sensed_pu_AVG (20 ms EMAVG of vBus_Pos_pu - vBus_Neg_pu),
     * target 0, output injected as a common-mode term below.
     * Rectifier_Step()/AdaptiveStep() now run every tick regardless of
     * p->enabled (main_cpu1.c), matching ref's run_control_loops() -- but
     * ref's OWN gating for this specific term is NOT "function is called",
     * nor even REC_PWM_ON: it's the SEPARATE, slower Rectifier_ON walked-in
     * flag (isr.h:1150-1160, set only once DC_Vref finishes its ~3 s ramp
     * in Rectifier_VdcStep() -- see rect_fully_on there). While
     * !Rectifier_ON (which covers BOTH "PWM off" AND "PWM on but still
     * walking in"), ref forces gOffset=0, duty_0_pu=0, AND resets
     * gv_mid_control.i10=0.0f every tick, handing the common-mode role to
     * the buck-boost stage's own gOffset_BB instead. Mirror that exactly:
     * compute normally once fully on; until then, force duty_0_pu and the
     * PI's integrator to 0 so neither can sit on a stale/stray value that
     * would otherwise go live, nor inject a full-strength correction for
     * whatever pos/neg imbalance exists right at the moment PWM releases
     * (before the rectifier's own switching has had any chance to settle
     * it) -- the precise condition most likely to bias one leg's output
     * immediately after pulse-release. */
    if(p->rect_fully_on)
    {
        float mid_err_pu_raw = (g_adc_shadow.vdc_pos_V - g_adc_shadow.vdc_neg_V) /
                               p->dc_v_fullscale_V;
        p->dc_mid_err_pu_filt += 0.004f * (mid_err_pu_raw - p->dc_mid_err_pu_filt);
        p->duty_0_pu = PI_Step(&p->mid_pi, p->dc_mid_err_pu_filt);
    }
    else
    {
        p->duty_0_pu = 0.0f;
        p->mid_pi.integrator = 0.0f;
    }

    /* -------------------------------------------------------------------
     * Step 6: Inverse Park → αβ modulation
     * ------------------------------------------------------------------ */
    DQ_PosNeg_To_ABC_Rect(&p->mod_dq, &p->mod_neg_dq, p->mod_sin, p->mod_cos, &p->mod_3ph);
    p->mod_r = p->mod_3ph.a;
    p->mod_y = p->mod_3ph.b;
    p->mod_b = p->mod_3ph.c;

    /* ref: gHall = -GINVC; vc_A = vRec_dq0.a + iRec_A_sensed_pu*gHall --
     * GINVC/ginvc stored positive (Rectifier_Init()/ApplyParams()), negated
     * here at the point of use, matching ref's structure exactly.
     *
     * iRec_A_sensed_pu is PU (ref's ADC scale normalizes every channel to
     * ~[-1,1] at full scale), NOT raw amps -- this port's p->ibridge_A is
     * physical amps (up to +-bridge_curr_fullscale_A, e.g. 300). Dividing
     * here to match ref's actual pu-based formula: without it, ginvc's
     * now-Modbus-settable range (0..<1.0, matching ref's own G_RecC<100
     * ceiling, meant to multiply a +-1 pu value) instead multiplies a
     * value up to 300x larger -- e.g. ginvc=0.5 * 150 A = 75, over 150x
     * past the +-0.96 duty clamp, saturating the modulation solid (seen
     * on the bench as the inner/clamp devices going fully on/off instead
     * of PWM-switching). The old compiled default (0.003) was a hand-
     * tuned compensation for that missing division, no longer needed or
     * correct now that the division is explicit -- see Rectifier_Init()'s
     * comment on the new default. */
    float ibridge_pu_fullscale = (p->bridge_curr_fullscale_A > 0.0f) ?
                                  p->bridge_curr_fullscale_A : 1.0f;
    p->mod_r -= p->ginvc * (p->ibridge_A.a / ibridge_pu_fullscale);
    p->mod_y -= p->ginvc * (p->ibridge_A.b / ibridge_pu_fullscale);
    p->mod_b -= p->ginvc * (p->ibridge_A.c / ibridge_pu_fullscale);

    /* Common-mode midpoint-balance injection -- ref's "- duty_0_pu*gOffset"
     * on vc_A/B/C, gOffset=0.5 while Rectifier_ON else 0.0 (isr.h:1151-1155).
     * duty_0_pu is already forced to 0 above while !rect_fully_on, so the
     * fixed 0.5f here is safe either way; kept as a literal rather than
     * adding a redundant second rect_fully_on check for the same
     * already-zeroed value. */
    p->mod_r -= p->duty_0_pu * 0.5f;
    p->mod_y -= p->duty_0_pu * 0.5f;
    p->mod_b -= p->duty_0_pu * 0.5f;

    /* ADALINE harmonic correction -- ref adds "+ harmonics*GHC" into vc_A/
     * B/C at this same point, before the gPL filter. harm_corr_r/y/b are
     * computed by Rectifier_AdaptiveStep(), now called BEFORE this function
     * (main_cpu1.c) specifically so the result is ready here. */
    p->mod_r += p->harm_corr_r;
    p->mod_y += p->harm_corr_y;
    p->mod_b += p->harm_corr_b;

    /* Lead/extrapolation filter -- ref's duty_A_pu = vc_A*gPL -
     * vc_A_Prev*(gPL-1.0f), gPL=2.0 (isr.h:1177-1190): one-sample linear
     * extrapolation (current + Δ since last tick) compensating the
     * one-sample computation/PWM-update delay. vc_r_prev stores the
     * PRE-extrapolation value (this tick's mod_r above), matching ref's
     * vc_A_Prev assignment order exactly. */
#define RECT_GPL 2.0f
    {
        float vc_r = p->mod_r, vc_y = p->mod_y, vc_b = p->mod_b;
        p->mod_r = vc_r * RECT_GPL - p->vc_r_prev * (RECT_GPL - 1.0f);
        p->mod_y = vc_y * RECT_GPL - p->vc_y_prev * (RECT_GPL - 1.0f);
        p->mod_b = vc_b * RECT_GPL - p->vc_b_prev * (RECT_GPL - 1.0f);
        p->vc_r_prev = vc_r;
        p->vc_y_prev = vc_y;
        p->vc_b_prev = vc_b;
    }

    /* Clamp modulation to ref's DUTY_CLAMP (±0.96, not ±1.0 -- user_settings.h
     * reserves 4% headroom) */
#define RECT_DUTY_CLAMP 0.96f
    if(p->mod_r >  RECT_DUTY_CLAMP) p->mod_r =  RECT_DUTY_CLAMP;
    if(p->mod_r < -RECT_DUTY_CLAMP) p->mod_r = -RECT_DUTY_CLAMP;
    if(p->mod_y >  RECT_DUTY_CLAMP) p->mod_y =  RECT_DUTY_CLAMP;
    if(p->mod_y < -RECT_DUTY_CLAMP) p->mod_y = -RECT_DUTY_CLAMP;
    if(p->mod_b >  RECT_DUTY_CLAMP) p->mod_b =  RECT_DUTY_CLAMP;
    if(p->mod_b < -RECT_DUTY_CLAMP) p->mod_b = -RECT_DUTY_CLAMP;

    /* -------------------------------------------------------------------
     * Step 8: Write PWM compare values (3-level NPC modulation).
     *
     * Matches ref's actual mechanism (UPS_Rect_P65x device_init.h's
     * HAL_updatePWMDuty() -- the same shared HAL function already ported
     * for the inverter, byte-identical in structure): the inactive leg is
     * disabled via an explicit Action-Qualifier continuous software force
     * (AQCSFRC = 0x09: A forced LOW, B forced HIGH), not by pinning its
     * compare value to a boundary. CMPA = TBPRD * |duty|, written to BOTH
     * legs of a pair every call -- harmless on the forced leg, whose
     * output is statically overridden regardless of its own CMPA.
     *
     * NO extra 0.5 factor here: `period` (EPWM_getTimeBasePeriod()) reads
     * back the LIVE TBPRD register, which EPWM_C
     onfigPowerLeg() already
     * programmed to the half-period value (PWM_PERIOD_CNT_DEFAULT =
     * CPU_FREQ_HZ/(2*SW_FREQ_HZ)) -- i.e. `period` IS TBPRD already, not
     * ref's raw (un-halved) PWM_PERIOD_TICKS constant. Ref's own
     * HAL_updatePWMDuty() divides THAT raw constant by 2 to arrive at the
     * same TBPRD value its setup function separately programmed
     * (PWM_PERIOD_TICKS>>1) -- both equal 12500 @ 8kHz/200MHz, matching
     * our `period`. So ref's "PWM_PERIOD_TICKS/2.0 * |duty|" and our
     * "period * |duty|" compute the IDENTICAL CMPA for the identical
     * physical TBPRD -- an extra "*0.5f" on top of our already-TBPRD
     * `period` would halve CMPA a second time, capping duty at half of
     * what |duty| should give (confirmed on the bench: duty pinned under
     * 50% regardless of how high the modulation index went). The
     * inverter's equivalent code (inverter_ctrl.c) never had this extra
     * factor -- only the rectifier did. */
    uint16_t period = EPWM_getTimeBasePeriod(EPWM1_BASE);

    float pwm_r = -p->mod_r;
    float pwm_y = -p->mod_y;
    float pwm_b = -p->mod_b;

    uint16_t duty_r_ticks = (uint16_t)((float)period * fabsf(pwm_r));
    uint16_t duty_y_ticks = (uint16_t)((float)period * fabsf(pwm_y));
    uint16_t duty_b_ticks = (uint16_t)((float)period * fabsf(pwm_b));

    /* Rectifier R phase (EPWM1: T1/T3, EPWM2: T2/T4) */
    if(pwm_r > 0.0f)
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
    if(pwm_y > 0.0f)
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
    if(pwm_b > 0.0f)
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
 * Called from ISR_EPWM1 at Fsw, BEFORE Rectifier_Step() (main_cpu1.c) so its
 * output (harm_corr_r/y/b) is ready for Step() to add into the modulation
 * before the PWM write -- it previously ran AFTER Step() and wrote p->mod_r/
 * y/b directly, which Step()'s own PWM write (same tick) had already
 * consumed, and the NEXT tick's Step() unconditionally overwrites mod_r/y/b
 * again before this function runs -- so the correction never reached PWM.
 *
 * Matches ref's harmonic_controller() call pattern exactly: fed the RAW
 * sensed phase current in per-unit (iInput_X_sensed_pu), NOT an error
 * against a reconstructed fundamental -- the per-order sin/cos correlation
 * inside the ADALINE itself extracts that harmonic from the raw signal (the
 * fundamental and other harmonics average out via orthogonality over many
 * cycles). This port previously fed amps (not pu) and pre-subtracted an
 * assumed cosine fundamental using a wrong trig identity for the Y/B phases
 * (-sin(theta+-120 deg) is not cos(theta+-120 deg) -- a different function,
 * not just a sign flip) -- neither of which matches ref.
 *
 * All three phases share the SAME base angle (p->spll_angle, matching ref's
 * single angleSPLL_radians) for a given harmonic order's trig basis.
 * ========================================================================== */
void Rectifier_AdaptiveStep(RectifierCtrl_t *p)
{
    p->harm_corr_r = 0.0f;
    p->harm_corr_y = 0.0f;
    p->harm_corr_b = 0.0f;

    /* Matches ref's explicit zeroing of ANN_PHx_N.out_sin/out_cos while
     * !Rectifier_ON (isr.h:1156-1158) -- Rectifier_ON is the SEPARATE,
     * slower walked-in flag (rect_fully_on here, set only once DC_Vref's
     * ~3 s ramp completes in Rectifier_VdcStep()), not REC_PWM_ON/
     * p->enabled. This function now runs every tick regardless of
     * p->enabled (main_cpu1.c), so without this the adaptive weights
     * (W_sin/W_cos) would keep tracking whatever error signal iin_A
     * produces while the bridge isn't switching -- line current through a
     * blocked NPC bridge with no active switching is not representative
     * of normal operation and could drive the weights somewhere that then
     * injects straight into mod_r/y/b. Suppressing this for as long as ref
     * does (through the whole walk-in, not just while PWM is fully off)
     * matters here specifically: the walk-in window is exactly when the
     * sensed current is least representative of steady-state harmonics.
     * Reset the full adaptive state (weights AND the trig-basis delay
     * registers, not just the output) for every order on every phase, not
     * just zero the final sum. */
    if(!p->rect_fully_on)
    {
        uint32_t k;
        for(k = 0U; k < HARM_NUM_ORDERS; k++)
        {
            p->harm_r[k].W_sin = 0.0f; p->harm_r[k].W_cos = 0.0f;
            p->harm_r[k].y_h   = 0.0f;
            p->harm_r[k].sin_dly[0] = 0.0f; p->harm_r[k].sin_dly[1] = 0.0f;
            p->harm_r[k].sin_dly[2] = 0.0f; p->harm_r[k].sin_dly[3] = 0.0f;
            p->harm_r[k].cos_dly[0] = 0.0f; p->harm_r[k].cos_dly[1] = 0.0f;
            p->harm_r[k].cos_dly[2] = 0.0f; p->harm_r[k].cos_dly[3] = 0.0f;

            p->harm_y[k].W_sin = 0.0f; p->harm_y[k].W_cos = 0.0f;
            p->harm_y[k].y_h   = 0.0f;
            p->harm_y[k].sin_dly[0] = 0.0f; p->harm_y[k].sin_dly[1] = 0.0f;
            p->harm_y[k].sin_dly[2] = 0.0f; p->harm_y[k].sin_dly[3] = 0.0f;
            p->harm_y[k].cos_dly[0] = 0.0f; p->harm_y[k].cos_dly[1] = 0.0f;
            p->harm_y[k].cos_dly[2] = 0.0f; p->harm_y[k].cos_dly[3] = 0.0f;

            p->harm_b[k].W_sin = 0.0f; p->harm_b[k].W_cos = 0.0f;
            p->harm_b[k].y_h   = 0.0f;
            p->harm_b[k].sin_dly[0] = 0.0f; p->harm_b[k].sin_dly[1] = 0.0f;
            p->harm_b[k].sin_dly[2] = 0.0f; p->harm_b[k].sin_dly[3] = 0.0f;
            p->harm_b[k].cos_dly[0] = 0.0f; p->harm_b[k].cos_dly[1] = 0.0f;
            p->harm_b[k].cos_dly[2] = 0.0f; p->harm_b[k].cos_dly[3] = 0.0f;
        }
        return;
    }

    if(p->open_loop) { return; }
    if((p->harm_enable & HARM_ENABLE_MASK_DEFAULT) == 0U) { return; }

    float ia_pu = p->iin_A.a / (float)INPUT_CURR_FULLSCALE_A;
    float ib_pu = p->iin_A.b / (float)INPUT_CURR_FULLSCALE_A;
    float ic_pu = p->iin_A.c / (float)INPUT_CURR_FULLSCALE_A;

    float harm_r = 0.0f, harm_y = 0.0f, harm_b = 0.0f;
    uint32_t i;
    for(i = 0U; i < HARM_NUM_ORDERS; i++)
    {
        if(p->harm_enable & (1U << i))
        {
            Adaline_Step1(&p->harm_r[i], p->spll_angle, ia_pu, &harm_r);
            Adaline_Step1(&p->harm_y[i], p->spll_angle, ib_pu, &harm_y);
            Adaline_Step1(&p->harm_b[i], p->spll_angle, ic_pu, &harm_b);
        }
    }

    /* Ref adds the harmonic output into vc_A/B/C ("+ harmonics*GHC"), not
     * subtracts -- this port previously subtracted it. Clamping now happens
     * uniformly in Rectifier_Step() alongside the damping/midpoint terms. */
    p->harm_corr_r = p->harm_gain * harm_r;
    p->harm_corr_y = p->harm_gain * harm_y;
    p->harm_corr_b = p->harm_gain * harm_b;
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
    if(!p->enabled)
    {
        p->id_ref_A = 0.0f;
        p->dvdt_ff  = 0.0f;
        /* Matches ref's sm_rec.c:754 (DC_Vref = vBus_sensed_pu) in the same
         * trip/off block that clears Rectifier_ON -- keep the walk-in
         * reference snapped to the live bus so the ramp below always
         * starts from wherever the bus actually is, never a stale value. */
        p->vdc_ref_walkin_V = g_adc_shadow.vdc_total_V;
        p->rect_fully_on    = 0U;
        return;
    }

    p->vdc_meas_V = g_adc_shadow.vdc_total_V;

    float dvBus_dt = p->vdc_meas_V - p->vdc_prev_V;
    p->vdc_prev_V = p->vdc_meas_V;

    /* Ref's DC_Vref/Rectifier_ON (sm_rec.c:1031-1042): a second, slower
     * walk-in stage beyond PWM-release (p->enabled). While not yet fully
     * on, the reference the PI actually runs against ramps from the
     * snapped bus voltage toward vdc_ref_V over ~3 s (ref's own comment)
     * instead of jumping straight to the target the instant PWM releases.
     * Once it arrives, rect_fully_on latches and this just tracks the live
     * target directly (matching ref's "else DC_Vref = vBusRef_adj;" --
     * e.g. so input-voltage-droop adjustments to vdc_ref_V still take
     * effect without re-ramping). Scaled by dc_v_fullscale_V/3s so a
     * smaller gap completes proportionally sooner, same as ref's own fixed
     * pu-per-tick step. */
    if(!p->rect_fully_on)
    {
        float ts_sw = 2.0f * (float)EPWM_getTimeBasePeriod(EPWM1_BASE)
                           / (float)CPU_FREQ_HZ;
        float vdc_walkin_step_V = p->dc_v_fullscale_V * ts_sw / 3.0f;

        /* Matches ref's single-sided check exactly (sm_rec.c:1034-1037):
         * only ramps UP toward the target; if the bus is already at or
         * above vdc_ref_V (e.g. a lower target than the current bus), it
         * snaps and latches fully-on immediately on the first tick, same
         * as ref -- no symmetric down-ramp. */
        if(p->vdc_ref_walkin_V < p->vdc_ref_V)
        {
            p->vdc_ref_walkin_V += vdc_walkin_step_V;
            if(p->vdc_ref_walkin_V > p->vdc_ref_V) { p->vdc_ref_walkin_V = p->vdc_ref_V; }
        }
        else
        {
            p->vdc_ref_walkin_V = p->vdc_ref_V;
            p->rect_fully_on    = 1U;
        }
    }
    else
    {
        p->vdc_ref_walkin_V = p->vdc_ref_V;
    }

    float vdc_err = p->vdc_ref_walkin_V - p->vdc_meas_V;
    float vdc_err_pu = vdc_err / p->dc_v_fullscale_V;

    /* B1: DC bus dV/dt feedforward + integrator decay, gated together on
     * overshoot-and-rising, matching ref's run_control_loops() exactly:
     * ref's vBus_err = vBus_sensed_pu - vBusRef_pu (bus ABOVE ref) -- our
     * vdc_err = ref - meas is the opposite sign, so the same condition here
     * is vdc_err < -deadband. dvdt_ff is otherwise exactly 0 in ref, not
     * computed every tick unconditionally.
     *
     * This previously computed dvdt_ff unconditionally AND decayed the
     * integrator on the OPPOSITE condition (vdc_err > +deadband -- bus
     * BELOW ref while still rising toward it, the normal charge-up
     * approach, not overshoot). That backward condition never decayed the
     * integrator during an actual overshoot, so a large positive
     * integrator built up during the approach kept blocking id_ref_A from
     * swinging negative long after the bus had overshot the reference. */
    /* Disabled in test_mode==1: bench testing drives vdc_meas_V by manually
     * injecting/stepping an external DC source rather than through the
     * rectifier's own switching action, which can produce a dvBus_dt far
     * larger/steppier than anything the real closed loop would ever see --
     * feeding that into dvdt_ff or using it to decay the integrator isn't
     * representative of real operation and only muddies bench results. */
    p->dvdt_ff = 0.0f;
    /* Ref's isr.h:953 wraps this whole check in "if(Rectifier_ON)" -- the
     * walked-in flag, not REC_PWM_ON/p->enabled. */
    if(p->rect_fully_on && (p->test_mode != 1U) &&
       (vdc_err < -p->vbus_dvdt_deadband_V) && (dvBus_dt > 0.0f))
    {
        p->dvdt_ff = p->dvdt_ff_gain * dvBus_dt / p->dc_v_fullscale_V;
        p->vdc_pi.integrator *= 0.95f;
    }

    /* PI step, dv/dt feedforward, and the inverter-load feedforward below
     * are all combined into id_ref_A BEFORE any clamp -- matching ref's
     * idRef_pu = gv_vBus_out - dvdt_ff + can_idRef_ff (all three terms
     * summed first; the walk-in and export clamps are then applied once,
     * to that total, in run_control_loops()). Previously the import/export
     * clamp ran here, then the feedforward below was added AFTER it with
     * only a partial re-clamp (walk-in/positive side only) -- a negative
     * feedforward contribution could have pushed id_ref_A past
     * -export_limit_A uncaught. */
    p->id_ref_A = (PI_Step(&p->vdc_pi, vdc_err_pu) - p->dvdt_ff) *
                  (float)INPUT_CURR_FULLSCALE_A;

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

    /* Walk-in ramp + import/export clamp, applied once to the fully
     * combined id_ref_A -- matches ref's single clamp point. */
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

        /* Matches ref's sm_rec.c walk-in exactly: a single if/else, not a
         * ramp-up-only clamp. If import_limit_A has DECREASED (lower power/
         * curr_ref_limit Modbus setting, or higher power_vd shrinking the
         * power-based cap) below the current id_walkin_limit_A, this snaps
         * id_walkin_limit_A straight down to the new, lower import_limit_A
         * immediately via the else branch -- same as ref's
         * "else iRect_Ref_limit_pu = Set_iRect_Ref_pu;". The previous
         * ramp-up-only version had no path to ever lower id_walkin_limit_A
         * once raised, so id_ref_A's upper clamp (below) could stay stuck
         * at a stale, too-high ceiling after the limit was reduced. */
        if(p->id_walkin_limit_A < import_limit_A - walk_step)
        {
            p->id_walkin_limit_A += walk_step;
        }
        else
        {
            p->id_walkin_limit_A = import_limit_A;
        }

        if(p->id_ref_A > p->id_walkin_limit_A) { p->id_ref_A = p->id_walkin_limit_A; }
        if(p->id_ref_A < -export_limit_A)      { p->id_ref_A = -export_limit_A; }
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
    float nom = (p->spll_freq_hz_filt >= 55.0f) ? 60.0f : 50.0f;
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
    /* Transducer full-scale calibration -- see ups_control.h's field
     * comments. Falls back to the compiled default set in Rectifier_Init()
     * if these registers are still 0 (uncalibrated). */
    if(par->input_v_fullscale_V > 0.0f) { p->input_v_fullscale_V = par->input_v_fullscale_V; }
    if(par->dc_v_fullscale_V    > 0.0f) { p->dc_v_fullscale_V    = par->dc_v_fullscale_V; }

    /* Matches ref's RecAdv_ApplyExpertSettings() exactly: DCVoltRef is a
     * plain signed `int` there with only an upper clamp applied to the
     * derived pu value (vBusRef_pu > 1.27f -> 1.27f) -- no lower bound, no
     * positive-only restriction, and not conditioned on any test/bench
     * mode. A negative (or sub-DC_BUS_MIN_V) reference is therefore a
     * deliberately allowed value in ref, not an oversight, so this no
     * longer restricts anything beyond the upper hardware ceiling
     * (DC_BUS_MAX_V) -- a real over-voltage limit, unlike the lower bound
     * this used to enforce. */
    if(par->rect_dc_voltage_ref_V <= (float)DC_BUS_MAX_V)
    {
        p->vdc_ref_V = par->rect_dc_voltage_ref_V;
    }
    /* Ref: "if(G_VFF < 200) Set_GVFF = G_VFF*0.01f" -- upper bound only
     * (Set_GVFF < 2.0), no lower bound; g_vff is int16_t (signed) and ref
     * allows it negative. The old ">=0.0f" already let 0.0 through (so no
     * boot-sentinel protection was in play here to begin with, unlike
     * rect_g_recc/rect_g_hc above) -- just widening to ref's actual
     * ceiling, same as those two. B4: ramp to new target. */
    if(par->rect_g_vff < 2.0f)             { p->vff_target = par->rect_g_vff; }
    /* Ref's RecAdvSetting.c: "GHC = -(float32_t)Repu.Rexps.G_HC*0.01f" --
     * UNCONDITIONAL and NEGATED (not ">0 means apply", and not stored
     * positive). g_hc/G_HC is int16_t (signed) -- rejecting <=0 here was
     * wrong twice over: it silently dropped legitimate negative settings,
     * AND stored the result with the opposite sign from ref (this port's
     * harm_gain was +1.0 by default where ref's equivalent default is -1.0
     * for the same register value). Only "!= 0.0f" is kept as the IPC
     * boot-sentinel exclusion (0 = CPU2 hasn't relayed a real value yet --
     * ref has no such phase, settings are FRAM-loaded before the control
     * loop ever runs, so it needs no sentinel at all). */
    if(par->rect_g_hc != 0.0f)             { p->harm_gain = -par->rect_g_hc; }
    /* rect_g_recc ("G_RecC") feeds GINVC on ref's rectifier board, not a
     * current-loop PI scaler -- see Rectifier_Step()'s comment. Ref:
     * "if(Repu.Rexps.G_RecC < 100) GINVC = Repu.Rexps.G_RecC*0.01f" --
     * an UPPER bound only (GINVC < 1.0), no lower bound -- g_recc is
     * int16_t (signed) and ref allows it negative. ">0.0f" wrongly
     * rejected 0..negative; "!=0.0f" keeps only the IPC boot-sentinel
     * exclusion, and "<1.0f" replicates ref's actual ceiling. Stored
     * positive (matching ref's GINVC) -- the negation happens only at the
     * point of injection (Rectifier_Step()), matching ref's gHall=-GINVC;
     * per standing convention, a sign change belongs only at the ADC read
     * (ibridge_A's CT-polarity compensation), not here. */
    if((par->rect_g_recc != 0.0f) && (par->rect_g_recc < 1.0f))
    {
        p->ginvc = par->rect_g_recc;
    }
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
    p->ibridge_filt_d     = 0.0f;  /* Reset EMAVG filter state                 */
    p->ibridge_filt_q     = 0.0f;
    p->ibridge_neg_filt_d = 0.0f;
    p->ibridge_neg_filt_q = 0.0f;
    p->dc_mid_err_pu_filt = 0.0f;  /* NPC midpoint EMAVG filter state         */
    p->duty_0_pu          = 0.0f;
    p->vc_r_prev          = 0.0f;  /* gPL lead-filter state -- avoid a spike  */
    p->vc_y_prev          = 0.0f;  /* on enable from stale pre-disable values */
    p->vc_b_prev          = 0.0f;
    /* Snap to the current (already-live, SenseGrid runs unconditionally)
     * grid voltage rather than zero -- unlike ibridge_filt_d/q (genuinely
     * ~0 while disabled), grid voltage is present regardless of enabled
     * state, so a zero reset would fake a "voltage ramping up from
     * nothing" transient into the feedforward instead of avoiding one. */
    p->filtered_vin_pos_d_V = p->vin_dq_V.d;
    p->filtered_vin_pos_q_V = p->vin_dq_V.q;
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
    p->mid_pi.integrator = 0.0f;
}
