/*******************************************************************************
 * inverter_ctrl.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * 3-phase 3-level NPC Inverter Controller.
 *
 * Topology: 3-phase / 4-wire output, 3-level NPC.
 * Supports 100% unbalanced load using positive/negative-sequence dq control,
 * matching the legacy UPS_Inv structure more closely than a simple abc loop.
 *
 * Control structure:
 *   Sinusoidal Vref generation from inverter angle
 *   Positive/negative-sequence dq voltage regulation
 *   dq command synthesis back to abc modulation
 *   Harmonic compensation: ADALINE (Adaptive Linear Neuron) for orders
 *     3,5,7,11,13 — frequency-adaptive, Ts-independent.
 *
 * Called from ISR_EPWM1 every call: 2×Fsw in double-update mode
 * (Fsw <= 10 kHz), 1×Fsw in single-update mode (Fsw > 10 kHz) -- see
 * PWM_IsSingleUpdateMode(). p->Ts is updated each call from the EPWM8
 * period register, doubled in single-update mode (Inverter_Step()).
 *
 * Bypass synchronisation:
 *   When bypass_sync_req = 1, a phase-lock loop drives output frequency to
 *   track bypass voltage angle, enabling bumpless transfer.
 *
 * ADC channels used:
 *   delta_i: ADCA0/B0/C0 (pins 43/46/22)   – module current-sharing error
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
#include "../include/parallel_sync.h"
#include <math.h>
#include <string.h>

extern CpuAdcShadow_t g_adc_shadow;
/* 50/60 Hz auto-sensing: bypass_pll.omega_nom needs to track whichever
 * nominal the rectifier detects on its own AC input (bypass normally
 * shares that same source). See Rectifier_DetectGridNominal(). */
extern RectifierCtrl_t g_rect;

#define PI_F     3.14159265f
#define TWO_PI_F (2.0f * PI_F)
#define INV_SQRT3_F 0.57735027f

/* POWER_MEAS_SINE_ANALYZER config, shared by Inverter_Init() (seed) and
 * Inverter_Step() (reconfigure-on-rate-change) -- same values CPU2's
 * metering.c uses for its own analyzer instances (METER_SA_THRESHOLD_V/
 * METER_MAX_FREQ_HZ/METER_MIN_FREQ_HZ). */
#define INV_SA_THRESHOLD_V  2.0f
#define INV_SA_MAX_FREQ_HZ  70.0f
#define INV_SA_MIN_FREQ_HZ  40.0f

/* check_fast_grid_fail() (UPS_Inv_P65x sm_inv.c:371-398) constants --
 * FAST_GRID_FAIL_LEVEL is unitless (pu); FAST_GRID_FAIL_DELAY_S is the
 * real-world ~5 ms target behind ref's own "50 ticks @ ~100us" (its
 * comment), converted to this port's own tick count from the live ISR
 * period rather than copying the raw tick count (ref's period doesn't
 * match this port's, which also varies with Fsw/update-mode). */
#define FAST_GRID_FAIL_LEVEL   0.17f
#define FAST_GRID_FAIL_DELAY_S 0.005f

#define SOGI_K_F                 1.41421356f
#define SOGI_FLL_GAMMA_F         2000.0f
#define SOGI_FLL_GAMMA_S2_F      5.0f
#define SOGI_VQ_MAX_F            2.0f
#define SOGI_VQ_LOSS_F           5.0f
#define SOGI_LOCK_THRESHOLD_F    10.0f
#define SOGI_ROCOF_LIMIT_F       2.0f
#define SOGI_VNORM_MIN_F         10.0f
#define SOGI_VMAG_MIN_F          (GRID_VOLTAGE_PEAK_V * 0.30f)
#define SOGI_FLL_OMEGADOT_LOCK_F 1.0f
#define SOGI_FLL_OMEGADOT_LPF_F  0.998f

/* UPS_Inv uses 3840 samples at 12.8 kHz (~300 ms) and 640 samples (~50 ms).
 * Convert that behaviour to time so the lock timing stays stable if Fsw moves. */
#define SOGI_FLL_LOCK_HOLD_S     0.30f
#define SOGI_FLL_UNLOCK_HOLD_S   0.05f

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

static void ABC_To_DQ_Pos(const Vec3ph_t *abc, float sin_t, float cos_t, VecDQ_t *dq)
{
    float alpha = (2.0f * abc->a - abc->b - abc->c) / 3.0f;
    float beta  = (abc->b - abc->c) * INV_SQRT3_F;
    dq->d = alpha * cos_t + beta * sin_t;
    dq->q = -alpha * sin_t + beta * cos_t;
}

static void ABC_To_DQ_Neg(const Vec3ph_t *abc, float sin_t, float cos_t, VecDQ_t *dq)
{
    float alpha = (2.0f * abc->a - abc->b - abc->c) / 3.0f;
    float beta  = (abc->b - abc->c) * INV_SQRT3_F;
    dq->d = alpha * cos_t - beta * sin_t;
    dq->q = alpha * sin_t + beta * cos_t;
}

static void DQ_PosNeg_To_ABC(const VecDQ_t *pos, const VecDQ_t *neg, float zero,
                             float sin_t, float cos_t, Vec3ph_t *abc)
{
    float alpha_p = pos->d * cos_t - pos->q * sin_t;
    float beta_p  = pos->d * sin_t + pos->q * cos_t;
    float alpha_n = neg->d * cos_t + neg->q * sin_t;
    float beta_n  = -neg->d * sin_t + neg->q * cos_t;
    float alpha = alpha_p + alpha_n;
    float beta  = beta_p + beta_n;

    /* Match UPS_Inv_P65x's DQ0_ABC_run() zero-sequence convention. */
    abc->a = alpha + 0.5f * zero;
    abc->b = -0.5f * alpha + 0.8660254f * beta + 0.5f * zero;
    abc->c = -0.5f * alpha - 0.8660254f * beta + 0.5f * zero;
}

static void SogiState_Update(SogiState_t *s, float v_in, float omega, float ts)
{
    float x1_prev = s->x1;
    float epsilon = v_in - s->x1;
    float dx1 = SOGI_K_F * omega * epsilon - omega * s->x2;
    float dx2 = omega * x1_prev;

    s->x1 += ts * dx1;
    s->x2 += ts * dx2;
    s->v_bp = s->x1;
    s->v_qp = s->x2;
}

static void SogiPll_ResetPi(PICtrl_t *pi)
{
    pi->integrator = 0.0f;
    pi->output     = 0.0f;
    pi->sat_flag   = 0U;
}

static void SogiPll_Init(SogiPll_t *pll, float omega_nom, float ts)
{
    memset(pll, 0, sizeof(*pll));

    pll->theta            = 0.0f;
    pll->omega            = omega_nom;
    pll->omega_filtered   = omega_nom;
    pll->freq_hz          = omega_nom / TWO_PI_F;
    pll->fll_gamma        = SOGI_FLL_GAMMA_F;
    pll->omega_prev       = omega_nom;
    pll->omega_dot_filtered = 1.0f;
    pll->vnorm_sq_filtered  = 26000.0f;
    pll->grid_freq_prev   = omega_nom;
    pll->theta_internal   = 0.0f;
    pll->omega_internal   = omega_nom;
    pll->omega_nom        = omega_nom;
    pll->slew_rate        = TWO_PI_F * 1.0f * ts;
    pll->stage            = 1U;

    pll->pi.kp      = 1.0f;
    pll->pi.ki      = 20.0f * ts;
    pll->pi.out_min = -(TWO_PI_F * 3.0f);
    pll->pi.out_max =  (TWO_PI_F * 3.0f);
}

static void SogiPll_UpdateSym(SogiPll_t *pll)
{
    float va  = (2.0f * pll->sogi_a.v_bp - pll->sogi_b.v_bp - pll->sogi_c.v_bp) / 3.0f;
    float vb  = (pll->sogi_b.v_bp - pll->sogi_c.v_bp) * INV_SQRT3_F;
    float qva = (2.0f * pll->sogi_a.v_qp - pll->sogi_b.v_qp - pll->sogi_c.v_qp) / 3.0f;
    float qvb = (pll->sogi_b.v_qp - pll->sogi_c.v_qp) * INV_SQRT3_F;
    float vp_sq;
    float vn_sq;

    pll->v_alpha_pos = 0.5f * (va - qvb);
    pll->v_beta_pos  = 0.5f * (vb + qva);
    pll->v_alpha_neg = 0.5f * (va + qvb);
    pll->v_beta_neg  = 0.5f * (vb - qva);

    vp_sq = pll->v_alpha_pos * pll->v_alpha_pos + pll->v_beta_pos * pll->v_beta_pos;
    vn_sq = pll->v_alpha_neg * pll->v_alpha_neg + pll->v_beta_neg * pll->v_beta_neg;
    if(vp_sq > 1.0f)
    {
        pll->v_neg_ratio = 0.999f * pll->v_neg_ratio + 0.001f * sqrtf(vn_sq / vp_sq);
    }
}

static void SogiPll_IslandedRun(SogiPll_t *pll, float ts)
{
    float omega_min = pll->omega_nom * 0.9f;
    float omega_max = pll->omega_nom * 1.1f;
    float delta = pll->omega_nom - pll->omega_internal;

    pll->slew_rate = TWO_PI_F * 1.0f * ts;
    if(delta > pll->slew_rate) { delta = pll->slew_rate; }
    if(delta < -pll->slew_rate) { delta = -pll->slew_rate; }

    pll->omega_internal += delta;
    if(pll->omega_internal < omega_min) { pll->omega_internal = omega_min; }
    if(pll->omega_internal > omega_max) { pll->omega_internal = omega_max; }

    pll->theta_internal += pll->omega_internal * ts;
    if(pll->theta_internal >= TWO_PI_F) { pll->theta_internal -= TWO_PI_F; }
    if(pll->theta_internal < 0.0f)      { pll->theta_internal += TWO_PI_F; }

    pll->theta      = pll->theta_internal;
    pll->omega      = pll->omega_internal;
    pll->freq_hz    = pll->omega / TWO_PI_F;
    pll->grid_valid = 0U;
    pll->locked     = 1U;
}

static void SogiPll_Update(SogiPll_t *pll, float va, float vb, float vc, float ts)
{
    float v_mag_sq = va * va + vb * vb + vc * vc;
    float f_nom = pll->omega_nom / TWO_PI_F;
    float f_min = f_nom - 6.0f;
    float f_max = f_nom + 6.0f;
    uint16_t was_islanded = pll->islanded;
    uint16_t lock_hold_samples;
    uint16_t unlock_hold_samples;

    pll->pi.ki = 20.0f * ts;

    pll->grid_valid = 1U;
    if(v_mag_sq < (3.0f * SOGI_VMAG_MIN_F * SOGI_VMAG_MIN_F))
    {
        pll->grid_valid = 0U;
    }
    if((pll->freq_hz <= f_min) || (pll->freq_hz >= f_max))
    {
        pll->grid_valid = 0U;
    }

    if(pll->grid_valid)
    {
        float rocof = (pll->omega - pll->grid_freq_prev) / ts / TWO_PI_F;
        pll->rocof_hz_s = 0.998f * pll->rocof_hz_s + 0.002f * rocof;
        pll->grid_freq_prev = pll->omega;

        if(fabsf(pll->rocof_hz_s) > SOGI_ROCOF_LIMIT_F)
        {
            pll->stage = 1U;
        }

        if((pll->freq_hz > (f_min + 0.5f)) && (pll->freq_hz < (f_max - 0.5f)))
        {
            pll->islanded = 0U;
        }
    }

    if(!pll->grid_valid)
    {
        if(!pll->islanded)
        {
            pll->theta_internal    = pll->theta;
            pll->omega_internal    = pll->omega;
            pll->stage             = 1U;
            pll->fll_lock_count    = 0U;
            pll->fll_unlock_count  = 0U;
            pll->re_entry_slew     = 0U;
            pll->fll_gamma         = SOGI_FLL_GAMMA_F;
            pll->vnorm_sq_filtered = 26000.0f;
            SogiPll_ResetPi(&pll->pi);
        }
        pll->islanded = 1U;
        pll->locked   = 0U;
    }

    if(pll->islanded)
    {
        if(ParallelSync_IsLocked())
        {
            /* No bypass/grid reference available -- track the parallel bus
             * master's fundamental frequency/phase instead of free-running
             * at nominal, so paralleled units share a common output phase. */
            ParallelSync_DriveIslandedPll(pll, ts);
        }
        else
        {
            SogiPll_IslandedRun(pll, ts);
        }
        pll->stage = 1U;
        return;
    }

    if(was_islanded && !pll->re_entry_slew)
    {
        pll->re_entry_slew     = 1U;
        pll->stage             = 1U;
        pll->fll_lock_count    = 0U;
        pll->fll_unlock_count  = 0U;
        pll->omega_dot_filtered = 1.0f;
        SogiPll_ResetPi(&pll->pi);
    }

    {
        float v_alpha = (2.0f * va - vb - vc) / 3.0f;
        float v_bp_a_prev = pll->sogi_a.v_bp;
        float epsilon_alpha;
        float ef;
        float omega_delta;
        float omega_min = pll->omega_nom * 0.9f;
        float omega_max = pll->omega_nom * 1.1f;
        float sin_th;
        float cos_th;
        float omega_pi_corr = 0.0f;
        float omega_total;

        SogiState_Update(&pll->sogi_a, v_alpha, pll->omega, ts);

        {
            float v_norm_sq_inst = pll->sogi_a.v_bp * pll->sogi_a.v_bp +
                                   pll->sogi_a.v_qp * pll->sogi_a.v_qp;
            pll->vnorm_sq_filtered = 0.995f * pll->vnorm_sq_filtered + 0.005f * v_norm_sq_inst;
            if(pll->vnorm_sq_filtered < (SOGI_VNORM_MIN_F * SOGI_VNORM_MIN_F))
            {
                pll->vnorm_sq_filtered = SOGI_VNORM_MIN_F * SOGI_VNORM_MIN_F;
            }
        }

        epsilon_alpha = v_alpha - v_bp_a_prev;
        ef = -(epsilon_alpha * pll->sogi_a.v_qp) / pll->vnorm_sq_filtered;
        pll->fll_ef = ef;

        omega_delta = pll->fll_gamma * ef * ts;
        if(pll->re_entry_slew)
        {
            pll->slew_rate = TWO_PI_F * 1.0f * ts;
            if(omega_delta > pll->slew_rate) { omega_delta = pll->slew_rate; }
            if(omega_delta < -pll->slew_rate) { omega_delta = -pll->slew_rate; }
        }
        pll->omega += omega_delta;
        if(pll->omega < omega_min) { pll->omega = omega_min; }
        if(pll->omega > omega_max) { pll->omega = omega_max; }

        SogiState_Update(&pll->sogi_b, vb, pll->omega, ts);
        SogiState_Update(&pll->sogi_c, vc, pll->omega, ts);
        SogiPll_UpdateSym(pll);

        sin_th = sinf(pll->theta);
        cos_th = cosf(pll->theta);
        pll->vd_pos =  pll->v_alpha_pos * cos_th + pll->v_beta_pos * sin_th;
        pll->vq_pos = -pll->v_alpha_pos * sin_th + pll->v_beta_pos * cos_th;

        if(pll->stage == 2U)
        {
            float vq_clamped = pll->vq_pos;
            if(vq_clamped > SOGI_VQ_MAX_F) { vq_clamped = SOGI_VQ_MAX_F; }
            if(vq_clamped < -SOGI_VQ_MAX_F) { vq_clamped = -SOGI_VQ_MAX_F; }
            pll->vq_error = vq_clamped;
            omega_pi_corr = PI_Step(&pll->pi, vq_clamped);
        }
        else
        {
            pll->vq_error = pll->vq_pos;
        }

        omega_total = pll->omega + omega_pi_corr;
        if(omega_total < omega_min) { omega_total = omega_min; }
        if(omega_total > omega_max) { omega_total = omega_max; }

        pll->omega_filtered = 0.9995f * pll->omega_filtered + 0.0005f * omega_total;
        pll->freq_hz        = pll->omega_filtered / TWO_PI_F;

        pll->theta += omega_total * ts;
        if(pll->theta >= TWO_PI_F) { pll->theta -= TWO_PI_F; }
        if(pll->theta < 0.0f)      { pll->theta += TWO_PI_F; }

        pll->theta_internal = pll->theta;
        pll->omega_internal = pll->omega;
    }

    pll->omega_dot_filtered = SOGI_FLL_OMEGADOT_LPF_F * pll->omega_dot_filtered +
                              (1.0f - SOGI_FLL_OMEGADOT_LPF_F) *
                              fabsf(pll->omega - pll->omega_prev);
    pll->omega_prev = pll->omega;

    lock_hold_samples = (uint16_t)(SOGI_FLL_LOCK_HOLD_S / ts);
    unlock_hold_samples = (uint16_t)(SOGI_FLL_UNLOCK_HOLD_S / ts);
    if(lock_hold_samples == 0U) { lock_hold_samples = 1U; }
    if(unlock_hold_samples == 0U) { unlock_hold_samples = 1U; }

    if(pll->stage == 1U)
    {
        if(pll->omega_dot_filtered < SOGI_FLL_OMEGADOT_LOCK_F)
        {
            pll->fll_lock_count++;
            if(pll->fll_lock_count >= lock_hold_samples)
            {
                pll->stage          = 2U;
                pll->fll_lock_count = 0U;
                pll->locked         = 0U;
                pll->fll_gamma      = SOGI_FLL_GAMMA_S2_F;
                pll->re_entry_slew  = 0U;
                SogiPll_ResetPi(&pll->pi);
            }
        }
        else
        {
            pll->fll_lock_count = 0U;
        }
        pll->locked = 0U;
    }
    else
    {
        if(fabsf(pll->vq_pos) > SOGI_VQ_LOSS_F)
        {
            pll->fll_unlock_count++;
            if(pll->fll_unlock_count >= unlock_hold_samples)
            {
                pll->fll_unlock_count   = 0U;
                pll->fll_lock_count     = 0U;
                pll->locked             = 0U;
                pll->stage              = 1U;
                pll->fll_gamma          = SOGI_FLL_GAMMA_F;
                pll->omega_dot_filtered = 1.0f;
                SogiPll_ResetPi(&pll->pi);
            }
            pll->locked = 0U;
        }
        else
        {
            pll->fll_unlock_count = 0U;
            pll->locked = (fabsf(pll->vq_error) < SOGI_LOCK_THRESHOLD_F) ? 1U : 0U;
        }
    }
}

/* ============================================================================
 * Static: ADALINE Widrow-Hoff update for one harmonic order, one phase.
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
 * per-phase ±120°-shifted angle) -- ref correlates each phase's own error
 * against one common basis and lets W_sin/W_cos absorb the phase; a 2-weight
 * ADALINE against a fixed-frequency basis can represent any phase/amplitude
 * sinusoid at that frequency regardless of the basis's own phase reference.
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
 * Inverter_Init()
 * ========================================================================== */
void Inverter_Init(InverterCtrl_t *p, float vout_ref_amp_V, float freq_hz)
{
    memset(p, 0, sizeof(InverterCtrl_t));

    p->vout_ref_amp_V        = vout_ref_amp_V;
    p->vout_ref_amp_target_V = vout_ref_amp_V;  /* no ramp needed at boot */
    p->vout_freq_hz   = freq_hz;

    /* Initial sample period at default switching frequency (updated each ISR) */
    p->Ts = 1.0f / (2.0f * (float)SW_FREQ_DEFAULT_HZ);  /* 1/(2×8kHz)=62.5µs */

    /* Matches ref's own initializer (sm_inv.c:147,
     * filtered_three_phase_rectified_voltage = 0.5f) -- starting the fast
     * grid-fail filter mid-scale, not at 0, avoids a spurious trip on the
     * very first tick before real samples arrive. */
    p->filt_rect_v_pu = 0.5f;

    /* RMS voltage analyzers (sa_vout/sa_vbyp/sa_vinv) -- memset() above
     * only zeroes accumulator state, not a valid config (nSamplesMin/Max/
     * emaFilterMultiplier must come from POWER_MEAS_SINE_ANALYZER_config(),
     * same as CPU2's Meter_Init()). Seeded here at the default rate;
     * Inverter_Step()'s own rate-change check reconfigures immediately on
     * its first call if the live rate differs. */
    {
        float init_rate_hz = (1.0f / p->Ts) / 3.0f;
        uint16_t j;
        for(j = 0U; j < 3U; j++)
        {
            POWER_MEAS_SINE_ANALYZER_reset(&p->sa_vout[j]);
            POWER_MEAS_SINE_ANALYZER_config(&p->sa_vout[j], init_rate_hz,
                INV_SA_THRESHOLD_V, INV_SA_MAX_FREQ_HZ, INV_SA_MIN_FREQ_HZ);
            POWER_MEAS_SINE_ANALYZER_reset(&p->sa_vbyp[j]);
            POWER_MEAS_SINE_ANALYZER_config(&p->sa_vbyp[j], init_rate_hz,
                INV_SA_THRESHOLD_V, INV_SA_MAX_FREQ_HZ, INV_SA_MIN_FREQ_HZ);
            POWER_MEAS_SINE_ANALYZER_reset(&p->sa_vinv[j]);
            POWER_MEAS_SINE_ANALYZER_config(&p->sa_vinv[j], init_rate_hz,
                INV_SA_THRESHOLD_V, INV_SA_MAX_FREQ_HZ, INV_SA_MIN_FREQ_HZ);
        }
    }

    /* Voltage outer loop PI per phase: BW ~200 Hz.
     * ki depends on Ts — here initialised at default Fsw; adapt if Fsw changes. */
    /* UPS_Inv_P65x GV_OPV defaults.  The loop below operates in p.u.; using
     * these gains against physical volts was the source of hard saturation. */
    float kp_v = 0.4f;
    float ki_v = 0.003f;
    float iref_max = 0.4f;

    p->vu_pi.kp = kp_v;  p->vu_pi.ki = ki_v;
    p->vu_pi.out_min = -iref_max; p->vu_pi.out_max = iref_max;

    p->vv_pi.kp = kp_v;  p->vv_pi.ki = ki_v;
    p->vv_pi.out_min = -iref_max; p->vv_pi.out_max = iref_max;

    p->vw_pi.kp = kp_v;  p->vw_pi.ki = ki_v;
    p->vw_pi.out_min = -iref_max; p->vw_pi.out_max = iref_max;

    /* Current inner loop PI per phase: BW ~1500 Hz                         */
    float kp_i = 0.6f;
    float ki_i = 0.01f;

    p->iu_pi.kp = kp_i;  p->iu_pi.ki = ki_i;
    p->iu_pi.out_min = -0.6f; p->iu_pi.out_max = 0.6f;

    p->iv_pi.kp = kp_i;  p->iv_pi.ki = ki_i;
    p->iv_pi.out_min = -0.6f; p->iv_pi.out_max = 0.6f;

    p->iw_pi.kp = kp_i;  p->iw_pi.ki = ki_i;
    p->iw_pi.out_min = -0.6f; p->iw_pi.out_max = 0.6f;

    /* Grid-export current loop (test_mode==3): same BW/gains as the current
     * loop above, output range matches gv_pos_id_pi's (it feeds the same
     * vcmd_pos_dq.d/q slot -- see Inverter_Step()). */
    p->gi_id_pi.kp = kp_i;  p->gi_id_pi.ki = ki_i;
    p->gi_id_pi.out_min = -0.6f; p->gi_id_pi.out_max = 0.6f;
    p->gi_iq_pi = p->gi_id_pi;
    p->gi_iq_pi.out_min = -0.8f; p->gi_iq_pi.out_max = 0.8f;
    p->active_pwr_ref_kW          = 0.0f;
    p->active_pwr_ref_target_kW   = 0.0f;
    p->reactive_pwr_ref_kvar      = 0.0f;
    p->reactive_pwr_ref_target_kvar = 0.0f;

    /* ADALINE harmonic compensator slots (active: 3,5,7,11,13).
     * μ is frequency-independent — no retuning needed when Fsw changes.
     * All orders default to mu=0.1; Modbus supplies a common override.
     * lim_vals: per-order weight clamp, matching UPS_Inv_P65x's
     * harmonic_controller() call-site limits for orders 3,5,7 (0.2,0.2,0.1);
     * orders 9/11/13 aren't in ref (9 is disabled here anyway, 11/13 are
     * this port's own extension) so they reuse the 7th-order limit as a
     * conservative floor.                                                   */
    uint16_t orders[HARM_NUM_ORDERS]   = {3U, 5U, 7U, 9U, 11U, 13U};
    float    lim_vals[HARM_NUM_ORDERS] = {0.2f, 0.2f, 0.1f, 0.1f, 0.1f, 0.1f};
    uint32_t i;
    for(i = 0U; i < HARM_NUM_ORDERS; i++)
    {
        p->harm_u[i].order = orders[i];  p->harm_u[i].mu = 0.1f;  p->harm_u[i].lim = lim_vals[i];
        p->harm_u[i].W_sin = 0.0f;       p->harm_u[i].W_cos = 0.0f;
        p->harm_v[i].order = orders[i];  p->harm_v[i].mu = 0.1f;  p->harm_v[i].lim = lim_vals[i];
        p->harm_v[i].W_sin = 0.0f;       p->harm_v[i].W_cos = 0.0f;
        p->harm_w[i].order = orders[i];  p->harm_w[i].mu = 0.1f;  p->harm_w[i].lim = lim_vals[i];
        p->harm_w[i].W_sin = 0.0f;       p->harm_w[i].W_cos = 0.0f;
    }
    p->harm_enable = HARM_ENABLE_MASK_DEFAULT;

    p->vff_gain            = 0.0f;
    p->harm_gain           = 1.0f;
    /* Compiled fallback matches the previous fixed INV_BRIDGE_CURR_FULLSCALE_A
     * constant -- unchanged behavior until recalibrated via Modbus for this
     * board's actual current transducer rating. */
    p->bridge_curr_fullscale_A = INV_BRIDGE_CURR_FULLSCALE_A;
    p->output_v_fullscale_V = OUTPUT_VOLT_FULLSCALE_V;
    p->inv_v_fullscale_V    = INV_VOLT_FULLSCALE_V;
    p->bypass_v_fullscale_V = BYPASS_VOLT_FULLSCALE_V;
    p->iff_gain            = 0.0f;
    p->iz_gain             = 0.0f;
    p->invc_gain           = 0.0f;
    /* Ref's GDELTAI (parallel current-sharing feedforward) has a fixed
     * nonzero default, unlike iff/iz/invc/line_drop above which ref itself
     * leaves at 0 pending a persisted register (isr.c:75, GDELTAI=1.0f). */
    p->share_delta_gain    = 1.0f;
    p->line_drop_gain      = 0.0f;
    p->bypass_vtrack_V     = 0.0f;
    p->retransfer_v_diff_V = 15.0f;
    p->sync_phase_rad      = 0.0f;
    p->sync_lock_rad       = 0.05f;   /* ~3 deg default margin */
    p->retransfer_ovlp_ms  = 20U;
    p->transfer_delay_ms   = 50U;
    p->async_xfer_delay_ms = 0U;

    p->gv_pos_id_pi.kp = kp_v;
    p->gv_pos_id_pi.ki = ki_v;
    p->gv_pos_id_pi.out_min = -iref_max;
    p->gv_pos_id_pi.out_max =  iref_max;
    p->gv_pos_iq_pi = p->gv_pos_id_pi;
    p->gv_neg_id_pi = p->gv_pos_id_pi;
    p->gv_neg_iq_pi = p->gv_pos_id_pi;

    SogiPll_Init(&p->bypass_pll, TWO_PI_F * GRID_FREQ_NOM_HZ, p->Ts);
    p->bypass_freq_hz = GRID_FREQ_NOM_HZ;
}

/* ============================================================================
 * Inverter_RescaleGains()
 * All the ki gains above (and the bypass SOGI-PLL's pi.ki/slew_rate, which
 * SogiPll_Init() also derives linearly from the ts it was passed) are
 * frozen at whatever p->Ts was when Inverter_Init() ran -- always the
 * compiled default, since a custom Fsw is only applied later
 * (PWM_SetRectifierTiming(), main_cpu1.c), after Init() has already run.
 * Call this once, right after that happens, to rescale every affected ki
 * (and the PLL's slew_rate) by (Ts_new/Ts_default) -- a no-op at the
 * compiled default (ratio = 1), proportional at any other Fsw. kp stays
 * fixed (not Ts-dependent); Modbus-settable parameters are untouched
 * (Inverter_ApplyParams() owns those).
 * ========================================================================== */
void Inverter_RescaleGains(InverterCtrl_t *p)
{
    float ts_default = 1.0f / (2.0f * (float)SW_FREQ_DEFAULT_HZ);
    float ts_new = (float)EPWM_getTimeBasePeriod(EPWM8_BASE) / (float)CPU_FREQ_HZ;
    float ratio;
    if(PWM_IsSingleUpdateMode()) { ts_new *= 2.0f; }
    ratio = ts_new / ts_default;

    p->vu_pi.ki *= ratio;  p->vv_pi.ki *= ratio;  p->vw_pi.ki *= ratio;
    p->iu_pi.ki *= ratio;  p->iv_pi.ki *= ratio;  p->iw_pi.ki *= ratio;
    p->gv_pos_id_pi.ki *= ratio;  p->gv_pos_iq_pi.ki *= ratio;
    p->gv_neg_id_pi.ki *= ratio;  p->gv_neg_iq_pi.ki *= ratio;
    p->gi_id_pi.ki *= ratio;  p->gi_iq_pi.ki *= ratio;
    p->bypass_pll.pi.ki     *= ratio;
    p->bypass_pll.slew_rate *= ratio;
}

/* ============================================================================
 * Inverter_Step()  –  Called in ISR_EPWM1 every call (2×Fsw double-update,
 * or 1×Fsw single-update above 10 kHz -- see PWM_IsSingleUpdateMode())
 * ========================================================================== */
void Inverter_Step(InverterCtrl_t *p)
{
    /* -------------------------------------------------------------------
     * Step 0: Update sample period from EPWM8 period register.
     * EPWM period count = CPU_FREQ / (2×Fsw)  →  period/CPU_FREQ = 1/(2×Fsw)
     * = the time between ISR_EPWM1 calls in double-update mode (fires at
     * both CTR=0 and CTR=PRD). Inverter_Step() runs every ISR call, so in
     * single-update mode (CTR=PRD only, Fsw > 10 kHz -- see
     * PWM_IsSingleUpdateMode()) the real inter-call time doubles to 1/Fsw;
     * without the ×2 here this loop's ki scaling and the bypass SOGI-PLL
     * (SogiPll_Update() below) would silently run on half the real Ts.
     * This automatically tracks any Fsw change applied by PWM_SetFrequency().
     * ------------------------------------------------------------------ */
    p->Ts = (float)EPWM_getTimeBasePeriod(EPWM8_BASE) / (float)CPU_FREQ_HZ;
    if(PWM_IsSingleUpdateMode())
    {
        p->Ts *= 2.0f;
    }

    /* Parallel-unit bus sync status, for telemetry/Modbus visibility. */
    p->parallel_sync_locked = ParallelSync_IsLocked();
    p->parallel_steck_ok    = ParallelSync_IsCableConnected();
    p->parallel_carrier_ok  = ParallelSync_IsCarrierSignalOk();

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

    /* 50/60 Hz auto-sensing: keep the bypass PLL's nominal in step with
     * whatever the rectifier has detected on its own AC input (defaults to
     * GRID_FREQ_NOM_HZ/50 Hz until the rectifier completes detection). */
    p->bypass_pll.omega_nom = TWO_PI_F * g_rect.grid_freq_nom_hz;

    /* Continuous bypass PLL:
     * Matches UPS_Inv SOGI-PLL behaviour by tracking bypass when available
     * and free-running at nominal frequency when islanded. */
    SogiPll_Update(&p->bypass_pll,
                   g_adc_shadow.vbypass_r_V,
                   g_adc_shadow.vbypass_y_V,
                   g_adc_shadow.vbypass_b_V,
                   p->Ts);
    p->bypass_angle   = p->bypass_pll.theta;
    p->bypass_freq_hz = p->bypass_pll.freq_hz;
    p->vout_freq_hz   = p->bypass_freq_hz;

    /* -------------------------------------------------------------------
     * Step 1b: One-cycle RMS voltage measurement for protection/transfer
     * sync, via TI's POWER_MEAS_SINE_ANALYZER (same library CPU2's
     * metering.c already uses for display) -- matches ref exactly
     * (UPS_Inv_P65x's Output_Volt/Bypass_Volt/transfer-sync diff are all
     * genuine one-cycle RMS: vInvRms, vOutputRms, vBypassRms, never a
     * decaying peak hold). Replaces the old PEAK_DECAY_ALPHA scheme, which
     * had no ref counterpart at all.
     *
     * Phase calls are staggered one-per-tick (s_rms_phase round-robin),
     * same reasoning as metering.c's own 3-way stagger ("lighten the
     * ISR") -- analyzer_rate_hz is this ISR's real call rate / 3 to match.
     * Re-`_config()`'d whenever that rate changes (Fsw/update-mode), same
     * as metering.c's own reconfigure-on-rate-change logic. */
    {
        static uint16_t s_rms_phase = 0U;
        static float    s_last_isr_rate_hz = 0.0f;
        float isr_rate_hz = 1.0f / p->Ts;
        uint16_t ph = s_rms_phase;

        if(fabsf(isr_rate_hz - s_last_isr_rate_hz) > 1.0f)
        {
            float analyzer_rate_hz = isr_rate_hz / 3.0f;
            uint16_t j;
            for(j = 0U; j < 3U; j++)
            {
                POWER_MEAS_SINE_ANALYZER_config(&p->sa_vout[j], analyzer_rate_hz,
                    INV_SA_THRESHOLD_V, INV_SA_MAX_FREQ_HZ, INV_SA_MIN_FREQ_HZ);
                POWER_MEAS_SINE_ANALYZER_config(&p->sa_vinv[j], analyzer_rate_hz,
                    INV_SA_THRESHOLD_V, INV_SA_MAX_FREQ_HZ, INV_SA_MIN_FREQ_HZ);
                POWER_MEAS_SINE_ANALYZER_config(&p->sa_vbyp[j], analyzer_rate_hz,
                    INV_SA_THRESHOLD_V, INV_SA_MAX_FREQ_HZ, INV_SA_MIN_FREQ_HZ);
            }
            s_last_isr_rate_hz = isr_rate_hz;
        }

        if(ph == 0U)      { p->sa_vout[0].v = p->vout_V.a; }
        else if(ph == 1U) { p->sa_vout[1].v = p->vout_V.b; }
        else              { p->sa_vout[2].v = p->vout_V.c; }
        POWER_MEAS_SINE_ANALYZER_run(&p->sa_vout[ph]);

        if(ph == 0U)      { p->sa_vinv[0].v = p->vinv_V.a; }
        else if(ph == 1U) { p->sa_vinv[1].v = p->vinv_V.b; }
        else              { p->sa_vinv[2].v = p->vinv_V.c; }
        POWER_MEAS_SINE_ANALYZER_run(&p->sa_vinv[ph]);

        if(ph == 0U)      { p->sa_vbyp[0].v = g_adc_shadow.vbypass_r_V; }
        else if(ph == 1U) { p->sa_vbyp[1].v = g_adc_shadow.vbypass_y_V; }
        else              { p->sa_vbyp[2].v = g_adc_shadow.vbypass_b_V; }
        POWER_MEAS_SINE_ANALYZER_run(&p->sa_vbyp[ph]);

        s_rms_phase = (ph >= 2U) ? 0U : (ph + 1U);
    }

    /* -------------------------------------------------------------------
     * Step 1c: Fast grid-fail anti-islanding trip -- test_mode==3 only.
     * Matches ref's check_fast_grid_fail() (sm_inv.c:371-398), called
     * unconditionally every ISR tick only in grid-export mode (sm_inv.c's
     * check_sm(): `if(TEST_MODE==3) check_fast_grid_fail(); else
     * SW1.Fast_Output_Fail=0;`). Senses the grid/load-side samples
     * (vout_V, same source as sa_vout above) directly -- a fast rectified
     * three-phase average with a quick IIR filter (0.98/0.02), NOT RMS
     * and NOT the old decaying peak hold; deliberately much faster than
     * the normal UV/OV debounce, since losing grid sync needs a quick
     * trip for anti-islanding.
     *
     * Deviation from ref, noted rather than silently matched: ref only
     * clears SW1.Fast_Output_Fail once its slower Output_Volt.OK_Flag is
     * also true (sm_inv.c:394) -- but that OK_Flag there is on the SAME
     * load-side source as this fast filter. This port's own slower check
     * (Prot_CheckOutputVoltage()) deliberately uses the bridge side
     * (sa_vinv) in both modes, so there is no matching load-side OK
     * state to gate on here. Clearing on this filter's own recovery
     * (filt_rect_v_pu >= FAST_GRID_FAIL_LEVEL) instead keeps this check
     * self-contained without pulling in a mismatched signal.
     * ------------------------------------------------------------------ */
    if(p->test_mode == 3U)
    {
        float rect_avg_pu = (fabsf(p->vout_V.a) + fabsf(p->vout_V.b) +
                              fabsf(p->vout_V.c)) / (3.0f * p->output_v_fullscale_V);
        p->filt_rect_v_pu += 0.02f * (rect_avg_pu - p->filt_rect_v_pu);

        if(p->filt_rect_v_pu < FAST_GRID_FAIL_LEVEL)
        {
            uint32_t fail_delay_ticks = (uint32_t)(FAST_GRID_FAIL_DELAY_S / p->Ts);
            if(fail_delay_ticks == 0UL) { fail_delay_ticks = 1UL; }
            if(++p->fast_grid_fail_count >= fail_delay_ticks)
            {
                p->fast_grid_fail_count = 0UL;
                p->fast_grid_fail = 1U;
            }
        }
        else
        {
            p->fast_grid_fail_count = 0UL;
            p->fast_grid_fail       = 0U;
        }
    }
    else if(p->fast_grid_fail != 0U)
    {
        p->fast_grid_fail_count = 0UL;
        p->fast_grid_fail       = 0U;
    }

    /* -------------------------------------------------------------------
     * Step 2: Generate output voltage references (sinusoidal)
     * vout_ref_U = A × sin(θ)
     * vout_ref_V = A × sin(θ − 2π/3)
     * vout_ref_W = A × sin(θ + 2π/3)
     * ------------------------------------------------------------------ */
    p->vout_angle = p->bypass_angle + p->sync_phase_rad;
    if(p->vout_angle >= TWO_PI_F) { p->vout_angle -= TWO_PI_F; }
    if(p->vout_angle < 0.0f)      { p->vout_angle += TWO_PI_F; }
    p->vout_sin = sinf(p->vout_angle);
    p->vout_cos = cosf(p->vout_angle);

    {
        /* A10: vout_ss_pu ramps the base target only -- bypass_vtrack_V is
         * a separate small trim correction for pre-transfer amplitude
         * matching, not part of the startup walk-in. */
        float ref_amp = (p->vout_ref_amp_V * p->vout_ss_pu) + p->bypass_vtrack_V;
        if(ref_amp < 0.0f) { ref_amp = 0.0f; }
        /* Reference d-axis convention: phase A is cos(theta), with the
         * remaining phases shifted by +/-120 degrees. */
        p->vout_ref_V.a = ref_amp * p->vout_cos;
        p->vout_ref_V.b = ref_amp * (-0.5f*p->vout_cos + 0.8660254f*p->vout_sin);
        p->vout_ref_V.c = ref_amp * (-0.5f*p->vout_cos - 0.8660254f*p->vout_sin);

        ABC_To_DQ_Pos(&p->vout_V, p->vout_sin, p->vout_cos, &p->vout_dq_pos_V);
        ABC_To_DQ_Neg(&p->vout_V, p->vout_sin, p->vout_cos, &p->vout_dq_neg_V);
        ABC_To_DQ_Pos(&p->vinv_V, p->vout_sin, p->vout_cos, &p->vinv_dq_pos_V);
        ABC_To_DQ_Neg(&p->vinv_V, p->vout_sin, p->vout_cos, &p->vinv_dq_neg_V);
        ABC_To_DQ_Pos(&p->iout_A, p->vout_sin, p->vout_cos, &p->iout_dq_pos_A);
        ABC_To_DQ_Neg(&p->iout_A, p->vout_sin, p->vout_cos, &p->iout_dq_neg_A);

        p->filt_vinv_pos_d += 0.02f * (p->vinv_dq_pos_V.d - p->filt_vinv_pos_d);
        p->filt_vinv_pos_q += 0.02f * (p->vinv_dq_pos_V.q - p->filt_vinv_pos_q);
        /* Reference EMAVG coefficient is 0.995 (new-sample weight 0.005).
         * The stronger filtering rejects the positive sequence's 2*w ripple
         * before it reaches the negative-sequence voltage PI. */
        p->filt_vinv_neg_d += 0.005f * (p->vinv_dq_neg_V.d - p->filt_vinv_neg_d);
        p->filt_vinv_neg_q += 0.005f * (p->vinv_dq_neg_V.q - p->filt_vinv_neg_q);
        p->filt_iout_pos_d += 0.1f * (p->iout_dq_pos_A.d - p->filt_iout_pos_d);
        p->filt_iout_pos_q += 0.1f * (p->iout_dq_pos_A.q - p->filt_iout_pos_q);
        p->filt_iout_neg_d += 0.1f * (p->iout_dq_neg_A.d - p->filt_iout_neg_d);
        p->filt_iout_neg_q += 0.1f * (p->iout_dq_neg_A.q - p->filt_iout_neg_q);
        /* Output (PCC) voltage, filtered -- grid-export mode's power calc/
         * feedforward reference point (as opposed to filt_vinv_*, which is
         * the inverter-bridge-internal voltage). */
        p->filt_vout_pos_d += 0.02f * (p->vout_dq_pos_V.d - p->filt_vout_pos_d);
        p->filt_vout_pos_q += 0.02f * (p->vout_dq_pos_V.q - p->filt_vout_pos_q);
    }
    /* A8/A9/grid-export power ref ramps moved to Inverter_RampStep(), called
     * once per ms from ISR_CPUTIMER0 -- these are slow open-loop soft-start
     * ramps with no need to run at switching frequency. See
     * Inverter_RampStep() below for the rates. */

    /* UPS_Inv-style positive/negative sequence dq voltage control */
    {
        /* A10: ramped base target, same vout_ss_pu scaling as the
         * diagnostic ref_amp above -- feeds both the PI's own reference
         * (ref_pu) and the feed-forward term's base (op_ref_pu), matching
         * ref's single ramped OP_V_SS_pu feeding both its PI error and its
         * own feed-forward (GVFF) the same way. */
        float ss_vout_ref_amp_V = p->vout_ref_amp_V * p->vout_ss_pu;
        float ref_amp = ss_vout_ref_amp_V + p->bypass_vtrack_V;
        if(ref_amp < 1.0f) { ref_amp = 1.0f; }
        float op_ref_pu = ss_vout_ref_amp_V / p->inv_v_fullscale_V;
        float ref_pu = ref_amp / p->inv_v_fullscale_V;
        float zero_cmd = 0.0f;
        Vec3ph_t mod_abc;

        if(p->test_mode == 3U)
        {
            /* Grid-tied active/reactive power export (ref UPS_Inv_P65x's
             * do_grid_Export(), TEST_MODE==3). Replaces the voltage loop
             * with a current loop driven by power setpoints: filt_vout_pos_d
             * is the PCC voltage (amplitude-invariant DQ, hence the 1.5x
             * for real power); GRID_EXPORT_VFF_GAIN/sign convention are
             * NOT bench-validated -- see system_params.h's comment on
             * GRID_EXPORT_VFF_GAIN and verify export direction/magnitude
             * on hardware before trusting this. BypassTransferStep() skips
             * itself entirely in this mode (main_cpu1.c). */
            float vd_pcc = (p->filt_vout_pos_d > 1.0f) ? p->filt_vout_pos_d : 1.0f;
            float p_ref_W  = p->active_pwr_ref_kW * 1000.0f;
            float q_ref_VAR = p->reactive_pwr_ref_kvar * 1000.0f;
            float id_ref_A =  p_ref_W  / (1.5f * vd_pcc);
            float iq_ref_A = -q_ref_VAR / (1.5f * vd_pcc);

            p->vcmd_pos_dq.d = PI_Step(&p->gi_id_pi,
                               (id_ref_A - p->filt_iout_pos_d) / (float)OUTPUT_CURR_FULLSCALE_A)
                               - (p->filt_vout_pos_d / p->inv_v_fullscale_V) *
                                 (float)GRID_EXPORT_VFF_GAIN;
            p->vcmd_pos_dq.q = PI_Step(&p->gi_iq_pi,
                               (iq_ref_A - p->filt_iout_pos_q) / (float)OUTPUT_CURR_FULLSCALE_A)
                               - (p->filt_vout_pos_q / p->inv_v_fullscale_V) *
                                 (float)GRID_EXPORT_VFF_GAIN;
            p->vcmd_neg_dq.d = 0.0f;
            p->vcmd_neg_dq.q = 0.0f;
        }
        else if(p->open_loop)
        {
            /* Match UPS_Inv_P65x TEST_MODE==2: OP_Vref_pu is requested
             * peak voltage divided by VINV_MAX_SENSE_VOLTS and multiplied
             * by the reference's fixed 2.15 modulator gain.  Instantaneous
             * DC-rail feedback is deliberately excluded from open loop. */
            float mod_target = (ref_amp / p->inv_v_fullscale_V) * 2.15f;
            if(mod_target > 0.95f) { mod_target = 0.95f; }
            if(mod_target < 0.0f)  { mod_target = 0.0f; }

            /* Reference OP_Vref_pu soft-starts in 0.0001-pu steps. */
            if(p->open_loop_mod_amp < mod_target)
            {
                p->open_loop_mod_amp += 0.0001f;
                if(p->open_loop_mod_amp > mod_target)
                {
                    p->open_loop_mod_amp = mod_target;
                }
            }
            else if(p->open_loop_mod_amp > mod_target)
            {
                p->open_loop_mod_amp -= 0.0001f;
                if(p->open_loop_mod_amp < mod_target)
                {
                    p->open_loop_mod_amp = mod_target;
                }
            }

            p->vcmd_pos_dq.d = p->open_loop_mod_amp;
            p->vcmd_pos_dq.q = 0.0f;
            p->vcmd_neg_dq.d = 0.0f;
            p->vcmd_neg_dq.q = 0.0f;
        }
        else
        {
            VecDQ_t delta_pos;
            VecDQ_t delta_neg;

            /* The reference controller is entirely per-unit.  Its DCL call
             * uses -vInv as feedback; PI_Step() accepts the already-combined
             * error, hence reference - (-feedback) becomes ref + vInv here. */
            ABC_To_DQ_Pos(&p->delta_i_A, p->vout_sin, p->vout_cos, &delta_pos);
            ABC_To_DQ_Neg(&p->delta_i_A, p->vout_sin, p->vout_cos, &delta_neg);
            delta_pos.d *= p->share_delta_gain / (float)DELTA_CURR_FULLSCALE_A;
            delta_pos.q *= p->share_delta_gain / (float)DELTA_CURR_FULLSCALE_A;
            delta_neg.d *= p->share_delta_gain / (float)DELTA_CURR_FULLSCALE_A;
            delta_neg.q *= p->share_delta_gain / (float)DELTA_CURR_FULLSCALE_A;
            if(delta_pos.d >  0.03f) delta_pos.d =  0.03f;
            if(delta_pos.d < -0.03f) delta_pos.d = -0.03f;
            if(delta_pos.q >  0.03f) delta_pos.q =  0.03f;
            if(delta_pos.q < -0.03f) delta_pos.q = -0.03f;
            if(delta_neg.d >  0.03f) delta_neg.d =  0.03f;
            if(delta_neg.d < -0.03f) delta_neg.d = -0.03f;
            if(delta_neg.q >  0.03f) delta_neg.q =  0.03f;
            if(delta_neg.q < -0.03f) delta_neg.q = -0.03f;

            p->vcmd_pos_dq.d = PI_Step(&p->gv_pos_id_pi,
                ref_pu + delta_pos.d + p->vinv_dq_pos_V.d / p->inv_v_fullscale_V);
            p->vcmd_pos_dq.q = PI_Step(&p->gv_pos_iq_pi,
                p->q_ref_pu + delta_pos.q + p->vinv_dq_pos_V.q / p->inv_v_fullscale_V);
            p->vcmd_neg_dq.d = PI_Step(&p->gv_neg_id_pi,
                delta_neg.d + p->filt_vinv_neg_d / p->inv_v_fullscale_V);
            p->vcmd_neg_dq.q = PI_Step(&p->gv_neg_iq_pi,
                delta_neg.q + p->filt_vinv_neg_q / p->inv_v_fullscale_V);
        }

        if(p->test_mode != 3U)
        {
            /* UPS_Inv_P65x: output-current feed-forward remains active in
             * open loop; voltage feed-forward is closed-loop only. */
            p->vcmd_pos_dq.d += p->iff_gain * p->iout_dq_pos_A.d / (float)OUTPUT_CURR_FULLSCALE_A;
            p->vcmd_pos_dq.q += p->iff_gain * p->iout_dq_pos_A.q / (float)OUTPUT_CURR_FULLSCALE_A;
            if(!p->open_loop)
            {
                p->vcmd_pos_dq.d += p->vff_gain * op_ref_pu;
            }
            zero_cmd = p->iz_gain * INV_SQRT3_F *
                (p->iout_A.a + p->iout_A.b + p->iout_A.c) /
                (float)OUTPUT_CURR_FULLSCALE_A;
        }

        DQ_PosNeg_To_ABC(&p->vcmd_pos_dq, &p->vcmd_neg_dq, zero_cmd,
                         p->vout_sin, p->vout_cos, &mod_abc);
        /* Everything downstream of dq command generation is common to open
         * and closed loop, matching the reference modulator path. */
        p->mod_u = mod_abc.a - p->invc_gain * p->ibridge_A.a / (float)INV_BRIDGE_CURR_FULLSCALE_A;
        p->mod_v = mod_abc.b - p->invc_gain * p->ibridge_A.b / (float)INV_BRIDGE_CURR_FULLSCALE_A;
        p->mod_w = mod_abc.c - p->invc_gain * p->ibridge_A.c / (float)INV_BRIDGE_CURR_FULLSCALE_A;
    }

    /* -------------------------------------------------------------------
     * Step 6: ADALINE harmonic compensation on top of the base modulation.
     * harm_enable is a per-harmonic bitmask; run the adaptive stage when
     * any supported harmonic slot is enabled.
     * ------------------------------------------------------------------ */
    if((p->harm_enable & HARM_ENABLE_MASK_DEFAULT) != 0U)
    {
        Inverter_AdaptiveStep(p);
    }

    /* Reference gPL=2 predictive modulator, followed by the final polarity
     * inversion used at HAL_updatePWMDuty().  Clamp before converting to the
     * magnitude-only NPC compare value. */
    {
        float vc_u = p->mod_u;
        float vc_v = p->mod_v;
        float vc_w = p->mod_w;
        p->mod_u = -(2.0f * vc_u - p->vc_prev.a);
        p->mod_v = -(2.0f * vc_v - p->vc_prev.b);
        p->mod_w = -(2.0f * vc_w - p->vc_prev.c);
        p->vc_prev.a = vc_u;
        p->vc_prev.b = vc_v;
        p->vc_prev.c = vc_w;
    }

    /* -------------------------------------------------------------------
     * Step 7: 3-level NPC PWM update (EPWM8-13).
     *
     * Matches ref's actual mechanism (UPS_Inv_P65x device_init.h's
     * HAL_updatePWMDuty(), cross-checked against AHF_P65x's
     * NPC_WRITE_PHASE -- same technique, independently written): the
     * inactive leg is disabled via an explicit Action-Qualifier
     * continuous software force (AQCSFRC = 0x09: A forced LOW, B forced
     * HIGH), not by pinning its compare value to a boundary. `period` is
     * TBPRD (half of the full up-down PWM cycle), so CMPA is TBPRD-scaled by
     * the magnitude-only duty and written to BOTH legs of a pair every call
     * -- harmless on the forced leg, whose output is statically overridden.
     * ------------------------------------------------------------------ */
    uint16_t period = EPWM_getTimeBasePeriod(EPWM8_BASE);

    if(p->mod_u >  0.98f) p->mod_u =  0.98f;
    if(p->mod_u < -0.98f) p->mod_u = -0.98f;
    if(p->mod_v >  0.98f) p->mod_v =  0.98f;
    if(p->mod_v < -0.98f) p->mod_v = -0.98f;
    if(p->mod_w >  0.98f) p->mod_w =  0.98f;
    if(p->mod_w < -0.98f) p->mod_w = -0.98f;

    uint16_t duty_u_ticks = (uint16_t)((float)period * fabsf(p->mod_u));
    uint16_t duty_v_ticks = (uint16_t)((float)period * fabsf(p->mod_v));
    uint16_t duty_w_ticks = (uint16_t)((float)period * fabsf(p->mod_w));

    /* U phase: EPWM8 (T1/T3), EPWM9 (T2/T4) */
    if(p->mod_u > 0.0f)
    {
        EPWM_setActionQualifierContSWForceAction(EPWM9_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
        EPWM_setActionQualifierContSWForceAction(EPWM9_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_HIGH);
        EPWM_setActionQualifierContSWForceAction(EPWM8_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
        EPWM_setActionQualifierContSWForceAction(EPWM8_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
    }
    else
    {
        EPWM_setActionQualifierContSWForceAction(EPWM8_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
        EPWM_setActionQualifierContSWForceAction(EPWM8_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_HIGH);
        EPWM_setActionQualifierContSWForceAction(EPWM9_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
        EPWM_setActionQualifierContSWForceAction(EPWM9_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
    }
    EPWM_setCounterCompareValue(EPWM8_BASE, EPWM_COUNTER_COMPARE_A, duty_u_ticks);
    EPWM_setCounterCompareValue(EPWM9_BASE, EPWM_COUNTER_COMPARE_A, duty_u_ticks);

    /* V phase: EPWM10 (T1/T3), EPWM11 (T2/T4) */
    if(p->mod_v > 0.0f)
    {
        EPWM_setActionQualifierContSWForceAction(EPWM11_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
        EPWM_setActionQualifierContSWForceAction(EPWM11_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_HIGH);
        EPWM_setActionQualifierContSWForceAction(EPWM10_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
        EPWM_setActionQualifierContSWForceAction(EPWM10_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
    }
    else
    {
        EPWM_setActionQualifierContSWForceAction(EPWM10_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
        EPWM_setActionQualifierContSWForceAction(EPWM10_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_HIGH);
        EPWM_setActionQualifierContSWForceAction(EPWM11_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
        EPWM_setActionQualifierContSWForceAction(EPWM11_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
    }
    EPWM_setCounterCompareValue(EPWM10_BASE, EPWM_COUNTER_COMPARE_A, duty_v_ticks);
    EPWM_setCounterCompareValue(EPWM11_BASE, EPWM_COUNTER_COMPARE_A, duty_v_ticks);

    /* W phase: EPWM12 (T1/T3), EPWM13 (T2/T4) */
    if(p->mod_w > 0.0f)
    {
        EPWM_setActionQualifierContSWForceAction(EPWM13_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
        EPWM_setActionQualifierContSWForceAction(EPWM13_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_HIGH);
        EPWM_setActionQualifierContSWForceAction(EPWM12_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
        EPWM_setActionQualifierContSWForceAction(EPWM12_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
    }
    else
    {
        EPWM_setActionQualifierContSWForceAction(EPWM12_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
        EPWM_setActionQualifierContSWForceAction(EPWM12_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_HIGH);
        EPWM_setActionQualifierContSWForceAction(EPWM13_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
        EPWM_setActionQualifierContSWForceAction(EPWM13_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
    }
    EPWM_setCounterCompareValue(EPWM12_BASE, EPWM_COUNTER_COMPARE_A, duty_w_ticks);
    EPWM_setCounterCompareValue(EPWM13_BASE, EPWM_COUNTER_COMPARE_A, duty_w_ticks);
}

/* ============================================================================
 * Inverter_AdaptiveStep()  –  ADALINE harmonic compensation.
 *
 * Each ADALINE estimator extracts its harmonic component from the voltage
 * error and generates a compensation signal added to the modulation index.
 * Matches UPS_Inv_P65x's harmonic_controller() call pattern exactly: all
 * three phases share the SAME base angle (p->vout_angle, matching ref's
 * single angleSPLL_radians) for a given harmonic order's trig basis -- only
 * the per-phase error input differs. The per-phase weights (W_sin/W_cos)
 * absorb whatever amplitude/phase each phase's own harmonic content has.
 * ========================================================================== */
void Inverter_AdaptiveStep(InverterCtrl_t *p)
{
    /* Use inverter phase voltage error like UPS_Inv harmonic path. */
    float eu = p->vinv_V.a / p->inv_v_fullscale_V;
    float ev = p->vinv_V.b / p->inv_v_fullscale_V;
    float ew = p->vinv_V.c / p->inv_v_fullscale_V;

    float harm_u = 0.0f, harm_v = 0.0f, harm_w = 0.0f;

    if(p->harm_enable & HARM_BIT_3)
    {
        Adaline_Step1(&p->harm_u[0], p->vout_angle, eu, &harm_u);
        Adaline_Step1(&p->harm_v[0], p->vout_angle, ev, &harm_v);
        Adaline_Step1(&p->harm_w[0], p->vout_angle, ew, &harm_w);
    }
    if(p->harm_enable & HARM_BIT_5)
    {
        Adaline_Step1(&p->harm_u[1], p->vout_angle, eu, &harm_u);
        Adaline_Step1(&p->harm_v[1], p->vout_angle, ev, &harm_v);
        Adaline_Step1(&p->harm_w[1], p->vout_angle, ew, &harm_w);
    }
    if(p->harm_enable & HARM_BIT_7)
    {
        Adaline_Step1(&p->harm_u[2], p->vout_angle, eu, &harm_u);
        Adaline_Step1(&p->harm_v[2], p->vout_angle, ev, &harm_v);
        Adaline_Step1(&p->harm_w[2], p->vout_angle, ew, &harm_w);
    }
    if(p->harm_enable & HARM_BIT_11)
    {
        Adaline_Step1(&p->harm_u[4], p->vout_angle, eu, &harm_u);
        Adaline_Step1(&p->harm_v[4], p->vout_angle, ev, &harm_v);
        Adaline_Step1(&p->harm_w[4], p->vout_angle, ew, &harm_w);
    }
    if(p->harm_enable & HARM_BIT_13)
    {
        Adaline_Step1(&p->harm_u[5], p->vout_angle, eu, &harm_u);
        Adaline_Step1(&p->harm_v[5], p->vout_angle, ev, &harm_v);
        Adaline_Step1(&p->harm_w[5], p->vout_angle, ew, &harm_w);
    }

    /* Add harmonic correction to modulation and clamp                      */
    float mod_u = p->mod_u + (p->harm_gain * harm_u);
    float mod_v = p->mod_v + (p->harm_gain * harm_v);
    float mod_w = p->mod_w + (p->harm_gain * harm_w);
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
    p->enabled  = 1U;
    p->open_loop_mod_amp = 0.0f;
    p->vff_gain = 0.0f;   /* A8: restart soft ramp each enable */
    p->vout_ss_pu = 0.0f; /* A10: restart voltage-reference soft-start ramp */
    p->q_ref_pu = 0.0f;   /* A9: restart Q ramp each enable    */
    p->active_pwr_ref_kW     = 0.0f;  /* Restart grid-export power ramps  */
    p->reactive_pwr_ref_kvar = 0.0f;  /* each enable, same as q_ref_pu    */
    p->vc_prev.a = 0.0f;
    p->vc_prev.b = 0.0f;
    p->vc_prev.c = 0.0f;
    /* Reference UPS_Inv_P65x REC_ON_PIN polarity: GPIO10 high enables the
     * external PWM gate, low blocks it. */
    GPIO_writePin(INV_BLOCK, 1U);
    PWM_EnableInverter();
}

void Inverter_Disable(InverterCtrl_t *p)
{
    p->enabled = 0U;
    p->open_loop_mod_amp = 0.0f;
    /* The output contactor (GPIO34) is CPU2-owned now -- bypass_sequencer.c
     * (CPU2) opens it itself, reacting to CPU1_STATUS_INV_RUNNING dropping
     * (its inverter_running check) within one relay tick of p->enabled
     * going to 0 here. No direct GPIO write possible from this core
     * anymore (see Phase 2 of the sequencing-restructure plan). */
    PWM_DisableInverter();
    GPIO_writePin(INV_BLOCK, 0U);    /* Disable external PWM gate (pin1) */
    p->vu_pi.integrator = 0.0f;
    p->vv_pi.integrator = 0.0f;
    p->vw_pi.integrator = 0.0f;
    p->iu_pi.integrator = 0.0f;
    p->iv_pi.integrator = 0.0f;
    p->iw_pi.integrator = 0.0f;
    p->gi_id_pi.integrator = 0.0f;
    p->gi_iq_pi.integrator = 0.0f;
    p->gv_pos_id_pi.integrator = 0.0f;
    p->gv_pos_iq_pi.integrator = 0.0f;
    p->gv_neg_id_pi.integrator = 0.0f;
    p->gv_neg_iq_pi.integrator = 0.0f;
    p->vc_prev.a = 0.0f;
    p->vc_prev.b = 0.0f;
    p->vc_prev.c = 0.0f;
    SogiPll_Init(&p->bypass_pll, TWO_PI_F * GRID_FREQ_NOM_HZ, p->Ts);
}

void Inverter_RequestBypassSync(InverterCtrl_t *p)
{
    p->bypass_sync_req = 1U;
    p->bypass_synced   = 0U;
}

/* ============================================================================
 * Inverter_BypassTrackStep()  –  Called every 1 ms from ISR_CPUTIMER0
 *
 * The one piece of the old BypassTransferStep() (main_cpu1.c) that stays on
 * CPU1: the bypass amplitude-tracking ramp, tightly coupled to Inverter_Step()'s
 * per-cycle voltage reference (bypass_vtrack_V feeds the modulation directly,
 * so it can't tolerate an IPC round trip). track_enable is a level, driven
 * every tick by bypass_sequencer.c (CPU2) via Cpu2ToCpu1Data.track_enable --
 * CPU2 owns *when* to track (its own transfer/retransfer state machine);
 * this just keeps running the ramp while asked to, exactly as before.
 * ========================================================================== */
void Inverter_BypassTrackStep(InverterCtrl_t *p, uint16_t track_enable)
{
    float track_step_V  = 0.5f;
    float track_limit_V = 0.10f * p->vout_ref_amp_V;

    if(track_enable)
    {
        float signed_diff = ((p->sa_vout[0].vRms - p->sa_vbyp[0].vRms) +
                             (p->sa_vout[1].vRms - p->sa_vbyp[1].vRms) +
                             (p->sa_vout[2].vRms - p->sa_vbyp[2].vRms)) / 3.0f;
        if(signed_diff < 0.0f)
        {
            p->bypass_vtrack_V += track_step_V;
        }
        else
        {
            p->bypass_vtrack_V -= track_step_V;
        }
        if(p->bypass_vtrack_V > track_limit_V)  { p->bypass_vtrack_V = track_limit_V; }
        if(p->bypass_vtrack_V < -track_limit_V) { p->bypass_vtrack_V = -track_limit_V; }
    }
    else
    {
        if(p->bypass_vtrack_V > track_step_V)         { p->bypass_vtrack_V -= track_step_V; }
        else if(p->bypass_vtrack_V < -track_step_V)   { p->bypass_vtrack_V += track_step_V; }
        else                                           { p->bypass_vtrack_V = 0.0f; }
    }
}

/* ============================================================================
 * Inverter_RampStep()  –  Called every 1 ms from ISR_CPUTIMER0
 *
 * Slow open-loop soft-start ramps that don't need to run at switching
 * frequency -- moved out of Inverter_Step() (ISR_EPWM1, up to ~16 kHz) to
 * lighten that ISR. Rates are expressed per millisecond and were rescaled
 * from their original per-ISR_EPWM1-call values (at the nominal 16 kHz
 * double-update rate) so the real-world ramp duration is unchanged from
 * before this move -- only where the ramp runs changed, not how fast it is.
 * As a side effect this also makes ramp duration independent of the live
 * Fsw/update-mode rate, which the old per-call placement was not.
 *
 *   A8: VFF gain soft ramp-in. Inverter_Enable() resets vff_gain to 0;
 *       Inverter_ApplyParams() sets vff_target. Prevents a voltage step on
 *       first enable.
 *   A9: Reactive power reference ramp. Prevents a step change in Q setpoint
 *       from causing an output voltage bump. q_ref_V = q_ref_pu ×
 *       vout_ref_amp_V, applied as the q-axis voltage reference.
 *   Grid-export power reference ramps (test_mode==3), same pattern as A9 --
 *       avoids a step change in exported power.
 * ========================================================================== */
#define VFF_RAMP_RATE_PER_MS        0.0016f   /* 0.0001 pu/call @ 16 kHz   */
#define Q_REF_RAMP_RATE_PER_MS      0.00016f  /* 0.00001 pu/call @ 16 kHz  */
#define PWR_REF_RAMP_RATE_KW_PER_MS  0.016f   /* 0.001 kW/call @ 16 kHz    */
#define PWR_REF_RAMP_RATE_KVAR_PER_MS 0.016f  /* 0.001 kvar/call @ 16 kHz  */
/* A10: reaches 1.0 in ~5 s -- matches ref's actual OP_V_SS_pu walk-in rate
 * (see ups_control.h's vout_ss_pu comment): ref's 0.0001-pu step runs in
 * check_inv_trip(), which only fires on 1 of a 5-slot round-robin
 * (time_slot==2) at ref's own ~100us ISR base rate -- i.e. once every
 * 500us, not every ISR tick -- giving 0.0001/500us = 0.2/s, ~5 s to reach
 * 1.0, not the ~1 s a naive every-tick reading would suggest. Always
 * ramps toward 1.0, never retreats (unlike vff_gain/q_ref_pu, which track
 * a settable target) -- there's no "target" here, just always walk in to
 * full scale once enabled, matching ref exactly. */
#define VOUT_SS_RAMP_RATE_PER_MS    0.0002f
/* A11: bidirectional reference-tracking ramp, same ~5 s full-fullscale
 * rate as A10 above (both are ref's same OP_Vref_pu/Set_OP_Vref_pu
 * mechanism, just one targeting 1.0 fixed and the other a live target) --
 * lets vout_ref_amp_V smoothly follow vout_ref_amp_target_V (up OR down)
 * whenever the Modbus-commanded reference changes while already running,
 * e.g. parallel modules tracking a common reference adjusted via HMI.
 * Runs unconditionally, independent of enable state or vout_ss_pu's own
 * walk-in. */
#define VOUT_REF_RAMP_RATE_V_PER_MS(p) ((p)->inv_v_fullscale_V * 0.0002f)
void Inverter_RampStep(InverterCtrl_t *p)
{
    if(p->vout_ss_pu < 1.0f)
    {
        p->vout_ss_pu += VOUT_SS_RAMP_RATE_PER_MS;
        if(p->vout_ss_pu > 1.0f) { p->vout_ss_pu = 1.0f; }
    }

    {
        float rate = VOUT_REF_RAMP_RATE_V_PER_MS(p);
        if(p->vout_ref_amp_V < p->vout_ref_amp_target_V)
        {
            p->vout_ref_amp_V += rate;
            if(p->vout_ref_amp_V > p->vout_ref_amp_target_V) { p->vout_ref_amp_V = p->vout_ref_amp_target_V; }
        }
        else if(p->vout_ref_amp_V > p->vout_ref_amp_target_V)
        {
            p->vout_ref_amp_V -= rate;
            if(p->vout_ref_amp_V < p->vout_ref_amp_target_V) { p->vout_ref_amp_V = p->vout_ref_amp_target_V; }
        }
    }

    if(p->vff_gain < p->vff_target)
    {
        p->vff_gain += VFF_RAMP_RATE_PER_MS;
        if(p->vff_gain > p->vff_target) { p->vff_gain = p->vff_target; }
    }
    else if(p->vff_gain > p->vff_target)
    {
        p->vff_gain -= VFF_RAMP_RATE_PER_MS;
        if(p->vff_gain < p->vff_target) { p->vff_gain = p->vff_target; }
    }

    if(p->q_ref_pu < p->q_ref_target_pu)
    {
        p->q_ref_pu += Q_REF_RAMP_RATE_PER_MS;
        if(p->q_ref_pu > p->q_ref_target_pu) { p->q_ref_pu = p->q_ref_target_pu; }
    }
    else if(p->q_ref_pu > p->q_ref_target_pu)
    {
        p->q_ref_pu -= Q_REF_RAMP_RATE_PER_MS;
        if(p->q_ref_pu < p->q_ref_target_pu) { p->q_ref_pu = p->q_ref_target_pu; }
    }

    if(p->active_pwr_ref_kW < p->active_pwr_ref_target_kW)
    {
        p->active_pwr_ref_kW += PWR_REF_RAMP_RATE_KW_PER_MS;
        if(p->active_pwr_ref_kW > p->active_pwr_ref_target_kW) { p->active_pwr_ref_kW = p->active_pwr_ref_target_kW; }
    }
    else if(p->active_pwr_ref_kW > p->active_pwr_ref_target_kW)
    {
        p->active_pwr_ref_kW -= PWR_REF_RAMP_RATE_KW_PER_MS;
        if(p->active_pwr_ref_kW < p->active_pwr_ref_target_kW) { p->active_pwr_ref_kW = p->active_pwr_ref_target_kW; }
    }
    if(p->reactive_pwr_ref_kvar < p->reactive_pwr_ref_target_kvar)
    {
        p->reactive_pwr_ref_kvar += PWR_REF_RAMP_RATE_KVAR_PER_MS;
        if(p->reactive_pwr_ref_kvar > p->reactive_pwr_ref_target_kvar) { p->reactive_pwr_ref_kvar = p->reactive_pwr_ref_target_kvar; }
    }
    else if(p->reactive_pwr_ref_kvar > p->reactive_pwr_ref_target_kvar)
    {
        p->reactive_pwr_ref_kvar -= PWR_REF_RAMP_RATE_KVAR_PER_MS;
        if(p->reactive_pwr_ref_kvar < p->reactive_pwr_ref_target_kvar) { p->reactive_pwr_ref_kvar = p->reactive_pwr_ref_target_kvar; }
    }
}

/* ============================================================================
 * Inverter_BypassSyncStep()  –  Called in ISR_EPWM1 when bypass_sync_req=1
 *
 * Tracks bypass voltage angle using a single-phase SPLL (bypass_pll) on the
 * R-phase bypass voltage (ADCA6). Matches UPS_Inv_P65x exactly: ref applies
 * NO phase-correction loop on top of the PLL at all -- its SOGI-PLL's own
 * tracked angle (pll.theta) is used directly as the output angle
 * (isr.h:1713, angleSPLL_radians = pll.theta), and the bypass-sync "ready"
 * flag (SW1.Sync_ok, sm_inv.c:668-687) is gated purely on the PLL's own
 * internal lock flag (pll.locked, a vq_error threshold inside the SOGI-PLL
 * itself) with an asymmetric debounce: 1 s of continuous lock to set, 100 ms
 * of continuous unlock to clear. There was previously a sync_pi PI
 * controller here computing a phase-error-based Δf correction -- ref has
 * no such loop; sync_pi was dead code (PI_Step was never called on it) and
 * has been removed.
 *
 * sync_lock_rad (operator-settable, inv_sync_lock_range_deg) is kept and
 * ANDed onto the lock decision below as an extra safety margin on top of
 * ref's PLL-lock-only criterion -- a deliberate addition beyond the ref
 * port, not something ref itself does.
 *
 * The separate output-vs-bypass voltage-magnitude agreement gate ref also
 * requires before actually permitting a transfer (check_volt_difference(),
 * sm_inv.c:459-474, sustained for ~50 samples) is handled elsewhere: the
 * filtered per-phase diffs computed below (sync_filt_diff_u/v/w_V) are
 * relayed to CPU2 and gated with a sustained ms-counter in
 * bypass_sequencer.c (transfer_count_ms/retransfer_count_ms) -- already a
 * faithful match, nothing to change there.
 *
 * Algorithm:
 *   1. Clarke αβ on bypass voltages (R/Y/B) → atan2(β, α) = bypass_angle_inst
 *   2. Low-pass track bypass_angle with IIR (avoids atan2 discontinuities
 *      by operating on the phase error Δθ, then integrating)
 *   3. Residual phase error e = wrap(vout_angle − bypass_angle, ±π)
 *   4. Lock debounce on (bypass_pll.locked && |e|<sync_lock_rad): 1 s
 *      continuously true sets bypass_synced; 100 ms continuously false
 *      (either condition) clears it.
 * ========================================================================== */

/* Ref's SW1.Sync_ok debounce (sm_inv.c:668-687): 100 ticks at its own 10 ms
 * task rate = 1 s continuous lock to set; 10 ticks = 100 ms continuous
 * unlock to clear. Converted to real-time counts at this function's live
 * per-call Ts (p->Ts) rather than a fixed tick count, since it runs every
 * ISR_EPWM1 call and Ts varies with Fsw/update-mode (see file header). */
#define SYNC_LOCK_CONFIRM_S    1.0f
#define SYNC_UNLOCK_CONFIRM_S  0.1f

static uint32_t s_sync_lock_count   = 0UL;
static uint32_t s_sync_unlock_count = 0UL;

void Inverter_BypassSyncStep(InverterCtrl_t *p)
{
    /* A5: Per-phase IIR voltage difference filtering (α=0.98, TC ≈ 25 ms at
     * 16 kHz). Runs unconditionally — BypassTransferStep reads these
     * fields at 1 ms rate. Matches ref's check_volt_difference()
     * (sm_inv.c:459-474) exactly: filters the RAW INSTANTANEOUS per-phase
     * sample difference directly (same SYNC_FILT_ALPHA=0.98 ref itself
     * uses) -- NOT RMS (that's a different, apparently display-only ref
     * diff, dA_rms at sm_inv.c:1274) and NOT a decaying peak hold either.
     *
     * Ref computes TWO separate diffs here, and so do we:
     *  - Transfer check:   |Voutput - Vbypass|  -> sync_filt_diff_u/v/w_V
     *    (gates BYPASS_STATE_TRANSFER_TRACK in bypass_sequencer.c)
     *  - Retransfer check: |Voutput + Vinv|     -> sync_retxfer_diff_u/v/w_V
     *    (gates BYPASS_STATE_RETRANSFER_TRACK) -- PLUS, not minus: ref's
     *    comment explains vOutput is ADC-inverted while vInv is not;
     *    confirmed this port has the identical convention
     *    (adc_setup.c: vout_u_V = -BipolarFromRaw(...), vinv_u_V =
     *    BipolarFromRaw(...) unnegated) -- so the same + applies here. */
#define SYNC_FILT_ALPHA  0.98f
    {
        float inst_u = fabsf(p->vout_V.a - g_adc_shadow.vbypass_r_V);
        float inst_v = fabsf(p->vout_V.b - g_adc_shadow.vbypass_y_V);
        float inst_w = fabsf(p->vout_V.c - g_adc_shadow.vbypass_b_V);
        p->sync_filt_diff_u_V = SYNC_FILT_ALPHA * p->sync_filt_diff_u_V +
                                (1.0f - SYNC_FILT_ALPHA) * inst_u;
        p->sync_filt_diff_v_V = SYNC_FILT_ALPHA * p->sync_filt_diff_v_V +
                                (1.0f - SYNC_FILT_ALPHA) * inst_v;
        p->sync_filt_diff_w_V = SYNC_FILT_ALPHA * p->sync_filt_diff_w_V +
                                (1.0f - SYNC_FILT_ALPHA) * inst_w;

        float retxfer_u = fabsf(p->vout_V.a + p->vinv_V.a);
        float retxfer_v = fabsf(p->vout_V.b + p->vinv_V.b);
        float retxfer_w = fabsf(p->vout_V.c + p->vinv_V.c);
        p->sync_retxfer_diff_u_V = SYNC_FILT_ALPHA * p->sync_retxfer_diff_u_V +
                                   (1.0f - SYNC_FILT_ALPHA) * retxfer_u;
        p->sync_retxfer_diff_v_V = SYNC_FILT_ALPHA * p->sync_retxfer_diff_v_V +
                                   (1.0f - SYNC_FILT_ALPHA) * retxfer_v;
        p->sync_retxfer_diff_w_V = SYNC_FILT_ALPHA * p->sync_retxfer_diff_w_V +
                                   (1.0f - SYNC_FILT_ALPHA) * retxfer_w;
    }

    /* A4: Bypass phase reversal detection.
     * Tracks the angular progression of the bypass positive-sequence vector
     * each sample.  Normal (ABC) sequence: theta advances → delta_theta > 0.
     * Reversed (ACB) sequence: theta retreats → delta_theta < 0.
     * Gate: 0.02–1.0 rad/sample window rejects noise and full-cycle wraps.
     * Counter range −300..100: set flag at +100 (100-sample confirm),
     * clear flag at −300 (400-sample clear after set).                         */
    {
        static float s_bypass_theta_prev = 0.0f;
        float theta_inst = atan2f(p->bypass_pll.v_beta_pos, p->bypass_pll.v_alpha_pos);
        float delta = theta_inst - s_bypass_theta_prev;
        if(delta >  PI_F) { delta -= TWO_PI_F; }
        if(delta < -PI_F) { delta += TWO_PI_F; }
        s_bypass_theta_prev = theta_inst;

        if(delta < -0.02f && delta > -1.0f)
        {
            if(p->phase_rev_count < 100) { p->phase_rev_count++; }
        }
        else if(delta > 0.02f)
        {
            if(p->phase_rev_count > -300) { p->phase_rev_count--; }
        }
        if(p->phase_rev_count >= 100)  { p->bypass_phase_reversed = 1U; }
        if(p->phase_rev_count <= -300) { p->bypass_phase_reversed = 0U; }
    }

    if(!p->bypass_sync_req) { return; }

    /* In UPS_Inv the modulation angle is already driven from the tracking PLL,
     * so sync state is mainly a lock qualification plus residual phase error. */
    float target_angle = p->bypass_angle + p->sync_phase_rad;
    if(target_angle >= TWO_PI_F) { target_angle -= TWO_PI_F; }
    if(target_angle < 0.0f)      { target_angle += TWO_PI_F; }
    float e = p->vout_angle - target_angle;
    if(e >  PI_F) { e -= TWO_PI_F; }
    if(e < -PI_F) { e += TWO_PI_F; }
    p->sync_error_rad = e;

    /* Step 4: Lock debounce -- ref's SW1.Sync_ok timing (asymmetric 1 s set /
     * 100 ms clear), ANDed with the operator-settable phase margin
     * (sync_lock_rad) as an extra safety check ref itself doesn't have. */
    uint32_t lock_confirm_ticks   = (uint32_t)(SYNC_LOCK_CONFIRM_S   / p->Ts);
    uint32_t unlock_confirm_ticks = (uint32_t)(SYNC_UNLOCK_CONFIRM_S / p->Ts);
    if(lock_confirm_ticks   == 0UL) { lock_confirm_ticks   = 1UL; }
    if(unlock_confirm_ticks == 0UL) { unlock_confirm_ticks = 1UL; }

    if(p->bypass_pll.locked && (fabsf(e) < p->sync_lock_rad))
    {
        if(++s_sync_lock_count >= lock_confirm_ticks)
        {
            s_sync_lock_count   = 0UL;
            p->bypass_synced    = 1U;
            s_sync_unlock_count = 0UL;
        }
    }
    else
    {
        s_sync_lock_count = 0UL;
        if(++s_sync_unlock_count >= unlock_confirm_ticks)
        {
            s_sync_unlock_count = 0UL;
            p->bypass_synced    = 0U;
        }
    }
}

/* ============================================================================
 * Inverter_ApplyParams()  –  Called from ISR_CPUTIMER0 on IPC_FLAG_CPU2_PARAM_UPDATE
 *
 * Maps advanced parameters received from CPU2 onto the live PI controllers
 * and configuration fields.  Only applies a value if it is in a plausible
 * non-zero range so that an uninitialised CPU2 payload does not corrupt gains.
 *
 * IPC field → controller mapping:
 *   op_v_pos_iq_kp/ki/out_max/out_min → positive-sequence q-axis voltage loop
 *   op_v_pos_id_kp/ki/out_max/out_min → positive-sequence d-axis voltage loop
 *   inv_voltage_ref_V (RMS)           → vout_ref_amp_V (peak = V × √2)
 *   inv_sync_lock_range_deg           → sync_lock_rad (bypass-sync phase margin)
 *   inv_harm_enable                   → harm_enable bitfield
 *
 * inv_sync_freq_diff_hz (ipc_shared.h) is RESERVED, no longer consumed --
 * it fed the removed sync_pi frequency-correction PI (see
 * Inverter_BypassSyncStep()'s header comment), which had no ref/
 * UPS_Inv_P65x counterpart. inv_sync_lock_range_deg is kept and wired to
 * sync_lock_rad deliberately, as an extra safety margin layered on top of
 * ref's PLL-lock-only criterion -- not itself a ref port.
 * ========================================================================== */
void Inverter_ApplyParams(InverterCtrl_t *p, const volatile Cpu2ToCpu1_t *par)
{
    float kp, ki, out_max, out_min;

    /* Transducer full-scale calibration -- see ups_control.h's field
     * comments. Falls back to the compiled default set in Inverter_Init()
     * if these registers are still 0 (uncalibrated). */
    if(par->output_v_fullscale_V > 0.0f) { p->output_v_fullscale_V = par->output_v_fullscale_V; }
    if(par->inv_v_fullscale_V    > 0.0f) { p->inv_v_fullscale_V    = par->inv_v_fullscale_V; }
    if(par->bypass_v_fullscale_V > 0.0f) { p->bypass_v_fullscale_V = par->bypass_v_fullscale_V; }

    /* --- Positive-sequence q-axis voltage loop -------------------------- */
    kp      = par->op_v_pos_iq_kp;
    ki      = par->op_v_pos_iq_ki;
    out_max = par->op_v_pos_iq_out_max;
    out_min = par->op_v_pos_iq_out_min;
    if(kp > 0.0f && ki >= 0.0f && out_max > 0.0f)
    {
        p->gv_pos_iq_pi.kp = kp;  p->gv_pos_iq_pi.ki = ki;
        p->gv_pos_iq_pi.out_max = out_max;  p->gv_pos_iq_pi.out_min = out_min;
    }

    /* --- Positive-sequence d-axis voltage loop -------------------------- */
    kp      = par->op_v_pos_id_kp;
    ki      = par->op_v_pos_id_ki;
    out_max = par->op_v_pos_id_out_max;
    out_min = par->op_v_pos_id_out_min;
    if(kp > 0.0f && ki >= 0.0f && out_max > 0.0f)
    {
        p->gv_pos_id_pi.kp = kp;  p->gv_pos_id_pi.ki = ki;
        p->gv_pos_id_pi.out_max = out_max;  p->gv_pos_id_pi.out_min = out_min;
    }

    kp      = par->op_v_neg_iq_kp;
    ki      = par->op_v_neg_iq_ki;
    out_max = par->op_v_neg_iq_out_max;
    out_min = par->op_v_neg_iq_out_min;
    if(kp > 0.0f && ki >= 0.0f && out_max > 0.0f)
    {
        p->gv_neg_iq_pi.kp = kp;  p->gv_neg_iq_pi.ki = ki;
        p->gv_neg_iq_pi.out_max = out_max;  p->gv_neg_iq_pi.out_min = out_min;
    }

    kp      = par->op_v_neg_id_kp;
    ki      = par->op_v_neg_id_ki;
    out_max = par->op_v_neg_id_out_max;
    out_min = par->op_v_neg_id_out_min;
    if(kp > 0.0f && ki >= 0.0f && out_max > 0.0f)
    {
        p->gv_neg_id_pi.kp = kp;  p->gv_neg_id_pi.ki = ki;
        p->gv_neg_id_pi.out_max = out_max;  p->gv_neg_id_pi.out_min = out_min;
    }

    /* --- Output voltage reference (RMS → peak) ---------------------------
     * Only the TARGET moves here -- Inverter_RampStep() ramps the live
     * vout_ref_amp_V toward it (both up and down), so a Modbus-commanded
     * change (e.g. parallel modules tracking a common HMI-adjusted
     * reference) never steps the real output instantly. */
    if(par->inv_voltage_ref_V > 0.0f)
    {
        p->vout_ref_amp_target_V = par->inv_voltage_ref_V * 1.41421356f;
    }

    if(par->inv_g_vff >= 0.0f)         { p->vff_target = par->inv_g_vff; } /* A8: ramp to new target */
    if(par->inv_g_hc >= 0.0f)          { p->harm_gain = -par->inv_g_hc; }
    if(par->inv_g_delta_i >= 0.0f)     { p->share_delta_gain = par->inv_g_delta_i; }
    if(par->inv_g_iff >= 0.0f)         { p->iff_gain = par->inv_g_iff; }
    /* Reference setting is entered as a positive magnitude and applied with
     * a negative sign in the zero-sequence current path. */
    p->iz_gain = -par->inv_g_iz;
    if(par->inv_g_invc >= 0.0f)        { p->invc_gain = par->inv_g_invc; }
    if(par->inv_line_drop_comp >= 0.0f){ p->line_drop_gain = par->inv_line_drop_comp; }
    if(par->inv_retransfer_v_diff_V > 0.0f)
    {
        p->retransfer_v_diff_V = par->inv_retransfer_v_diff_V;
    }
    if(par->inv_sync_phase_deg > -360.0f && par->inv_sync_phase_deg < 360.0f)
    {
        p->sync_phase_rad = par->inv_sync_phase_deg * (PI_F / 180.0f);
    }
    if(par->inv_sync_lock_range_deg > 0.0f)
    {
        p->sync_lock_rad = par->inv_sync_lock_range_deg * (PI_F / 180.0f);
    }
    if(par->inv_retransfer_ovlp_ms > 0U)
    {
        p->retransfer_ovlp_ms = par->inv_retransfer_ovlp_ms;
    }
    if(par->inv_transfer_delay_ms > 0U)
    {
        p->transfer_delay_ms = par->inv_transfer_delay_ms;
    }
    if(par->inv_async_xfer_delay_ms > 0U)
    {
        p->async_xfer_delay_ms = par->inv_async_xfer_delay_ms;
    }

    /* --- Harmonic compensation per-harmonic enable bitfield -------------- */
    p->harm_enable = par->inv_harm_enable & HARM_ENABLE_MASK_DEFAULT;

    /* --- Test mode / open loop (unconditional -- 0 is a valid, meaningful
     * value for both, unlike the ">0 means apply" params above). ----------
     * test_mode: 0=normal, 1=forced bench start, 3=grid-tied power export.
     * open_loop: independent flag, composable with either test_mode value.
     * See InverterCtrl_t's own comment (ups_control.h) and Inverter_Step(). */
    p->test_mode = par->inv_test_mode;
    p->open_loop = par->inv_open_loop;
    p->active_pwr_ref_target_kW     = par->inv_active_pwr_ref_kW;
    p->reactive_pwr_ref_target_kvar = par->inv_reactive_pwr_ref_kvar;

    /* --- E_mu: Uniform ADALINE learning rate for all harmonic orders ------ */
    if(par->inv_harm_mu > 0.0f && par->inv_harm_mu < 1.0f)
    {
        uint16_t i;
        for(i = 0U; i < HARM_NUM_ORDERS; i++)
        {
            p->harm_u[i].mu = par->inv_harm_mu;
            p->harm_v[i].mu = par->inv_harm_mu;
            p->harm_w[i].mu = par->inv_harm_mu;
        }
    }
}
