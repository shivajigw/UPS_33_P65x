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
 *
 * Called from ISR_EPWM1 at Fsw (rectifier-synchronous update).
 * DC bus outer loop is called from ISR_CPUTIMER0 at 1 ms (lower BW).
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

#include "driverlib.h"
#include "device.h"
#include "../include/system_params.h"
#include "../include/cla_shared.h"
#include "../include/ups_control.h"
#include <math.h>
#include <string.h>

/* External ADC shadow (written by CLA Task1) */
extern CpuAdcShadow_t g_adc_shadow;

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

/* ============================================================================
 * Rectifier_Init()
 * ========================================================================== */
void Rectifier_Init(RectifierCtrl_t *p, float vdc_ref_V)
{
    memset(p, 0, sizeof(RectifierCtrl_t));

    p->vdc_ref_V       = vdc_ref_V;
    p->vdc_variable_mode = 0U;    /* Fixed DC bus by default                  */
    p->vdc_vin_ratio   = 1.35f;   /* Diode bridge ratio: Vdc ≈ 1.35 × VLL    */

    /* DC bus voltage outer PI: BW ~20 Hz, Fsw update (nested in 1ms task)   */
    /* Kp = 2π × BW × C_dc / (3/2 × Vin_peak)  — TODO: tune for actual C_dc  */
    p->vdc_pi.kp     = 0.5f;
    p->vdc_pi.ki     = 0.005f;
    p->vdc_pi.out_min = -OC_INPUT_TRIP_A;
    p->vdc_pi.out_max =  OC_INPUT_TRIP_A;

    /* d-axis current PI (active power): BW ~1 kHz at Fsw                    */
    /* Kp = L × ωc / Vdc_nom; Ki = R × ωc / Vdc_nom  (TODO: tune per LCL)  */
    p->id_pi.kp      = 2.0f;
    p->id_pi.ki      = 0.02f;
    p->id_pi.out_min = -1.0f;    /* Normalised voltage command                */
    p->id_pi.out_max =  1.0f;

    /* q-axis current PI (reactive power, unity PF target) */
    p->iq_pi.kp      = 2.0f;
    p->iq_pi.ki      = 0.02f;
    p->iq_pi.out_min = -1.0f;
    p->iq_pi.out_max =  1.0f;

    /* SPLL PI: tuned for ~5 Hz phase-lock bandwidth                         */
    p->spll_pi.kp     = 100.0f;
    p->spll_pi.ki     = 1000.0f;
    p->spll_pi.out_min = 2.0f * 3.14159265f * 45.0f;   /* ω at 45 Hz        */
    p->spll_pi.out_max = 2.0f * 3.14159265f * 55.0f;   /* ω at 55 Hz        */
    p->spll_omega      = 2.0f * 3.14159265f * GRID_FREQ_NOM_HZ;
}

/* ============================================================================
 * Rectifier_Step()  –  Called in ISR_EPWM1 at Fsw
 * ========================================================================== */
void Rectifier_Step(RectifierCtrl_t *p)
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
     * PI → ω → integrate → θ
     * ------------------------------------------------------------------ */
    float inv_sqrt3 = 0.57735027f;
    p->vin_ab_V.alpha = (2.0f/3.0f)*(p->vin_V.a - 0.5f*p->vin_V.b - 0.5f*p->vin_V.c);
    p->vin_ab_V.beta  = (2.0f/3.0f)*(inv_sqrt3*(p->vin_V.b - p->vin_V.c))*1.7320508f;

    p->spll_sin = sinf(p->spll_angle);
    p->spll_cos = cosf(p->spll_angle);

    p->vin_dq_V.d =  p->vin_ab_V.alpha * p->spll_cos + p->vin_ab_V.beta * p->spll_sin;
    p->vin_dq_V.q = -p->vin_ab_V.alpha * p->spll_sin + p->vin_ab_V.beta * p->spll_cos;

    /* SPLL error = vq (drive to zero) */
    float spll_error = p->vin_dq_V.q;
    p->spll_omega   = PI_Step(&p->spll_pi, spll_error);
    p->spll_freq_hz = p->spll_omega / (2.0f * 3.14159265f);

    /* Integrate angle (Euler, Ts = 1/Fsw) */
    float ts_sw = 1.0f / (float)SW_FREQ_DEFAULT_HZ;  /* TODO: use runtime Fsw */
    p->spll_angle += p->spll_omega * ts_sw;
    if(p->spll_angle > 2.0f * 3.14159265f) { p->spll_angle -= 2.0f * 3.14159265f; }

    /* Lock detection: |spll_freq_hz - 50| < 0.5 Hz for 200 ms              */
    float freq_err = p->spll_freq_hz - GRID_FREQ_NOM_HZ;
    p->grid_locked = (freq_err > -0.5f && freq_err < 0.5f) ? 1U : 0U;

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

    /* -------------------------------------------------------------------
     * Step 4: Clarke + Park on input current
     * ------------------------------------------------------------------ */
    p->iin_ab_A.alpha = (2.0f/3.0f)*(p->iin_A.a - 0.5f*p->iin_A.b - 0.5f*p->iin_A.c);
    p->iin_ab_A.beta  = (2.0f/3.0f)*(inv_sqrt3*(p->iin_A.b - p->iin_A.c))*1.7320508f;

    p->iin_dq_A.d =  p->iin_ab_A.alpha * p->spll_cos + p->iin_ab_A.beta * p->spll_sin;
    p->iin_dq_A.q = -p->iin_ab_A.alpha * p->spll_sin + p->iin_ab_A.beta * p->spll_cos;

    /* -------------------------------------------------------------------
     * Step 5: Inner current loop (dq)
     * id_ref comes from outer DC bus loop (updated in ISR_CPUTIMER0 at 1ms)
     * iq_ref = 0 for unity power factor
     * Feed-forward: add vd/vq to decouple (cross-coupling terms ωL·iq, ωL·id)
     * ------------------------------------------------------------------ */
    float id_err = p->id_ref_A - p->iin_dq_A.d;
    float iq_err = p->iq_ref_A - p->iin_dq_A.q;

    p->mod_dq.d = PI_Step(&p->id_pi, id_err) + p->ff_vd_V;
    p->mod_dq.q = PI_Step(&p->iq_pi, iq_err) + p->ff_vq_V;

    /* Feed-forward voltage (grid voltage in dq, normalised to Vdc/2)        */
    p->ff_vd_V = p->vin_dq_V.d / (p->vdc_meas_V * 0.5f);
    p->ff_vq_V = p->vin_dq_V.q / (p->vdc_meas_V * 0.5f);

    /* -------------------------------------------------------------------
     * Step 6: Inverse Park → αβ modulation
     * ------------------------------------------------------------------ */
    p->mod_ab.alpha = p->mod_dq.d * p->spll_cos - p->mod_dq.q * p->spll_sin;
    p->mod_ab.beta  = p->mod_dq.d * p->spll_sin + p->mod_dq.q * p->spll_cos;

    /* -------------------------------------------------------------------
     * Step 7: Inverse Clarke → 3-phase modulation indices
     * ------------------------------------------------------------------ */
    p->mod_r = p->mod_ab.alpha;
    p->mod_y = -0.5f * p->mod_ab.alpha + 0.8660254f * p->mod_ab.beta;
    p->mod_b = -0.5f * p->mod_ab.alpha - 0.8660254f * p->mod_ab.beta;

    /* Clamp modulation to [−1, +1] */
    if(p->mod_r >  1.0f) p->mod_r =  1.0f;
    if(p->mod_r < -1.0f) p->mod_r = -1.0f;
    if(p->mod_y >  1.0f) p->mod_y =  1.0f;
    if(p->mod_y < -1.0f) p->mod_y = -1.0f;
    if(p->mod_b >  1.0f) p->mod_b =  1.0f;
    if(p->mod_b < -1.0f) p->mod_b = -1.0f;

    /* -------------------------------------------------------------------
     * Step 8: Write PWM compare values (3-level NPC modulation)
     * For 3-level NPC:
     *   If mod >= 0: T1_CMP = period*(1-mod), T2_CMP = period
     *   If mod < 0:  T1_CMP = period,         T2_CMP = period*(1+mod)
     * TBPRD is the half-period for up-down count.
     * ------------------------------------------------------------------ */
    uint16_t period = EPWM_getTimeBasePeriod(EPWM1_BASE);

    /* Rectifier R phase (EPWM1: T1/T3, EPWM2: T2/T4) */
    if(p->mod_r >= 0.0f)
    {
        EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A,
            (uint16_t)(period * (1.0f - p->mod_r)));
        EPWM_setCounterCompareValue(EPWM2_BASE, EPWM_COUNTER_COMPARE_A, period);
    }
    else
    {
        EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A, period);
        EPWM_setCounterCompareValue(EPWM2_BASE, EPWM_COUNTER_COMPARE_A,
            (uint16_t)(period * (1.0f + p->mod_r)));
    }

    /* Rectifier Y phase (EPWM3: T1/T3, EPWM4: T2/T4) */
    if(p->mod_y >= 0.0f)
    {
        EPWM_setCounterCompareValue(EPWM3_BASE, EPWM_COUNTER_COMPARE_A,
            (uint16_t)(period * (1.0f - p->mod_y)));
        EPWM_setCounterCompareValue(EPWM4_BASE, EPWM_COUNTER_COMPARE_A, period);
    }
    else
    {
        EPWM_setCounterCompareValue(EPWM3_BASE, EPWM_COUNTER_COMPARE_A, period);
        EPWM_setCounterCompareValue(EPWM4_BASE, EPWM_COUNTER_COMPARE_A,
            (uint16_t)(period * (1.0f + p->mod_y)));
    }

    /* Rectifier B phase (EPWM5: T1/T3, EPWM14: T2/T4) */
    if(p->mod_b >= 0.0f)
    {
        EPWM_setCounterCompareValue(EPWM5_BASE, EPWM_COUNTER_COMPARE_A,
            (uint16_t)(period * (1.0f - p->mod_b)));
        EPWM_setCounterCompareValue(EPWM14_BASE, EPWM_COUNTER_COMPARE_A, period);
    }
    else
    {
        EPWM_setCounterCompareValue(EPWM5_BASE, EPWM_COUNTER_COMPARE_A, period);
        EPWM_setCounterCompareValue(EPWM14_BASE, EPWM_COUNTER_COMPARE_A,
            (uint16_t)(period * (1.0f + p->mod_b)));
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
 * Rectifier_Enable() / Rectifier_Disable()
 * ========================================================================== */
void Rectifier_Enable(RectifierCtrl_t *p)
{
    p->enabled = 1U;
    GPIO_writePin(66U, 0U);    /* Clear Rect Block output (pin112)            */
    PWM_EnableRectifier();
}

void Rectifier_Disable(RectifierCtrl_t *p)
{
    p->enabled = 0U;
    PWM_DisableRectifier();
    GPIO_writePin(66U, 1U);    /* Assert Rect Block (pin112)                  */
    /* Reset integrators */
    p->id_pi.integrator = 0.0f;
    p->iq_pi.integrator = 0.0f;
    p->vdc_pi.integrator = 0.0f;
}
