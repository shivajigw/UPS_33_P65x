/*******************************************************************************
 * dcbalancer_ctrl.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * DC Midpoint Balancer Controller.
 *
 * Purpose: Maintain balance between DC bus positive rail (+Vdc/2) and
 * negative rail (−Vdc/2) of the 3-level NPC topology.
 * Without balancing, capacitor voltage imbalance increases THD and can
 * exceed IGBT voltage ratings.
 *
 * Control: PI(imbalance_V) → duty → EPWM17 (T1/T2)
 *   imbalance_V = vdc_pos_V − (vdc_total_V / 2)
 *   Positive imbalance → positive rail too high → increase T1 duty
 *   The DC balance bridge transfers charge between positive and negative rails.
 *
 * ADC channels:
 *   vdc_pos:  ADCA10 (pin62) – DC Bus Positive
 *   vdc_neg:  ADCB10 (pin61) – DC Bus Negative
 *   ibridge:  ADCA14 (pin44) – DC Balance Bridge Current (CMPSS-4)
 *
 * PWM output: EPWM17 (GPIO67 pin132 = T1, GPIO68 pin133 = T2)
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/cla_shared.h"
#include "../include/ups_control.h"
#include <math.h>
#include <string.h>

extern CpuAdcShadow_t g_adc_shadow;

static inline float PI_Step_DCB(PICtrl_t *pi, float error)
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
 * DcBalancer_Init()
 * ========================================================================== */
void DcBalancer_Init(DcBalancerCtrl_t *p)
{
    memset(p, 0, sizeof(DcBalancerCtrl_t));

    p->balance_ref_V = 0.0f;   /* Target: zero imbalance                      */

    /* Balancer PI: slow BW (~5 Hz). ki correct at Ts = 1/(2×SW_FREQ_DEFAULT_HZ)
     * (DcBalancer_Step runs every ISR_EPWM1 call, same cadence as the
     * inverter) -- ki_10k × (10000/16000), a legacy rate-scaling factor
     * from an earlier design point, kept as-is rather than re-derived. */
    p->balance_pi.kp     = 0.05f;
    p->balance_pi.ki     = 0.0003125f;  /* ki_10k × (10000/16000) */
    p->balance_pi.out_min = 0.02f;   /* Minimum duty (avoid zero crossing)    */
    p->balance_pi.out_max = 0.48f;   /* Maximum duty (< 50% for safety)       */
}

/* ============================================================================
 * DcBalancer_RescaleGains()
 * balance_pi.ki above is correct only at Ts = 1/(2×SW_FREQ_DEFAULT_HZ) but
 * set once, at boot -- before a custom Fsw is ever applied
 * (PWM_SetRectifierTiming(), main_cpu1.c). Call this once, right after
 * that happens, to rescale ki by (Ts_new/Ts_default) -- a no-op at the
 * compiled default, proportional otherwise. kp is untouched (not Ts-
 * dependent).
 * ========================================================================== */
void DcBalancer_RescaleGains(DcBalancerCtrl_t *p)
{
    float ts_default = 1.0f / (2.0f * (float)SW_FREQ_DEFAULT_HZ);
    float ts_new = (float)EPWM_getTimeBasePeriod(EPWM17_BASE) / (float)CPU_FREQ_HZ;
    float ratio;
    if(PWM_IsSingleUpdateMode()) { ts_new *= 2.0f; }
    ratio = ts_new / ts_default;

    p->balance_pi.ki *= ratio;
}

/* ============================================================================
 * DcBalancer_Step()  –  Called in ISR_EPWM1 at 2×Fsw (variable)
 * ========================================================================== */
void DcBalancer_Step(DcBalancerCtrl_t *p)
{
    if(!p->enabled)
    {
        p->duty = 0.0f;
        return;
    }

    /* Step 1: Read DC bus rails */
    p->vdc_pos_V = g_adc_shadow.vdc_pos_V;
    p->vdc_neg_V = g_adc_shadow.vdc_neg_V;
    p->ibridge_dcbal_A = g_adc_shadow.ibridge_dcbal_A;

    /* Step 2: Compute imbalance */
    /* vdc_neg_V is measured as a magnitude (positive ADC reading for negative rail) */
    float vdc_half = g_adc_shadow.vdc_total_V * 0.5f;
    p->vdc_imbalance_V = p->vdc_pos_V - vdc_half;   /* + = positive rail high */

    /* Step 3: Balancer PI */
    float err = p->balance_ref_V - p->vdc_imbalance_V;
    p->duty = PI_Step_DCB(&p->balance_pi, err);

    /* Step 4: Write EPWM17 compare value */
    uint16_t period = EPWM_getTimeBasePeriod(EPWM17_BASE);
    uint16_t cmp    = (uint16_t)(p->duty * (float)period);
    EPWM_setCounterCompareValue(EPWM17_BASE, EPWM_COUNTER_COMPARE_A, cmp);
    EPWM_setCounterCompareValue(EPWM17_BASE, EPWM_COUNTER_COMPARE_B, period - cmp);
}

/* ============================================================================
 * DcBalancer_Enable() / DcBalancer_Disable()
 * ========================================================================== */
void DcBalancer_Enable(DcBalancerCtrl_t *p)
{
    p->enabled = 1U;
    GPIO_writePin(DCBAL_BLOCK, 0U);  /* Clear DCBal Block (pin79) */
    PWM_EnableDcBalancer();
}

void DcBalancer_Disable(DcBalancerCtrl_t *p)
{
    p->enabled = 0U;
    p->duty    = 0.0f;
    PWM_DisableDcBalancer();
    GPIO_writePin(DCBAL_BLOCK, 1U);  /* Assert DCBal Block (pin79) */
    p->balance_pi.integrator = 0.0f;
}
