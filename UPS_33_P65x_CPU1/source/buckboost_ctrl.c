/*******************************************************************************
 * buckboost_ctrl.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * 3-level DC-DC Converter (Buck-Boost) Controller.
 *
 * Topology: 3-level NPC DC-DC (T1-T4 switches), provides:
 *   CHARGE mode  : DC bus → battery (CC/CV charging profile)
 *   DISCHARGE mode: battery → DC bus support during mains failure
 *   TEST mode    : controlled discharge to programmable DOD for battery test
 *
 * Control structure:
 *   Charge CC:  PI(ibatt_ref − ibatt_meas) → duty
 *   Charge CV:  PI(vbatt_ref − vbatt_meas) → ibatt_ref → inner current loop
 *   Discharge:  PI(vdc_ref − vdc_meas) → ibatt_ref → inner current loop
 *   Test:       Track SOC/DOD → switch to CC charge when DOD target reached
 *
 * Called from ISR_EPWM1 at Fsw (inside s_rect_div block, same rate as rectifier).
 * Bridge current feedback via ADCB4 (CMPSS-5) for hardware OC protection.
 *
 * ADC channels:
 *   ibatt:    ADCA4  (pin39) – Battery Current-1
 *   vbatt:    ADCA11 (pin63) – Battery Voltage Positive
 *   ibridge:  ADCB4  (pin64) – Buck/Boost Bridge Current (CMPSS-5)
 *   vdc_total from ADC shadow
 *
 * PWM outputs: EPWM15 (T1/T2), EPWM16 (T4/T3)
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/cla_shared.h"
#include "../include/ups_control.h"
#include <math.h>
#include <string.h>

extern CpuAdcShadow_t g_adc_shadow;

/* TS_SW computed at runtime from EPWM15 period register — adapts to variable Fsw */

static inline float PI_Step_BB(PICtrl_t *pi, float error)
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
 * BuckBoost_Init()
 * ========================================================================== */
void BuckBoost_Init(BuckBoostCtrl_t *p)
{
    memset(p, 0, sizeof(BuckBoostCtrl_t));

    p->mode          = BB_MODE_IDLE;
    p->ibatt_ref_A   = 0.0f;
    p->vbatt_ref_V   = (float)BATTERY_VOLT_MAX_V;
    p->vdc_ref_V     = (float)DC_BUS_DEFAULT_REF_V;  /* Matched to rectifier   */
    p->dod_target_pct = (float)BATTERY_DOD_DEFAULT_PCT;
    p->soc_est_pct   = 100.0f;   /* Assume full at start                      */
    p->batt_float_v_V = (float)BATTERY_VOLT_MAX_V;
    p->batt_boost_v_V = (float)BATTERY_VOLT_MAX_V;
    p->batt_ext_boost_v_V = (float)BATTERY_VOLT_MAX_V;
    p->batt_low_trip_v_V  = (float)BATTERY_VOLT_MIN_V;
    p->batt_nominal_v_V   = (float)BATTERY_VOLT_NOM_V;
    p->charge_curr_limit_A = (float)BATTERY_CURR_CHG_MAX_A;
    p->discharge_curr_limit_A = (float)BATTERY_CURR_DCH_MAX_A;
    p->bridge_peak_curr_limit_A = (float)OC_BB_BRIDGE_TRIP_A;
    p->boost_voltage_ref_V = (float)DC_BUS_DEFAULT_REF_V;
    p->buck_to_boost_v_V = (float)DC_BUS_DEFAULT_REF_V - 20.0f;
    p->boost_to_buck_v_V = (float)DC_BUS_DEFAULT_REF_V + 20.0f;
    p->support_active = 0U;

    /* Inner battery current PI: BW ~500 Hz, tuned for Fsw (default 8 kHz).
     * ki = kp × 2π × BW_HZ × Ts_sw = 0.02 × 2π × 500 × (1/8000) ≈ 0.007854 */
    p->ibatt_pi.kp     = 0.02f;
    p->ibatt_pi.ki     = p->ibatt_pi.kp * 2.0f * 3.14159265f
                         * (float)BB_CURR_BW_HZ / (float)SW_FREQ_DEFAULT_HZ;
    p->ibatt_pi.out_min = 0.0f;
    p->ibatt_pi.out_max = 0.95f;   /* Max duty cycle */

    /* Battery voltage PI (CV mode outer loop): BW ~5 Hz.
     * ki rescaled from 1ms to Fsw: 0.005 × (1/8000)/(1/1000) = 0.000625    */
    p->vbatt_pi.kp     = 0.5f;
    p->vbatt_pi.ki     = 0.000625f;
    p->vbatt_pi.out_min = 0.0f;
    p->vbatt_pi.out_max = (float)BATTERY_CURR_CHG_MAX_A;

    /* DC bus support PI (discharge mode): BW ~20 Hz.
     * ki rescaled from 1ms to Fsw: 0.003 × (1/8000)/(1/1000) = 0.000375    */
    p->vdc_pi.kp     = 0.3f;
    p->vdc_pi.ki     = 0.000375f;
    p->vdc_pi.out_min = 0.0f;
    p->vdc_pi.out_max = (float)BATTERY_CURR_DCH_MAX_A;
}

/* ============================================================================
 * BuckBoost_Step()  –  Called in ISR_EPWM1 at Fsw (inside s_rect_div block)
 * ========================================================================== */
void BuckBoost_Step(BuckBoostCtrl_t *p)
{
    if(!p->enabled)
    {
        p->duty = 0.0f;
        return;
    }

    if(p->batt_nominal_v_V < 1.0f)
    {
        p->batt_nominal_v_V = (float)BATTERY_VOLT_NOM_V;
    }

    /* Switching period — computed at runtime to track variable Fsw           */
    float ts_sw = 2.0f * (float)EPWM_getTimeBasePeriod(EPWM15_BASE)
                       / (float)CPU_FREQ_HZ;

    /* Step 1: Read ADC results */
    p->ibatt_A      = g_adc_shadow.ibatt_A;
    p->vbatt_V      = g_adc_shadow.vbatt_V;
    p->ibridge_bb_A = g_adc_shadow.ibridge_bb_A;
    p->vdc_total_V  = g_adc_shadow.vdc_total_V;

    float duty = 0.0f;

    switch(p->mode)
    {
        /* ---------------------------------------------------------------
         * CHARGE CC: Constant current, ibatt_ref set by Modbus/sequencer
         * ------------------------------------------------------------- */
        case BB_MODE_CHARGE_CC:
        {
            /* Check if battery voltage reached CV threshold */
            if(p->vbatt_V >= p->vbatt_ref_V)
            {
                p->mode = BB_MODE_CHARGE_CV;
                break;
            }
            float err = p->ibatt_ref_A - p->ibatt_A;
            duty = PI_Step_BB(&p->ibatt_pi, err);
            break;
        }

        /* ---------------------------------------------------------------
         * CHARGE CV: Constant voltage, reduce current as battery fills
         * ------------------------------------------------------------- */
        case BB_MODE_CHARGE_CV:
        {
            /* Outer voltage loop → inner current reference */
            float volt_err = p->vbatt_ref_V - p->vbatt_V;
            p->ibatt_ref_A = PI_Step_BB(&p->vbatt_pi, volt_err);
            if(p->ibatt_ref_A > p->charge_curr_limit_A)
            {
                p->ibatt_ref_A = p->charge_curr_limit_A;
            }

            float curr_err = p->ibatt_ref_A - p->ibatt_A;
            duty = PI_Step_BB(&p->ibatt_pi, curr_err);

            /* Charge complete when current drops below 5% of max */
            if(p->ibatt_A < (float)BATTERY_CURR_CHG_MAX_A * 0.05f)
            {
                p->charge_complete = 1U;
                p->mode = BB_MODE_IDLE;
            }
            break;
        }

        /* ---------------------------------------------------------------
         * DISCHARGE: Battery supports DC bus (UPS on battery mode)
         * ----------------------------------------------------------- */
        case BB_MODE_DISCHARGE:
        {
            /* Check battery low voltage */
            if(p->vbatt_V <= p->batt_low_trip_v_V)
            {
                p->mode = BB_MODE_FAULT;
                PWM_DisableBuckBoost();
                break;
            }
            if((p->buck_to_boost_v_V > 0.0f) &&
               (p->vdc_total_V <= p->buck_to_boost_v_V))
            {
                p->support_active = 1U;
            }
            else if((p->boost_to_buck_v_V > 0.0f) &&
                    (p->vdc_total_V >= p->boost_to_buck_v_V))
            {
                p->support_active = 0U;
            }

            if(!p->support_active)
            {
                p->ibatt_ref_A = 0.0f;
                duty = 0.0f;
                break;
            }
            /* Outer DC bus voltage loop → battery discharge current ref.
             * Positive error (vdc below ref) → more discharge current demanded. */
            float vdc_err = p->vdc_ref_V - p->vdc_total_V;
            p->ibatt_ref_A = PI_Step_BB(&p->vdc_pi, vdc_err);
            if(p->ibatt_ref_A > p->discharge_curr_limit_A)
            {
                p->ibatt_ref_A = p->discharge_curr_limit_A;
            }

            float curr_err = p->ibatt_ref_A - (-p->ibatt_A);  /* neg = discharging */
            duty = PI_Step_BB(&p->ibatt_pi, curr_err);

            /* SOC estimation (Coulomb counting – simplified) */
            p->soc_est_pct -= (p->ibatt_A * ts_sw / 3600.0f)
                              / (0.01f * (float)UPS_RATED_POWER_KVA * 1000.0f / p->batt_nominal_v_V)
                              * 100.0f;
            if(p->soc_est_pct < 0.0f) { p->soc_est_pct = 0.0f; }
            break;
        }

        /* ---------------------------------------------------------------
         * TEST: Controlled discharge to programmable DOD
         * ----------------------------------------------------------- */
        case BB_MODE_TEST:
        {
            p->dod_current_pct = 100.0f - p->soc_est_pct;
            if(p->dod_current_pct >= p->dod_target_pct)
            {
                p->test_complete = 1U;
                p->mode = BB_MODE_CHARGE_CC;   /* Start recharge              */
                p->ibatt_ref_A = (float)BATTERY_CURR_CHG_MAX_A * 0.5f;
                break;
            }
            /* Discharge at C/5 rate for battery test */
            p->ibatt_ref_A = (float)BATTERY_CURR_DCH_MAX_A * 0.2f;
            if(p->ibatt_ref_A > p->discharge_curr_limit_A)
            {
                p->ibatt_ref_A = p->discharge_curr_limit_A;
            }
            float curr_err = p->ibatt_ref_A - (-p->ibatt_A);
            duty = PI_Step_BB(&p->ibatt_pi, curr_err);

            /* SOC update */
            p->soc_est_pct -= (p->ibatt_A * ts_sw / 3600.0f)
                              / (0.01f * (float)UPS_RATED_POWER_KVA * 1000.0f / p->batt_nominal_v_V)
                              * 100.0f;
            break;
        }

        case BB_MODE_IDLE:
        case BB_MODE_FAULT:
        default:
            duty = 0.0f;
            break;
    }

    /* Clamp duty */
    if(duty > 0.95f) duty = 0.95f;
    if(duty < 0.0f)  duty = 0.0f;
    if((p->bridge_peak_curr_limit_A > 0.0f) &&
       (fabsf(p->ibridge_bb_A) >= p->bridge_peak_curr_limit_A))
    {
        duty = 0.0f;
    }
    p->duty = duty;

    /* Write PWM compare values */
    uint16_t period = EPWM_getTimeBasePeriod(EPWM15_BASE);
    uint16_t cmp    = (uint16_t)(duty * (float)period);
    EPWM_setCounterCompareValue(EPWM15_BASE, EPWM_COUNTER_COMPARE_A, cmp);
    EPWM_setCounterCompareValue(EPWM16_BASE, EPWM_COUNTER_COMPARE_A, period - cmp);
}

void BuckBoost_ApplyParams(BuckBoostCtrl_t *p, const volatile Cpu2ToCpu1_t *par)
{
    if(par->batt_float_v_V > 0.0f)      { p->batt_float_v_V = par->batt_float_v_V; }
    if(par->batt_boost_v_V > 0.0f)      { p->batt_boost_v_V = par->batt_boost_v_V; }
    if(par->batt_ext_boost_v_V > 0.0f)  { p->batt_ext_boost_v_V = par->batt_ext_boost_v_V; }
    if(par->batt_low_trip_v_V > 0.0f)   { p->batt_low_trip_v_V = par->batt_low_trip_v_V; }
    if(par->batt_nominal_v_V > 0.0f)    { p->batt_nominal_v_V = par->batt_nominal_v_V; }
    if(par->boost_peak_curr_limit_A > 0.0f)
    {
        p->bridge_peak_curr_limit_A = par->boost_peak_curr_limit_A;
        p->discharge_curr_limit_A   = par->boost_peak_curr_limit_A;
    }
    if(par->boost_voltage_ref_V > 0.0f)
    {
        p->boost_voltage_ref_V = par->boost_voltage_ref_V;
        p->vdc_ref_V           = par->boost_voltage_ref_V;
    }
    if(par->buck_to_boost_v_V > 0.0f)   { p->buck_to_boost_v_V = par->buck_to_boost_v_V; }
    if(par->boost_to_buck_v_V > 0.0f)   { p->boost_to_buck_v_V = par->boost_to_buck_v_V; }

    if(par->batt_chg_curr_ref_A > 0.0f) { p->charge_curr_limit_A = par->batt_chg_curr_ref_A; }
    if(p->bridge_peak_curr_limit_A > 0.0f)
    {
        if(p->charge_curr_limit_A > p->bridge_peak_curr_limit_A)
        {
            p->charge_curr_limit_A = p->bridge_peak_curr_limit_A;
        }
        if(p->discharge_curr_limit_A > p->bridge_peak_curr_limit_A)
        {
            p->discharge_curr_limit_A = p->bridge_peak_curr_limit_A;
        }
    }
    if(par->batt_i_kp > 0.0f)           { p->ibatt_pi.kp = par->batt_i_kp; }
    if(par->batt_i_ki > 0.0f)           { p->ibatt_pi.ki = par->batt_i_ki; }
    if(par->batt_i_out_min || par->batt_i_out_max)
    {
        p->ibatt_pi.out_min = par->batt_i_out_min;
        p->ibatt_pi.out_max = par->batt_i_out_max;
    }
    if(par->batt_v_kp > 0.0f)           { p->vbatt_pi.kp = par->batt_v_kp; }
    if(par->batt_v_ki > 0.0f)           { p->vbatt_pi.ki = par->batt_v_ki; }
    if(par->batt_v_out_min || par->batt_v_out_max)
    {
        p->vbatt_pi.out_min = par->batt_v_out_min;
        p->vbatt_pi.out_max = par->batt_v_out_max;
    }

    if(p->mode == BB_MODE_CHARGE_CV)
    {
        p->vbatt_ref_V = p->batt_float_v_V;
    }
}

/* ============================================================================
 * BuckBoost_SetMode() / Enable / Disable
 * ========================================================================== */
void BuckBoost_SetMode(BuckBoostCtrl_t *p, BbMode_t mode)
{
    p->mode = mode;
    p->support_active = 0U;
    if(mode == BB_MODE_CHARGE_CC || mode == BB_MODE_CHARGE_CV)
    {
        p->vbatt_ref_V = p->batt_float_v_V;
    }
    else if(mode == BB_MODE_DISCHARGE)
    {
        p->vdc_ref_V = p->boost_voltage_ref_V;
    }
    /* Reset integrators on mode change */
    p->ibatt_pi.integrator = 0.0f;
    p->vbatt_pi.integrator = 0.0f;
    p->vdc_pi.integrator   = 0.0f;
}

void BuckBoost_Enable(BuckBoostCtrl_t *p)
{
    p->enabled = 1U;
    GPIO_writePin(38U, 0U);    /* Clear BB Block (pin85)                      */
    PWM_EnableBuckBoost();
}

void BuckBoost_Disable(BuckBoostCtrl_t *p)
{
    p->enabled = 0U;
    p->duty    = 0.0f;
    PWM_DisableBuckBoost();
    GPIO_writePin(38U, 1U);    /* Assert BB Block (pin85)                     */
    p->ibatt_pi.integrator = 0.0f;
    p->vbatt_pi.integrator = 0.0f;
    p->vdc_pi.integrator   = 0.0f;
}
