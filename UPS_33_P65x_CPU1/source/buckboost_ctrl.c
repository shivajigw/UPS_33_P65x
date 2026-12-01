/*******************************************************************************
 * buckboost_ctrl.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * 3-level DC-DC Converter (Buck-Boost) Controller.
 *
 * Topology: two-leg interleaved buck/boost DC-DC. Each leg (EPWM15,
 *   EPWM16) has an independent buck channel (A) and boost channel (B) --
 *   mutually exclusive via continuous software force, not a dead-band
 *   complementary pair. Matches UPS_Rect_P65x's Q1_Q2_PWM_BASE/
 *   Q3_Q4_PWM_BASE scheme (HAL_BuckPWMDuty()/HAL_BoostPWMDuty()) on the
 *   same EPWM15/16 module numbers. Provides:
 *   CHARGE mode  : DC bus → battery (CC/CV charging profile), buck channel
 *   DISCHARGE mode: battery → DC bus support during mains failure, boost channel
 *   TEST mode    : controlled discharge to programmable DOD, boost channel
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
 * PWM outputs: EPWM15 (A=buck,B=boost), EPWM16 (A=buck,B=boost)
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/cla_shared.h"
#include "../include/ups_control.h"
#include <math.h>
#include <string.h>

extern CpuAdcShadow_t g_adc_shadow;
extern BuckBoostCtrl_t g_bb;
extern volatile Cpu2ToCpu1_t Cpu2ToCpu1Data;
extern volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;
extern volatile uint32_t g_cpu1_fault_flags;
extern volatile uint32_t g_cpu1_fault_flags_ext;
/* B6: Direct access to inverter output current for boost feedforward */
extern InverterCtrl_t g_inv;
/* C2: Battery temperature from temperature MUX scanner */
extern FanCtrl_t g_fan;
/* C6: Rectifier enabled flag for charge soft-start gate */
extern RectifierCtrl_t g_rect;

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

/* Release only the software OST used by BB_HW_STATE_DEAD. Hardware bridge
 * over-current remains a cycle-by-cycle DCAEVT2 trip. A latched global or
 * BB-local CPU1 fault must never be cleared here. */
static inline void BuckBoost_ReleaseDeadOst(void)
{
    uint32_t bb_blocking_faults = CPU1_FAULT_BB_LOCAL_MASK |
                                  (~CPU1_FAULT_STAGE_LOCAL_MASK);
    uint32_t bb_blocking_faults_ext = CPU1_FAULT2_WOUND_OT_BB |
                                      (~CPU1_FAULT2_STAGE_LOCAL_MASK);

    if(((g_cpu1_fault_flags & bb_blocking_faults) == 0UL) &&
       ((g_cpu1_fault_flags_ext & bb_blocking_faults_ext) == 0UL))
    {
        EPWM_clearTripZoneFlag(EPWM15_BASE,
                               EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);
        EPWM_clearTripZoneFlag(EPWM16_BASE,
                               EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);
    }
}

static void BuckBoost_CheckTransition(BuckBoostCtrl_t *p)
{
    if(Cpu2ToCpu1Data.buck_to_boost_v_V > 0.0f)
    {
        p->buck_to_boost_v_V = Cpu2ToCpu1Data.buck_to_boost_v_V;
    }
    if(Cpu2ToCpu1Data.boost_to_buck_v_V > 0.0f)
    {
        p->boost_to_buck_v_V = Cpu2ToCpu1Data.boost_to_buck_v_V;
    }

    /* F3: Hysteresis debounce — require N consecutive ticks outside the band
     * before switching support_active.  Prevents chattering at borderline bus. */
    if((p->buck_to_boost_v_V > 0.0f) &&
       (p->vdc_total_V <= p->buck_to_boost_v_V))
    {
        /* Bus voltage below engage threshold: count up toward engage delay    */
        if(p->buck_to_boost_count < BB_BUCK_TO_BOOST_DEBOUNCE_MS)
        {
            p->buck_to_boost_count++;
        }
        if(p->buck_to_boost_count >= BB_BUCK_TO_BOOST_DEBOUNCE_MS)
        {
            p->support_active = 1U;
        }
        p->boost_to_buck_count = 0U;        /* Reset opposite counter         */
    }
    else if((p->boost_to_buck_v_V > 0.0f) &&
            (p->vdc_total_V >= p->boost_to_buck_v_V))
    {
        /* Bus voltage above disengage threshold: count up toward disengage   */
        if(p->boost_to_buck_count < BB_BOOST_TO_BUCK_DEBOUNCE_MS)
        {
            p->boost_to_buck_count++;
        }
        if(p->boost_to_buck_count >= BB_BOOST_TO_BUCK_DEBOUNCE_MS)
        {
            p->support_active = 0U;
        }
        p->buck_to_boost_count = 0U;        /* Reset opposite counter         */
    }
    else
    {
        /* Voltage in hysteresis band — clear both counters */
        p->buck_to_boost_count = 0U;
        p->boost_to_buck_count = 0U;
    }
}

void check_buck_boost_transition(void)
{
    g_bb.vdc_total_V = g_adc_shadow.vdc_total_V;
    if(g_bb.mode == BB_MODE_DISCHARGE)
    {
        BuckBoost_CheckTransition(&g_bb);
    }
}

/* ============================================================================
 * BuckBoost_Init()
 * ========================================================================== */
void BuckBoost_Init(BuckBoostCtrl_t *p)
{
    memset(p, 0, sizeof(BuckBoostCtrl_t));

    p->mode          = BB_MODE_IDLE;
    p->hw_state      = BB_HW_STATE_DEAD;   /* Outputs start forced low (OST) */
    p->charge_phase  = BB_CHARGE_PHASE_CC;
    p->ibatt_ref_A   = 0.0f;
    p->vbatt_ref_V   = (float)BATTERY_VOLT_MAX_V;
    p->vbatt_ref_ramp_V = (float)BATTERY_VOLT_MAX_V;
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
    p->boost_voltage_ref_V = (float)DC_BUS_DEFAULT_REF_V;
    p->buck_to_boost_v_V = (float)DC_BUS_DEFAULT_REF_V - 20.0f;
    p->boost_to_buck_v_V = (float)DC_BUS_DEFAULT_REF_V + 20.0f;
    p->support_active = 0U;

    /* C1: Float/Boost state machine defaults */
    p->boost_timeout_ticks = 0U;            /* No timeout until set via params  */

    /* C2: Temperature compensation defaults */
    p->batt_temp_C           = 25.0f;       /* Assume ambient until sensor reads*/
    p->batt_temp_comp_mv_per_C = 0.0f;      /* Disabled until set via params    */
    p->batt_temp_sensor_enable = 0U;

    /* C3/C4: Peukert and Coulomb counting defaults */
    p->peukert_n        = 1.2f;
    p->batt_temp_factor = 1.0f;
    p->batt_capacity_ah = 0.0f;             /* Must be set via params           */
    p->batt_remaining_ah = 0.0f;

    /* C7: Pre-alarm defaults — 10 V above hard trip */
    p->batt_pre_alarm_v_V = (float)BATTERY_VOLT_MIN_V + 10.0f;

    /* Inner battery current PI: BW ~500 Hz, tuned for Fsw (default 8 kHz).
     * ki = kp × 2π × BW_HZ × Ts_sw = 0.02 × 2π × 500 × (1/8000) ≈ 0.007854 */
    p->ibatt_pi.kp     = 0.6f;
    p->ibatt_pi.ki     = 0.05f;
    p->ibatt_pi.out_min = 0.0f;
    p->ibatt_pi.out_max = 0.97f;

    /* Battery voltage PI (CV mode outer loop): BW ~5 Hz.
     * ki rescaled from 1ms to Fsw: 0.005 × (1/8000)/(1/1000) = 0.000625    */
    p->vbatt_pi.kp     = 0.8f;
    p->vbatt_pi.ki     = 0.01f;
    p->vbatt_pi.out_min = 0.0f;
    p->vbatt_pi.out_max = 0.95f;

    /* DC bus support PI (discharge mode): BW ~20 Hz.
     * ki rescaled from 1ms to Fsw: 0.003 × (1/8000)/(1/1000) = 0.000375    */
    p->vdc_pi.kp      = 0.6f;
    p->vdc_pi.ki      = 0.005f;
    p->vdc_pi.out_min = -0.2f;
    p->vdc_pi.out_max =  0.8f;
}

/* ============================================================================
 * BuckBoost_RescaleGains()
 * ibatt_pi/vbatt_pi/vdc_pi.ki above are correct at Ts = 1/SW_FREQ_DEFAULT_HZ
 * (BuckBoost_Step runs once per Fsw cycle) but set only once, at boot --
 * before a custom Fsw is ever applied (PWM_SetRectifierTiming(),
 * main_cpu1.c). Call this once, right after that happens, to rescale every
 * affected ki by (Ts_new/Ts_default) -- a no-op at the compiled default,
 * proportional otherwise. kp and the Modbus-settable fields
 * (BuckBoost_ApplyParams()'s territory) are untouched.
 * ========================================================================== */
void BuckBoost_RescaleGains(BuckBoostCtrl_t *p)
{
    float ts_default = 1.0f / (float)SW_FREQ_DEFAULT_HZ;
    float ts_new = 2.0f * (float)EPWM_getTimeBasePeriod(EPWM15_BASE)
                        / (float)CPU_FREQ_HZ;
    float ratio = ts_new / ts_default;

    p->ibatt_pi.ki *= ratio;
    p->vbatt_pi.ki *= ratio;
    p->vdc_pi.ki   *= ratio;
}

/* ============================================================================
 * BuckBoost_DriveCmpa()  –  Release the trip-zone OST force and write the
 * compare-A value (same on EPWM15/16) for the leg's active drive state.
 * Clamps cmpa_pu away from 0/1 by one dead-time tick so the dead-band unit
 * always has a valid edge to insert its delay against.
 * ========================================================================== */
static void BuckBoost_DriveCmpa(uint16_t period, float cmpa_pu)
{
    float guard = (float)DEADTIME_BB_CNT / (float)period;
    if(cmpa_pu < guard)            { cmpa_pu = guard; }
    if(cmpa_pu > (1.0f - guard))   { cmpa_pu = 1.0f - guard; }

    EPWM_clearTripZoneFlag(EPWM15_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);
    EPWM_clearTripZoneFlag(EPWM16_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);

    uint16_t cmp = (uint16_t)(cmpa_pu * (float)period);
    EPWM_setCounterCompareValue(EPWM15_BASE, EPWM_COUNTER_COMPARE_A, cmp);
    EPWM_setCounterCompareValue(EPWM16_BASE, EPWM_COUNTER_COMPARE_A, cmp);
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

    /* C2: Update battery temperature from MUX scanner (ch14 = TMUX_BATT_ROOM_TEMP) */
    p->batt_temp_C = g_fan.temp_C[14];

    /* Battery overvoltage: matches UPS_Rect_P65x's FW1.Batt_OV check, which
     * gates only the charger trip (sm_rec.c:368) -- the booster/discharge
     * trip (sm_rec.c:425) never tests Batt_OV, so a battery that's merely
     * still high while discharging must not stop the booster. */
    if((p->vbatt_V >= (float)BATT_OV_TRIP_V) &&
       ((p->mode == BB_MODE_CHARGE_CC) || (p->mode == BB_MODE_CHARGE_CV)))
    {
        p->mode = BB_MODE_FAULT;
        PWM_DisableBuckBoost();
    }

    float duty = 0.0f;

    switch(p->mode)
    {
        /* ---------------------------------------------------------------
         * CHARGE CC: Constant current, ibatt_ref set by Modbus/sequencer
         * C1: transition to CV/Boost when vbatt reaches boost threshold.
         * C6: soft-start ramp — 1 s settle + 1.5 s ramp after rect runs.
         * ------------------------------------------------------------- */
        case BB_MODE_CHARGE_CC:
        {
            /* C1: Transition to CV Boost phase when voltage reaches boost ref */
            if(p->vbatt_V >= p->batt_boost_v_V)
            {
                p->mode          = BB_MODE_CHARGE_CV;
                p->charge_phase  = BB_CHARGE_PHASE_BOOST;
                p->vbatt_ref_V   = p->batt_boost_v_V;
                p->boost_timer_ticks = 0U;
                /* Initialise ramp to current battery voltage for bumpless transition */
                p->vbatt_ref_ramp_V = p->vbatt_V;
                break;
            }

            /* C6: Charge current soft-start ramp -- 1 s settle + 1.5 s ramp,
             * in ticks at the LIVE Fsw (ts_sw = 1/Fsw, computed above from
             * the EPWM15 period register), not the compiled-in default.
             * BuckBoost_Step() runs once per Fsw cycle, so 1/ts_sw ticks
             * really is one second regardless of what Fsw is configured. */
            uint32_t walkin_settle_ticks = (uint32_t)(1.0f / ts_sw);
            uint32_t walkin_ramp_ticks   = (uint32_t)(1.5f / ts_sw);
            if(!g_rect.enabled)
            {
                p->charge_walkin_ticks = 0U;
                p->charge_walkin_done  = 0U;
                p->ibatt_ramp_A        = 0.0f;
            }
            else if(!p->charge_walkin_done)
            {
                p->charge_walkin_ticks++;
                if(p->charge_walkin_ticks < walkin_settle_ticks)
                {
                    p->ibatt_ramp_A = 0.0f;
                }
                else
                {
                    float ramp_ticks = (float)(p->charge_walkin_ticks - walkin_settle_ticks);
                    p->ibatt_ramp_A  = p->ibatt_ref_A * ramp_ticks / (float)walkin_ramp_ticks;
                    if(p->ibatt_ramp_A >= p->ibatt_ref_A)
                    {
                        p->ibatt_ramp_A       = p->ibatt_ref_A;
                        p->charge_walkin_done = 1U;
                    }
                }
            }
            float ibatt_cmd = p->charge_walkin_done ? p->ibatt_ref_A : p->ibatt_ramp_A;
            float err = (ibatt_cmd - p->ibatt_A) / (float)BATT_CURR_FULLSCALE_A;
            duty = PI_Step_BB(&p->ibatt_pi, err);
            break;
        }

        /* ---------------------------------------------------------------
         * CHARGE CV: Float/Boost two-stage CV (C1)
         * C2: temperature-compensated voltage reference.
         * B5: battery droop sharing.
         * ------------------------------------------------------------- */
        case BB_MODE_CHARGE_CV:
        {
            /* C1: Soft-ramp vbatt_ref_ramp_V toward vbatt_ref_V */
            float vbatt_step = p->batt_boost_v_V * 0.0001f;
            if(vbatt_step < 0.001f) { vbatt_step = 0.001f; }
            if(p->vbatt_ref_ramp_V < p->vbatt_ref_V - vbatt_step)
            {
                p->vbatt_ref_ramp_V += vbatt_step;
            }
            else if(p->vbatt_ref_ramp_V > p->vbatt_ref_V + vbatt_step)
            {
                p->vbatt_ref_ramp_V -= vbatt_step;
            }
            else
            {
                p->vbatt_ref_ramp_V = p->vbatt_ref_V;
            }

            /* C1: Float/Boost phase transitions */
            if(p->charge_phase == BB_CHARGE_PHASE_BOOST)
            {
                p->boost_timer_ticks++;
                /* Boost → Float: current tapered to 20%, or timeout */
                if((p->ibatt_A <= 0.20f * p->charge_curr_limit_A) ||
                   ((p->boost_timeout_ticks > 0U) &&
                    (p->boost_timer_ticks >= p->boost_timeout_ticks)))
                {
                    p->charge_phase = BB_CHARGE_PHASE_FLOAT;
                    p->vbatt_ref_V  = p->batt_float_v_V;
                }
            }
            else /* BB_CHARGE_PHASE_FLOAT */
            {
                /* Float → Boost: current rises to 50% (battery re-energised) */
                if(p->ibatt_A >= 0.50f * p->charge_curr_limit_A)
                {
                    p->charge_phase      = BB_CHARGE_PHASE_BOOST;
                    p->vbatt_ref_V       = p->batt_boost_v_V;
                    p->boost_timer_ticks = 0U;
                }
                /* Charge complete: current < 5% while in float */
                if(p->ibatt_A < (float)BATTERY_CURR_CHG_MAX_A * 0.05f)
                {
                    p->charge_complete = 1U;
                    p->mode = BB_MODE_IDLE;
                    break;
                }
            }

            /* C2: Temperature-compensated effective reference */
            float vref_base = p->vbatt_ref_ramp_V;
            if(p->batt_temp_sensor_enable && p->batt_temp_comp_mv_per_C > 0.0f)
            {
                float delta_v = p->batt_temp_comp_mv_per_C
                                * (25.0f - p->batt_temp_C) / 1000.0f;
                float v_max = vref_base * 1.10f;
                float v_min = vref_base * 0.90f;
                vref_base += delta_v;
                if(vref_base > v_max) { vref_base = v_max; }
                if(vref_base < v_min) { vref_base = v_min; }
            }

            /* Outer voltage loop → inner current reference.
             * B5: Battery share droop on effective reference.             */
            float volt_err = ((vref_base - p->batt_share_droop_gain * p->ibatt_A)
                              - p->vbatt_V) / (float)BATT_VOLT_FULLSCALE_V;
            p->ibatt_ref_A = PI_Step_BB(&p->vbatt_pi, volt_err) *
                             (float)BATT_CURR_FULLSCALE_A;
            if(p->ibatt_ref_A > p->charge_curr_limit_A)
            {
                p->ibatt_ref_A = p->charge_curr_limit_A;
            }

            float curr_err = (p->ibatt_ref_A - p->ibatt_A) /
                             (float)BATT_CURR_FULLSCALE_A;
            duty = PI_Step_BB(&p->ibatt_pi, curr_err);
            break;
        }

        /* ---------------------------------------------------------------
         * DISCHARGE: Battery supports DC bus (UPS on battery mode)
         * C7: battery pre-alarm check.
         * ----------------------------------------------------------- */
        case BB_MODE_DISCHARGE:
        {
            /* Battery undervoltage is intentionally disabled in Test Mode. */
            if((p->vbatt_V <= p->batt_low_trip_v_V) &&
               (g_rect.test_mode != 1U))
            {
                p->mode = BB_MODE_FAULT;
                PWM_DisableBuckBoost();
                break;
            }

            /* C7: Battery pre-alarm (soft warning, 1 s debounce at the LIVE
             * Fsw -- see the walk-in ramp comment above for why ts_sw is
             * the right conversion from seconds to ticks here). */
            uint32_t batt_pre_alarm_confirm_ticks = (uint32_t)(1.0f / ts_sw);
            if(p->batt_pre_alarm_v_V > 0.0f)
            {
                if(p->vbatt_V < p->batt_pre_alarm_v_V)
                {
                    if(p->batt_pre_alarm_count < batt_pre_alarm_confirm_ticks)
                    {
                        p->batt_pre_alarm_count++;
                    }
                    if(p->batt_pre_alarm_count >= batt_pre_alarm_confirm_ticks)
                    {
                        p->batt_pre_alarm = 1U;
                    }
                }
                else
                {
                    p->batt_pre_alarm_count = 0U;
                    p->batt_pre_alarm       = 0U;
                }
            }

            BuckBoost_CheckTransition(p);

            if(!p->support_active)
            {
                p->ibatt_ref_A = 0.0f;
                duty = 0.0f;
                break;
            }
            /* Outer DC bus voltage loop → battery discharge current ref. */
            float vdc_err = (p->vdc_ref_V - p->vdc_total_V) /
                            (float)DCBUS_POS_FULLSCALE_V;
            p->ibatt_ref_A = PI_Step_BB(&p->vdc_pi, vdc_err) *
                             (float)BATT_CURR_FULLSCALE_A;
            if(p->ibatt_ref_A > p->discharge_curr_limit_A)
            {
                p->ibatt_ref_A = p->discharge_curr_limit_A;
            }

            float curr_err = (p->ibatt_ref_A - (-p->ibatt_A)) /
                             (float)BATT_CURR_FULLSCALE_A;  /* neg = discharging */
            duty = PI_Step_BB(&p->ibatt_pi, curr_err);

            /* B6: Boost feedforward from inverter output current */
            if((p->boost_ff_gain > 0.0f) && (p->discharge_curr_limit_A > 0.0f))
            {
                float inv_iout_pu = g_inv.filt_iout_pos_d / p->discharge_curr_limit_A;
                duty += inv_iout_pu * p->boost_ff_gain;
            }
            break;
        }

        /* ---------------------------------------------------------------
         * TEST: Controlled discharge to programmable DOD (C5)
         * C5: operator-configurable test_current_A; defaults to C/5.
         * SOC tracking handled by the C4 1 s Coulomb counter below.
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
            /* C5: Use configured test rate, defaulting to C/5 */
            float test_rate = (p->test_current_A > 0.0f)
                              ? p->test_current_A
                              : (float)BATTERY_CURR_DCH_MAX_A * 0.2f;
            if(test_rate > p->discharge_curr_limit_A)
            {
                test_rate = p->discharge_curr_limit_A;
            }
            p->ibatt_ref_A = test_rate;
            float curr_err = (p->ibatt_ref_A - (-p->ibatt_A)) /
                             (float)BATT_CURR_FULLSCALE_A;
            duty = PI_Step_BB(&p->ibatt_pi, curr_err);
            break;
        }

        case BB_MODE_IDLE:
        case BB_MODE_FAULT:
        default:
            duty = 0.0f;
            break;
    }

    /* C3/C4: Coulomb counting SOC and Peukert autonomy — 1 s update interval */
    {
        uint32_t fsw_ticks_per_s = (uint32_t)((float)CPU_FREQ_HZ
                                   / (2.0f * (float)EPWM_getTimeBasePeriod(EPWM15_BASE)));
        if(fsw_ticks_per_s < 1000UL) { fsw_ticks_per_s = 1000UL; } /* Safety floor */
        p->soc_timer_ticks++;
        if(p->soc_timer_ticks >= fsw_ticks_per_s)
        {
            p->soc_timer_ticks = 0U;

            /* Temperature derating factor (IEC 896-2 piecewise) */
            float tc = p->batt_temp_C;
            float tf;
            if(tc >= 25.0f)       { tf = 1.0f + 0.003f * (tc - 25.0f); }
            else if(tc >= 10.0f)  { tf = 1.0f - 0.008f * (25.0f - tc); }
            else if(tc >=  0.0f)  { tf = 0.88f - 0.014f * (10.0f - tc); }
            else                  { tf = 0.74f - 0.016f * (-tc); }
            if(tf > 1.05f) { tf = 1.05f; }
            if(tf < 0.20f) { tf = 0.20f; }
            p->batt_temp_factor = tf;

            /* Effective capacity */
            float effective_ah = (p->batt_capacity_ah > 0.0f)
                                  ? p->batt_capacity_ah * tf
                                  : (float)UPS_RATED_POWER_KVA * 1000.0f
                                    / p->batt_nominal_v_V * 0.1f; /* fallback */

            /* Coulomb counting: ibatt > 0 = charging, < 0 = discharging */
            if(effective_ah > 0.0f)
            {
                float delta_ah = p->ibatt_A * 1.0f / 3600.0f;  /* ts = 1 s */
                p->batt_remaining_ah += delta_ah;
                if(p->batt_remaining_ah > effective_ah) { p->batt_remaining_ah = effective_ah; }
                if(p->batt_remaining_ah < 0.0f)         { p->batt_remaining_ah = 0.0f; }
                p->soc_est_pct = (p->batt_remaining_ah / effective_ah) * 100.0f;
            }

            /* C3: Peukert autonomy estimate during discharge */
            float I_dis = -(p->ibatt_A);  /* positive when discharging */
            if((p->mode == BB_MODE_DISCHARGE || p->mode == BB_MODE_TEST)
               && I_dis > 0.1f && effective_ah > 0.0f)
            {
                float I_10h = effective_ah / 10.0f;
                float ratio = (I_10h > 0.0f) ? (I_10h / I_dis) : 1.0f;
                float peukert_mult = powf(ratio, p->peukert_n - 1.0f);
                p->estimated_runtime_min = (p->batt_remaining_ah / I_dis)
                                           * peukert_mult * 60.0f;
                if(p->estimated_runtime_min < 0.0f) { p->estimated_runtime_min = 0.0f; }
            }
            else if(p->mode != BB_MODE_DISCHARGE && p->mode != BB_MODE_TEST)
            {
                p->estimated_runtime_min = 0.0f;  /* Not meaningful while charging */
            }

            /* C4: Mirror to IPC for CPU2 FRAM checkpoint */
            Cpu1ToCpu2Data.soc_est_pct          = p->soc_est_pct;
            Cpu1ToCpu2Data.estimated_runtime_min = p->estimated_runtime_min;
            Cpu1ToCpu2Data.batt_pre_alarm        = p->batt_pre_alarm;
        }
    }

    /* Clamp duty */
    if(duty > 0.95f) duty = 0.95f;
    if(duty < 0.0f)  duty = 0.0f;
    p->duty = duty;

    /* Write PWM compare value.
     * Bidirectional synchronous half-bridge (EPWM15/16): channel A is the
     * permanent compare-driven master, channel B is always its hardware
     * dead-band complement (EPWM_ConfigBuckBoost(), pwm_setup.c). Buck and
     * boost share the SAME compare-A register -- buck writes duty
     * directly (A is the active switch), boost writes 1-duty (so B, A's
     * complement, becomes the active switch). Ported from
     * UPS_Rect_P65x_BB_Refractor's HAL_BB_PWMDuty()/BB_HW_State.
     *
     * Switching directions passes through BB_HW_STATE_DEAD for one tick:
     * both outputs forced low via the trip-zone OST force (the same
     * mechanism PWM_EnableBuckBoost()/PWM_DisableBuckBoost() use) -- NOT
     * continuous AQ software force, which can't force both outputs low on
     * a dead-band leg (forcing A low would just make B, its hardware
     * complement, go high). Same duty on both EPWM15/16 -- no per-leg trim
     * (no per-leg current sensing on this board; ibridge_bb_A is a single
     * combined bridge-current channel). */
    uint16_t period = EPWM_getTimeBasePeriod(EPWM15_BASE);
    int8_t bb_req = 0;
    if(p->mode == BB_MODE_CHARGE_CC || p->mode == BB_MODE_CHARGE_CV) { bb_req = -1; } /* buck */
    else if(p->mode == BB_MODE_DISCHARGE || p->mode == BB_MODE_TEST) { bb_req = 1; }  /* boost */

    switch(p->hw_state)
    {
        case BB_HW_STATE_BUCK:
            if(bb_req != -1)
            {
                EPWM_forceTripZoneEvent(EPWM15_BASE, EPWM_TZ_FORCE_EVENT_OST);
                EPWM_forceTripZoneEvent(EPWM16_BASE, EPWM_TZ_FORCE_EVENT_OST);
                p->hw_state = BB_HW_STATE_DEAD;
            }
            else
            {
                BuckBoost_DriveCmpa(period, duty);
                /* The preceding DEAD tick forced OST. Load a safe compare
                 * first, then release that software trip for buck pulses. */
                BuckBoost_ReleaseDeadOst();
            }
            break;

        case BB_HW_STATE_BOOST:
            if(bb_req != 1)
            {
                EPWM_forceTripZoneEvent(EPWM15_BASE, EPWM_TZ_FORCE_EVENT_OST);
                EPWM_forceTripZoneEvent(EPWM16_BASE, EPWM_TZ_FORCE_EVENT_OST);
                p->hw_state = BB_HW_STATE_DEAD;
            }
            else
            {
                BuckBoost_DriveCmpa(period, 1.0f - duty);
                /* The preceding DEAD tick forced OST. Load a safe compare
                 * first, then release that software trip for boost pulses. */
                BuckBoost_ReleaseDeadOst();
            }
            break;

        case BB_HW_STATE_DEAD:
        default:
            EPWM_forceTripZoneEvent(EPWM15_BASE, EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM16_BASE, EPWM_TZ_FORCE_EVENT_OST);
            if(bb_req == -1)     { p->hw_state = BB_HW_STATE_BUCK; }
            else if(bb_req == 1) { p->hw_state = BB_HW_STATE_BOOST; }
            break;
    }
}

void BuckBoost_ApplyParams(BuckBoostCtrl_t *p, const volatile Cpu2ToCpu1_t *par)
{
    if(par->batt_float_v_V > 0.0f)      { p->batt_float_v_V = par->batt_float_v_V; }
    if(par->batt_boost_v_V > 0.0f)      { p->batt_boost_v_V = par->batt_boost_v_V; }
    if(par->batt_ext_boost_v_V > 0.0f)  { p->batt_ext_boost_v_V = par->batt_ext_boost_v_V; }
    if(par->batt_low_trip_v_V > 0.0f)   { p->batt_low_trip_v_V = par->batt_low_trip_v_V; }
    if(par->batt_nominal_v_V > 0.0f)    { p->batt_nominal_v_V = par->batt_nominal_v_V; }
    if(par->boost_voltage_ref_V > 0.0f)
    {
        p->boost_voltage_ref_V = par->boost_voltage_ref_V;
        p->vdc_ref_V           = par->boost_voltage_ref_V;
    }
    if(par->buck_to_boost_v_V > 0.0f)   { p->buck_to_boost_v_V = par->buck_to_boost_v_V; }
    if(par->boost_to_buck_v_V > 0.0f)   { p->boost_to_buck_v_V = par->boost_to_buck_v_V; }

    if(par->batt_chg_curr_ref_A > 0.0f) { p->charge_curr_limit_A = par->batt_chg_curr_ref_A; }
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

    /* C1: Boost timeout */
    if(par->batt_boost_timeout_ms > 0U)
    {
        /* Convert ms to Fsw ticks at current switching frequency */
        float ts_sw = 2.0f * (float)EPWM_getTimeBasePeriod(EPWM15_BASE)
                           / (float)CPU_FREQ_HZ;
        p->boost_timeout_ticks = (uint32_t)((float)par->batt_boost_timeout_ms
                                             * 0.001f / ts_sw);
    }
    else
    {
        p->boost_timeout_ticks = 0U;
    }

    /* C2: Temperature compensation */
    if(par->batt_temp_comp_mv_per_C > 0.0f)
    {
        p->batt_temp_comp_mv_per_C = par->batt_temp_comp_mv_per_C;
    }
    p->batt_temp_sensor_enable = par->batt_temp_sensor_enable;

    /* C3/C4: Peukert and capacity */
    if(par->batt_capacity_ah > 0.0f)  { p->batt_capacity_ah = par->batt_capacity_ah; }
    if(par->batt_peukert_n > 1.0f)    { p->peukert_n = par->batt_peukert_n; }

    /* C5: Test current */
    if(par->batt_test_current_A >= 0.0f) { p->test_current_A = par->batt_test_current_A; }

    /* C7: Pre-alarm threshold */
    if(par->batt_pre_alarm_v_V > 0.0f) { p->batt_pre_alarm_v_V = par->batt_pre_alarm_v_V; }

    /* Update vbatt_ref_V when mode is CV (keep ramp following new reference) */
    if(p->mode == BB_MODE_CHARGE_CV)
    {
        p->vbatt_ref_V = (p->charge_phase == BB_CHARGE_PHASE_BOOST)
                         ? p->batt_boost_v_V
                         : p->batt_float_v_V;
    }
}

/* ============================================================================
 * BuckBoost_SetMode() / Enable / Disable
 * ========================================================================== */
void BuckBoost_SetMode(BuckBoostCtrl_t *p, BbMode_t mode)
{
    p->mode = mode;
    p->support_active = 0U;
    p->buck_to_boost_count = 0U;   /* F3: Clear transition debounce counters   */
    p->boost_to_buck_count = 0U;

    /* C1/C6: Reset charge state machine and soft-start on any mode change */
    p->charge_phase       = BB_CHARGE_PHASE_CC;
    p->boost_timer_ticks  = 0U;
    p->charge_walkin_ticks = 0U;
    p->charge_walkin_done  = 0U;
    p->ibatt_ramp_A        = 0.0f;

    /* C7: Clear pre-alarm debounce on mode change */
    p->batt_pre_alarm_count = 0U;
    p->batt_pre_alarm       = 0U;

    if(mode == BB_MODE_CHARGE_CC || mode == BB_MODE_CHARGE_CV)
    {
        /* C1: Start toward boost voltage; ramp initialised to current vbatt */
        p->vbatt_ref_V      = p->batt_boost_v_V;
        p->vbatt_ref_ramp_V = p->vbatt_V;  /* bumpless — vbatt read in last Step */
        /* C4: Reset remaining Ah if nearly empty to avoid negative drift */
        if(p->soc_est_pct < 5.0f)
        {
            p->batt_remaining_ah = 0.0f;
        }
    }
    else if(mode == BB_MODE_DISCHARGE)
    {
        p->vdc_ref_V = p->boost_voltage_ref_V;
    }

    /* Reset integrators on mode change. ibatt_pi's output *is* the duty
     * command (drives EPWM compare-A directly) -- on entering discharge,
     * seed it with the physics-based steady-state boost duty estimate
     * (cmpa = 1 - Vbatt/Vboost) instead of 0, so the first ISR ticks after
     * the DEAD-state handover don't start from a cold/wrong duty and cause
     * a DC-bus transient. Ported from UPS_Rect_P65x_BB_Refractor's engage
     * logic. vbatt_pi/vdc_pi are outer loops in different units (A, not
     * duty) -- leave them zeroed. */
    if(mode == BB_MODE_DISCHARGE)
    {
        float d_seed = (p->vdc_ref_V > 1.0f) ? (1.0f - p->vbatt_V / p->vdc_ref_V) : 0.1f;
        if(d_seed < p->ibatt_pi.out_min) { d_seed = p->ibatt_pi.out_min; }
        if(d_seed > p->ibatt_pi.out_max) { d_seed = p->ibatt_pi.out_max; }
        p->ibatt_pi.integrator = d_seed;
    }
    else
    {
        p->ibatt_pi.integrator = 0.0f;
    }
    p->vbatt_pi.integrator = 0.0f;
    p->vdc_pi.integrator   = 0.0f;
}

void BuckBoost_Enable(BuckBoostCtrl_t *p)
{
    p->enabled = 1U;
    GPIO_writePin(BB_BLOCK, 0U);     /* Clear BB Block (pin85) */
    PWM_EnableBuckBoost();
}

void BuckBoost_Disable(BuckBoostCtrl_t *p)
{
    p->enabled = 0U;
    p->duty    = 0.0f;
    PWM_DisableBuckBoost();
    GPIO_writePin(BB_BLOCK, 1U);     /* Assert BB Block (pin85) */
    /* Re-sync software state with the forced-low HW state so a later
     * BuckBoost_Enable() doesn't release OST onto a stale compare-A value
     * left over from whichever direction was active before disable. */
    p->hw_state = BB_HW_STATE_DEAD;
    p->ibatt_pi.integrator = 0.0f;
    p->vbatt_pi.integrator = 0.0f;
    p->vdc_pi.integrator   = 0.0f;
}
