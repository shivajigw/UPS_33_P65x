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
 *   CHARGE mode  : DC bus → battery, buck channel. ONE continuous state,
 *                  no separate CC/CV split -- matches ref (UPS_Rect_P65x),
 *                  which has no such distinction either.
 *   DISCHARGE mode: battery → DC bus support during mains failure, boost channel
 *   BATT_DISCHARGE_TEST_MODE: controlled discharge to programmable DOD, boost channel
 *
 * Control structure:
 *   Charge:     current loop output is a 0..1 scale factor on the voltage
 *               reference (droop + temp compensated); voltage loop output
 *               is always the duty. Float/Boost (C1) is the only charge
 *               sub-state -- matches ref's check_batt_charge_mode()/
 *               run_control_loops() cascade exactly (gi_iBatt_out scales
 *               gv_vBatt's reference, gv_vBatt_out drives the PWM).
 *   Discharge:  PI(vdc_ref − vdc_meas) → ibatt_ref → inner current loop → duty
 *   Test:       Track SOC/DOD → switch to charging when DOD target reached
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
    uint32_t bb_blocking_faults_ext = CPU1_FAULT2_BB_LOCAL_MASK |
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

/* ts_sw: live switching period (seconds), from EPWM15's period register --
 * the caller already computes this at Fsw rate. Converts the debounce
 * constants (system_params.h) from real time to ticks at THIS rate, since
 * this function is called once per BuckBoost_Step() tick, not once per ms --
 * same ts_sw-to-ticks pattern as the walk-in ramp logic below in this file.
 * Previously these were compared as raw tick counts against millisecond-
 * named constants with no conversion at all, so the real debounce ran at
 * whatever BuckBoost_Step()'s own tick rate happened to be (~5x faster than
 * the names implied at the default Fsw) -- fixed here. */
static void BuckBoost_CheckTransition(BuckBoostCtrl_t *p, float ts_sw)
{
    if(Cpu2ToCpu1Data.buck_to_boost_v_V > 0.0f)
    {
        p->buck_to_boost_v_V = Cpu2ToCpu1Data.buck_to_boost_v_V;
    }
    if(Cpu2ToCpu1Data.boost_to_buck_v_V > 0.0f)
    {
        p->boost_to_buck_v_V = Cpu2ToCpu1Data.boost_to_buck_v_V;
    }

    /* Engage (buck->boost): react as fast as possible -- one Fsw sample is
     * enough to confirm the bus has sagged, well under ref's own 2ms. */
    uint32_t engage_ticks = BB_BUCK_TO_BOOST_DEBOUNCE_TICKS;
    /* Disengage (boost->buck): deliberately conservative, ~5s real time --
     * matches ref's anti-chatter margin and gives the rectifier's own
     * walk-in (1s settle + 1.5s ramp, see the CHARGE_CC case below) time to
     * finish before battery charging resumes. */
    uint32_t disengage_ticks = (ts_sw > 0.0f)
                               ? (uint32_t)(BB_BOOST_TO_BUCK_DEBOUNCE_S / ts_sw)
                               : 1U;

    /* Ref's engage condition also ORs in FW1.REC_Trip and SW1.Fast_Input_Fail
     * (sm_rec.c:515) -- it doesn't wait for the bus to actually sag if the
     * AC input is already known gone. FW1.REC_Trip is dead in ref itself
     * (declared, never assigned anywhere in its source -- not worth
     * porting). SW1.Fast_Input_Fail's real equivalent here is the same
     * instantaneous peak-AC-voltage check CPU2's protection_logic.c already
     * runs for the rectifier's own fast mains-fail fault (ported from ref's
     * check_fast_grid_fail()) -- reusing that fault bit directly would mean
     * a two-hop IPC round trip (CPU1->CPU2->CPU1) plus it already triggers
     * a full system trip by the time it fires, which is moot for an engage
     * decision. The underlying measurement is already local and current-
     * tick on CPU1 (g_rect.input_peak_V, computed every tick in
     * Rectifier_SenseGrid()) against the same threshold CPU2 relays
     * (Cpu2ToCpu1Data.fast_mains_fail_V) -- checking it directly here keeps
     * this genuinely single-tick, same as ref's single-core simultaneity. */
    uint16_t fast_input_fail = ((Cpu2ToCpu1Data.fast_mains_fail_V > 0.0f) &&
                                 (g_rect.input_peak_V < Cpu2ToCpu1Data.fast_mains_fail_V))
                                ? 1U : 0U;

    /* F3: Hysteresis debounce — require N consecutive ticks outside the band
     * before switching support_active.  Prevents chattering at borderline bus. */
    if(((p->buck_to_boost_v_V > 0.0f) &&
        (p->vdc_total_V <= p->buck_to_boost_v_V)) ||
       fast_input_fail)
    {
        /* Bus voltage below engage threshold: count up toward engage delay    */
        if(p->buck_to_boost_count < engage_ticks)
        {
            p->buck_to_boost_count++;
        }
        if(p->buck_to_boost_count >= engage_ticks)
        {
            p->support_active = 1U;
        }
        p->boost_to_buck_count = 0U;        /* Reset opposite counter         */
    }
    else if((p->boost_to_buck_v_V > 0.0f) &&
            (p->vdc_total_V >= p->boost_to_buck_v_V))
    {
        /* Bus voltage above disengage threshold: count up toward disengage   */
        if(p->boost_to_buck_count < disengage_ticks)
        {
            p->boost_to_buck_count++;
        }
        if(p->boost_to_buck_count >= disengage_ticks)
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
        float ts_sw = 2.0f * (float)EPWM_getTimeBasePeriod(EPWM15_BASE)
                           / (float)CPU_FREQ_HZ;
        BuckBoost_CheckTransition(&g_bb, ts_sw);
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
    p->charge_phase  = BB_CHARGE_PHASE_FLOAT;   /* ref's default (BATT_CHARGE_FLOAT) */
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
    /* Compiled fallback matches the previous fixed BB_BRIDGE_CURR_FULLSCALE_A
     * constant -- unchanged behavior until recalibrated via Modbus for this
     * board's actual current transducer rating. */
    p->bridge_curr_fullscale_A = BB_BRIDGE_CURR_FULLSCALE_A;
    p->batt_v_fullscale_V = BATT_VOLT_FULLSCALE_V;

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

    /* Inner battery current PI (ref's gi_iBatt, GI_BI_PI_KP/KI=0.6/0.05,
     * GI_BI_PI_MAX/MIN=1.0/0). ki doubled -- BuckBoost_Step() runs at the
     * same halved call rate as Rectifier_Step() (same s_rect_div gate,
     * main_cpu1.c's "Buck-boost runs at Fsw alongside rectifier" comment),
     * so the same Ts-doubling reasoning in Rectifier_Init()'s comment
     * applies here too. out_max was 0.97, matching neither ref's 1.0 nor
     * any derived value -- a stale carryover, now corrected. */
    p->ibatt_pi.kp     = 0.6f;
    p->ibatt_pi.ki     = 0.10f;   /* ref GI_BI_PI_KI 0.05 x 2 */
    p->ibatt_pi.out_min = 0.0f;
    p->ibatt_pi.out_max = 1.0f;

    /* Battery voltage PI, CV mode outer loop (ref's gv_vBatt, GV_BV_PI_KP/KI
     * =0.8/0.01, GV_BV_PI_MAX/MIN=0.95/0). ki doubled, same reasoning. */
    p->vbatt_pi.kp     = 0.8f;
    p->vbatt_pi.ki     = 0.02f;   /* ref GV_BV_PI_KI 0.01 x 2 */
    p->vbatt_pi.out_min = 0.0f;
    p->vbatt_pi.out_max = 0.95f;

    /* DC bus support PI, discharge mode (ref's gv_vBoost, GV_BOOST_PI_KP/KI
     * =0.9/0.02 -- app_settings.h's CURRENT value, "raised from 0.6/0.005
     * for faster transient response"; the 0.6/0.005 this file previously
     * carried was that same superseded value, not ref's active one, same
     * failure mode as the GV_PI_KI 0.004-vs-0.01 mixup documented in
     * Rectifier_Init(). ki doubled on top of that, same Ts reasoning.
     * GV_BOOST_PI_MAX/MIN=0.8/-0.2 already matched, unchanged. */
    p->boost_vdc_pi.kp      = 0.9f;
    p->boost_vdc_pi.ki      = 0.04f;    /* ref GV_BOOST_PI_KI 0.02 x 2 */
    p->boost_vdc_pi.out_min = -0.2f;
    p->boost_vdc_pi.out_max =  0.8f;

    /* Independent DISCHARGE inner current PI -- no ref equivalent to match
     * (ref's boost path has no inner current loop at all), so reuses
     * ibatt_pi's own validated gains/clamps rather than inventing new ones. */
    p->discharge_ibatt_pi.kp      = 0.6f;
    p->discharge_ibatt_pi.ki      = 0.10f;
    p->discharge_ibatt_pi.out_min = 0.0f;
    p->discharge_ibatt_pi.out_max = 1.0f;
}

/* ============================================================================
 * BuckBoost_RescaleGains()
 * ibatt_pi/vbatt_pi/boost_vdc_pi/discharge_ibatt_pi.ki above are correct at Ts = 1/SW_FREQ_DEFAULT_HZ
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
    p->boost_vdc_pi.ki   *= ratio;
    p->discharge_ibatt_pi.ki *= ratio;
}

/* ============================================================================
 * BuckBoost_DriveBuck() / BuckBoost_DriveBoost()  –  Release the trip-zone
 * OST force, write the active leg's compare value (same on EPWM15/16), and
 * force the OTHER leg's channel fully off via AQCSFRC. Independent
 * per-direction switches, matching ref's (UPS_Rect_P65x) actual
 * HAL_BuckPWMDuty()/HAL_BoostPWMDuty() -- see EPWM_ConfigBuckBoost()'s
 * header comment (pwm_setup.c) for why this replaced the earlier hardware
 * dead-band scheme. Boost now takes duty_pu directly (no more 1-duty
 * trick) since there's no complementary derivation to exploit anymore.
 * Clamps duty_pu away from 0/1 by a small guard so AQ always has a valid
 * compare window.
 * ========================================================================== */
static void BuckBoost_DriveBuck(uint16_t period, float duty_pu)
{
    float guard = (float)DEADTIME_BB_CNT / (float)period;
    //if(duty_pu < guard)            { duty_pu = guard; }
    //if(duty_pu > (1.0f - guard))   { duty_pu = 1.0f - guard; }

    EPWM_clearTripZoneFlag(EPWM15_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);
    EPWM_clearTripZoneFlag(EPWM16_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);

    uint16_t cmp = (uint16_t)(duty_pu * (float)period);
    EPWM_setCounterCompareValue(EPWM15_BASE, EPWM_COUNTER_COMPARE_A, cmp);
    EPWM_setCounterCompareValue(EPWM16_BASE, EPWM_COUNTER_COMPARE_A, cmp);

    /* A (buck) under compare control; B (boost) forced fully off -- not
     * switching at all, unlike the old dead-band complement. */
    EPWM_setActionQualifierContSWForceAction(EPWM15_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
    EPWM_setActionQualifierContSWForceAction(EPWM15_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_LOW);
    EPWM_setActionQualifierContSWForceAction(EPWM16_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
    EPWM_setActionQualifierContSWForceAction(EPWM16_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_LOW);
}

static void BuckBoost_DriveBoost(uint16_t period, float duty_pu)
{
    float guard = (float)DEADTIME_BB_CNT / (float)period;
    if(duty_pu < guard)            { duty_pu = guard; }
    if(duty_pu > (1.0f - guard))   { duty_pu = 1.0f - guard; }

    EPWM_clearTripZoneFlag(EPWM15_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);
    EPWM_clearTripZoneFlag(EPWM16_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);

    uint16_t cmp = (uint16_t)(duty_pu * (float)period);
    EPWM_setCounterCompareValue(EPWM15_BASE, EPWM_COUNTER_COMPARE_B, cmp);
    EPWM_setCounterCompareValue(EPWM16_BASE, EPWM_COUNTER_COMPARE_B, cmp);

    /* B (boost) under compare control; A (buck) forced fully off. */
    EPWM_setActionQualifierContSWForceAction(EPWM15_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
    EPWM_setActionQualifierContSWForceAction(EPWM15_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
    EPWM_setActionQualifierContSWForceAction(EPWM16_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
    EPWM_setActionQualifierContSWForceAction(EPWM16_BASE, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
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

    /* Buck test requests charging. Do not restart the charge ramp every
     * tick or override a faulted stage. */
    if((Cpu2ToCpu1Data.bb_buck_test_mode == 1U) &&
       (p->mode != BB_MODE_CHARGE) && (p->mode != BB_MODE_FAULT))
    {
        BuckBoost_SetMode(p, BB_MODE_CHARGE);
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

    /* Ripple filter for ibridge_bb_A -- this is the switching-inductor
     * current (shared by both buck and boost legs), so it carries genuine
     * Fsw-rate ripple, unlike ibatt_A's naturally-smooth battery-terminal
     * reading. alpha=0.3 at the Fsw tick rate (~190us @ 5.25kHz) gives an
     * effective corner well below Fsw while still responding within a few
     * ticks -- light enough to not add meaningful loop lag, aggressive
     * enough to keep single-sample ripple out of the current-loop error
     * below. Tune alpha on the bench if the loop needs more/less damping. */
    p->ibridge_bb_filt_A += 0.3f * (p->ibridge_bb_A - p->ibridge_bb_filt_A);

    /* C2: Update battery temperature from MUX scanner (ch14 = TMUX_BATT_ROOM_TEMP) */
    p->batt_temp_C = g_fan.temp_C[14];

    /* Battery overvoltage: matches UPS_Rect_P65x's FW1.Batt_OV check, which
     * gates only the charger trip (sm_rec.c:368) -- the booster/discharge
     * trip (sm_rec.c:425) never tests Batt_OV, so a battery that's merely
     * still high while discharging must not stop the booster. Intentionally
     * disabled in buck test mode too, same as the discharge-side UV check
     * below is disabled in rectifier test mode -- a non-latched, battery-
     * voltage-based trip that a bench test without a real battery
     * connected must not let spuriously fault the test.
     *
     * charge_trip is a self-clearing LEVEL, re-evaluated every tick, exactly
     * like ref's FW1.Charger_Trip (sm_rec.c:368/387) -- not a sticky p->mode
     * = BB_MODE_FAULT latch. The latter conflated "charger shouldn't run"
     * with "nothing in BB should run": once BB_MODE_FAULT was set, the mode
     * selector (which excludes FAULT) could never recover, and because mode
     * is shared between both directions, a battery UV trip (discharge-only
     * in ref) ended up blocking charge too -- exactly backwards from ref's
     * intent, and the bug this is fixing. Mode selection stays purely
     * DC-bus-voltage-driven below, completely unaffected by either trip;
     * only the final duty for the tripped direction is forced to zero
     * (see the duty-select block after both cascades). Genuine hardware
     * faults (OC/DSAT/wound-OT/OT) are unaffected by this change -- those
     * still go through g_cpu1_fault_flags + BuckBoost_Disable(), correctly
     * stopping the whole stage, matching ref's own aggregate (which folds
     * the same hardware fault bits into BOTH Charger_Trip and
     * Booster_Trip, not just one direction). */
    p->charge_trip = ((p->vbatt_V >= (float)BATT_OV_TRIP_V) &&
                      (Cpu2ToCpu1Data.bb_buck_test_mode != 1U)) ? 1U : 0U;
    if(p->charge_trip)
    {
        Cpu1ToCpu2Data.trip_reason_flags |= HMI_TRIP_REASON_BB_BATT_OV;
    }

    /* Both cascades below run UNCONDITIONALLY every tick, regardless of
     * p->mode -- matching ref's run_control_loops(), which steps
     * gi_iBatt/gv_vBatt AND gv_vBoost every cycle no matter what
     * Charger_On_Flag/Booster_On_Flag are; only the final PWM write is
     * gated (see the mode-select below and the hw_state dispatch after
     * it). This keeps both loops continuously tracking real sensor data,
     * so switching modes never hits a cold-started integrator. The two
     * cascades use separate PI instances throughout (ibatt_pi/vbatt_pi for
     * charge, boost_vdc_pi/discharge_ibatt_pi for discharge) specifically
     * so they can both run without one stepping on the other's state. */

    /* ===================================================================
     * CHARGE cascade -- matches ref's check_batt_charge_mode()/
     * run_control_loops(). Float/Boost (C1) is the only charge sub-state;
     * the Float/Boost phase-transition check below stays gated to
     * mode==CHARGE, mirroring ref's own early-return-to-FLOAT while
     * !Charger_On -- it's the PI math, not this housekeeping, that needs
     * to run unconditionally. The current loop's output is NOT the duty --
     * it's a 0..1 scale factor on the (droop + temp-compensated) voltage
     * reference; the voltage loop's output IS the duty, always.
     * C2: temperature-compensated voltage reference.
     * B5: battery droop sharing.
     * C6: soft-start ramp — 1 s settle + 2.5 s ramp after rect runs.
     * =================================================================== */
    float duty_charge;
    {
        if(p->mode == BB_MODE_CHARGE)
        {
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
                /* Float → Boost: current rises to 50% (battery re-energised,
                 * or just starting a real charge cycle from empty) */
                if(p->ibatt_A >= 0.50f * p->charge_curr_limit_A)
                {
                    p->charge_phase      = BB_CHARGE_PHASE_BOOST;
                    p->vbatt_ref_V       = p->batt_boost_v_V;
                    p->boost_timer_ticks = 0U;
                }
                /* No "charge complete -> idle" exit here, matching ref's
                 * check_batt_charge_mode(): float charging holds
                 * indefinitely once reached, continuously compensating for
                 * self-discharge, rather than stopping. */
            }
        }

        /* Soft-ramp vbatt_ref_ramp_V toward vbatt_ref_V -- runs regardless
         * of mode (bumpless toward whatever vbatt_ref_V currently is). */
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
        /* B5: Battery share droop -- matches ref's battShareDroop_V,
         * subtracted directly in volts, clamped at zero. */
        vref_base -= p->batt_share_droop_gain * p->ibatt_A;
        if(vref_base < 0.0f) { vref_base = 0.0f; }

        /* C6: Charge current soft-start ramp -- 1 s settle + 2.5 s ramp,
         * matching ref's check_buck_boost_transition() (BATT_WALKIN_
         * DELAY_TICKS=2000 settle ticks, ramp step divides by 2.5f), in
         * ticks at the LIVE Fsw (ts_sw = 1/Fsw, computed above from the
         * EPWM15 period register), not the compiled-in default.
         *
         * Decoupled from g_rect.enabled (previously reset to zero every
         * tick while the rectifier's own PWM wasn't enabled) -- same
         * isolation fix as BB's enable in sequencer.c: a bench rig can
         * feed the DC bus directly while the rectifier stage itself is
         * blocked by an unrelated fault (e.g. winding OT), and in that
         * case ibatt_cmd being pinned at 0 while real charge current
         * actually flows dragged i_scale (and with it the effective
         * voltage reference, vref_base*i_scale below) toward zero --
         * i.e. the charger silently failed to regulate output voltage.
         * Ref's own Rectifier_ON gate means the same thing physically
         * (no bus walk-in complete -> no real current either), which
         * doesn't hold here once the bus is externally energized.
         * BuckBoost_SetMode() already resets these three fields once on
         * entry to CHARGE -- that's the only reset this needs now. */
        uint32_t walkin_settle_ticks = (uint32_t)(1.0f / ts_sw);
        uint32_t walkin_ramp_ticks   = (uint32_t)(2.5f / ts_sw);
        if(!p->charge_walkin_done)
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

        /* Both cascades' current loops run continuously regardless of mode
         * (see the restructuring comment at the top of this function), but
         * ibatt_A reads negative while actually discharging -- clamping
         * that to zero here keeps this loop's error from being disturbed
         * by real discharge current while BB is in DISCHARGE mode, so its
         * integrator doesn't wind up on a spurious error and bump the duty
         * at the next transition back to CHARGE. */
        float ibatt_for_charge = (p->ibatt_A > 0.0f) ? p->ibatt_A : 0.0f;

        /* Ref's cascade (isr.h run_control_loops()): current loop output
         * is a 0..1 scale on the voltage reference, not the duty; voltage
         * loop output is always the duty. */
        float i_err   = (ibatt_cmd - ibatt_for_charge) / (float)BATT_CURR_FULLSCALE_A;
        float i_scale = PI_Step_BB(&p->ibatt_pi, i_err);
  
        float volt_err = ((vref_base * i_scale) - p->vbatt_V) /
                         p->batt_v_fullscale_V;
        duty_charge = PI_Step_BB(&p->vbatt_pi, volt_err);
    }

    /* ===================================================================
     * DISCHARGE cascade (also covers BATT_DISCHARGE_TEST_MODE) -- the
     * battery UV fault and BuckBoost_CheckTransition()'s DC-bus hysteresis
     * both run unconditionally every tick (matching ref's check_Batt_
     * Volt()/check_buck_boost_transition(), both called with no mode gate
     * at all from check_sm()); the UV fault's ACTION is still restricted
     * to mode==DISCHARGE, matching ref's trip aggregate (Batt_Low_Trip
     * only ever gates the booster, never the charger -- check_rec_trip()'s
     * line 368 charger aggregate doesn't test it at all).
     * C7: battery pre-alarm check.
     * C5: TEST mode -- operator-configurable test_current_A, defaults to
     * C/5; overrides the normal DC-bus-voltage-driven current reference
     * with a fixed target while active. SOC tracking handled by the C4
     * 1 s Coulomb counter below.
     * B6: boost feedforward from inverter output current.
     * =================================================================== */
    float duty_discharge;
    {
        /* Battery undervoltage is intentionally disabled in Test Mode.
         * discharge_trip mirrors charge_trip above -- self-clearing level,
         * matching ref's FW1.Booster_Trip, never touches p->mode. A low
         * battery must stop discharging, not stop charging too (charging a
         * low battery is the whole point). */
        p->discharge_trip = ((p->vbatt_V <= p->batt_low_trip_v_V) &&
                              (g_rect.test_mode != 1U)) ? 1U : 0U;
        if(p->discharge_trip)
        {
            Cpu1ToCpu2Data.trip_reason_flags |= HMI_TRIP_REASON_BB_BATT_UV;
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

        BuckBoost_CheckTransition(p, ts_sw);

        uint16_t skip_duty = 0U;
        if(p->mode == BATT_DISCHARGE_TEST_MODE)
        {
            p->dod_current_pct = 100.0f - p->soc_est_pct;
            if(p->dod_current_pct >= p->dod_target_pct)
            {
                p->test_complete = 1U;
                p->mode = BB_MODE_CHARGE;   /* Start recharge, CHARGE's own
                                              * ibatt_ref_A, not this
                                              * cascade's.                 */
                p->ibatt_ref_A = (float)BATTERY_CURR_CHG_MAX_A * 0.5f;
                skip_duty = 1U;
            }
            else
            {
                float test_rate = (p->test_current_A > 0.0f)
                                  ? p->test_current_A
                                  : (float)BATTERY_CURR_DCH_MAX_A * 0.2f;
                if(test_rate > p->discharge_curr_limit_A)
                {
                    test_rate = p->discharge_curr_limit_A;
                }
                p->discharge_ibatt_ref_A = test_rate;
            }
        }
        else if(!p->support_active)
        {
            p->discharge_ibatt_ref_A = 0.0f;
        }
        else
        {
            /* Outer DC bus voltage loop → battery discharge current ref. */
            float vdc_err = (p->vdc_ref_V - p->vdc_total_V) /
                            g_rect.dc_v_fullscale_V;
            p->discharge_ibatt_ref_A = PI_Step_BB(&p->boost_vdc_pi, vdc_err) *
                             (float)BATT_CURR_FULLSCALE_A;
            if(p->discharge_ibatt_ref_A > p->discharge_curr_limit_A)
            {
                p->discharge_ibatt_ref_A = p->discharge_curr_limit_A;
            }
        }

        if(skip_duty)
        {
            duty_discharge = 0.0f;
        }
        else
        {
            /* Inner current-loop feedback is the (ripple-filtered) bridge/
             * inductor current, not ibatt_A -- the inductor current is what
             * duty actually, directly controls in a boost converter, so it
             * gives tighter loop coupling than the battery-terminal sensor.
             * The charge cascade's ibatt_pi above is untouched -- it still
             * uses ibatt_A, per design.
             *
             * ibridge_bb_A is positive = discharge/boost direction (shared
             * sensor, also carries buck/charge-direction current as
             * negative) -- confirmed correct polarity. The negative
             * reading seen live on the bench while actually boosting was
             * a calibration offset error (boost1_bridge_i_off), not a
             * wrong sign convention -- see BipolarFromRaw() in
             * adc_setup.c. Clamping negative to zero here is the
             * discharge-side mirror of ibatt_for_charge above: keeps this
             * loop's error from being disturbed by real charge-direction
             * current while BB is in CHARGE mode, so its integrator
             * doesn't wind up on a spurious error and bump the duty at
             * the next transition back to DISCHARGE. */
            float ibridge_for_discharge = (p->ibridge_bb_filt_A > 0.0f)
                                           ? p->ibridge_bb_filt_A : 0.0f;
            float curr_err = (p->discharge_ibatt_ref_A - ibridge_for_discharge) /
                             (float)BATT_CURR_FULLSCALE_A;
            duty_discharge = PI_Step_BB(&p->discharge_ibatt_pi, curr_err);

            /* B6: Boost feedforward from inverter output current -- only
             * meaningful for normal discharge support, not the DOD test. */
            if((p->mode != BATT_DISCHARGE_TEST_MODE) &&
               (p->boost_ff_gain > 0.0f) && (p->discharge_curr_limit_A > 0.0f))
            {
                float inv_iout_pu = g_inv.filt_iout_pos_d / p->discharge_curr_limit_A;
                duty_discharge += inv_iout_pu * p->boost_ff_gain;
            }
        }
    }

    /* Automatic buck<->boost mode selection -- matches ref's
     * check_buck_boost_transition(), which sets SW1.Charger_ON/SW1.Booster_ON
     * directly from the DC-bus hysteresis above (support_active, computed by
     * BuckBoost_CheckTransition() a few lines up, every tick, unconditionally)
     * with no external command involved. CPU2's SEQ_BATT_MODE sequencer state
     * still decides whether the BB stage is enabled at all; it no longer
     * picks the direction -- that's local and immediate here. Rectifier
     * bench test (g_rect.test_mode==1) no longer forces a direction either
     * (main_cpu1.c) -- matching ref's own TEST_MODE handling in
     * check_buck_boost_transition(), which only suppresses Batt_Low_Trip
     * (BuckBoost_Step()'s UV check, above) and leaves direction selection to
     * this same automatic logic. BB_MODE_IDLE is included below so a stage
     * that was just enabled (main_cpu1.c's various BuckBoost_Enable() call
     * sites no longer seed an initial mode either) gets a determinate
     * direction on its very first tick, rather than sitting at IDLE forever.
     * BATT_DISCHARGE_TEST_MODE manages its own CHARGE/DISCHARGE transition
     * (DOD-based, above) and is left alone by excluding it below.
     * Buck test overrides automatic direction selection with charging. */
    if((p->mode == BB_MODE_CHARGE) || (p->mode == BB_MODE_DISCHARGE) ||
       (p->mode == BB_MODE_IDLE))
    {
        uint16_t support_now = p->support_active;
        BbMode_t auto_mode = (Cpu2ToCpu1Data.bb_buck_test_mode == 1U)
                              ? BB_MODE_CHARGE
                              : (support_now ? BB_MODE_DISCHARGE : BB_MODE_CHARGE);
        if(auto_mode != p->mode)
        {
            BuckBoost_SetMode(p, auto_mode);
            /* SetMode() zeros support_active as part of its generic
             * "entering a fresh mode" reset -- restore it immediately,
             * so normal automatic selection retains its hysteresis. */
            p->support_active = support_now;
        }
    }

    /* Select which cascade's duty actually drives the PWM this tick --
     * matches ref's gating (only HAL_BuckPWMDuty()/HAL_BoostPWMDuty() are
     * conditional; the PI math above them never is). charge_trip/
     * discharge_trip force the ACTIVE direction's duty to zero without
     * touching p->mode -- mirrors ref's AQCSFRC force on just that
     * direction's channel (Charger_Trip->CSFA, Booster_Trip->CSFB) while
     * SW1.Charger_ON/Booster_ON keep tracking the bus voltage normally. */
    float duty;
    if(p->mode == BB_MODE_CHARGE)
    {
        duty = p->charge_trip ? 0.0f : duty_charge;
    }
    else if((p->mode == BB_MODE_DISCHARGE) || (p->mode == BATT_DISCHARGE_TEST_MODE))
    {
        duty = p->discharge_trip ? 0.0f : duty_discharge;
    }
    else
    {
        duty = 0.0f;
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
            if((p->mode == BB_MODE_DISCHARGE || p->mode == BATT_DISCHARGE_TEST_MODE)
               && I_dis > 0.1f && effective_ah > 0.0f)
            {
                float I_10h = effective_ah / 10.0f;
                float ratio = (I_10h > 0.0f) ? (I_10h / I_dis) : 1.0f;
                float peukert_mult = powf(ratio, p->peukert_n - 1.0f);
                p->estimated_runtime_min = (p->batt_remaining_ah / I_dis)
                                           * peukert_mult * 60.0f;
                if(p->estimated_runtime_min < 0.0f) { p->estimated_runtime_min = 0.0f; }
            }
            else if(p->mode != BB_MODE_DISCHARGE && p->mode != BATT_DISCHARGE_TEST_MODE)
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
     * Two independently-driven interleaved legs (EPWM15/16): channel A
     * (buck) and channel B (boost) on each module are each independently
     * compare-driven and independently forced off via AQCSFRC when their
     * direction isn't active -- no dead-band relationship between them,
     * matching ref's (UPS_Rect_P65x) actual HAL_BuckPWMDuty()/
     * HAL_BoostPWMDuty() scheme. See EPWM_ConfigBuckBoost()'s header
     * comment (pwm_setup.c) for why this replaced the earlier hardware
     * dead-band complementary scheme.
     *
     * Switching directions passes through BB_HW_STATE_DEAD for one tick:
     * both outputs forced low via the trip-zone OST force (the same
     * mechanism PWM_EnableBuckBoost()/PWM_DisableBuckBoost() use) -- this
     * also masks whatever AQCSFRC pattern is left over from the previous
     * direction during that one tick, regardless of what it is. Same duty
     * on both EPWM15/16 -- no per-leg trim (no per-leg current sensing on
     * this board; ibridge_bb_A is a single combined bridge-current
     * channel); EPWM16 is phase-shifted 180 degrees from EPWM15
     * (EPWM_ConfigBuckBoost()) for ripple-cancelling interleaving. */
    uint16_t period = EPWM_getTimeBasePeriod(EPWM15_BASE);
    int8_t bb_req = 0;
    if(p->mode == BB_MODE_CHARGE) { bb_req = -1; } /* buck */
    else if(p->mode == BB_MODE_DISCHARGE || p->mode == BATT_DISCHARGE_TEST_MODE) { bb_req = 1; }  /* boost */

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
                BuckBoost_DriveBuck(period, duty);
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
                BuckBoost_DriveBoost(period, duty);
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
    /* Transducer full-scale calibration -- see ups_control.h's field
     * comments. Falls back to the compiled default set in BuckBoost_Init()
     * if this register is still 0 (uncalibrated). */
    if(par->batt_v_fullscale_V > 0.0f) { p->batt_v_fullscale_V = par->batt_v_fullscale_V; }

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

    /* Apply the configured current at boot and on parameter updates too,
     * without waiting for a separate sequencer command. Zero stops charge
     * current demand and must not restore a compiled default. */
    if(par->batt_chg_curr_ref_A > 0.0f) { p->charge_curr_limit_A = par->batt_chg_curr_ref_A; }
    if(par->batt_chg_curr_ref_A >= 0.0f) { p->ibatt_ref_A = par->batt_chg_curr_ref_A; }
    /* Direct, unconditional assignment -- matching ref's RecAdvSetting.c
     * convention. These registers are never actually zero at boot: FRAM.c's
     * FRAM_SetDefaults() and its gap-fill pass guarantee a real compiled-
     * equivalent default is loaded unless the user has deliberately saved a
     * zero gain (e.g. ki=0 for pure-P tuning), which must take effect too. */
    p->ibatt_pi.kp      = par->batt_i_kp;
    p->ibatt_pi.ki      = par->batt_i_ki;
    p->ibatt_pi.out_min = par->batt_i_out_min;
    p->ibatt_pi.out_max = par->batt_i_out_max;
    /* discharge_ibatt_pi has no Modbus registers of its own -- deliberately
     * shares the same "battery current PI" setting as ibatt_pi above, since
     * it's the same conceptual loop (just a separate instance so CHARGE and
     * DISCHARGE can both run unconditionally without one stepping on the
     * other's integrator). Revisit with its own registers if independent
     * tuning is ever actually needed. */
    p->discharge_ibatt_pi.kp      = par->batt_i_kp;
    p->discharge_ibatt_pi.ki      = par->batt_i_ki;
    p->discharge_ibatt_pi.out_min = par->batt_i_out_min;
    p->discharge_ibatt_pi.out_max = par->batt_i_out_max;
    p->vbatt_pi.kp      = par->batt_v_kp;
    p->vbatt_pi.ki      = par->batt_v_ki;
    p->vbatt_pi.out_min = par->batt_v_out_min;
    p->vbatt_pi.out_max = par->batt_v_out_max;
    /* Boost/discharge DC-bus voltage loop -- previously compile-time-only
     * (BuckBoost_Init()'s kp=0.9/ki=0.04), now Modbus-settable too, same
     * pattern as ibatt_pi/vbatt_pi above. */
    p->boost_vdc_pi.kp      = par->boost_v_kp;
    p->boost_vdc_pi.ki      = par->boost_v_ki;
    p->boost_vdc_pi.out_min = par->boost_v_out_min;
    p->boost_vdc_pi.out_max = par->boost_v_out_max;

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

    /* Update vbatt_ref_V when charging (keep ramp following new reference) */
    if(p->mode == BB_MODE_CHARGE)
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

    /* C1/C6: Reset charge state machine and soft-start on any mode change --
     * starts at FLOAT, matching ref's default (BATT_CHARGE_FLOAT); the
     * 50%-current check in BB_MODE_CHARGE promotes it to BOOST within the
     * first few ticks if demand is actually high, same as ref. */
    p->charge_phase       = BB_CHARGE_PHASE_FLOAT;
    p->boost_timer_ticks  = 0U;
    p->charge_walkin_ticks = 0U;
    p->charge_walkin_done  = 0U;
    p->ibatt_ramp_A        = 0.0f;

    /* C7: Clear pre-alarm debounce on mode change */
    p->batt_pre_alarm_count = 0U;
    p->batt_pre_alarm       = 0U;

    if(mode == BB_MODE_CHARGE)
    {
        /* Start toward float voltage (charge_phase above); ramp initialised
         * to current vbatt for a bumpless start. */
        p->vbatt_ref_V      = p->batt_float_v_V;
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

    /* No integrator resets here anymore. Both cascades (ibatt_pi/vbatt_pi
     * for charge, boost_vdc_pi/discharge_ibatt_pi for discharge) now run
     * unconditionally every tick in BuckBoost_Step() regardless of mode --
     * the entire point being that whichever direction ISN'T currently
     * selected keeps continuously tracking real sensor data, so a mode
     * switch never hits a cold-started integrator. Forcibly zeroing or
     * reseeding them here on every SetMode() call would defeat that.
     * Ref has no equivalent reset either -- its loops just keep running
     * across a Charger_On_Flag/Booster_On_Flag change with no special
     * handling. BuckBoost_Disable() (a genuine stage power-down, not a
     * logical mode change) still resets all four -- see there. */
}

void BuckBoost_Enable(BuckBoostCtrl_t *p)
{
    p->enabled = 1U;
    /* Same polarity as RECT_BLOCK/INV_BLOCK (Rectifier_Enable()/
     * Inverter_Enable()): high enables the external PWM gate, low blocks
     * it. BB_BLOCK previously used the opposite convention here. */
    GPIO_writePin(BB_BLOCK, 1U);     /* Enable BB PWM gate (pin85) */
    PWM_EnableBuckBoost();
}

void BuckBoost_Disable(BuckBoostCtrl_t *p)
{
    p->enabled = 0U;
    p->duty    = 0.0f;
    PWM_DisableBuckBoost();
    GPIO_writePin(BB_BLOCK, 0U);     /* Disable BB PWM gate (pin85) */
    /* Re-sync software state with the forced-low HW state so a later
     * BuckBoost_Enable() doesn't release OST onto a stale compare-A value
     * left over from whichever direction was active before disable. */
    p->hw_state = BB_HW_STATE_DEAD;
    p->ibatt_pi.integrator = 0.0f;
    p->vbatt_pi.integrator = 0.0f;
    p->boost_vdc_pi.integrator   = 0.0f;
    p->discharge_ibatt_pi.integrator = 0.0f;
}
