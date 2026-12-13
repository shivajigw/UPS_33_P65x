/*******************************************************************************
 * pwm_setup.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * EPWM module configuration for all UPS power stages.
 *
 * All PWMs: up-down count (centre-aligned), TBCLK = SYSCLK = 200 MHz.
 * Period = CPU_FREQ_HZ / (2 × Fsw). Default Fsw = 6.4 kHz → Period = 15625.
 *
 * Topology: 3-level NPC (each phase: T1, T2, T3=complement of T2, T4=complement of T1)
 *   T1/T3 on one EPWM module (A=T1, B=T3 with independent dead time).
 *   T2/T4 on next EPWM module (A=T2, B=T4).
 *   For 3-level NPC: T1+T2 = upper switch pair; T3+T4 = lower switch pair.
 *   Dead time applied between T1↔T4 and T2↔T3 to prevent shoot-through.
 *
 * EPWM allocation:
 *   EPWM1 (GPIO00/01) : Rectifier R  T1/T3          pin 160/161
 *   EPWM2 (GPIO02/03) : Rectifier R  T2/T4          pin 162/163
 *   EPWM3 (GPIO04/05) : Rectifier Y  T1/T3          pin 164/165
 *   EPWM4 (GPIO06/07) : Rectifier Y  T2/T4          pin 166/167
 *   EPWM5 (GPIO08/09) : Rectifier B  T1/T3          pin 18/19
 *   EPWM14 (GPIO26/27): Rectifier B  T2/T4          pin 82/125
 *   EPWM8 (GPIO74/75) : Inverter U   T1/T3          pin 141/142
 *   EPWM9 (GPIO63/64) : Inverter U   T2/T4          pin 109/110
 *   EPWM10 (GPIO18/19): Inverter V   T1/T3          pin 10/12
 *   EPWM11 (GPIO69/70): Inverter V   T2/T4          pin 134/135
 *   EPWM12 (GPIO22/23): Inverter W   T1/T3          pin 11/21
 *   EPWM13 (GPIO24/25): Inverter W   T2/T4          pin 159/153
 *   EPWM15 (GPIO28/29): Buck/Boost leg 1  A=buck,B=boost  pin 74/73
 *   EPWM16 (GPIO52/55): Buck/Boost leg 2  A=buck,B=boost  pin 96/100,
 *     phase-shifted 180 degrees from EPWM15 for ripple-cancelling
 *     interleaving.
 *     Two independently compare-driven switches, NOT a dead-band
 *     complementary pair: A (buck) and B (boost) are each independently
 *     AQCSFRC-forced off when their direction isn't active, matching ref's
 *     (UPS_Rect_P65x) actual HAL_BuckPWMDuty()/HAL_BoostPWMDuty() scheme.
 *     BuckBoost_DriveBuck()/BuckBoost_DriveBoost() (buckboost_ctrl.c) write
 *     duty directly to CMPA or CMPB respectively. A mandatory one-tick DEAD
 *     state (BB_HW_STATE_DEAD, both outputs forced low via the trip-zone
 *     OST force) guards every buck<->boost handover. See
 *     EPWM_ConfigBuckBoost() and BbHwState_t (ups_control.h).
 *   EPWM17 (GPIO67/68): DC Balancer  T1/T2          pin 132/133
 *   EPWM18 (GPIO104/105): Fan Speed PWM             pin 147/106
 *
 * ADC/ISR trigger: EPWM1 SOCA/INT at CTR=PRD always, PLUS CTR=0 when Fsw is
 *              at or below PWM_SINGLE_UPDATE_THRESHOLD_HZ (10 kHz) --
 *              double-update (2×Fsw) for the Si band (≤6.4 kHz), single-
 *              update (1×Fsw) for the SiC band (12-20 kHz). See
 *              EPWM1_SetUpdateMode()/PWM_IsSingleUpdateMode() below and the
 *              mode-aware dispatch in ISR_EPWM1 (main_cpu1.c).
 *              EPWM8 SOCA at CTR=0 (inverter sync, same rate as EPWM1 ISR).
 *
 * Trip zones:
 *   - CBC: converter-local CMPSS trips routed through dedicated EPWM XBAR
 *          lines and armed only on DCAEVT2. Any phase OC cycle-trips every
 *          PWM leg in that converter, without affecting another converter.
 *   - OST: software/DSAT hard faults force a one-shot trip via
 *          EPWM_TZ_FORCE_EVENT_OST (PWM_ForceOST(), PWM_DisableInverter(),
 *          etc.). There is no hardware-sourced OST line (OSHT5/XBAR_TRIP5
 *          is retired -- DC-bus-OV fast protection is a CLA software check
 *          reading ADCA10/ADCB10 directly; see adc_setup.c CMPSS_Setup()).
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/ipc_shared.h"

static void PWM_SetupXBAR(void)
{
    /* Match the AHF philosophy: keep CBC stage-local and reserve a separate
     * trip line for global fast DC-OV. */
    XBAR_disableEPWMMux(XBAR_TRIP1, 0xFFFFFFFFFFFFFFFFULL);
    XBAR_disableEPWMMux(XBAR_TRIP2, 0xFFFFFFFFFFFFFFFFULL);
    XBAR_disableEPWMMux(XBAR_TRIP3, 0xFFFFFFFFFFFFFFFFULL);
    XBAR_disableEPWMMux(XBAR_TRIP4, 0xFFFFFFFFFFFFFFFFULL);
    XBAR_disableEPWMMux(XBAR_TRIP5, 0xFFFFFFFFFFFFFFFFULL);
    XBAR_disableEPWMMux(XBAR_TRIP6, 0xFFFFFFFFFFFFFFFFULL);
    XBAR_disableEPWMMux(XBAR_TRIP7, 0xFFFFFFFFFFFFFFFFULL);
    XBAR_disableEPWMMux(XBAR_TRIP8, 0xFFFFFFFFFFFFFFFFULL);
    XBAR_disableEPWMMux(XBAR_TRIP9, 0xFFFFFFFFFFFFFFFFULL);

    /* TRIP1: Rectifier R phase OC only, both current directions. CMPSS2/
     * CMPSS10 (Y/B's own sense) used to be ganged in here too, left over
     * from before the per-phase isolation split below (TRIP6/TRIP7) --
     * removed, since that made R trip on Y's or B's current reading, not
     * just its own. */
    XBAR_setEPWMMuxConfig(XBAR_TRIP1, XBAR_EPWM_MUX14_CMPSS8_CTRIPH);
    XBAR_setEPWMMuxConfig(XBAR_TRIP1, XBAR_EPWM_MUX15_CMPSS8_CTRIPL);
#if !BENCH_DISABLE_ALL_FAULTS
    XBAR_enableEPWMMux(XBAR_TRIP1, XBAR_MUX14 | XBAR_MUX15);
#endif

    /* TRIP2: Inverter U phase OC only, both current directions. Same
     * cleanup as TRIP1 -- CMPSS7/CMPSS11 (V/W's own sense) removed. */
    XBAR_setEPWMMuxConfig(XBAR_TRIP2, XBAR_EPWM_MUX58_CMPSS9_CTRIPH);
    XBAR_setEPWMMuxConfig(XBAR_TRIP2, XBAR_EPWM_MUX07_CMPSS4_CTRIPL);
#if !BENCH_DISABLE_ALL_FAULTS
    XBAR_enableEPWMMux(XBAR_TRIP2, XBAR_MUX58 | XBAR_MUX07);
#endif

    /* TRIP3: Buck-boost bridge OC, both current directions. */
    XBAR_setEPWMMuxConfig(XBAR_TRIP3, XBAR_EPWM_MUX08_CMPSS5_CTRIPH);
    XBAR_setEPWMMuxConfig(XBAR_TRIP3, XBAR_EPWM_MUX09_CMPSS5_CTRIPL);
#if !BENCH_DISABLE_ALL_FAULTS
    XBAR_enableEPWMMux(XBAR_TRIP3, XBAR_MUX08 | XBAR_MUX09);
#endif

    /* TRIP4: DC balancer positive OC only. CMPSS4 low belongs to inverter U. */
    XBAR_setEPWMMuxConfig(XBAR_TRIP4, XBAR_EPWM_MUX06_CMPSS4_CTRIPH);
#if !BENCH_DISABLE_ALL_FAULTS
    XBAR_enableEPWMMux(XBAR_TRIP4, XBAR_MUX06);
#endif

    /* TRIP6: Rectifier Y phase OC, both current directions. */
    XBAR_setEPWMMuxConfig(XBAR_TRIP6, XBAR_EPWM_MUX02_CMPSS2_CTRIPH);
    XBAR_setEPWMMuxConfig(XBAR_TRIP6, XBAR_EPWM_MUX03_CMPSS2_CTRIPL);
    XBAR_enableEPWMMux(XBAR_TRIP6, XBAR_MUX02 | XBAR_MUX03);

    /* TRIP7: Rectifier B phase OC, both current directions. */
    XBAR_setEPWMMuxConfig(XBAR_TRIP7, XBAR_EPWM_MUX60_CMPSS10_CTRIPH);
    XBAR_setEPWMMuxConfig(XBAR_TRIP7, XBAR_EPWM_MUX61_CMPSS10_CTRIPL);
    XBAR_enableEPWMMux(XBAR_TRIP7, XBAR_MUX60 | XBAR_MUX61);

    /* TRIP8: Inverter V phase OC, both current directions. */
    XBAR_setEPWMMuxConfig(XBAR_TRIP8, XBAR_EPWM_MUX12_CMPSS7_CTRIPH);
    XBAR_setEPWMMuxConfig(XBAR_TRIP8, XBAR_EPWM_MUX13_CMPSS7_CTRIPL);
    XBAR_enableEPWMMux(XBAR_TRIP8, XBAR_MUX12 | XBAR_MUX13);

    /* TRIP9: Inverter W phase OC, both current directions. */
    XBAR_setEPWMMuxConfig(XBAR_TRIP9, XBAR_EPWM_MUX62_CMPSS11_CTRIPH);
    XBAR_setEPWMMuxConfig(XBAR_TRIP9, XBAR_EPWM_MUX63_CMPSS11_CTRIPL);
    XBAR_enableEPWMMux(XBAR_TRIP9, XBAR_MUX62 | XBAR_MUX63);

    /* TRIP5 retired: CMPSS8's low comparator moved to TRIP1 above (it is
     * physically wired to ADCA8, the Rectifier-R current pin, not ADCA10).
     * Nothing else feeds TRIP5/OSHT5; it stays disabled from the sweep
     * above. DC-bus-OV fast protection is the CLA Task1 software check. */
}

/*============================================================================
 * EPWM1 single/double-update mode select.
 * Double-update (ZRO|PRD, 2×Fsw) for Fsw <= PWM_SINGLE_UPDATE_THRESHOLD_HZ,
 * single-update (PRD only, 1×Fsw) above it. Keeps the worst-case control-
 * ISR period at ~50 µs at both band edges instead of letting double-update
 * run all the way to 20 kHz (25 µs, below ISR_EPWM1's own documented
 * budget). See system_params.h's PWM_SINGLE_UPDATE_THRESHOLD_HZ comment.
 *===========================================================================*/
static uint16_t s_pwm_single_update = 0U;

static void EPWM1_SetUpdateMode(uint32_t sw_freq_hz)
{
    s_pwm_single_update = (sw_freq_hz > (uint32_t)PWM_SINGLE_UPDATE_THRESHOLD_HZ) ? 1U : 0U;

    HWREGH(EPWM1_BASE + EPWM_O_ETSOCAMIXEN) =
        s_pwm_single_update ? EPWM_ETSOCAMIXEN_PRD
                            : (EPWM_ETSOCAMIXEN_ZRO | EPWM_ETSOCAMIXEN_PRD);
    HWREGH(EPWM1_BASE + EPWM_O_ETINTMIXEN) =
        s_pwm_single_update ? EPWM_ETINTMIXEN_PRD
                            : (EPWM_ETINTMIXEN_ZRO | EPWM_ETINTMIXEN_PRD);
}

uint16_t PWM_IsSingleUpdateMode(void)
{
    return s_pwm_single_update;
}

/*============================================================================
 * PWM_GetIsrRateHz()  –  Live ISR_EPWM1 call rate (Hz): 2×Fsw in double-
 * update mode, 1×Fsw in single-update mode. Single source of truth for
 * every ms-to-ticks conversion that runs on an ISR_EPWM1-rate counter
 * (e.g. protection_cpu1.c's soft-OC/slow-DC-OV debounce limits) -- those
 * must not hard-code SAMP_FREQ_DEFAULT_HZ, since both Fsw and the update
 * mode are runtime-variable.
 *===========================================================================*/
uint32_t PWM_GetIsrRateHz(void)
{
    uint32_t period = (uint32_t)EPWM_getTimeBasePeriod(EPWM1_BASE);
    uint32_t rate;
    if(period == 0UL) { return 0UL; }
    rate = CPU_FREQ_HZ / period;
    if(s_pwm_single_update) { rate /= 2UL; }
    return rate;
}

/*============================================================================
 * INTERNAL HELPER: configure one power EPWM leg to match the AHF_P65x pattern.
 * Modulation is compare-A driven; output B is generated from EPWM_A through
 * the dead-band unit, just like the working AHF project.
 *===========================================================================*/
static void EPWM_ConfigPowerLeg(uint32_t base, uint16_t period, uint16_t dt_cnt,
                                uint16_t is_master, uint16_t en_soca,
                                uint16_t en_int,
                                EPWM_DigitalCompareTripInput cbc_tripin)
{
    /* Time-base */
    EPWM_setPeriodLoadMode(base, EPWM_PERIOD_SHADOW_LOAD);
    EPWM_setTimeBasePeriod(base, period);
    EPWM_setTimeBaseCounter(base, 0U);
    EPWM_setTimeBaseCounterMode(base, EPWM_COUNTER_MODE_UP_DOWN);
    EPWM_setClockPrescaler(base, EPWM_CLOCK_DIVIDER_1, EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setPhaseShift(base, 0U);
    if(is_master)
    {
        EPWM_setSyncOutPulseMode(base, EPWM_SYNC_OUT_PULSE_ON_CNTR_ZERO);
        EPWM_disablePhaseShiftLoad(base);
    }
    else
    {
        EPWM_setSyncInPulseSource(base, EPWM_SYNC_IN_PULSE_SRC_SYNCOUT_EPWM1);
        EPWM_enablePhaseShiftLoad(base);
    }

    /* Compare-A-driven centre-aligned PWM, matching AHF_P65x behavior. */
    EPWM_setCounterCompareValue(base, EPWM_COUNTER_COMPARE_A, 0U);
    EPWM_setCounterCompareShadowLoadMode(base, EPWM_COUNTER_COMPARE_A,
        EPWM_COMP_LOAD_ON_CNTR_ZERO_PERIOD);
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A,
        EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A,
        EPWM_AQ_OUTPUT_LOW, EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);

    /* Dead-band: complementary B derived from EPWM_A. */
    EPWM_setDeadBandControlShadowLoadMode(base, EPWM_DB_LOAD_ON_CNTR_ZERO);
    EPWM_setRisingEdgeDelayCountShadowLoadMode(base, EPWM_RED_LOAD_ON_CNTR_PERIOD);
    EPWM_setFallingEdgeDelayCountShadowLoadMode(base, EPWM_FED_LOAD_ON_CNTR_ZERO);
    EPWM_setRisingEdgeDeadBandDelayInput(base, EPWM_DB_INPUT_EPWMA);
    EPWM_setFallingEdgeDeadBandDelayInput(base, EPWM_DB_INPUT_EPWMA);
    EPWM_setDeadBandDelayMode(base, EPWM_DB_RED, true);
    EPWM_setDeadBandDelayMode(base, EPWM_DB_FED, true);
    EPWM_setDeadBandDelayPolarity(base, EPWM_DB_RED, EPWM_DB_POLARITY_ACTIVE_HIGH);
    EPWM_setDeadBandDelayPolarity(base, EPWM_DB_FED, EPWM_DB_POLARITY_ACTIVE_LOW);
    EPWM_setRisingEdgeDelayCount(base, dt_cnt);
    EPWM_setFallingEdgeDelayCount(base, dt_cnt);
    EPWM_setDeadBandCounterClock(base, EPWM_DB_COUNTER_CLOCK_FULL_CYCLE);

    /* EPWM1 is the master trigger source for CLA/ADC and the EPWM1 ISR. */
    if(en_soca)
    {
        EPWM_enableADCTrigger(base, EPWM_SOC_A);
        EPWM_setADCTriggerSource(base, EPWM_SOC_A,
            EPWM_SOC_TBCTR_ETSOCAMIX);
        /* ETSOCAMIXEN bits set by EPWM1_SetUpdateMode() below (double- vs
         * single-update, from this init-time period). */
        EPWM_setADCTriggerEventPrescale(base, EPWM_SOC_A, 1U);
    }

    if(en_int)
    {
        /* Use ETINTMIX mode; ETINTMIXEN bits set by EPWM1_SetUpdateMode()
         * below -- fires at both CTR=0 and CTR=PRD (2×Fsw, double-update)
         * or CTR=PRD only (1×Fsw, single-update) depending on Fsw. This
         * mirrors the ETSOCAMIX pattern used for ADC triggering.           */
        EPWM_setInterruptSource(base, EPWM_INT_TBCTR_ETINTMIX);
        EPWM1_SetUpdateMode(CPU_FREQ_HZ / (2UL * (uint32_t)period));
        EPWM_setInterruptEventCount(base, 1U);
        EPWM_enableInterrupt(base);
    }

    /* Power-stage protection: stage-local CBC on DCAEVT2, global DC-OV on
     * OSHT5, and software/DSAT faults via forced OST. */
    EPWM_selectDigitalCompareTripInput(base, cbc_tripin,
        EPWM_DC_TYPE_DCAH);
    EPWM_setTripZoneDigitalCompareEventCondition(base, EPWM_TZ_DC_OUTPUT_A2,
        EPWM_TZ_EVENT_DCXH_HIGH);
    EPWM_setDigitalCompareEventSource(base, EPWM_DC_MODULE_A, EPWM_DC_EVENT_2,
        EPWM_DC_EVENT_SOURCE_ORIG_SIGNAL);
    EPWM_setDigitalCompareEventSyncMode(base, EPWM_DC_MODULE_A, EPWM_DC_EVENT_2,
        EPWM_DC_EVENT_INPUT_NOT_SYNCED);
    EPWM_clearTripZoneFlag(base, EPWM_TZ_FLAG_CBC |
                                 EPWM_TZ_FLAG_DCAEVT2 |
                                 EPWM_TZ_FLAG_OST |
                                 EPWM_TZ_INTERRUPT);
    EPWM_enableTripZoneSignals(base, EPWM_TZ_SIGNAL_DCAEVT2);
    /* Emulator-stop: force a trip when the debugger halts the CPU, so PWM
     * doesn't keep outputting a frozen duty cycle on real hardware while
     * halted at a breakpoint. Present in both UPS_Inv_P65x/UPS_Rect_P65x's
     * HAL_setupPWMforTrip(); was missing here. */
    EPWM_enableTripZoneSignals(base, EPWM_TZ_SIGNAL_CBC6);
    EPWM_setTripZoneAction(base, EPWM_TZ_ACTION_EVENT_TZA, EPWM_TZ_ACTION_LOW);
    EPWM_setTripZoneAction(base, EPWM_TZ_ACTION_EVENT_TZB, EPWM_TZ_ACTION_LOW);
    /* UPS_Rect_P65x uses CNTR_ZERO alone; UPS_Inv_P65x uses
     * CNTR_ZERO_PERIOD (clears at both counter extremes, not just the
     * bottom) -- per explicit instruction, using the inverter's setting
     * uniformly for every leg here (rect and inv), not split per stage. */
    EPWM_selectCycleByCycleTripZoneClearEvent(base, EPWM_TZ_CBC_PULSE_CLR_CNTR_ZERO_PERIOD);
    EPWM_forceTripZoneEvent(base, EPWM_TZ_FORCE_EVENT_OST);

    EPWM_setActionQualifierContSWForceShadowMode(base,
        EPWM_AQ_SW_SH_LOAD_ON_CNTR_ZERO_PERIOD);
}

/*============================================================================
 * INTERNAL HELPER: configure the DC balancer PWM module.
 * This stage uses both compare A and compare B directly, so keep both
 * channels independently compare-driven instead of deriving B from dead-band.
 *===========================================================================*/
static void EPWM_ConfigDcBalancer(uint32_t base, uint16_t period,
                                  EPWM_DigitalCompareTripInput cbc_tripin)
{
    EPWM_setPeriodLoadMode(base, EPWM_PERIOD_SHADOW_LOAD);
    EPWM_setTimeBasePeriod(base, period);
    EPWM_setTimeBaseCounter(base, 0U);
    EPWM_setTimeBaseCounterMode(base, EPWM_COUNTER_MODE_UP_DOWN);
    EPWM_setClockPrescaler(base, EPWM_CLOCK_DIVIDER_1, EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setSyncInPulseSource(base, EPWM_SYNC_IN_PULSE_SRC_SYNCOUT_EPWM1);
    EPWM_setPhaseShift(base, 0U);
    EPWM_enablePhaseShiftLoad(base);

    EPWM_setCounterCompareValue(base, EPWM_COUNTER_COMPARE_A, 0U);
    EPWM_setCounterCompareValue(base, EPWM_COUNTER_COMPARE_B, period);
    EPWM_setCounterCompareShadowLoadMode(base, EPWM_COUNTER_COMPARE_A,
        EPWM_COMP_LOAD_ON_CNTR_ZERO_PERIOD);
    EPWM_setCounterCompareShadowLoadMode(base, EPWM_COUNTER_COMPARE_B,
        EPWM_COMP_LOAD_ON_CNTR_ZERO_PERIOD);

    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A,
        EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A,
        EPWM_AQ_OUTPUT_LOW, EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_B,
        EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPB);
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_B,
        EPWM_AQ_OUTPUT_LOW, EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPB);

    EPWM_selectDigitalCompareTripInput(base, cbc_tripin,
        EPWM_DC_TYPE_DCAH);
    EPWM_setTripZoneDigitalCompareEventCondition(base, EPWM_TZ_DC_OUTPUT_A2,
        EPWM_TZ_EVENT_DCXH_HIGH);
    EPWM_setDigitalCompareEventSource(base, EPWM_DC_MODULE_A, EPWM_DC_EVENT_2,
        EPWM_DC_EVENT_SOURCE_ORIG_SIGNAL);
    EPWM_setDigitalCompareEventSyncMode(base, EPWM_DC_MODULE_A, EPWM_DC_EVENT_2,
        EPWM_DC_EVENT_INPUT_NOT_SYNCED);
    EPWM_clearTripZoneFlag(base, EPWM_TZ_FLAG_CBC |
                                 EPWM_TZ_FLAG_DCAEVT2 |
                                 EPWM_TZ_FLAG_OST |
                                 EPWM_TZ_INTERRUPT);
    EPWM_enableTripZoneSignals(base, EPWM_TZ_SIGNAL_DCAEVT2);
    /* Emulator-stop: force a trip when the debugger halts the CPU, so PWM
     * doesn't keep outputting a frozen duty cycle on real hardware while
     * halted at a breakpoint. Present in both UPS_Inv_P65x/UPS_Rect_P65x's
     * HAL_setupPWMforTrip(); was missing here. */
    EPWM_setTripZoneAction(base, EPWM_TZ_ACTION_EVENT_TZA, EPWM_TZ_ACTION_LOW);
    EPWM_setTripZoneAction(base, EPWM_TZ_ACTION_EVENT_TZB, EPWM_TZ_ACTION_LOW);
    EPWM_selectCycleByCycleTripZoneClearEvent(base, EPWM_TZ_CBC_PULSE_CLR_CNTR_ZERO);
    EPWM_forceTripZoneEvent(base, EPWM_TZ_FORCE_EVENT_OST);
}

/*============================================================================
 * INTERNAL HELPER: configure one buck-boost EPWM module.
 *
 * Independent dual-compare leg, matching ref's (UPS_Rect_P65x) actual
 * HAL_BuckPWMDuty()/HAL_BoostPWMDuty() scheme -- NOT a hardware dead-band
 * complementary pair. Channel A (buck) and channel B (boost) are each
 * independently compare-driven (CMPA/CMPB) and independently forced off via
 * AQCSFRC when their direction isn't active -- same pattern already used by
 * EPWM_ConfigDcBalancer() in this file. An earlier version of this function
 * used hardware dead-band (B as A's complement, ported from the archived,
 * never-validated UPS_Rect_P65x_BB_Refractor variant) on the theory that the
 * idle leg was doing synchronous rectification -- confirmed false for this
 * board (no sync-rect MOSFET on the idle side), so that idle-leg switching
 * was pure wasted IGBT/choke loss with no offsetting benefit. Reverted to
 * ref's independent scheme.
 *
 * Both channels default to continuous-force LOW here (BB_HW_STATE_DEAD);
 * BuckBoost_Step() releases the force once a direction is committed, and
 * re-asserts OST (trip-zone, which sits downstream of AQCSFRC and masks it
 * regardless of the AQCSFRC pattern left over from the previous direction)
 * for one tick on every buck<->boost handover.
 *===========================================================================*/
static void EPWM_ConfigBuckBoost(uint32_t base, uint16_t period,
                                 uint16_t phase_shift_ticks,
                                 EPWM_DigitalCompareTripInput cbc_tripin)
{
    EPWM_setPeriodLoadMode(base, EPWM_PERIOD_SHADOW_LOAD);
    EPWM_setTimeBasePeriod(base, period);
    EPWM_setTimeBaseCounter(base, 0U);
    EPWM_setTimeBaseCounterMode(base, EPWM_COUNTER_MODE_UP_DOWN);
    EPWM_setClockPrescaler(base, EPWM_CLOCK_DIVIDER_1, EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setSyncInPulseSource(base, EPWM_SYNC_IN_PULSE_SRC_SYNCOUT_EPWM1);
    /* 180-degree interleaving between EPWM15 (0 ticks) and EPWM16 (period
     * ticks = half the full up-down switching cycle) -- restores ref's
     * two-leg ripple-cancellation interleaving; this board's boost choke is
     * physically designed assuming the doubled effective switching
     * frequency that gives. */
    EPWM_setPhaseShift(base, phase_shift_ticks);
    EPWM_enablePhaseShiftLoad(base);

    EPWM_setCounterCompareValue(base, EPWM_COUNTER_COMPARE_A, 0U);
    EPWM_setCounterCompareShadowLoadMode(base, EPWM_COUNTER_COMPARE_A,
        EPWM_COMP_LOAD_ON_CNTR_ZERO_PERIOD);
    EPWM_setCounterCompareValue(base, EPWM_COUNTER_COMPARE_B, 0U);
    EPWM_setCounterCompareShadowLoadMode(base, EPWM_COUNTER_COMPARE_B,
        EPWM_COMP_LOAD_ON_CNTR_ZERO_PERIOD);

    /* Channel A (buck) and channel B (boost): independently compare-driven,
     * no dead-band relationship between them. */
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A,
        EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A,
        EPWM_AQ_OUTPUT_LOW, EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_B,
        EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPB);
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_B,
        EPWM_AQ_OUTPUT_LOW, EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPB);

    /* AQCSFRC changes (buck<->boost<->dead handover) land cleanly at a
     * period boundary, matching ref's HAL_setupPWMinUpDownCountActiveHigh-
     * Mode(). Start both channels forced off (safe state); BuckBoost_Step()
     * drives the correct pattern per BB_HW_STATE_*. */
    EPWM_setActionQualifierContSWForceShadowMode(base,
        EPWM_AQ_SW_SH_LOAD_ON_CNTR_ZERO_PERIOD);
    EPWM_setActionQualifierContSWForceAction(base, EPWM_AQ_OUTPUT_A,
        EPWM_AQ_SW_OUTPUT_LOW);
    EPWM_setActionQualifierContSWForceAction(base, EPWM_AQ_OUTPUT_B,
        EPWM_AQ_SW_OUTPUT_LOW);

    /* Trip zone: CMPSS-5 OC (both halves, see adc_setup.c CMPSS_Setup()).
     * This is also the mechanism BuckBoost_Step() uses for BB_HW_STATE_DEAD
     * (EPWM_TZ_FORCE_EVENT_OST / EPWM_clearTripZoneFlag(...OST)) -- trip-
     * zone action sits downstream of AQCSFRC and forces TZA+TZB low
     * directly regardless of whatever AQCSFRC pattern is currently set. The
     * EPWM_forceTripZoneEvent() call at the end of this function starts
     * the module in that same forced-safe state, matching every other
     * leg (EPWM_ConfigPowerLeg()) and BB_HW_STATE_DEAD's default. */
    EPWM_selectDigitalCompareTripInput(base, cbc_tripin,
        EPWM_DC_TYPE_DCAH);
    EPWM_setTripZoneDigitalCompareEventCondition(base, EPWM_TZ_DC_OUTPUT_A2,
        EPWM_TZ_EVENT_DCXH_HIGH);
    EPWM_setDigitalCompareEventSource(base, EPWM_DC_MODULE_A, EPWM_DC_EVENT_2,
        EPWM_DC_EVENT_SOURCE_ORIG_SIGNAL);
    EPWM_setDigitalCompareEventSyncMode(base, EPWM_DC_MODULE_A, EPWM_DC_EVENT_2,
        EPWM_DC_EVENT_INPUT_NOT_SYNCED);
    EPWM_clearTripZoneFlag(base, EPWM_TZ_FLAG_CBC |
                                 EPWM_TZ_FLAG_DCAEVT2 |
                                 EPWM_TZ_FLAG_OST |
                                 EPWM_TZ_INTERRUPT);
    EPWM_enableTripZoneSignals(base, EPWM_TZ_SIGNAL_DCAEVT2);
    /* Emulator-stop: force a trip when the debugger halts the CPU, so PWM
     * doesn't keep outputting a frozen duty cycle on real hardware while
     * halted at a breakpoint. Present in both UPS_Inv_P65x/UPS_Rect_P65x's
     * HAL_setupPWMforTrip(); was missing here. */
    EPWM_enableTripZoneSignals(base, EPWM_TZ_SIGNAL_CBC6);
    EPWM_setTripZoneAction(base, EPWM_TZ_ACTION_EVENT_TZA, EPWM_TZ_ACTION_LOW);
    EPWM_setTripZoneAction(base, EPWM_TZ_ACTION_EVENT_TZB, EPWM_TZ_ACTION_LOW);
    EPWM_selectCycleByCycleTripZoneClearEvent(base, EPWM_TZ_CBC_PULSE_CLR_CNTR_ZERO);
    EPWM_forceTripZoneEvent(base, EPWM_TZ_FORCE_EVENT_OST);
}

/*============================================================================
 * PWM_Setup()  –  Configure all EPWM modules
 *===========================================================================*/
void PWM_Setup(void)
{
    uint16_t period = (uint16_t)PWM_PERIOD_CNT_DEFAULT;  /* 12500 @ 8 kHz   */
    uint16_t dt_inv  = (uint16_t)DEADTIME_INV_CNT;
    uint16_t dt_rect = (uint16_t)DEADTIME_RECT_CNT;
    uint16_t dt_dcbal= (uint16_t)DEADTIME_DCBAL_CNT;

    /* Match the working AHF_P65x assumption: EPWMCLK = SYSCLK = 200 MHz. */
    SysCtl_setEPWMClockDivider(SYSCTL_EPWMCLK_DIV_1);

    /* Enable EPWM clocks */
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM2);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM3);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM4);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM5);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM8);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM9);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM10);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM11);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM12);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM13);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM14);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM15);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM16);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM17);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM18);

    /* Disable all EPWM clocks from TB before config (per TI recommendation) */
    SysCtl_disablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
    PWM_SetupXBAR();

    /* -------------------------------------------------------------------
     * RECTIFIER  –  3-phase NPC (R/Y/B, each phase = two EPWM modules)
     * ------------------------------------------------------------------ */
    /* EPWM1: Rectifier R T1(GPIO00 pin160) / T3(GPIO01 pin161) — SOCA+INT */
    EPWM_ConfigPowerLeg(EPWM1_BASE, period, dt_rect, 1U, 1U, 1U,
                        EPWM_DC_TRIP_TRIPIN1);

    /* EPWM2: Rectifier R T2(GPIO02 pin162) / T4(GPIO03 pin163) */
    EPWM_ConfigPowerLeg(EPWM2_BASE, period, dt_rect, 0U, 0U, 0U,
                        EPWM_DC_TRIP_TRIPIN1);

    /* EPWM3: Rectifier Y T1(GPIO04 pin164) / T3(GPIO05 pin165) */
    EPWM_ConfigPowerLeg(EPWM3_BASE, period, dt_rect, 0U, 0U, 0U,
                        EPWM_DC_TRIP_TRIPIN6);

    /* EPWM4: Rectifier Y T2(GPIO06 pin166) / T4(GPIO07 pin167) */
    EPWM_ConfigPowerLeg(EPWM4_BASE, period, dt_rect, 0U, 0U, 0U,
                        EPWM_DC_TRIP_TRIPIN6);

    /* EPWM5: Rectifier B T1(GPIO08 pin18) / T3(GPIO09 pin19) */
    EPWM_ConfigPowerLeg(EPWM5_BASE, period, dt_rect, 0U, 0U, 0U,
                        EPWM_DC_TRIP_TRIPIN7);

    /* EPWM14: Rectifier B T2(GPIO26 pin82) / T4(GPIO27 pin125) */
    EPWM_ConfigPowerLeg(EPWM14_BASE, period, dt_rect, 0U, 0U, 0U,
                        EPWM_DC_TRIP_TRIPIN7);

    /* -------------------------------------------------------------------
     * INVERTER  –  3-phase NPC (U/V/W, each phase = two EPWM modules)
     * ------------------------------------------------------------------ */
    /* EPWM8:  Inverter U T1(GPIO74 pin141) / T3(GPIO75 pin142) */
    EPWM_ConfigPowerLeg(EPWM8_BASE,  period, dt_inv, 0U, 0U, 0U,
                        EPWM_DC_TRIP_TRIPIN2);

    /* EPWM9:  Inverter U T2(GPIO63 pin109) / T4(GPIO64 pin110) */
    EPWM_ConfigPowerLeg(EPWM9_BASE,  period, dt_inv, 0U, 0U, 0U,
                        EPWM_DC_TRIP_TRIPIN2);

    /* EPWM10: Inverter V T1(GPIO18 pin10) / T3(GPIO19 pin12) */
    EPWM_ConfigPowerLeg(EPWM10_BASE, period, dt_inv, 0U, 0U, 0U,
                        EPWM_DC_TRIP_TRIPIN8);

    /* EPWM11: Inverter V T2(GPIO69 pin134) / T4(GPIO70 pin135) */
    EPWM_ConfigPowerLeg(EPWM11_BASE, period, dt_inv, 0U, 0U, 0U,
                        EPWM_DC_TRIP_TRIPIN8);

    /* EPWM12: Inverter W T1(GPIO22 pin11) / T3(GPIO23 pin21) */
    EPWM_ConfigPowerLeg(EPWM12_BASE, period, dt_inv, 0U, 0U, 0U,
                        EPWM_DC_TRIP_TRIPIN9);

    /* EPWM13: Inverter W T2(GPIO24 pin159) / T4(GPIO25 pin153) */
    EPWM_ConfigPowerLeg(EPWM13_BASE, period, dt_inv, 0U, 0U, 0U,
                        EPWM_DC_TRIP_TRIPIN9);

    /* -------------------------------------------------------------------
     * BUCK-BOOST  –  3-level DC-DC. Two independently-driven interleaved
     * legs (A=buck, B=boost on each module, no dead-band relationship) --
     * see EPWM_ConfigBuckBoost() and BuckBoost_Step()'s BB_HW_STATE_*
     * machine. EPWM16 is phase-shifted 180 degrees from EPWM15 for ripple-
     * cancelling interleaving.
     * ------------------------------------------------------------------ */
    /* EPWM15: Buck/Boost leg 1 -- A(GPIO28 pin74) buck, B(GPIO29 pin73) boost */
    EPWM_ConfigBuckBoost(EPWM15_BASE, period, 0U, EPWM_DC_TRIP_TRIPIN3);

    /* EPWM16: Buck/Boost leg 2 -- A(GPIO52 pin96) buck, B(GPIO55 pin100) boost */
    EPWM_ConfigBuckBoost(EPWM16_BASE, period, period, EPWM_DC_TRIP_TRIPIN3);

    /* -------------------------------------------------------------------
     * DC BALANCER
     * ------------------------------------------------------------------ */
    /* EPWM17: DC Balancer T1(GPIO67 pin132) / T2(GPIO68 pin133) */
    (void)dt_dcbal;
    EPWM_ConfigDcBalancer(EPWM17_BASE, period, EPWM_DC_TRIP_TRIPIN4);

    /* -------------------------------------------------------------------
     * FAN SPEED PWM  –  EPWM18, up-count, 25 kHz
     *   GPIO104 / EPWM18_A (pin 147) : Fan channel 1
     *   GPIO105 / EPWM18_B (pin 106) : Fan channel 2
     *
     * Period = CPU_FREQ_HZ / FAN_PWM_FREQ_HZ = 200 MHz / 25 kHz = 8000.
     * Both outputs share the same duty: Set at ZERO, Clear at CMPA/CMPB.
     * CMPA = CMPB = period × duty% / 100.
     * At 100 % duty CMPA is set to period+1 in fan_ctrl.c so Clear never fires.
     * Initial duty = FAN_DUTY_MIN_PCT (25%) → CMPA = FAN_PWM_DUTY_MIN_CNT (2000).
     * No dead-time, no trip-zone: EPWM18 is not a power switch.
     * ------------------------------------------------------------------ */
    EPWM_setTimeBasePeriod(EPWM18_BASE, (uint16_t)FAN_PWM_PERIOD_CNT);
    EPWM_setTimeBaseCounterMode(EPWM18_BASE, EPWM_COUNTER_MODE_UP);
    EPWM_setClockPrescaler(EPWM18_BASE, EPWM_CLOCK_DIVIDER_1,
                           EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBaseCounter(EPWM18_BASE, 0U);
    EPWM_disablePhaseShiftLoad(EPWM18_BASE);

    /* Initial duty = 25 % minimum */
    EPWM_setCounterCompareValue(EPWM18_BASE, EPWM_COUNTER_COMPARE_A,
                                (uint16_t)FAN_PWM_DUTY_MIN_CNT);
    EPWM_setCounterCompareValue(EPWM18_BASE, EPWM_COUNTER_COMPARE_B,
                                (uint16_t)FAN_PWM_DUTY_MIN_CNT);

    /* Output A (GPIO104): Set at ZERO, Clear at CMPA rising             */
    EPWM_setActionQualifierAction(EPWM18_BASE, EPWM_AQ_OUTPUT_A,
        EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_ZERO);
    EPWM_setActionQualifierAction(EPWM18_BASE, EPWM_AQ_OUTPUT_A,
        EPWM_AQ_OUTPUT_LOW,  EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);

    /* Output B (GPIO105): Set at ZERO, Clear at CMPB rising             */
    EPWM_setActionQualifierAction(EPWM18_BASE, EPWM_AQ_OUTPUT_B,
        EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_ZERO);
    EPWM_setActionQualifierAction(EPWM18_BASE, EPWM_AQ_OUTPUT_B,
        EPWM_AQ_OUTPUT_LOW,  EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPB);

    /* Re-enable TB clock synchronisation */
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
}

/*============================================================================
 * PWM_SetFrequency()
 * Update all power EPWM periods to new switching frequency.
 * Call only when all PWMs are disabled (power-cycle required in normal use).
 *===========================================================================*/
void PWM_SetFrequency(uint32_t sw_freq_hz)
{
    if(sw_freq_hz < (uint32_t)SW_FREQ_MIN_HZ || sw_freq_hz > (uint32_t)SW_FREQ_MAX_HZ)
    {
        return;   /* Out of range – reject silently */
    }
    uint16_t period = (uint16_t)(CPU_FREQ_HZ / (2U * sw_freq_hz));
    uint32_t bases[] = {
        EPWM1_BASE, EPWM2_BASE, EPWM3_BASE, EPWM4_BASE,
        EPWM5_BASE, EPWM14_BASE,
        EPWM8_BASE, EPWM9_BASE, EPWM10_BASE, EPWM11_BASE,
        EPWM12_BASE, EPWM13_BASE,
        EPWM15_BASE, EPWM16_BASE, EPWM17_BASE
    };
    uint32_t i;
    for(i = 0U; i < sizeof(bases)/sizeof(bases[0]); i++)
    {
        EPWM_setTimeBasePeriod(bases[i], period);
    }

    /* Re-select EPWM1's double-/single-update ADC/ISR trigger for the new
     * Fsw -- see EPWM1_SetUpdateMode()'s header comment. */
    EPWM1_SetUpdateMode(sw_freq_hz);
}

void PWM_SetRectifierTiming(uint32_t sw_freq_hz, uint16_t dead_band_ns)
{
    uint32_t bases[] = {
        EPWM1_BASE, EPWM2_BASE, EPWM3_BASE,
        EPWM4_BASE, EPWM5_BASE, EPWM14_BASE
    };
    uint16_t dt_cnt = 0U;
    uint32_t i;

    if(sw_freq_hz >= (uint32_t)SW_FREQ_MIN_HZ &&
       sw_freq_hz <= (uint32_t)SW_FREQ_MAX_HZ)
    {
        /* EPWM1 is the master ISR/ADC time-base, so keep all power stages
         * frequency-aligned when the rectifier expert carrier is changed. */
        PWM_SetFrequency(sw_freq_hz);
    }

    if(dead_band_ns > 0U)
    {
        /* Multiply by CPU_FREQ_MHZ (200) BEFORE dividing by 1000U -- the
         * reverse order integer-truncates to 0, silently disabling dead
         * time. See the matching fix in system_params.h's DEADTIME_*_CNT. */
        dt_cnt = (uint16_t)(((uint32_t)dead_band_ns * CPU_FREQ_MHZ) / 1000U);
    }

    for(i = 0U; i < sizeof(bases)/sizeof(bases[0]); i++)
    {
        if(dt_cnt != 0U)
        {
            EPWM_setRisingEdgeDelayCount(bases[i], dt_cnt);
            EPWM_setFallingEdgeDelayCount(bases[i], dt_cnt);
        }
    }
}

/*============================================================================
 * PWM_ForceOST()  –  Force one-shot trip on all power EPWMs (safe state)
 *===========================================================================*/
void PWM_ForceOST(void)
{
    uint32_t bases[] = {
        EPWM1_BASE, EPWM2_BASE, EPWM3_BASE, EPWM4_BASE,
        EPWM5_BASE, EPWM14_BASE,
        EPWM8_BASE, EPWM9_BASE, EPWM10_BASE, EPWM11_BASE,
        EPWM12_BASE, EPWM13_BASE,
        EPWM15_BASE, EPWM16_BASE, EPWM17_BASE
    };
    uint32_t i;
    for(i = 0U; i < sizeof(bases)/sizeof(bases[0]); i++)
    {
        EPWM_forceTripZoneEvent(bases[i], EPWM_TZ_FORCE_EVENT_OST);
    }
}

/*============================================================================
 * PWM_ClearOST()  –  Clear one-shot trip (call only after safe conditions)
 *===========================================================================*/
void PWM_ClearOST(void)
{
    uint32_t bases[] = {
        EPWM1_BASE, EPWM2_BASE, EPWM3_BASE, EPWM4_BASE,
        EPWM5_BASE, EPWM14_BASE,
        EPWM8_BASE, EPWM9_BASE, EPWM10_BASE, EPWM11_BASE,
        EPWM12_BASE, EPWM13_BASE,
        EPWM15_BASE, EPWM16_BASE, EPWM17_BASE
    };
    uint32_t i;
    for(i = 0U; i < sizeof(bases)/sizeof(bases[0]); i++)
    {
        EPWM_clearTripZoneFlag(bases[i],
            EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);
    }
}

/* Individual enable/disable helpers */
void PWM_EnableInverter(void)
{
    uint32_t bases[] = { EPWM8_BASE, EPWM9_BASE, EPWM10_BASE, EPWM11_BASE,
                         EPWM12_BASE, EPWM13_BASE };
    for(uint32_t i = 0U; i < 6U; i++) {
        EPWM_clearTripZoneFlag(bases[i], EPWM_TZ_INTERRUPT |
                                        EPWM_TZ_FLAG_OST |
                                        EPWM_TZ_FLAG_CBC |
                                        EPWM_TZ_FLAG_DCAEVT2);
    }
}

/* Deterministic no-power waveform used only by BENCH_DISABLE_ALL_FAULTS.
 * This deliberately bypasses the control-loop duty calculation and every
 * hardware trip input so a scope check can isolate the ePWM/GPIO path. */
void PWM_BenchForcePulses(void)
{
#if BENCH_DISABLE_ALL_FAULTS
    uint32_t bases[] = {
        EPWM1_BASE, EPWM2_BASE, EPWM3_BASE, EPWM4_BASE,
        EPWM5_BASE, EPWM14_BASE,
        EPWM8_BASE, EPWM9_BASE, EPWM10_BASE, EPWM11_BASE,
        EPWM12_BASE, EPWM13_BASE
    };
    uint32_t i;

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
    /* Both reference converters drive their external PWM gate high while
     * running and low while tripped. */
    GPIO_writePin(RECT_BLOCK, 1U);
    GPIO_writePin(INV_BLOCK, 1U);

    for(i = 0U; i < (sizeof(bases) / sizeof(bases[0])); i++)
    {
        uint16_t period = EPWM_getTimeBasePeriod(bases[i]);

        EPWM_disableTripZoneSignals(bases[i], EPWM_TZ_SIGNAL_DCAEVT2);
        EPWM_clearTripZoneFlag(bases[i], EPWM_TZ_INTERRUPT |
                                         EPWM_TZ_FLAG_OST |
                                         EPWM_TZ_FLAG_CBC |
                                         EPWM_TZ_FLAG_DCAEVT2);
        EPWM_setActionQualifierContSWForceAction(bases[i], EPWM_AQ_OUTPUT_A,
                                                 EPWM_AQ_SW_DISABLED);
        EPWM_setActionQualifierContSWForceAction(bases[i], EPWM_AQ_OUTPUT_B,
                                                 EPWM_AQ_SW_DISABLED);
        EPWM_setCounterCompareValue(bases[i], EPWM_COUNTER_COMPARE_A,
                                    (uint16_t)(period / 2U));
    }

 #endif
}

/* Observe the actual control-generated PWM without changing any ePWM state. */
void PWM_BenchCaptureStatus(void)
{
#if BENCH_DISABLE_ALL_FAULTS
    static uint32_t capture_calls = 0UL;

    capture_calls++;
    Cpu1ToCpu2Data.bench_pwm_calls = capture_calls;
    Cpu1ToCpu2Data.bench_rect_tbctr = EPWM_getTimeBaseCounterValue(EPWM1_BASE);
    Cpu1ToCpu2Data.bench_rect_tbprd = EPWM_getTimeBasePeriod(EPWM1_BASE);
    Cpu1ToCpu2Data.bench_rect_cmpa =
        EPWM_getCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A);
    Cpu1ToCpu2Data.bench_rect_tzflg = EPWM_getTripZoneFlagStatus(EPWM1_BASE);
    Cpu1ToCpu2Data.bench_rect_aqcsfrc = HWREGH(EPWM1_BASE + EPWM_O_AQCSFRC);
    Cpu1ToCpu2Data.bench_inv_tbctr = EPWM_getTimeBaseCounterValue(EPWM8_BASE);
    Cpu1ToCpu2Data.bench_inv_tbprd = EPWM_getTimeBasePeriod(EPWM8_BASE);
    Cpu1ToCpu2Data.bench_inv_cmpa =
        EPWM_getCounterCompareValue(EPWM8_BASE, EPWM_COUNTER_COMPARE_A);
    Cpu1ToCpu2Data.bench_inv_tzflg = EPWM_getTripZoneFlagStatus(EPWM8_BASE);
    Cpu1ToCpu2Data.bench_inv_aqcsfrc = HWREGH(EPWM8_BASE + EPWM_O_AQCSFRC);
    Cpu1ToCpu2Data.bench_block_levels =
        (uint16_t)(GPIO_readPin(RECT_BLOCK) | (GPIO_readPin(INV_BLOCK) << 1U));
    Cpu1ToCpu2Data.bench_rect_pin_levels =
        (uint16_t)(GPIO_readPin(0U) | (GPIO_readPin(1U) << 1U));
    Cpu1ToCpu2Data.bench_inv_pin_levels =
        (uint16_t)(GPIO_readPin(74U) | (GPIO_readPin(75U) << 1U));
#endif
}
void PWM_DisableInverter(void)
{
    uint32_t bases[] = { EPWM8_BASE, EPWM9_BASE, EPWM10_BASE, EPWM11_BASE,
                         EPWM12_BASE, EPWM13_BASE };
    for(uint32_t i = 0U; i < 6U; i++) {
        EPWM_forceTripZoneEvent(bases[i], EPWM_TZ_FORCE_EVENT_OST);
    }
}
void PWM_EnableRectifier(void)
{
    uint32_t bases[] = { EPWM1_BASE, EPWM2_BASE, EPWM3_BASE,
                         EPWM4_BASE, EPWM5_BASE, EPWM14_BASE };
    for(uint32_t i = 0U; i < 6U; i++) {
        EPWM_clearTripZoneFlag(bases[i], EPWM_TZ_INTERRUPT |
                                        EPWM_TZ_FLAG_OST |
                                        EPWM_TZ_FLAG_CBC |
                                        EPWM_TZ_FLAG_DCAEVT2);
    }
}
void PWM_DisableRectifier(void)
{
    uint32_t bases[] = { EPWM1_BASE, EPWM2_BASE, EPWM3_BASE,
                         EPWM4_BASE, EPWM5_BASE, EPWM14_BASE };
    for(uint32_t i = 0U; i < 6U; i++) {
        EPWM_forceTripZoneEvent(bases[i], EPWM_TZ_FORCE_EVENT_OST);
    }
}
void PWM_EnableBuckBoost(void)
{
    EPWM_clearTripZoneFlag(EPWM15_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST |
                                        EPWM_TZ_FLAG_CBC | EPWM_TZ_FLAG_DCAEVT2);
    EPWM_clearTripZoneFlag(EPWM16_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST |
                                        EPWM_TZ_FLAG_CBC | EPWM_TZ_FLAG_DCAEVT2);
}
void PWM_DisableBuckBoost(void)
{
    EPWM_forceTripZoneEvent(EPWM15_BASE, EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(EPWM16_BASE, EPWM_TZ_FORCE_EVENT_OST);
}
void PWM_EnableDcBalancer(void)
{
    EPWM_clearTripZoneFlag(EPWM17_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST |
                                        EPWM_TZ_FLAG_CBC | EPWM_TZ_FLAG_DCAEVT2);
}
void PWM_DisableDcBalancer(void)
{
    EPWM_forceTripZoneEvent(EPWM17_BASE, EPWM_TZ_FORCE_EVENT_OST);
}
