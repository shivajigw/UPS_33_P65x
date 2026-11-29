/*******************************************************************************
 * fan_ctrl.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * Temperature-controlled fan speed control (adapted from UPS_Inv_P65x pattern).
 *
 * Temperature sensing
 * ───────────────────
 * A 16-channel analog MUX (e.g. CD4067) feeds ADCB SOC11 (ADCB11, pin 51).
 * GPIO92(S0) / GPIO82(S1) / GPIO88(S2) / GPIO94(S3) select the active channel.
 * Channels (TempMuxCh_t enum in system_params.h):
 *   0  DC Balancer Temp-1        8  BB IGBT Temp 1
 *   1  DC Balancer Temp-2        9  BB IGBT Temp 2
 *   2  Rectifier B Phase Temp   10  BB IGBT Temp 3 [Spare]
 *   3  Inverter B Phase Temp    11  BB IGBT Temp 4 [Spare]
 *   4  Rectifier Y Phase Temp   12  STSW Temp-1
 *   5  Inverter Y Phase Temp    13  STSW Temp-2
 *   6  Rectifier R Phase Temp   14  Battery Room Temp
 *   7  Inverter R Phase Temp    15  Ambient Temp
 *
 * TempMux_ScanStep() is called every ISR_EPWM1 tick (2×Fsw, ~16 kHz) --
 * matches UPS_Inv_P65x's readTempratureSignals() (runISR2(), same mux GPIOs
 * 92/82/88/94), not a 1 ms housekeeping tick. Pipelined, no explicit settle
 * wait: each call reads the ADC result triggered *last* call (for the
 * channel the MUX was already sitting on), then advances to the next
 * channel and triggers its conversion -- the ~62.5 µs gap until the next
 * call is the settle time, same as the proven single-CPU reference design
 * on this exact mux circuit. Full 16-channel scan completes in ~1 ms, not
 * the previous 32 ms (1 ms/channel settle-tick state machine, no longer
 * used).
 *
 * NTC conversion
 * ──────────────
 * NTC 5 kΩ @ 25 °C, B = 3470 K; 3.0 V supply, 1 kΩ pull-up.
 * Lookup table + linear interpolation (14 points, −10 °C to 120 °C).
 * IIR low-pass filter applied after conversion: α = 0.95 (τ ≈ 16 channels ×
 * ~62.5 µs × α/(1−α) ≈ 1 ms × 19 ≈ 19 ms per channel -- was ~600 ms before
 * the scan rate moved to ISR_EPWM1).
 *
 * Fan control algorithm (matches UPS_Inv_P65x logic)
 * ────────────────────────────────────────────────────
 * Input  : max IGBT temperature across Rect R/Y/B, Inv U/V/W, BB, STSW channels
 *          + output current load percentage.
 * Output : EPWM18 CMPA and CMPB (both channels driven identically).
 *
 *   temp < FAN_TEMP_START_C (50 °C)   → FAN_DUTY_MIN_PCT (25%)
 *   temp in [START, FULL)              → linear ramp 25 % → 100 %
 *   temp ≥ FAN_TEMP_FULL_C (70 °C)    → 100 %
 *   load ≥ FAN_LOAD_FULL_PCT (70 %)   → 100 % regardless of temperature
 *
 * Hysteresis rules (prevents oscillation):
 *   Speed INCREASE : immediate (no delay).
 *   From 100 %     : decrease only when temp < (FULL − HYSTERESIS) = 60 °C
 *                    AND load < FAN_LOAD_FULL_PCT.
 *   From ramp zone : decrease only when temp < (START − HYSTERESIS) = 40 °C.
 *
 * FanCtrl_UpdateDuty() is called every FAN_UPDATE_MS (100 ms) from the 1 ms
 * task counter in ISR_CPUTIMER0.
 *
 * Fan fail monitoring
 * ───────────────────
 * GPIO40  (Fan Fail_1, pin 87) : active-low, 0 = fail.
 * GPIO224 (Fan Fail_2, pin 92) : active-low, 0 = fail.
 * Latched after FAN_FAIL_DEBOUNCE_TICKS (20) consecutive asserted readings
 * at the 100 ms update rate → 2-second confirmation delay.
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/ups_control.h"
#include <string.h>

/*============================================================================
 * NTC 5 kΩ LOOKUP TABLE
 * Source: β-equation (B=3470 K, R25=5 kΩ, Rpullup=1 kΩ, Vsupply=3.0 V)
 * verified against UPS_Inv_P65x hardware measurements.
 *
 * s_ntc_adc[i]  : 12-bit ADC count (ascending order = descending temperature)
 * s_ntc_temp[i] : Temperature × 10 in °C (i.e. 200 → 20.0 °C)
 * 14 breakpoints cover −10 °C to 120 °C.
 *===========================================================================*/
static const uint16_t s_ntc_adc[14] = {
     869U, 1133U, 1351U, 1597U, 1870U, 2157U, 2457U,
    2758U, 3044U, 3304U, 3508U, 3687U, 3822U, 3918U
};
static const int16_t s_ntc_temp_c10[14] = {
    1200, 1100, 1000, 900, 800, 700, 600,
     500,  400,  300, 200, 100,   0, -100   /* °C × 10 */
};
#define NTC_TABLE_SIZE  14U

/*============================================================================
 * NTC_RawToTempC()
 * Convert 12-bit ADC count (ADCB11) to temperature in °C using the lookup
 * table and linear interpolation.  Returns clamped values for out-of-range.
 *===========================================================================*/
static float NTC_RawToTempC(uint16_t raw)
{
    /* Table entries are sorted by ADC count (ascending).
     * Higher count → lower temperature (larger NTC resistance → higher Vout). */
    if(raw <= s_ntc_adc[0])
    {
        return 120.0f;   /* Hotter than table range — clamp at maximum         */
    }
    if(raw >= s_ntc_adc[NTC_TABLE_SIZE - 1U])
    {
        return -10.0f;   /* Colder than table range — clamp at minimum         */
    }

    /* Binary search for bracketing interval */
    uint16_t lo = 0U;
    uint16_t hi = NTC_TABLE_SIZE - 2U;
    while(lo < hi)
    {
        uint16_t mid = (lo + hi + 1U) / 2U;
        if(s_ntc_adc[mid] <= raw) { lo = mid; }
        else                       { hi = mid - 1U; }
    }
    /* lo is now the lower bracket index: s_ntc_adc[lo] <= raw < s_ntc_adc[lo+1] */
    float x0 = (float)s_ntc_adc[lo];
    float x1 = (float)s_ntc_adc[lo + 1U];
    float y0 = (float)s_ntc_temp_c10[lo]       * 0.1f;   /* °C */
    float y1 = (float)s_ntc_temp_c10[lo + 1U]  * 0.1f;
    return y0 + (y1 - y0) * (((float)raw - x0) / (x1 - x0));
}

/*============================================================================
 * FanCtrl_Init()
 * Initialise FanCtrl_t to safe defaults.  Call once before enabling ISRs.
 *===========================================================================*/
void FanCtrl_Init(FanCtrl_t *p)
{
    uint16_t ch;

    memset(p, 0, sizeof(FanCtrl_t));

    /* Pre-load temperature array to ambient (25 °C) so filter converges fast */
    for(ch = 0U; ch < TMUX_NUM_CHANNELS; ch++)
    {
        p->temp_C[ch] = 25.0f;
    }
    p->temp_max_igbt_C = 25.0f;
    p->temp_max_all_C  = 25.0f;

    /* Start at minimum duty – fans run immediately at power-on                */
    p->duty_cur_pct  = (uint16_t)FAN_DUTY_MIN_PCT;
    p->duty_cmpa     = (uint16_t)FAN_PWM_DUTY_MIN_CNT;
    p->at_full_speed = 0U;

    /* MUX scanner: start at channel 0 and trigger its first conversion now,
     * so the pipelined TempMux_ScanStep() (which always reads back a
     * conversion already in flight for p->mux_channel) has something valid
     * to read on its very first call. */
    p->mux_channel = 0U;

    /* Set MUX to channel 0 and apply initial duty to EPWM18 */
    GPIO_writePin(92U,  0U);   /* S0 = 0 */
    GPIO_writePin(82U,  0U);   /* S1 = 0 */
    GPIO_writePin(88U,  0U);   /* S2 = 0 */
    GPIO_writePin(94U,  0U);   /* S3 = 0 */
    ADC_forceSOC(ADCB_BASE, ADC_SOC_NUMBER11);
    PWM_SetFanDuty(p->duty_cur_pct);
}

/*============================================================================
 * TempMux_ScanStep()
 * Call every ISR_EPWM1 tick (2×Fsw, ~16 kHz) -- matches UPS_Inv_P65x's
 * readTempratureSignals() (runISR2()) on this exact mux circuit.
 *
 * Pipelined, no explicit settle-wait state:
 *   1. Read back the ADCB SOC11 result for p->mux_channel -- its conversion
 *      was triggered last call, so it has had one full ISR period
 *      (~62.5 µs) to settle and complete, same as the reference design.
 *   2. Advance to the next channel, set the new MUX select lines, and
 *      trigger ITS conversion (to be read back next call).
 *===========================================================================*/
void TempMux_ScanStep(FanCtrl_t *p)
{
    /* --- Read back the channel selected (and triggered) last call -------- */
    uint16_t raw = ADC_readResult(ADCBRESULT_BASE, ADC_SOC_NUMBER11);

    /* Convert to °C and apply IIR low-pass filter (α = 0.95) --
     * τ ≈ 16 channels × ~62.5 µs × α/(1−α) ≈ 1 ms × 19 ≈ 19 ms per channel. */
    float new_temp = NTC_RawToTempC(raw);
    p->temp_C[p->mux_channel] =
        0.95f * p->temp_C[p->mux_channel] + 0.05f * new_temp;

    /* --- Advance to the next channel, select it, trigger its conversion -- */
    p->mux_channel = (p->mux_channel + 1U) % (uint16_t)TMUX_NUM_CHANNELS;
    {
        uint16_t ch = p->mux_channel;
        GPIO_writePin(92U,  (ch >> 0U) & 1U);   /* S0 */
        GPIO_writePin(82U,  (ch >> 1U) & 1U);   /* S1 */
        GPIO_writePin(88U,  (ch >> 2U) & 1U);   /* S2 */
        GPIO_writePin(94U,  (ch >> 3U) & 1U);   /* S3 */
    }
    /* Software-force SOC11 on ADCB (configured in adc_setup.c with SW trig) */
    ADC_forceSOC(ADCB_BASE, ADC_SOC_NUMBER11);
}

/*============================================================================
 * FanCtrl_UpdateDuty()
 * Call every FAN_UPDATE_MS (100 ms) from ISR_CPUTIMER0.
 *
 * 1. Finds maximum IGBT temperature from the fan-critical MUX channels.
 * 2. Computes load percentage from p->iout_max_A (caller must update this).
 * 3. Determines target duty using linear ramp + load override.
 * 4. Applies hysteresis to prevent rapid oscillation around thresholds.
 * 5. Writes duty to EPWM18 via PWM_SetFanDuty().
 * 6. Monitors fan fail GPIO inputs with debounce.
 *===========================================================================*/
void FanCtrl_UpdateDuty(FanCtrl_t *p)
{
    uint16_t ch;

    /* ---------------------------------------------------------------------- *
     * Step 1: Compute max IGBT temperature                                    *
     * Channels that drive the fan: Rect R/Y/B, Inv U/V/W, BB IGBT 1/2,      *
     * STSW 1/2.  Ambient and battery room are excluded from the fan trigger   *
     * (they are still stored in temp_C[] for HMI / protection use).          *
     * ---------------------------------------------------------------------- */
    float tmax = p->temp_C[TMUX_RECT_R_TEMP];
    if(p->temp_C[TMUX_RECT_Y_TEMP]    > tmax) { tmax = p->temp_C[TMUX_RECT_Y_TEMP]; }
    if(p->temp_C[TMUX_RECT_B_TEMP]    > tmax) { tmax = p->temp_C[TMUX_RECT_B_TEMP]; }
    if(p->temp_C[TMUX_INV_R_TEMP]     > tmax) { tmax = p->temp_C[TMUX_INV_R_TEMP]; }
    if(p->temp_C[TMUX_INV_Y_TEMP]     > tmax) { tmax = p->temp_C[TMUX_INV_Y_TEMP]; }
    if(p->temp_C[TMUX_INV_B_TEMP]     > tmax) { tmax = p->temp_C[TMUX_INV_B_TEMP]; }
    if(p->temp_C[TMUX_BB_IGBT_TEMP1]  > tmax) { tmax = p->temp_C[TMUX_BB_IGBT_TEMP1]; }
    if(p->temp_C[TMUX_BB_IGBT_TEMP2]  > tmax) { tmax = p->temp_C[TMUX_BB_IGBT_TEMP2]; }
    if(p->temp_C[TMUX_STSW_TEMP1]     > tmax) { tmax = p->temp_C[TMUX_STSW_TEMP1]; }
    if(p->temp_C[TMUX_STSW_TEMP2]     > tmax) { tmax = p->temp_C[TMUX_STSW_TEMP2]; }
    p->temp_max_igbt_C = tmax;

    /* Overall max (all 16 channels, for HMI display and fault logging)        */
    float tmax_all = tmax;
    for(ch = 0U; ch < (uint16_t)TMUX_NUM_CHANNELS; ch++)
    {
        if(p->temp_C[ch] > tmax_all) { tmax_all = p->temp_C[ch]; }
    }
    p->temp_max_all_C = tmax_all;

    /* ---------------------------------------------------------------------- *
     * Step 2: Compute load percentage                                          *
     * Caller populates p->iout_max_A from the ADC shadow each 1 ms cycle.    *
     * ---------------------------------------------------------------------- */
    float load = (p->iout_max_A / UPS_RATED_CURRENT_A) * 100.0f;
    if(load < 0.0f)   { load = 0.0f; }
    if(load > 100.0f) { load = 100.0f; }
    p->load_pct = load;

    /* ---------------------------------------------------------------------- *
     * Step 3: Determine duty target                                            *
     * ---------------------------------------------------------------------- */
    uint16_t duty_target;

    if(tmax >= (float)FAN_TEMP_FULL_C || load >= (float)FAN_LOAD_FULL_PCT)
    {
        /* Temperature at or above FULL, or heavy load → maximum speed         */
        duty_target = (uint16_t)FAN_DUTY_MAX_PCT;
    }
    else if(tmax >= (float)FAN_TEMP_START_C)
    {
        /* Linear ramp: START°C → FAN_DUTY_MIN_PCT;  FULL°C → 100%            */
        float ramp = (tmax - (float)FAN_TEMP_START_C)
                   / ((float)FAN_TEMP_FULL_C - (float)FAN_TEMP_START_C);
        float duty_f = (float)FAN_DUTY_MIN_PCT
                     + ramp * (float)(FAN_DUTY_MAX_PCT - FAN_DUTY_MIN_PCT);
        if(duty_f > (float)FAN_DUTY_MAX_PCT) { duty_f = (float)FAN_DUTY_MAX_PCT; }
        duty_target = (uint16_t)duty_f;
    }
    else
    {
        /* Below START threshold → minimum duty (keep fans spinning)           */
        duty_target = (uint16_t)FAN_DUTY_MIN_PCT;
    }
    p->duty_target_pct = duty_target;

    /* ---------------------------------------------------------------------- *
     * Step 4: Hysteresis — immediate on increase, delayed on decrease         *
     * ---------------------------------------------------------------------- */
    if(duty_target > p->duty_cur_pct)
    {
        /* Speed increase: apply immediately */
        p->duty_cur_pct  = duty_target;
        p->at_full_speed = (duty_target == (uint16_t)FAN_DUTY_MAX_PCT) ? 1U : 0U;
    }
    else if(duty_target < p->duty_cur_pct)
    {
        /* Speed decrease: hysteresis guard */
        if(p->at_full_speed)
        {
            /* Currently at 100%: only step down once temp is well below FULL
             * AND load is no longer in the heavy zone.                        */
            if(tmax < ((float)FAN_TEMP_FULL_C - (float)FAN_TEMP_HYSTERESIS_C)
               && load < (float)FAN_LOAD_FULL_PCT)
            {
                p->duty_cur_pct  = duty_target;
                p->at_full_speed = 0U;
            }
        }
        else
        {
            /* In ramp zone: only step down once temp has fallen well below
             * the start of the ramp.                                          */
            if(tmax < ((float)FAN_TEMP_START_C - (float)FAN_TEMP_HYSTERESIS_C))
            {
                p->duty_cur_pct = duty_target;
            }
        }
    }
    /* else duty_target == duty_cur_pct → no change needed */

    /* ---------------------------------------------------------------------- *
     * Step 5: Apply duty to EPWM18                                            *
     * ---------------------------------------------------------------------- */
    PWM_SetFanDuty(p->duty_cur_pct);

    /* ---------------------------------------------------------------------- *
     * Step 6: Fan fail monitoring (GPIO active-low, 0 = fail asserted)        *
     * ---------------------------------------------------------------------- */

    /* Fan 1  –  GPIO40 (pin 87) */
    if(GPIO_readPin(40U) == 0U)
    {
        p->fan1_fail_count++;
        if(p->fan1_fail_count >= (uint16_t)FAN_FAIL_DEBOUNCE_TICKS)
        {
            p->fan1_fail       = 1U;
            p->fan1_fail_count = (uint16_t)FAN_FAIL_DEBOUNCE_TICKS; /* saturate */
        }
    }
    else
    {
        /* De-assert: clear counter but not the latched flag.
         * The sequencer / protection layer must explicitly clear fan1_fail.   */
        p->fan1_fail_count = 0U;
    }

    /* Fan 2  –  GPIO224 (pin 92) */
    if(GPIO_readPin(224U) == 0U)
    {
        p->fan2_fail_count++;
        if(p->fan2_fail_count >= (uint16_t)FAN_FAIL_DEBOUNCE_TICKS)
        {
            p->fan2_fail       = 1U;
            p->fan2_fail_count = (uint16_t)FAN_FAIL_DEBOUNCE_TICKS;
        }
    }
    else
    {
        p->fan2_fail_count = 0U;
    }
}

/*============================================================================
 * PWM_SetFanDuty()
 * Write duty_pct (0–100) to EPWM18 CMPA and CMPB.
 * Both outputs (GPIO104 and GPIO105) track the same duty cycle.
 *
 * EPWM18 is configured as up-count, Set at ZERO / Clear at CMPA (and CMPB).
 * duty_cmpa = FAN_PWM_PERIOD_CNT × duty_pct / 100
 * At 100 %: cmpa = PERIOD + 1  →  Clear event never fires → output stays HIGH.
 * At 0 %  : cmpa = 0           →  Clear fires immediately → output stays LOW.
 *           (In practice, minimum is FAN_DUTY_MIN_PCT = 25 %.)
 *===========================================================================*/
void PWM_SetFanDuty(uint16_t duty_pct)
{
    uint16_t cmpa;

    if(duty_pct >= (uint16_t)FAN_DUTY_MAX_PCT)
    {
        /* 100 % duty: set CMPA beyond period so the Clear event never occurs  */
        cmpa = (uint16_t)(FAN_PWM_PERIOD_CNT + 1U);
    }
    else if(duty_pct == 0U)
    {
        cmpa = 0U;
    }
    else
    {
        cmpa = (uint16_t)((uint32_t)FAN_PWM_PERIOD_CNT * (uint32_t)duty_pct / 100U);
    }

    EPWM_setCounterCompareValue(EPWM18_BASE, EPWM_COUNTER_COMPARE_A, cmpa);
    EPWM_setCounterCompareValue(EPWM18_BASE, EPWM_COUNTER_COMPARE_B, cmpa);
}

