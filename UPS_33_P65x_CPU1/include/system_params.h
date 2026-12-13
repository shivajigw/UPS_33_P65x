/*******************************************************************************
 * system_params.h
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * System-wide constants, ratings and configuration parameters
 * 3-phase IGBT-IGBT UPS  (3-ph/3-wire rectifier, 3-ph/4-wire inverter)
 ******************************************************************************/
#ifndef SYSTEM_PARAMS_H
#define SYSTEM_PARAMS_H

/* TEMPORARY UNPOWERED TABLE TEST ONLY.
 * 1: bypass every software fault latch and all CMPSS->ePWM CBC trip routing
 *    so raw PWM timing can be checked with no power stage connected.
 * 0: restore the complete normal protection system.
 * Never apply DC bus, mains, battery, or gate-driver power while this is 1. */
#define BENCH_DISABLE_ALL_FAULTS     0U

/*============================================================================
 * CPU / CLOCK
 *===========================================================================*/
#define CPU_FREQ_MHZ            200UL
#define CPU_FREQ_HZ             (CPU_FREQ_MHZ * 1000000UL)
#define LSPCLK_HZ               (CPU_FREQ_HZ / 4UL)   /* 50 MHz – SCI/SPI clock */

/*============================================================================
 * SAMPLING & SWITCHING
 *
 * Sampling = 2× switching frequency (variable with Fsw).
 * EPWM1 generates SOCA at CTR=0 AND CTR=PRD (ETSOCAMIX) → CLA Task 1 at 2×Fsw.
 * CPU ISR_EPWM1 fires via ETINTMIX (CTR=0 AND CTR=PRD) at 2×Fsw:
 *   – Inverter_Step + Inverter_AdaptiveStep every call (2×Fsw)
 *   – Rectifier_Step + Rectifier_AdaptiveStep every 2nd call (Fsw)
 *   – DcBalancer_Step every call (2×Fsw)
 *   – Protection checks (soft OC, slow DC OV) every call
 * CPU ISR_CPUTIMER0 runs at 1 ms (DC bus outer loop, battery management,
 *   protection polling, sequencer interface).
 *
 * Switching frequency is settable 5–20 kHz via Modbus; a change only takes
 * effect after a control-supply reset (s_rect_sw_freq_applied latch in
 * main_cpu1.c), applied once at boot while all power stages are stopped.
 *
 * Two device bands are expected on this board: Si (≤6.4 kHz) and SiC
 * (12–20 kHz) -- see PWM_SINGLE_UPDATE_THRESHOLD_HZ below for how the ISR/
 * ADC sampling scheme differs between them.
 *===========================================================================*/
#define SW_FREQ_DEFAULT_HZ      5250U           /* Default switching frequency  */
#define SW_FREQ_MIN_HZ          5000U           /* Minimum settable Fsw         */
#define SW_FREQ_MAX_HZ          20000U          /* Maximum settable Fsw (20 kHz)*/

/* Above this Fsw, the EPWM1 ADC/ISR trigger switches from double-update
 * (fires at both CTR=0 and CTR=PRD, i.e. 2×Fsw) to single-update (CTR=PRD
 * only, i.e. 1×Fsw) -- see PWM_IsSingleUpdateMode() in pwm_setup.c. This
 * keeps the worst-case control-ISR period at ~50 µs at both band edges
 * (1/(2×10kHz) and 1/20kHz) instead of letting double-update run all the
 * way to 20 kHz, which would shrink the ISR period to 25 µs -- less than
 * its own documented budget (see ISR_EPWM1 in main_cpu1.c). Si devices
 * (≤6.4 kHz) stay double-update; SiC devices (12-20 kHz) use single-update. */
#define PWM_SINGLE_UPDATE_THRESHOLD_HZ  10000U

#define SAMP_FREQ_DEFAULT_HZ    (2U * SW_FREQ_DEFAULT_HZ)   /* 10.5 kHz default */
#define TASK_1MS_FREQ_HZ        1000U           /* CPUTIMER2 1 ms task          */

/* PWM period counts (up-down count → period = CPU_FREQ / (2 × Fsw))          */
#define PWM_PERIOD_CNT_DEFAULT  (CPU_FREQ_HZ / (2U * SW_FREQ_DEFAULT_HZ))  /* 19047 @ 5.25kHz */
#define PWM_PERIOD_CNT_MIN      (CPU_FREQ_HZ / (2U * SW_FREQ_MAX_HZ))      /* 5000 @ 20kHz   */
#define PWM_PERIOD_CNT_MAX      (CPU_FREQ_HZ / (2U * SW_FREQ_MIN_HZ))      /* 20000 @ 5kHz   */

/* Timer period for 1 ms task (CPUTIMER2): 200 MHz / 1000 = 200000 - 1        */
#define CPUTIMER2_PERIOD_CNT    (CPU_FREQ_HZ / TASK_1MS_FREQ_HZ - 1U)      /* 199999 */

/*============================================================================
 * SYSTEM RATINGS
 *===========================================================================*/
#define UPS_RATED_POWER_KVA     50.0f           /* UPS rated apparent power (kVA)  */
#define UPS_RATED_CURRENT_A     70.0f           /* Output rated current per phase (A) – 33 kVA / (√3 × 415V) */
#define GRID_FREQ_NOM_HZ        50.0f           /* Nominal grid frequency (Hz)     */
#define GRID_VOLTAGE_NOM_V      415.0f          /* Line-to-line RMS (V)            */
#define GRID_VOLTAGE_PHASE_V    239.6f          /* Phase-to-neutral RMS (415/√3)   */
#define GRID_VOLTAGE_PEAK_V     338.8f          /* Phase peak (239.6 × √2)         */

/*============================================================================
 * DC BUS
 * Rectifier DC bus is Modbus-selectable: 700 V to maximum, or fixed.
 * Default nominal 800 V suits 415 V AC input with margin for 3-level NPC.
 *===========================================================================*/
#define DC_BUS_NOM_V            750.0f          /* Nominal DC bus (V)              */
#define DC_BUS_MIN_V            630.0f          /* Minimum settable DC bus ref (V) */
#define DC_BUS_MAX_V            900.0f          /* Maximum DC bus (V) – hard limit */
#define DC_BUS_DEFAULT_REF_V   750.0f          /* Default modbus-settable ref      */
#define DC_BUS_MIDPOINT_V       (DC_BUS_NOM_V / 2.0f)  /* NPC midpoint 400 V      */

/*============================================================================
 * BATTERY
 *===========================================================================*/
#define BATTERY_VOLT_NOM_V      480.0f          /* Nominal battery string voltage  */
#define BATTERY_VOLT_MAX_V      552.0f          /* Maximum charge voltage (CV mode)*/
#define BATTERY_VOLT_MIN_V      390.0f          /* Low battery cutoff voltage      */
#define BATTERY_CURR_CHG_MAX_A  20.0f           /* Maximum charge current (A)      */
#define BATTERY_CURR_DCH_MAX_A  120.0f           /* Maximum discharge current (A)   */
#define BATTERY_DOD_DEFAULT_PCT 30.0f           /* Default depth of discharge (%)   */

/*============================================================================
 * ADC SCALING  (all sensors: 0–3.3 V → 0–4095 ADC counts)
 * Bipolar signals (currents, AC voltages) use midscale = 2047.5 as zero.
 *===========================================================================*/
#define ADC_FULLSCALE_CNT       4095.0f
#define ADC_MIDSCALE_CNT        2047.5f         /* Zero for bipolar signals        */
#define ADC_VREF_V              3.3f
#define ADC_CNT_TO_V            (ADC_VREF_V / ADC_FULLSCALE_CNT)

/* --- Current sensors (Hall effect, bipolar ±full-scale → 0–3.3 V) --------- */
/* Inverter filter inductor delta-current: ADCA6/B6/C6 (pins 57/55/27)        */
#define DELTA_CURR_FULLSCALE_A  150.0f          /* ±150 A full-scale            */
#define ADC_SCALE_DELTA_I_A     (DELTA_CURR_FULLSCALE_A / ADC_MIDSCALE_CNT)

/* Output current: ADCA2/B2/C2 (pins 41/48/31)                                */
#define OUTPUT_CURR_FULLSCALE_A 300.0f          /* ±100 A full-scale            */
#define ADC_SCALE_OUTPUT_I_A    (OUTPUT_CURR_FULLSCALE_A / ADC_MIDSCALE_CNT)

/* Input (rectifier) current: ADCA3/B3/C3 (pins 40/49/30)                     */
#define INPUT_CURR_FULLSCALE_A  300.0f          /* ±100 A full-scale            */
#define ADC_SCALE_INPUT_I_A     (INPUT_CURR_FULLSCALE_A / ADC_MIDSCALE_CNT)

/* Inverter bridge currents: ADCA7/B7/C7 (pins 58/56/26) – CMPSS-9/7/11      */
#define INV_BRIDGE_CURR_FULLSCALE_A  300.0f
#define ADC_SCALE_INV_BRIDGE_A  (INV_BRIDGE_CURR_FULLSCALE_A / ADC_MIDSCALE_CNT)

/* Rectifier bridge currents: ADCA8/B8/C8 (pins 59/66/25) – CMPSS-8/2/10    */
#define RECT_BRIDGE_CURR_FULLSCALE_A 300.0f
#define ADC_SCALE_RECT_BRIDGE_A (RECT_BRIDGE_CURR_FULLSCALE_A / ADC_MIDSCALE_CNT)

/* Buck-Boost bridge current: ADCB4 (pin 64) – CMPSS-5                        */
#define BB_BRIDGE_CURR_FULLSCALE_A   300.0f
#define ADC_SCALE_BB_BRIDGE_A   (BB_BRIDGE_CURR_FULLSCALE_A / ADC_MIDSCALE_CNT)

/* Battery current: ADCA4 (pin 39) – bipolar (charge +, discharge -)           */
#define BATT_CURR_FULLSCALE_A   200.0f
#define ADC_SCALE_BATT_I_A      (BATT_CURR_FULLSCALE_A / ADC_MIDSCALE_CNT)

/* DC Balance bridge current: ADCA14 (pin 44) – CMPSS-4                       */
#define DCBAL_CURR_FULLSCALE_A  50.0f
#define ADC_SCALE_DCBAL_I_A     (DCBAL_CURR_FULLSCALE_A / ADC_MIDSCALE_CNT)

/* --- Voltage sensors (attenuator: AC/DC → 0–3.3 V, unipolar or bipolar) --- */
/* Total output voltage (post-filter): ADCC4/B0/C0 (pins 29/46/22), GPIO15 low */
#define OUTPUT_VOLT_FULLSCALE_V 800.0f          /* ±500 V peak full-scale       */
#define ADC_SCALE_OUTPUT_V_V    (OUTPUT_VOLT_FULLSCALE_V / ADC_MIDSCALE_CNT)

/* Inverter mid-point voltage: ADCA5/B5/C5 (pins 38/65/28) – bipolar           */
#define INV_VOLT_FULLSCALE_V    800.0f
#define ADC_SCALE_INV_V_V       (INV_VOLT_FULLSCALE_V / ADC_MIDSCALE_CNT)

/* Bypass voltage: ADCC4/B0/C0 (pins 29/46/22), GPIO15 high                   */
#define BYPASS_VOLT_FULLSCALE_V 800.0f
#define ADC_SCALE_BYPASS_V_V    (BYPASS_VOLT_FULLSCALE_V / ADC_MIDSCALE_CNT)

/* Input (rectifier) voltage: ADCA9/B9/C9 (pins 60/67/24) – bipolar           */
#define INPUT_VOLT_FULLSCALE_V  800.0f
#define ADC_SCALE_INPUT_V_V     (INPUT_VOLT_FULLSCALE_V / ADC_MIDSCALE_CNT)

/* DC Bus positive voltage: ADCA10 (pin 62) – unipolar 0 to 1260 V            */
#define DCBUS_POS_FULLSCALE_V   630.0f
#define ADC_SCALE_DCBUS_POS_V   (DCBUS_POS_FULLSCALE_V / ADC_FULLSCALE_CNT)

/* DC Bus negative voltage: ADCB10 (pin 61) – unipolar 0 to −1260 V           */
#define DCBUS_NEG_FULLSCALE_V   630.0f
#define ADC_SCALE_DCBUS_NEG_V   (DCBUS_NEG_FULLSCALE_V / ADC_FULLSCALE_CNT)

/* Battery positive voltage: ADCA11 (pin 63) – unipolar 0–700 V               */
#define BATT_VOLT_FULLSCALE_V   700.0f
#define ADC_SCALE_BATT_V_V      (BATT_VOLT_FULLSCALE_V / ADC_FULLSCALE_CNT)

/* Temperature MUX input: ADCB11 (pin 51)                                      */
/* NTC: 5 kΩ @ 25°C, B = 3470 K; 3.0 V supply, 1 kΩ pull-up                 */
#define ADC_SCALE_TEMP_MUX_V    (ADC_VREF_V / ADC_FULLSCALE_CNT)

/*============================================================================
 * NTC THERMISTOR PARAMETERS
 * Circuit: 3.0 V – 1 kΩ pull-up – NTC – GND
 *===========================================================================*/
#define NTC_B_CONST             3470.0f         /* Beta constant (K)             */
#define NTC_R25_OHM             5000.0f         /* Resistance at 25°C (Ω)        */
#define NTC_T25_K               298.15f         /* 25°C in Kelvin                */
#define NTC_PULLUP_OHM          1000.0f         /* Pull-up resistor (Ω)          */
#define NTC_VSUPPLY_V           3.0f            /* NTC divider supply (V)        */
#define ADC_SCALE_NTC_V         (ADC_VREF_V / ADC_FULLSCALE_CNT)

/*============================================================================
 * TEMPERATURE MUX CHANNEL DEFINITIONS
 * 16-channel analog MUX (CD4067 or similar)
 * Control GPIOs: GPIO92(S0), GPIO82(S1), GPIO88(S2), GPIO94(S3)
 * ADC input: ADCB11 (pin 51)
 *===========================================================================*/
typedef enum
{
    TMUX_DCBAL_TEMP1    = 0,   /* DC Balancer Temp-1                         */
    TMUX_DCBAL_TEMP2    = 1,   /* DC Balancer Temp-2 [Spare]                 */
    TMUX_RECT_B_TEMP    = 2,   /* Rectifier B Phase IGBT Temp                */
    TMUX_INV_B_TEMP     = 3,   /* Inverter B Phase IGBT Temp                 */
    TMUX_RECT_Y_TEMP    = 4,   /* Rectifier Y Phase IGBT Temp                */
    TMUX_INV_Y_TEMP     = 5,   /* Inverter Y Phase IGBT Temp                 */
    TMUX_RECT_R_TEMP    = 6,   /* Rectifier R Phase IGBT Temp                */
    TMUX_INV_R_TEMP     = 7,   /* Inverter R Phase IGBT Temp                 */
    TMUX_BB_IGBT_TEMP1  = 8,   /* Buck-Boost IGBT Temp 1                     */
    TMUX_BB_IGBT_TEMP2  = 9,   /* Buck-Boost IGBT Temp 2                     */
    TMUX_BB_IGBT_TEMP3  = 10,  /* Buck-Boost IGBT Temp 3 [Spare]             */
    TMUX_BB_IGBT_TEMP4  = 11,  /* Buck-Boost IGBT Temp 4 [Spare]             */
    TMUX_STSW_TEMP1     = 12,  /* Static Switch Temp-1                       */
    TMUX_STSW_TEMP2     = 13,  /* Static Switch Temp-2                       */
    TMUX_BATT_ROOM_TEMP = 14,  /* Battery Room Temperature                   */
    TMUX_AMBIENT_TEMP   = 15,  /* Ambient Temperature                        */
    TMUX_NUM_CHANNELS   = 16
} TempMuxCh_t;

/*============================================================================
 * PROTECTION THRESHOLDS
 *===========================================================================*/
/* --- Overcurrent (hardware CMPSS, then software confirmation) ------------- */
#define OC_INV_BRIDGE_TRIP_A    300.0f   /* Inverter bridge instant OC (A)   */
#define OC_RECT_BRIDGE_TRIP_A   300.0f   /* Rectifier bridge instant OC (A)  */
#define OC_BB_BRIDGE_TRIP_A     300.0f   /* Buck-Boost bridge OC (A)         */
#define OC_DCBAL_TRIP_A         40.0f    /* DC Balancer OC (A)               */
#define OC_OUTPUT_TRIP_A        300.0f   /* Output current soft OC trip (A)  */
#define OC_INPUT_TRIP_A         120.0f   /* Input current soft OC trip (A)   */
#define OC_BATT_TRIP_A          300.0f    /* Battery current OC (A)           */

/* CBC (cycle-by-cycle) current limit                                         */
#define CBC_INV_LIMIT_A         250.0f   /* Inverter CBC limit (A)           */
#define CBC_RECT_LIMIT_A        250.0f   /* Rectifier CBC limit (A)          */
#define CBC_BB_LIMIT_A          200.0f   /* Buck-Boost CBC limit (A)         */
#define CBC_TRIP_COUNT_MAX      100U     /* Excessive CBC trips → hard fault  */

/* --- DC Bus Overvoltage – two-tier, PER CAPACITOR (split sensing) -------- */
/* Each NPC capacitor (positive rail and negative rail) is sensed separately.
 * Fast: fixed threshold AND fixed delay (not Modbus-settable) -- this
 * board's own hardcoded value, 450 V/cap, independent of either single-
 * board ref project's own rating. Trips rectifier, inverter, AND buck-
 * boost together (Prot_TripAll() stops all of them unconditionally).
 * Slow: threshold AND delay are both Modbus-settable, with separate
 * rectifier and inverter+buck-boost (shared) settings -- see
 * Prot_CheckDcOvSlow()/Prot_UpdateAdvParams() (protection_cpu1.c).
 * Protection trips if EITHER capacitor exceeds its threshold (catches imbalance
 * as well as bulk OV). */

/* Fast → CLA Task1 (ADCA10 + ADCB10), EMA-filtered (alpha=0.9, fixed) then
 * compared every tick -- filter method matches UPS_Rect_P65x's
 * filterAndCheckForBusOverVoltage(); threshold is this board's own fixed
 * 450 V/cap, not Modbus-settable. */
#define OVERVOLT_DC_FAST_V      450.0f   /* Per-capacitor, fixed */

/* Slow (configurable delay) → ISR_EPWM1 (2×Fsw)
 * Checked on both vdc_pos_V and vdc_neg_V individually.                      */
#define OVERVOLT_DC_SLOW_V      425.0f   /* Per-capacitor: half of 850 V total */
#define OVERVOLT_DC_SLOW_CYCLES 10U      /* 10 × 100 µs = 1 ms default        */

/* DC Bus Undervoltage – per capacitor (half of 650 V total)                 */
#define UNDERVOLT_DC_V          325.0f   /* Per-capacitor: half of 650 V total */
/* Hysteresis margin above UNDERVOLT_DC_V (or its Modbus-settable override,
 * inv_dc_uv_level_V) before Prot_CheckInverterDcUv() auto-restarts the
 * inverter -- without this, recovery would re-trigger right at the trip
 * threshold since dc_uv_percap_V defaults to exactly half of dc_ok_total_V. */
#define DC_UV_RECOVERY_MARGIN_V 10.0f

/* --- Temperature ------------------------------------------------------- */
#define OT_IGBT_TRIP_C          85.0f
#define OT_IGBT_WARN_C          75.0f
#define OT_AMBIENT_TRIP_C       55.0f
#define OT_AMBIENT_WARN_C       50.0f
#define OT_BATT_ROOM_TRIP_C     40.0f

/* --- Output Voltage ---------------------------------------------------- */
#define OUTPUT_OV_TRIP_V        270.0f   /* Output phase OV trip (V peak)    */
#define OUTPUT_UV_TRIP_V        170.0f   /* Output phase UV trip (V peak)    */

/* --- Input Voltage ----------------------------------------------------- */
#define INPUT_OV_TRIP_V         290.0f   /* Input phase OV trip (V peak)     */
#define INPUT_UV_TRIP_V         160.0f   /* Input phase UV trip (V peak)     */

/* --- Battery Voltage --------------------------------------------------- */
#define BATT_OV_TRIP_V          560.0f
#define BATT_UV_TRIP_V          390.0f

/*============================================================================
 * DEAD TIME (IGBT switching, in nanoseconds)
 *===========================================================================*/
#define DEADTIME_INVERTER_NS    1500U    /* 1.5 µs inverter dead time        */
#define DEADTIME_RECTIFIER_NS   1500U    /* 1.5 µs rectifier dead time       */
#define DEADTIME_BUCKBOOST_NS   1500U    /* 1.5 µs buck-boost dead time      */
#define DEADTIME_DCBAL_NS       1500U    /* 1.5 µs DC balancer dead time     */

/* Dead time in PWM clock counts (TBCLK = CPU_FREQ_HZ with /1 prescaler).
 * CRITICAL: multiply by CPU_FREQ_MHZ (200) BEFORE dividing by 1000U -- the
 * reverse order ((CPU_FREQ_MHZ / 1000U) evaluated first) integer-truncates
 * to 0, which previously made every one of these constants evaluate to 0
 * counts, i.e. NO dead-time at all on the rectifier/inverter NPC legs
 * (real shoot-through risk). See the matching fix in pwm_setup.c's
 * PWM_SetRectifierTiming() for the same bug in the runtime recompute.    */
#define DEADTIME_INV_CNT        ((DEADTIME_INVERTER_NS  * CPU_FREQ_MHZ) / 1000U)
#define DEADTIME_RECT_CNT       ((DEADTIME_RECTIFIER_NS * CPU_FREQ_MHZ) / 1000U)
/* Buck-boost (EPWM15/16) no longer uses hardware dead-band -- A/B are
 * independently AQCSFRC-forced, not a complementary pair (see
 * EPWM_ConfigBuckBoost(), pwm_setup.c). This constant is now only reused by
 * BuckBoost_DriveBuck()/DriveBoost() (buckboost_ctrl.c) as a small software
 * guard clamping duty away from exactly 0/1, not as real inserted dead time. */
#define DEADTIME_BB_CNT         ((DEADTIME_BUCKBOOST_NS * CPU_FREQ_MHZ) / 1000U)
#define DEADTIME_DCBAL_CNT      ((DEADTIME_DCBAL_NS     * CPU_FREQ_MHZ) / 1000U)

/*============================================================================
 * CONTROL LOOP BANDWIDTHS (for PI tuning reference)
 *===========================================================================*/
#define INV_CURR_BW_HZ          1500.0f  /* Inverter inner current loop BW   */
#define INV_VOLT_BW_HZ          200.0f   /* Inverter voltage loop BW         */
#define RECT_CURR_BW_HZ         1000.0f  /* Rectifier current loop BW        */
#define RECT_VOLT_BW_HZ         20.0f    /* Rectifier DC bus voltage loop BW */
#define BB_CURR_BW_HZ           500.0f   /* Buck-Boost current loop BW       */

/* Grid-export mode (Inverter test_mode==3) voltage feedforward gain. No
 * established value exists in this codebase or a directly-convertible one
 * in the reference's per-unit system -- default 1.0 (unity feedforward),
 * NOT bench-validated. Verify export direction/magnitude on hardware
 * before trusting this; adjust here if needed. */
#define GRID_EXPORT_VFF_GAIN    1.0f

/* --- Rectifier active damping (LCL resonance suppression) ------------------- */
/* Stored POSITIVE, matching ref's GINVC (RecAdvSetting.c: GINVC = G_RecC*
 * 0.01f, always >=0 in practice) -- the negation happens only at the point
 * of injection (Rectifier_Step(), matching ref's gHall=-GINVC), not here.
 *
 * Rectifier_Step() now divides p->ibridge_A by bridge_curr_fullscale_A
 * before multiplying by ginvc, matching ref's own pu-based formula
 * (gHall*iRec_A_sensed_pu, iRec_A_sensed_pu already pu) -- this constant
 * used to be a hand-tuned compensation for that missing division (0.003
 * raw-amps-scale ~ 0.003*300 = 0.9 pu-scale), which is no longer needed
 * now that the division is explicit. 0.05 here is a conservative,
 * NOT-bench-verified starting point in the now-correct pu scale (ref's own
 * ceiling is just under 1.0) -- re-tune on the bench for this unit's
 * actual LCL resonance, don't trust this number as final. */
#define RECT_DAMPING_GAIN       (0.05f)

/* --- Rectifier current walk-in ramp ---------------------------------------- */
/* Step size per Fsw tick to ramp id_walkin_limit from 0 to OC_INPUT_TRIP_A.  */
/* Ramp time ≈ OC_INPUT_TRIP_A / RECT_WALKIN_STEP_A / Fsw.                   */
/* At 8 kHz: 120 A / 0.075 / 8000 = 200 ms ramp to full current.             */
#define RECT_WALKIN_STEP_A      (0.075f)

/* --- F3: Buck-Boost mode transition hysteresis (debounce times) ------------ */
/* Require N consecutive 1 ms ticks outside the transition band before        */
/* switching support_active.  Prevents chattering at borderline DC bus.       */
/* buck→boost (engage discharge): short confirm — battery support wanted fast  */
/* boost→buck (stop discharge):   longer confirm — avoid dropping support too  */
/*   early on transient bus recovery.                                          */
/* One Fsw sample confirms the bus has sagged -- react as fast as possible,
 * faster even than ref's own 2ms. Compared directly as a tick count (not
 * converted via ts_sw) since "1" already means "1 tick" at any Fsw. */
#define BB_BUCK_TO_BOOST_DEBOUNCE_TICKS  1U
/* ~5s real time, converted via ts_sw at runtime (BuckBoost_CheckTransition())
 * -- deliberately conservative, matching ref's anti-chatter margin; also
 * gives the rectifier's own 1s-settle + 1.5s-ramp walk-in time to finish
 * before battery charging resumes. */
#define BB_BOOST_TO_BUCK_DEBOUNCE_S      5.0f

/*============================================================================
 * CONTACTOR / PROTECTION GPIO ASSIGNMENTS
 * Active levels match hardware (opto-coupler and relay driver inversion).
 *===========================================================================*/
#define RECT_SS_CON_GPIO        85U      /* Soft-start contactor (active-low)  */
#define RECT_MAIN_CON_GPIO      86U      /* Main input contactor (active-low)  */
/* TEMPORARY DEBUG: keep CPU1's CPU2-heartbeat recovery path from reclaiming
 * GPIO85/GPIO86 while diagnosing CPU2 precharge ownership. Set to 0 for
 * normal fail-safe operation. */
#define DISABLE_CPU1_RECT_CONTACTOR_RECLAIM  1U
#define PROT_EPO_GPIO           91U      /* Emergency power-off input (act-hi) */
#define PROT_WOUND_OT_GPIO      76U      /* Rectifier winding OT (active-low)  */
#define INV_WOUND_OT_GPIO       77U      /* Inverter winding OT (active-low)   */
#define BB_WOUND_OT_GPIO         99U      /* Buck-boost winding OT (active-low) */
#define FAN1_FAIL_GPIO          40U      /* Fan 1 fail sense (active-low)      */
#define FAN2_FAIL_GPIO          224U     /* Fan 2 fail sense (active-low)      */
#define DSAT_RECT_R_PHASE      45U       /* DI - DSAT Rectifier Phase R        */
#define DSAT_RECT_Y_PHASE      133U      /* DI - DSAT Rectifier Phase Y        */
#define DSAT_RECT_B_PHASE      49U       /* DI - DSAT Rectifier Phase B        */
#define DI_DSAT_INV_U_PHASE     39U      /* DI - DSAT Inverter Phase U         */
#define DI_DSAT_INV_V_PHASE     73U      /* DI - DSAT Inverter Phase V         */
#define DI_DSAT_INV_W_PHASE     78U      /* DI - DSAT Inverter Phase W         */
#define RECT_BLOCK              66U      /* DO - rectifier PWM enable, active high */
#define INV_BLOCK               10U      /* DO - inverter PWM enable, active high */
#define BB_BLOCK                38U      /* DO - BB Block                      */
#define DCBAL_BLOCK             30U      /* DO - DCBal Block                   */

/* Output contactor / bypass STSW -- same GPIOs as SetOutputContactor()/
 * SetBypassStsw() (main_cpu1.c), both active-high (1=closed, 0=open). */
#define OUTPUT_CON_GPIO         34U      /* DO - Output contactor (Inv STSW)   */
#define BYP_STSW_GPIO1          17U      /* DO - Bypass STSW (paired w/ 48)    */
#define BYP_STSW_GPIO2          48U      /* DO - Bypass STSW (paired w/ 17)    */

/*============================================================================
 * PARALLEL BUS GPIO ASSIGNMENTS  (see parallel_sync.h)
 *===========================================================================*/
#define PARALLEL_SYNC_IN_GPIO    35U      /* DI - Low-freq sync capture (ECAP1 via Input X-BAR) */
#define PARALLEL_SYNC_OUT_GPIO   41U      /* DO - Low-freq sync square-wave output (master)     */
#define PARALLEL_CARRIER_IN_GPIO 103U     /* DI - PWM carrier sync capture (ECAP4, monitor-only) */
#define PARALLEL_STECK_OK_GPIO   31U      /* DI - Parallel cable connected ("Steck_Ok")          */

/*============================================================================
 * RECTIFIER SEQUENCER TIMING
 * All values in milliseconds (ticked by the 1 ms ISR_CPUTIMER0 task).
 *===========================================================================*/
/* Grid qualify: PLL must stay locked for this long before precharge starts    */
#define RECT_GRID_QUAL_MS           1000UL

/* Precharge: DC bus must rise above threshold within timeout                  */
#define RECT_PRECHARGE_THRESH_V     250.0f   /* V – DC bus "charged" threshold */
#define RECT_PRECHARGE_TIMEOUT_MS   6000UL   /* 6 s – precharge fault if exceeded */
#define RECT_PRECHARGE_HOLD_MS      3000UL   /* 3 s hold at threshold before close */

/* Contactor switching delay: allow contacts to settle                         */
#define RECT_MAIN_CONT_DELAY_MS     100UL

/* PWM release: DC bus stabilisation after main contactor close                */
#define RECT_PWM_DELAY_MS           2000UL

/* Protection input debounce times (ms)                                        */
/* Ref (UPS_Rect_P65x) has no debounce on EPO at all -- treated as an
 * instant safety stop. Deliberately deviating per explicit request: 1 s,
 * same noise-immunity margin as the winding-OT debounce above. */
#define RECT_EPO_DEBOUNCE_MS        1000UL
/* Matches ref (UPS_Rect_P65x check_overtemperature(), sm_rec.c) exactly:
 * that function runs at 100ms/call (explicit "//100ms" comment there) and
 * debounces winding OT at >=10 counts -- a real 1000ms (1s) debounce, same
 * as the adjacent BB heatsink-temp check's "1 sec delay" comment. Our
 * equivalent counter here increments once per 1ms (Prot_CheckSlowInputs()),
 * so matching ref's real debounce time means 1000, not 10 -- the previous
 * value gave only a 10ms debounce, 100x faster than ref and easily
 * triggered by a brief GPIO/electrical noise glitch. */
#define RECT_WOUND_OT_DEBOUNCE_MS   1000UL

/*============================================================================
 * HARMONIC COMPENSATION ORDERS (inverter output)
 *===========================================================================*/
#define HARM_COMP_ORDER_3       1        /* Enable 3rd harmonic compensation  */
#define HARM_COMP_ORDER_5       1        /* Enable 5th                        */
#define HARM_COMP_ORDER_7       1        /* Enable 7th                        */
#define HARM_COMP_ORDER_9       0        /* 9th not used in active compensation */
#define HARM_COMP_ORDER_11      1        /* Enable 11th                       */
#define HARM_COMP_ORDER_13      1        /* Enable 13th                       */
#define HARM_NUM_ORDERS         6U       /* Total compensated orders          */
#define HARM_BIT_3              (1U << 0)
#define HARM_BIT_5              (1U << 1)
#define HARM_BIT_7              (1U << 2)
#define HARM_BIT_9              (1U << 3)
#define HARM_BIT_11             (1U << 4)
#define HARM_BIT_13             (1U << 5)
#define HARM_ENABLE_MASK_DEFAULT \
    ((HARM_COMP_ORDER_3  ? HARM_BIT_3  : 0U) | \
     (HARM_COMP_ORDER_5  ? HARM_BIT_5  : 0U) | \
     (HARM_COMP_ORDER_7  ? HARM_BIT_7  : 0U) | \
     (HARM_COMP_ORDER_9  ? HARM_BIT_9  : 0U) | \
     (HARM_COMP_ORDER_11 ? HARM_BIT_11 : 0U) | \
     (HARM_COMP_ORDER_13 ? HARM_BIT_13 : 0U))

/*============================================================================
 * IPC WATCHDOG
 *===========================================================================*/
/* CPU2 heartbeat arrives every 10 ms; nothing on this link needs a
 * sub-second reaction, so this is widened to a few seconds of real
 * silence rather than tripping on a brief scheduling/debug-halt blip. */
#define IPC_WATCHDOG_TIMEOUT_MS 3000U    /* CPU2 must respond within 3 s     */
#define CLA_WDG_TIMEOUT_CYCLES  200U     /* CLA: no heartbeat → 200 CLA ticks*/

/* Temporary PCB bench setting. Must be cleared before powered testing. */
#define BENCH_DISABLE_ALL_WATCHDOGS  1U

/*============================================================================
 * FAN SPEED CONTROL
 * EPWM18A/GPIO104 (pin 147) and EPWM18B/GPIO105 (pin 106)
 * Up-count mode, 25 kHz, Set at ZERO / Clear at CMPA.
 * duty % = CMPA / FAN_PWM_PERIOD_CNT × 100
 *
 * Temperature ramp (from UPS_Inv_P65x pattern):
 *   < FAN_TEMP_START_C  → FAN_DUTY_MIN_PCT (keep air moving, bearings lubricated)
 *   START → FULL        → linear ramp from MIN to 100%
 *   ≥ FAN_TEMP_FULL_C   → 100% (full speed)
 *   load > FAN_LOAD_FULL_PCT % rated → force 100% regardless of temperature
 *
 * Hysteresis prevents hunting: speed only decreases after temperature falls
 * FAN_TEMP_HYSTERESIS_C below the threshold that triggered the last increase.
 *
 * Fan fail: GPIO40 (Fan Fail_1, pin 87), GPIO224 (Fan Fail_2, pin 92)
 *   Active-low inputs (0 = fan fail asserted).
 *   Latched after FAN_FAIL_DEBOUNCE_TICKS consecutive assertions.
 *===========================================================================*/

/* Temperature thresholds (°C) */
#define FAN_TEMP_START_C        50.0f    /* Begin speed ramp                  */
#define FAN_TEMP_FULL_C         70.0f    /* Full speed threshold              */
#define FAN_TEMP_HYSTERESIS_C   10.0f    /* Hysteresis for speed reduction    */

/* Duty limits (%) */
#define FAN_DUTY_MIN_PCT        25U      /* Minimum running duty (25%)        */
#define FAN_DUTY_MAX_PCT        100U     /* Full speed (100%)                 */

/* Load override: force full speed when output current exceeds this % rated   */
#define FAN_LOAD_FULL_PCT       70U

/* Fan speed update period: called every FAN_UPDATE_MS milliseconds           */
#define FAN_UPDATE_MS           100U

/* Fan fail debounce: consecutive FAN_UPDATE_MS ticks with fail asserted      */
#define FAN_FAIL_DEBOUNCE_TICKS 20U     /* 20 × 100 ms = 2 s confirmation    */

/* EPWM18 fan PWM: up-count, 25 kHz                                           */
/* Period = 200 MHz / 25 kHz = 8000 counts                                   */
#define FAN_PWM_FREQ_HZ         25000U
#define FAN_PWM_PERIOD_CNT      (CPU_FREQ_HZ / FAN_PWM_FREQ_HZ)             /* 8000 */
#define FAN_PWM_DUTY_MIN_CNT    ((FAN_PWM_PERIOD_CNT * FAN_DUTY_MIN_PCT) / 100U)  /* 2000 */

/* TMUX_SETTLE_MS is no longer used -- TempMux_ScanStep() (fan_ctrl.c) moved
 * to ISR_EPWM1 (~16 kHz) and is pipelined (one channel settled per ISR
 * period, no explicit wait state), matching UPS_Inv_P65x's
 * readTempratureSignals() on the same mux circuit. Left defined, unused. */
#define TMUX_SETTLE_MS          2U       /* MUX + RC settling time (ms)       */

#endif /* SYSTEM_PARAMS_H */
