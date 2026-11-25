/*******************************************************************************
 * parallel_sync.c
 * TMS320F28P650DK8  -  UPS_33_P65x  CPU1
 * Parallel-unit low-frequency fundamental sync (master/slave), ported from
 * UPS_Inv_P65x's HAL_setupSyncECAP()/runSyncControl()/runBusSyncPLL().
 *
 * Low-frequency fundamental sync (GPIO35 in / GPIO41 out, via ECAP1 through
 * the Input X-BAR) is implemented in full, matching the reference project:
 *   - slave: measures the master's GPIO35 edge period via ECAP1, runs a
 *     two-stage (FREQ_ACQUIRE -> PHASE_LOCK) PLL to track it
 *   - master: self-promotes after a staggered per-unit timeout
 *     (parallel_unit_id from Cpu2ToCpu1Data) if no master signal is seen,
 *     and drives GPIO41 with a square wave at its own output angle
 *
 * PWM-carrier sync (GPIO103 in, via ECAP4) is wired for MONITORING ONLY in
 * this pass: it measures carrier-period validity and exposes
 * ParallelSync_IsCarrierSignalOk(), but takes no corrective action (no
 * TBPRD slewing, no carrier-sync-out). Two reasons:
 *   - GPIO15, the pin the generic DSP pinout doc calls "Spare Bus (high
 *     freq)" and that the reference project uses for carrier-sync-OUT, is
 *     already wired on this schematic to ADC_SetVbypVoutMux() (adc_setup.c)
 *     -- it is not free, so no unit can transmit carrier sync yet.
 *   - The reference's corrective action slews the TBPRD of the EPWM module
 *     driving the main ISR/ADC trigger -- EPWM1 here, shared by every power
 *     stage via PWM_SetFrequency(). That is deferred as its own follow-up.
 *
 * GPIO31 ("Steck_Ok", parallel cable connected) is not part of the
 * reference project; it's wired here as a simple status read since it's
 * part of the same hardware bus.
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/ups_control.h"
#include "../include/ipc_shared.h"
#include "../include/parallel_sync.h"

extern InverterCtrl_t g_inv;

#define PI_F      3.14159265f
#define TWO_PI_F  (2.0f * PI_F)

/* ----------------------------------------------------------------------
 * Tuning constants, ported 1:1 from UPS_Inv_P65x/inc/user_settings.h
 * -------------------------------------------------------------------- */
#define SYNC_STANDALONE_FREQ_MIN_HZ          45.0f   /* ECAP1 acceptance floor (Hz)        */
#define SYNC_STANDALONE_FREQ_MAX_HZ          65.0f   /* ECAP1 acceptance ceiling (Hz)       */
#define SYNC_FREQ_MAX_DEVIATION_PU           0.25f   /* +-25% omega_internal clamp          */
#define SYNC_PHASE_GAIN                      50.0f   /* phase PLL Kp (tau ~ 20 ms)          */
#define SYNC_LOCK_RANGE                      0.05f   /* +-18 deg lock window half-width (turns) */
#define BUS_SYNC_FREQ_SLEW_GAIN              0.0003f /* FREQ_ACQUIRE IIR gain (tau ~ 333 ms) */
#define BUS_SYNC_FREQ_ACQUIRE_THRESHOLD_PU   0.005f  /* 0.5% freq error -> enter PHASE_LOCK  */
#define BUS_SYNC_FREQ_MEAS_ALPHA              0.5f   /* IIR weight, eCAP period->freq        */

#define PWM_SYNC_MISS_THRESHOLD              4U      /* ISR ticks without edge before "lost" */
#define PWM_SYNC_PERIOD_MARGIN_SHIFT          3U      /* period tolerance = nominal >> 3      */

/* Input X-BAR routing (any GPIO -> any XBAR_INPUTn -> eCAP), matches the
 * reference project's own SYNC_ECAP_INPUTXBAR/PWM_SYNC_ECAP_INPUTXBAR. */
#define SYNC_ECAP_BASE                 ECAP1_BASE
#define SYNC_ECAP_INPUTXBAR            XBAR_INPUT7
#define SYNC_ECAP_INPUT                ECAP_INPUT_INPUTXBAR7

#define PWM_SYNC_ECAP_BASE             ECAP4_BASE
#define PWM_SYNC_ECAP_INPUTXBAR        XBAR_INPUT10
#define PWM_SYNC_ECAP_INPUT            ECAP_INPUT_INPUTXBAR10

/* ----------------------------------------------------------------------
 * Module-local state (mirrors the reference's global sync_* variables)
 * -------------------------------------------------------------------- */
static uint16_t s_sync_mode             = SYNC_SLAVE;  /* power-on default: slave */
static uint32_t s_bus_sync_timeout_cnt  = 0UL;
static uint16_t s_sync_edge_received    = 0U;
static uint16_t s_bus_sync_signal_ok    = 0U;
static uint16_t s_sync_locked           = 0U;
static uint16_t s_sync_phase_state      = 0U;     /* 0=FREQ_ACQUIRE, 1=PHASE_LOCK */
static uint16_t s_slave_sync_pll_active = 0U;
static float    s_sync_master_angle     = 0.0f;   /* master phase predictor, turns [0,1) */
static float    s_sync_target_step      = 0.0f;   /* tracked master frequency, Hz */

static uint16_t s_pwm_sync_signal_ok    = 0U;
static uint16_t s_pwm_sync_miss_count   = 0U;
static uint32_t s_pwm_sync_prev_cap     = 0xFFFFFFFFUL;

static uint16_t s_steck_ok              = 0U;

/*============================================================================
 * ParallelSync_Setup()
 * Route GPIO35 -> ECAP1 and GPIO103 -> ECAP4 through the Input X-BAR, and
 * arm both eCAP modules for continuous-capture, rising-edge timestamping.
 * Polled from ParallelSync_Update() -- no CPU interrupt needed, matching
 * the reference project's HAL_setupSyncECAP()/HAL_setupPWMSyncECAP().
 *
 * GPIO35/41/103/31 themselves need no mux/direction changes here -- they
 * are already configured as plain digital I/O in gpio_setup.c, and the
 * Input X-BAR reads a pin's value independent of its own peripheral mux.
 *===========================================================================*/
void ParallelSync_Setup(void)
{
    /* Low-frequency fundamental sync capture: GPIO35 -> ECAP1 */
    XBAR_setInputPin(INPUTXBAR_BASE, SYNC_ECAP_INPUTXBAR, PARALLEL_SYNC_IN_GPIO);

    ECAP_disableTimeStampCapture(SYNC_ECAP_BASE);
    ECAP_stopCounter(SYNC_ECAP_BASE);
    ECAP_selectECAPInput(SYNC_ECAP_BASE, SYNC_ECAP_INPUT);
    ECAP_enableCaptureMode(SYNC_ECAP_BASE);
    ECAP_setCaptureMode(SYNC_ECAP_BASE, ECAP_CONTINUOUS_CAPTURE_MODE, ECAP_EVENT_1);
    ECAP_setEventPolarity(SYNC_ECAP_BASE, ECAP_EVENT_1, ECAP_EVNT_RISING_EDGE);
    ECAP_enableCounterResetOnEvent(SYNC_ECAP_BASE, ECAP_EVENT_1);
    ECAP_disableInterrupt(SYNC_ECAP_BASE, ECAP_ISR_SOURCE_CAPTURE_EVENT_1);
    ECAP_clearInterrupt(SYNC_ECAP_BASE, ECAP_ISR_SOURCE_CAPTURE_EVENT_1);
    ECAP_startCounter(SYNC_ECAP_BASE);
    ECAP_enableTimeStampCapture(SYNC_ECAP_BASE);

    /* PWM-carrier monitoring (capture-only): GPIO103 -> ECAP4 */
    XBAR_setInputPin(INPUTXBAR_BASE, PWM_SYNC_ECAP_INPUTXBAR, PARALLEL_CARRIER_IN_GPIO);

    ECAP_disableTimeStampCapture(PWM_SYNC_ECAP_BASE);
    ECAP_stopCounter(PWM_SYNC_ECAP_BASE);
    ECAP_selectECAPInput(PWM_SYNC_ECAP_BASE, PWM_SYNC_ECAP_INPUT);
    ECAP_enableCaptureMode(PWM_SYNC_ECAP_BASE);
    ECAP_setCaptureMode(PWM_SYNC_ECAP_BASE, ECAP_CONTINUOUS_CAPTURE_MODE, ECAP_EVENT_1);
    ECAP_setEventPolarity(PWM_SYNC_ECAP_BASE, ECAP_EVENT_1, ECAP_EVNT_RISING_EDGE);
    ECAP_disableLoadCounter(PWM_SYNC_ECAP_BASE);  /* free-running TSCTR -> period = delta between captures */
    ECAP_disableInterrupt(PWM_SYNC_ECAP_BASE, ECAP_ISR_SOURCE_CAPTURE_EVENT_1);
    ECAP_clearInterrupt(PWM_SYNC_ECAP_BASE, ECAP_ISR_SOURCE_CAPTURE_EVENT_1);
    ECAP_startCounter(PWM_SYNC_ECAP_BASE);
    ECAP_enableTimeStampCapture(PWM_SYNC_ECAP_BASE);
}

/*============================================================================
 * Internal: slave-side low-freq edge polling. Mirrors runSyncControl()'s
 * SYNC_SLAVE branch. Updates s_sync_target_step/s_sync_master_angle/
 * s_bus_sync_signal_ok for ParallelSync_DriveIslandedPll() to consume.
 *===========================================================================*/
static void PollLowFreqSlaveEdge(void)
{
    if(ECAP_getInterruptSource(SYNC_ECAP_BASE) & ECAP_ISR_SOURCE_CAPTURE_EVENT_1)
    {
        ECAP_clearInterrupt(SYNC_ECAP_BASE, ECAP_ISR_SOURCE_CAPTURE_EVENT_1);
        uint32_t cap1_ticks = ECAP_getEventTimeStamp(SYNC_ECAP_BASE, ECAP_EVENT_1);
        if(cap1_ticks > 0UL)
        {
            float new_target = (float)CPU_FREQ_HZ / (float)cap1_ticks;
            if(new_target >= SYNC_STANDALONE_FREQ_MIN_HZ &&
               new_target <= SYNC_STANDALONE_FREQ_MAX_HZ)
            {
                s_bus_sync_timeout_cnt = 0UL;
                s_bus_sync_signal_ok   = 1U;
                s_sync_master_angle    = 0.0f;  /* master is at 0 deg on every rising edge */

                if(!s_slave_sync_pll_active)
                {
                    /* First valid edge: bumpless handover. g_inv.bypass_pll's
                     * theta/theta_internal are already unified by islanded
                     * free-run, so no extra copy is needed here. */
                    s_sync_target_step   = new_target;
                    s_slave_sync_pll_active = 1U;
                    s_sync_phase_state   = 0U;  /* begin in FREQ_ACQUIRE */
                }
                else
                {
                    s_sync_target_step = s_sync_target_step * (1.0f - BUS_SYNC_FREQ_MEAS_ALPHA)
                                        + new_target * BUS_SYNC_FREQ_MEAS_ALPHA;
                }
                s_sync_edge_received = 1U;
            }
        }
    }
}

/*============================================================================
 * Internal: PWM-carrier validity monitoring only (no corrective action).
 * Mirrors the validity/miss-count half of the reference's carrier state
 * machine; the TBPRD-slew half is deferred (see file header).
 *===========================================================================*/
static void PollCarrierMonitor(void)
{
    if(s_sync_mode != SYNC_SLAVE)
    {
        s_pwm_sync_miss_count = 0U;
        s_pwm_sync_prev_cap   = 0xFFFFFFFFUL;
        s_pwm_sync_signal_ok  = 0U;
        return;
    }

    if(ECAP_getInterruptSource(PWM_SYNC_ECAP_BASE) & ECAP_ISR_SOURCE_CAPTURE_EVENT_1)
    {
        ECAP_clearInterrupt(PWM_SYNC_ECAP_BASE, ECAP_ISR_SOURCE_CAPTURE_EVENT_1);
        uint32_t cap = ECAP_getEventTimeStamp(PWM_SYNC_ECAP_BASE, ECAP_EVENT_1);

        if(s_pwm_sync_prev_cap != 0xFFFFFFFFUL)
        {
            uint32_t period  = cap - s_pwm_sync_prev_cap;
            /* EPWM1 TBCLK = SYSCLK (no prescale, see pwm_setup.c), and ECAP4's
             * free-running TSCTR also counts at SYSCLK. EPWM1 is up-down
             * (centre-aligned), so one full carrier cycle is 2*TBPRD counts
             * -- matches the reference's own pwm_sync_tbprd_2x convention,
             * and stays correct even if Fsw is changed at runtime. */
            uint32_t nominal = 2UL * (uint32_t)EPWM_getTimeBasePeriod(EPWM1_BASE);
            if(nominal > 0UL &&
               period >= (nominal - (nominal >> PWM_SYNC_PERIOD_MARGIN_SHIFT)) &&
               period <= (nominal + (nominal >> PWM_SYNC_PERIOD_MARGIN_SHIFT)))
            {
                s_pwm_sync_miss_count = 0U;
                s_pwm_sync_signal_ok  = 1U;
            }
            else if(s_pwm_sync_miss_count < PWM_SYNC_MISS_THRESHOLD)
            {
                s_pwm_sync_miss_count++;
            }
            else
            {
                s_pwm_sync_signal_ok = 0U;
            }
        }
        s_pwm_sync_prev_cap = cap;
    }
    else if(s_pwm_sync_miss_count < PWM_SYNC_MISS_THRESHOLD)
    {
        s_pwm_sync_miss_count++;
    }
    else
    {
        s_pwm_sync_signal_ok = 0U;
    }
}

/*============================================================================
 * ParallelSync_Update()
 * Call once per ISR_EPWM1 tick (2x Fsw), before Inverter_Step() so the bus
 * sync state is fresh when ParallelSync_DriveIslandedPll() is consulted.
 *===========================================================================*/
void ParallelSync_Update(void)
{
    s_steck_ok = (GPIO_readPin(PARALLEL_STECK_OK_GPIO) != 0U) ? 1U : 0U;

    if(s_sync_mode == SYNC_SLAVE)
    {
        PollLowFreqSlaveEdge();

        /* Slave -> master promotion: staggered per-unit timeout (in
         * ISR_EPWM1 ticks, i.e. units of ts) so only one unit self-promotes
         * when no master signal is present -- lower parallel_unit_id
         * promotes sooner. Same staggering formula as the reference
         * project's Parallel_ID scheme. */
        uint32_t timeout_limit = (uint32_t)1000U *
            ((uint32_t)Cpu2ToCpu1Data.parallel_unit_id + 1UL);

        if(s_bus_sync_timeout_cnt < timeout_limit)
        {
            s_bus_sync_timeout_cnt++;
        }
        else
        {
            s_bus_sync_signal_ok = 0U;
            s_sync_edge_received = 0U;
            s_sync_locked        = 0U;
            s_sync_phase_state   = 0U;
            s_sync_mode          = SYNC_MASTER;
        }
    }
    else /* SYNC_MASTER */
    {
        s_bus_sync_timeout_cnt  = 0UL;
        s_sync_locked           = 0U;
        s_sync_edge_received    = 0U;
        s_bus_sync_signal_ok    = 0U;
        s_slave_sync_pll_active = 0U;  /* allow re-acquire if demoted back to slave */
        s_sync_master_angle     = 0.0f;
        s_sync_phase_state      = 0U;

        /* Drive GPIO41 from this unit's own output angle -- same square-wave
         * convention as the reference (high for the first half-cycle). */
        GPIO_writePin(PARALLEL_SYNC_OUT_GPIO,
                      (g_inv.bypass_pll.theta < PI_F) ? 1U : 0U);
    }

    if(s_sync_mode == SYNC_SLAVE)
    {
        GPIO_writePin(PARALLEL_SYNC_OUT_GPIO, 0U);
    }

    PollCarrierMonitor();
}

/*============================================================================
 * ParallelSync_DriveIslandedPll()
 * Ported from runBusSyncPLL(): two-stage (FREQ_ACQUIRE -> PHASE_LOCK) PLL
 * that locks pll->omega_internal/theta_internal to the parallel bus master
 * instead of letting them free-run at nominal. Called from inverter_ctrl.c
 * in place of SogiPll_IslandedRun(pll, ts) while ParallelSync_IsLocked().
 *===========================================================================*/
void ParallelSync_DriveIslandedPll(SogiPll_t *pll, float ts)
{
    float omega_target = s_sync_target_step * TWO_PI_F;
    float omega_min     = omega_target * (1.0f - SYNC_FREQ_MAX_DEVIATION_PU);
    float omega_max     = omega_target * (1.0f + SYNC_FREQ_MAX_DEVIATION_PU);

    if(s_sync_phase_state == 0U)
    {
        /* FREQ_ACQUIRE: IIR slew only, no phase correction. */
        pll->omega_internal += (omega_target - pll->omega_internal) * BUS_SYNC_FREQ_SLEW_GAIN;

        float freq_err = omega_target - pll->omega_internal;
        if(freq_err < 0.0f) { freq_err = -freq_err; }
        if(s_sync_edge_received &&
           freq_err < omega_target * BUS_SYNC_FREQ_ACQUIRE_THRESHOLD_PU)
        {
            s_sync_master_angle = pll->theta_internal / TWO_PI_F;
            s_sync_phase_state  = 1U;
        }
        s_sync_locked = 0U;
    }
    else
    {
        /* PHASE_LOCK: advance master predictor, apply proportional phase correction. */
        s_sync_master_angle += s_sync_target_step * ts;
        if(s_sync_master_angle >= 1.0f) { s_sync_master_angle -= 1.0f; }

        float master_theta = s_sync_master_angle * TWO_PI_F;
        if(master_theta >= TWO_PI_F) { master_theta -= TWO_PI_F; }
        if(master_theta < 0.0f)      { master_theta += TWO_PI_F; }

        float phase_err = pll->theta_internal - master_theta;
        if(phase_err > PI_F)  { phase_err -= TWO_PI_F; }
        if(phase_err < -PI_F) { phase_err += TWO_PI_F; }

        pll->omega_internal = omega_target - SYNC_PHASE_GAIN * phase_err;

        float abs_phase = (phase_err < 0.0f) ? -phase_err : phase_err;
        s_sync_locked = (s_bus_sync_signal_ok &&
                         abs_phase < SYNC_LOCK_RANGE * TWO_PI_F) ? 1U : 0U;
    }

    if(pll->omega_internal < omega_min) { pll->omega_internal = omega_min; }
    if(pll->omega_internal > omega_max) { pll->omega_internal = omega_max; }

    pll->theta_internal += pll->omega_internal * ts;
    if(pll->theta_internal >= TWO_PI_F) { pll->theta_internal -= TWO_PI_F; }
    if(pll->theta_internal < 0.0f)      { pll->theta_internal += TWO_PI_F; }

    pll->theta   = pll->theta_internal;
    pll->omega   = pll->omega_internal;
    pll->freq_hz = pll->omega / TWO_PI_F;
    pll->locked  = s_sync_locked;
}

uint16_t ParallelSync_IsLocked(void)
{
    return s_sync_locked;
}

uint16_t ParallelSync_IsCableConnected(void)
{
    return s_steck_ok;
}

uint16_t ParallelSync_IsCarrierSignalOk(void)
{
    return s_pwm_sync_signal_ok;
}
