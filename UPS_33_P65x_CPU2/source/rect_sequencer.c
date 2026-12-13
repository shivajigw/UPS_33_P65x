/*******************************************************************************
 * rect_sequencer.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * Rectifier input-contactor precharge sequencer.
 *
 * Ported from CPU1 (see git history) as part of moving all sequencing and
 * slow protection decisions to CPU2 -- contactor GPIOs (85/86) are CPU2-
 * owned now (gpio_setup_cpu2.c), and the full state machine runs here.
 * Only the three control-loop actions that actually touch CPU1-local
 * state (Rectifier_Enable/Disable/DetectGridNominal, all RectifierCtrl_t
 * fields) still cross the IPC boundary, via one-shot commands consumed by
 * ApplyCpu2CommandUpdate() (main_cpu1.c).
 *
 * Stepped every 1 ms by ISR_CPU2_TIMER0, ahead of Seq_Step() (sequencer.c)
 * so the overall sequencer always reads this tick's state.
 *
 * State flow:
 *   IDLE -> WAIT_GRID -> PRECHARGE -> CLOSE_MAIN -> PWM_DELAY -> RUNNING -> TRIP
 *
 * Contactor GPIO assignments (system_params.h):
 *   RECT_SS_CON_GPIO   = GPIO85  (active-low: 0 = contactor closed)
 *   RECT_MAIN_CON_GPIO = GPIO86  (active-low: 0 = contactor closed)
 *
 * Hardware requirement: The SS contactor routes the grid through a resistor
 * to limit inrush to the DC bus capacitors during precharge. Once the DC
 * bus reaches the precharge threshold (held for the hold time), the main
 * contactor is closed and the SS contactor opened simultaneously to bypass
 * the resistor. The SS contactor remains open for the rest of the
 * operating cycle.
 *
 * Fault handling: unlike the original CPU1 version, this sequencer cannot
 * call Prot_TripAll() directly (that is CPU1-local). On a latched fault
 * (its own check below, or a precharge timeout) it only opens its own
 * contactors and transitions to RECT_SEQ_TRIP; Seq_Step() reads that state
 * (the consolidated fault check, applied to every state, plus the
 * SEQ_RECT_STARTING case specifically) and drives the overall sequencer
 * to SEQ_FAULT itself, which sets cmd_emergency_stop every tick while in
 * SEQ_FAULT -- that is what reaches Prot_TripAll() on CPU1 for the actual
 * PWM/gate-driver block. A precharge timeout specifically is latched via
 * precharge_fail_latched (RectSeqCtrl_t) -- the direct equivalent of
 * UPS_Rect_P65x's FW1.Precharge_Fail -- requiring an explicit fault-reset
 * to clear, same as any other rectifier fault. A HMI/Modbus-visible
 * specific fault *code* for this (vs. just the generic SEQ_FAULT state)
 * is still deferred to Phase 3's planned cmd_fault_code IPC field.
 *
 * Precharge threshold/hold-time are read directly from CPU2's own Modbus-
 * held settings each tick (g_mb_rect_user.ss_con_on_v,
 * g_mb_rect_alarm.precharge_holdoff_dly) rather than cached/relayed --
 * simpler than the original CPU1 version, which received these via
 * Rectifier_ApplyParams() from an IPC-relayed copy of the same registers.
 *
 * Reference: UPS_Rect_P65x sm_rec.c, AHF_P65x ahf_control.c
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/ipc_shared.h"
#include "../include/ups_metering.h"
#include "../include/modbus_regs.h"

extern volatile uint16_t g_pending_cmd;

/* Contactor control macros (active-low relay driver) */
#define SS_CON_CLOSE()    GPIO_writePin(RECT_SS_CON_GPIO,   0U)
#define SS_CON_OPEN()     GPIO_writePin(RECT_SS_CON_GPIO,   1U)
#define MAIN_CON_CLOSE()  GPIO_writePin(RECT_MAIN_CON_GPIO, 0U)
#define MAIN_CON_OPEN()   GPIO_writePin(RECT_MAIN_CON_GPIO, 1U)

/*============================================================================
 * RectSeq_Init()
 * Called once from main() before interrupts are enabled, after
 * GPIO_Setup_CPU2() has transferred ownership of GPIO85/86 to CPU2.
 *===========================================================================*/
void RectSeq_Init(RectSeqCtrl_t *s)
{
    s->state        = RECT_SEQ_IDLE;
    s->timer_ms     = 0UL;
    s->grid_ok_ms   = 0UL;
    s->enable_req   = 0U;
    s->ss_con_cmd   = 1U;   /* 1 = open  */
    s->main_con_cmd = 1U;   /* 1 = open  */
    s->prechg_ok    = 0U;
    s->auto_retry   = 0U;
    s->precharge_fail_latched = 0U;

    /* Ensure both contactors start open */
    SS_CON_OPEN();
    MAIN_CON_OPEN();
}

/*============================================================================
 * RectSeq_Step()  –  Called every 1 ms from ISR_CPU2_TIMER0
 *
 * cpu1:             shadow of CPU1's relayed state (rect_input_ok,
 *                   fault_flags/fault_flags_ext).
 * m:                CPU2's own metering (vdc_total_V).
 * cmd:              CPU2->CPU1 one-shot command block; zeroed per-tick by
 *                   Seq_Step() (sequencer.c) at the top of its own call --
 *                   this function only ever sets bits in it.
 * cpu2_fault_flags: CPU2's own independent fault detection (ProtLogic_Step()).
 *===========================================================================*/
void RectSeq_Step(RectSeqCtrl_t *s, const Cpu1ToCpu2_t *cpu1,
                   const MeteringData_t *m, Cpu2ToCpu1_t *cmd,
                   uint32_t cpu2_fault_flags)
{
    /* These are one-shot IPC commands. Clear last tick's value before this
     * state-machine step sets a new edge; otherwise an old enable and a later
     * disable can remain asserted together on every future command update. */
    cmd->cmd_detect_grid_nominal = 0U;
    cmd->cmd_rect_pwm_enable     = 0U;
    cmd->cmd_rect_pwm_disable    = 0U;

    float precharge_thresh_V = (g_mb_rect_user.ss_con_on_v > 0U) ?
        ((float)g_mb_rect_user.ss_con_on_v * 0.1f) : RECT_PRECHARGE_THRESH_V_DEFAULT;
    uint32_t precharge_hold_ms_cfg = (g_mb_rect_alarm.precharge_holdoff_dly > 0U) ?
        (uint32_t)g_mb_rect_alarm.precharge_holdoff_dly : RECT_PRECHARGE_HOLD_MS_DEFAULT;

    /* Explicit allowlist, matching ref's check_rec_trip() (sm_rec.c:979-980)
     * exactly: Rec_OC/OT/OL_Trip + Dsat + Precharge_Fail + Rev_Power_Flow +
     * Rec_Wound_Comp_OT (all = CPU1_FAULT_RECT_LOCAL_MASK) + Emergency_Off
     * (CPU1_FAULT_EPO) + DCOV/Rec_fast_dc_ov (CPU1_FAULT_DC_OV_FAST/_SLOW).
     * Previously this was the opposite -- "exclude every bit explicitly
     * carved out for other stages, treat everything else as rectifier-
     * relevant" -- which missed CPU1_FAULT_STSW_OT (static switch OT, a
     * bypass-hardware fault) entirely, so a static-switch overtemperature
     * incorrectly tripped the rectifier. An explicit list can't have that
     * failure mode: anything not named here simply isn't rectifier-
     * relevant, by construction. fault_flags_ext has no rectifier-specific
     * bit at all (winding OT lives in the regular word, bit 20) and ref
     * has no extended-fault-word concept either, so nothing from that word
     * belongs here. CPU2_FAULT_RECT_LOCAL_MASK (INPUT_OV/UV + RECT_OT) is
     * the existing explicit analog on the CPU2-detected side, matching
     * ref's Input_Fail/Rec_OT_Trip. CPU1_FAULT_CPU2_COMMS_LOSS/
     * CPU2_FAULT_CPU1_COMMS are deliberately left out of this specific
     * check -- a comms loss already drives a global Prot_TripAll() via a
     * separate path, so it doesn't need to duplicate here. */
    uint32_t rect_relevant_cpu1_faults = cpu1->fault_flags &
        (CPU1_FAULT_RECT_LOCAL_MASK | CPU1_FAULT_EPO |
         CPU1_FAULT_DC_OV_FAST | CPU1_FAULT_DC_OV_SLOW);
    uint32_t rect_relevant_cpu1_faults_ext = 0UL;
    uint32_t rect_relevant_cpu2_faults = cpu2_fault_flags &
        CPU2_FAULT_RECT_LOCAL_MASK;
    uint16_t faults_latched = (rect_relevant_cpu1_faults != 0UL) ||
                              (rect_relevant_cpu1_faults_ext != 0UL) ||
                              (rect_relevant_cpu2_faults != 0UL);

    /* The reference rectifier owns its contactor state machine; a transient
     * top-level sequencer state must not turn a healthy mains condition into
     * an accidental rectifier stop.  Seq_Step() normally asserts enable_req,
     * but keep this local recovery here as well so a one-tick zero cannot
     * drive WAIT_GRID/PRECHARGE/RUNNING into ordinary IDLE. */
    if(!faults_latched &&
       ((g_mb_rect_user.test_mode == 1U) ||
        cpu1->rect_input_ok))
    {
        s->enable_req = 1U;
    }

    /* Precharge failure is outside the Test Mode whitelist. */
    if(g_mb_rect_user.test_mode == 1U)
    {
        s->precharge_fail_latched = 0U;
    }

    /* ---- Asynchronous rectifier/system fault trip -------------------------- */
    if(faults_latched && s->state != RECT_SEQ_IDLE && s->state != RECT_SEQ_TRIP)
    {
        cmd->cmd_rect_pwm_disable = 1U;
        g_pending_cmd = 1U;
        SS_CON_OPEN();
        MAIN_CON_OPEN();
        s->ss_con_cmd   = 1U;
        s->main_con_cmd = 1U;
        s->timer_ms     = 0UL;
        s->state        = RECT_SEQ_TRIP;
        return;
    }

    switch(s->state)
    {
        /* -----------------------------------------------------------------
         * IDLE: Sit here until enable_req is asserted.
         * Both contactors remain open, rectifier PWM inhibited.
         * ----------------------------------------------------------------- */
        case RECT_SEQ_IDLE:
        {
            if(s->enable_req)
            {
                s->grid_ok_ms = 0UL;
                s->timer_ms   = 0UL;
                s->state      = RECT_SEQ_WAIT_GRID;
            }
            break;
        }

        /* -----------------------------------------------------------------
         * WAIT_GRID: Wait for SPLL lock maintained for RECT_GRID_QUAL_MS.
         * Lock lost mid-qualify restarts the qualify counter. Gated on
         * rect_input_ok (voltage/frequency window qualified) alone.
         * rect_sync_ok (an additional, stricter PLL-quality check, 0.003pu
         * q-error held for a full continuous second with no partial
         * credit) used to gate this too and was also re-checked
         * continuously through PRECHARGE/RUNNING below -- removed: ref
         * only ever checks its equivalent (SW1.Sync_ok) once, at the
         * INIT->PRECHARGE_START transition (sm_rec.c:698), never again
         * afterward, and rect_sync_ok has no corresponding fault/status
         * bit, so a transient drop silently reopened the SS contactor
         * with no way to diagnose why.
         * ----------------------------------------------------------------- */
        case RECT_SEQ_WAIT_GRID:
        {
            if(!s->enable_req)
            {
                s->grid_ok_ms = 0UL;
                s->state      = RECT_SEQ_IDLE;
                break;
            }
            /* The reference rectifier's TEST_MODE continuously forces the
             * input-qualified/start state so bench operation is possible
             * while AC is absent or being raised slowly on a variac.  Do not
             * leave the port stuck here waiting for a PLL that cannot lock in
             * that condition. Genuine CPU1/CPU2 fault words are still handled
             * by the asynchronous fault gate above. */
            if((g_mb_rect_user.test_mode == 1U) ||
               cpu1->rect_input_ok)
            {
                if(g_mb_rect_user.test_mode == 1U)
                {
                    s->grid_ok_ms = RECT_GRID_QUAL_MS;
                }
                else
                {
                    s->grid_ok_ms++;
                }
                if(s->grid_ok_ms >= RECT_GRID_QUAL_MS)
                {
                    /* 50/60 Hz auto-sensing: the SPLL has now held lock
                     * (broad 45-65 Hz window) for the full qualify period,
                     * so spll_freq_hz is a settled estimate on CPU1 --
                     * classify it and narrow the acceptance window before
                     * proceeding. */
                    cmd->cmd_detect_grid_nominal = 1U;
                    g_pending_cmd = 1U;
                    SS_CON_CLOSE();
                    s->ss_con_cmd  = 0U;
                    s->timer_ms    = 0UL;
                    s->prechg_ok   = 0U;
                    s->state       = RECT_SEQ_PRECHARGE;
                }
            }
            else
            {
                s->grid_ok_ms = 0UL;   /* Reset qualify if lock drops */
            }
            break;
        }

        /* -----------------------------------------------------------------
         * PRECHARGE: SS contactor closed. DC bus charges through soft-start
         * resistor. Two exit conditions:
         *   (a) vdc_total_V reaches threshold AND held for HOLD delay -> advance
         *   (b) timer exceeds TIMEOUT_MS -> precharge fault
         * ----------------------------------------------------------------- */
        case RECT_SEQ_PRECHARGE:
        {
            if(!s->enable_req)
            {
                SS_CON_OPEN();
                MAIN_CON_OPEN();
                s->ss_con_cmd   = 1U;
                s->main_con_cmd = 1U;
                s->timer_ms     = 0UL;
                s->prechg_ok    = 0U;
                s->state      = RECT_SEQ_IDLE;
                break;
            }

            /* Precharge is permitted only while the input window that
             * started it remains valid. Without this check, loss of the
             * input window after entering PRECHARGE left the active-low
             * soft-start contactor energised until timeout. rect_sync_ok
             * used to be ANDed in here too -- removed, see the WAIT_GRID
             * comment above. */
            if((g_mb_rect_user.test_mode != 1U) &&
               !cpu1->rect_input_ok)
            {
                SS_CON_OPEN();
                MAIN_CON_OPEN();
                s->ss_con_cmd   = 1U;
                s->main_con_cmd = 1U;
                s->timer_ms     = 0UL;
                s->grid_ok_ms   = 0UL;
                s->prechg_ok    = 0U;
                s->state        = RECT_SEQ_WAIT_GRID;
                break;
            }

            s->timer_ms++;

            /* Timeout check -- dedicated sticky latch, matching
             * UPS_Rect_P65x's FW1.Precharge_Fail (sm_rec.c). Unlike the
             * async-fault-trip path above (which relies on cpu1/cpu2
             * fault flags, cleared via Prot_Reset()/CPU1), a pure
             * precharge timeout never sets any of those -- without its
             * own latch, RECT_SEQ_TRIP's recovery check below would see
             * no fault latched and (with enable_req autonomously held at
             * 1) recover on the very next tick, with no reset required. */
            if(s->timer_ms >= RECT_PRECHARGE_TIMEOUT_MS)
            {
                SS_CON_OPEN();
                s->ss_con_cmd = 1U;
                s->precharge_fail_latched = 1U;
                s->state      = RECT_SEQ_TRIP;
                break;
            }

            /* Monitor DC bus. Test mode bypasses the voltage-threshold check
             * itself (not the timers) -- matches UPS_Rect_P65x's sm_rec.c
             * TEST_MODE override. Needed to bench-test PWM/DC-regulation
             * behavior while ramping AC in from zero via a variac: the bus
             * never reaches the full-voltage threshold (tuned for nominal
             * AC) at reduced input, so that check is simply the wrong gate
             * to apply here -- the main contactor still needs to close so
             * PWM can start and be verified as AC is ramped up. */
            if((m->vdc_total_V >= precharge_thresh_V) ||
               (g_mb_rect_user.test_mode == 1U))
            {
                s->prechg_ok = 1U;
            }

            /* Advance when charged AND minimum hold time elapsed */
            if(s->prechg_ok && (s->timer_ms >= precharge_hold_ms_cfg))
            {
                /* Open SS, close main simultaneously to bypass resistor */
                SS_CON_OPEN();
                MAIN_CON_CLOSE();
                s->ss_con_cmd   = 1U;
                s->main_con_cmd = 0U;
                s->timer_ms     = 0UL;
                s->state        = RECT_SEQ_CLOSE_MAIN;
            }
            break;
        }

        /* -----------------------------------------------------------------
         * CLOSE_MAIN: Wait RECT_MAIN_CONT_DELAY_MS for main contactor arc
         * suppression and mechanical settle before releasing PWM.
         * ----------------------------------------------------------------- */
        case RECT_SEQ_CLOSE_MAIN:
        {
            s->timer_ms++;
            if(s->timer_ms >= RECT_MAIN_CONT_DELAY_MS)
            {
                s->timer_ms = 0UL;
                s->state    = RECT_SEQ_PWM_DELAY;
            }
            break;
        }

        /* -----------------------------------------------------------------
         * PWM_DELAY: Additional stabilisation delay (RECT_PWM_DELAY_MS = 2 s)
         * before enabling rectifier PWM — allows DC bus to settle and avoids
         * large transient currents on first switch.
         *
         * cmd_rect_pwm_enable is retried every tick (not fired once) until
         * CPU1 actually confirms via cpu1->pwm_rect_enabled -- previously
         * this was a single one-shot pulse followed immediately by an
         * unconditional transition to RECT_SEQ_RUNNING, so a transient
         * CPU1-local fault active on that exact tick (cleared a moment
         * later) made ApplyCpu2CommandUpdate() skip Rectifier_Enable(),
         * the one-shot was gone for good, and the sequencer was left
         * claiming RUNNING with no real PWM -- permanently, surviving
         * even a power-on reset if the same race recurred. Retrying is
         * safe: CPU1's handler already guards on !g_rect.enabled. If
         * confirmation never arrives within the timeout, trip instead of
         * silently sitting in a false RUNNING state.
         * ----------------------------------------------------------------- */
        case RECT_SEQ_PWM_DELAY:
        {
            s->timer_ms++;
            if(s->timer_ms >= RECT_PWM_DELAY_MS)
            {
                cmd->cmd_rect_pwm_enable = 1U;
                g_pending_cmd = 1U;
                if(cpu1->pwm_rect_enabled)
                {
                    s->timer_ms = 0UL;
                    s->state    = RECT_SEQ_RUNNING;
                }
                else if((s->timer_ms - RECT_PWM_DELAY_MS) >=
                        RECT_PWM_ENABLE_CONFIRM_TIMEOUT_MS)
                {
                    s->state = RECT_SEQ_TRIP;
                }
            }
            break;
        }

        /* -----------------------------------------------------------------
         * RUNNING: Normal rectifier operation.
         * Deassert enable_req for controlled shutdown (no fault).
         * Fault path handled at the top of this function.
         * ----------------------------------------------------------------- */
        case RECT_SEQ_RUNNING:
        {
            if(!s->enable_req)
            {
                cmd->cmd_rect_pwm_disable = 1U;
                g_pending_cmd = 1U;
                MAIN_CON_OPEN();
                s->main_con_cmd = 1U;
                s->timer_ms     = 0UL;
                s->state        = RECT_SEQ_IDLE;
            }
            /* Forced bench mode deliberately runs without a qualified grid
             * input.  WAIT_GRID already bypasses this interlock in test
             * mode; keep the same policy after PWM is enabled or the state
             * machine would disable it again on the very next 1 ms tick. */
            else if((g_mb_rect_user.test_mode != 1U) &&
                    !cpu1->rect_input_ok)
            {
                cmd->cmd_rect_pwm_disable = 1U;
                g_pending_cmd = 1U;
                SS_CON_OPEN();
                MAIN_CON_OPEN();
                s->ss_con_cmd   = 1U;
                s->main_con_cmd = 1U;
                s->timer_ms     = 0UL;
                s->grid_ok_ms   = 0UL;
                s->state        = RECT_SEQ_WAIT_GRID;
            }
            break;
        }

        /* -----------------------------------------------------------------
         * TRIP: Fault latched. Both contactors open, rectifier inhibited.
         *
         * Recovery paths (both require precharge_fail_latched clear too --
         * set only by the precharge timeout above, cleared only by an
         * explicit fault-reset, matching UPS_Rect_P65x's FW1.Precharge_Fail):
         *  Manual : operator clears faults via CPU2 Modbus (Seq_SetResetCmd()
         *           -> cmd_fault_reset -> Prot_Reset() on CPU1, and clears
         *           precharge_fail_latched directly -- both handled
         *           entirely by Seq_Step()'s own SEQ_FAULT case, not
         *           duplicated here), then re-asserts enable_req.
         *  Auto   : s->auto_retry = 1 -> wait 5 s, retry once faults clear.
         * ----------------------------------------------------------------- */
        case RECT_SEQ_TRIP:
        {
            s->timer_ms++;

            if(s->auto_retry && s->timer_ms >= 5000UL)
            {
                s->timer_ms = 0UL;
                if(!faults_latched && !s->precharge_fail_latched)
                {
                    s->grid_ok_ms = 0UL;
                    s->state      = RECT_SEQ_WAIT_GRID;
                }
                /* Else: fault persists — timer reset, will retry again in 5 s */
            }
            else if(!s->auto_retry && !faults_latched &&
                    !s->precharge_fail_latched && s->enable_req)
            {
                s->timer_ms   = 0UL;
                s->grid_ok_ms = 0UL;
                s->state      = RECT_SEQ_WAIT_GRID;
            }
            break;
        }

        default:
            s->state = RECT_SEQ_IDLE;
            break;
    }
}
