/*******************************************************************************
 * sequencer.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * UPS Sequencer State Machine.
 *
 * States:
 *   SEQ_INIT          Power-on; wait for CPU1 IPC handshake
 *   SEQ_IDLE          Inverter/output off, awaiting start command -- the
 *                      rectifier and battery charging may already be
 *                      running here (see below)
 *   SEQ_RECT_STARTING Confirming the DC bus is up before starting the
 *                      inverter (often near-instant -- the rectifier may
 *                      already be running from well before Start)
 *   SEQ_DC_BUS_OK     DC bus at reference; ready to start inverter
 *   SEQ_INV_STARTING  Inverter enabled; voltage ramp to reference
 *   SEQ_NORMAL        Full UPS operation (inverter on output, battery float)
 *   SEQ_BATT_MODE     Mains failed; inverter running from battery
 *   SEQ_BYPASS        On static bypass (inverter off or in fault)
 *   SEQ_XFER_TO_INV   Transferring from bypass back to inverter (sync required)
 *   SEQ_XFER_TO_BYP   Transferring from inverter to bypass
 *   SEQ_BATT_LOW      Battery near shutdown threshold; send alert
 *   SEQ_SHUTDOWN      Controlled shutdown of the inverter/output only
 *   SEQ_FAULT         Hard fault; all stages off; wait for manual reset
 *
 * Start/Stop (s_start_cmd/s_stop_cmd) gate the inverter/output only. The
 * rectifier (DC bus) and buck-boost (battery charging) run autonomously
 * whenever grid is present and the system isn't faulted/initializing --
 * even before Start is pressed and even after Stop -- so the battery and
 * DC bus stay maintained independent of whether the UPS output is
 * commanded on. See the policy block at the top of Seq_Step(). A tripped
 * rectifier (precharge failure or other rectifier fault) does not auto-
 * retry; it requires an explicit fault-reset command, same as any other
 * latched fault.
 *
 * Called from ISR_CPU2_TIMER0 every 1 ms.
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/ups_metering.h"
#include "../include/ipc_shared.h"
#include "../include/modbus_regs.h"
#include <string.h>

/* State names for Modbus/HMI */
const char * const SEQ_STATE_NAMES[SEQ_NUM_STATES] = {
    "INIT", "IDLE", "RECT_STARTING", "DC_BUS_OK", "INV_STARTING",
    "NORMAL", "BATT_MODE", "BYPASS", "XFER_TO_INV", "XFER_TO_BYP",
    "BATT_LOW", "SHUTDOWN", "FAULT"
};

/* Timeout counters (in 1ms ticks) */
/* SEQ_RECT_START_TIMEOUT_MS removed -- was a redundant outer backstop for
 * SEQ_RECT_STARTING, in case rect_sequencer.c itself hung and never
 * reported RECT_SEQ_RUNNING/RECT_SEQ_TRIP. Now that a precharge timeout
 * is a real, correctly-latched fault there (precharge_fail_latched,
 * RectSeqCtrl_t), rect_sequencer.c is guaranteed to reach one of those two
 * states within its own bounded worst case (~9.1s) -- matches
 * UPS_Rect_P65x, which has no equivalent outer watchdog either. */
#define SEQ_INV_START_TIMEOUT_MS    2000U   /* Inverter must start in 2 s     */
#define SEQ_XFER_TIMEOUT_MS          500U   /* Transfer must complete in 500ms */
#define SEQ_SHUTDOWN_TIMEOUT_MS     3000U   /* Shutdown sequence 3 s          */

/* Input voltage 'present' threshold */
#define INPUT_VOLT_PRESENT_V        180.0f  /* Phase RMS must exceed this     */
#define INPUT_VOLT_LOST_V           150.0f  /* Below this = mains failed      */
#define OUTPUT_VOLT_OK_V            200.0f  /* Inverter output OK threshold   */
#define BATT_LOW_SOC_PCT            20.0f   /* Battery low alert threshold    */
#define BATT_SHUTDOWN_SOC_PCT        5.0f   /* Battery shutdown threshold     */

static uint32_t s_state_timer_ms = 0U;     /* Time in current state (ms)     */
static uint16_t s_start_cmd      = 0U;     /* Start UPS command from Modbus  */
static uint16_t s_stop_cmd       = 0U;     /* Stop command                   */
static uint16_t s_bypass_cmd     = 0U;     /* Manual bypass command          */
static uint16_t s_reset_cmd      = 0U;     /* Fault reset command            */

extern volatile uint16_t g_pending_cmd;
extern RectSeqCtrl_t     g_rectseq;
extern void ProtLogic_ResetFaults(void);

/* GPIO ownership: rectifier input contactors (85/86) and output
 * contactor/STSW (34/17/48) are all CPU2-owned now. This file only sets
 * g_rectseq.enable_req below (rect_sequencer.c drives GPIO85/86 directly);
 * bypass_sequencer.c drives GPIO34/17/48 directly, reacting to this
 * sequencer's own seq_state (published below, every call) and
 * cmd_close_stsw/cmd_open_stsw. */

/* ============================================================================
 * Seq_Init()
 * ========================================================================== */
void Seq_Init(void)
{
    s_state_timer_ms = 0U;
    s_start_cmd      = 0U;
    s_stop_cmd       = 0U;
    s_bypass_cmd     = 0U;
    s_reset_cmd      = 0U;
}

/* ============================================================================
 * Seq_SetStartCmd() / Seq_SetStopCmd() etc. (called from Modbus write handler)
 * ========================================================================== */
void Seq_SetStartCmd(void) { s_start_cmd  = 1U; }
void Seq_SetStopCmd(void)  { s_stop_cmd   = 1U; }
void Seq_SetBypassCmd(void){ s_bypass_cmd = 1U; }
void Seq_SetResetCmd(void) { s_reset_cmd  = 1U; }

/* ============================================================================
 * Seq_Step()  –  Called from ISR_CPU2_TIMER0 every 1 ms
 * ========================================================================== */
void Seq_Step(SequencerState_t *state,
              const MeteringData_t *m,
              const Cpu1ToCpu2_t   *cpu1,
              Cpu2ToCpu1_t         *cmd,
              uint32_t             cpu2_fault_flags)
{
    uint32_t local_cpu1_faults = cpu1->fault_flags & CPU1_FAULT_STAGE_LOCAL_MASK;
    uint32_t local_cpu1_faults_ext = cpu1->fault_flags_ext & CPU1_FAULT2_STAGE_LOCAL_MASK;
    uint32_t global_cpu1_faults = cpu1->fault_flags & ~CPU1_FAULT_STAGE_LOCAL_MASK;
    uint32_t global_cpu1_faults_ext = cpu1->fault_flags_ext & ~CPU1_FAULT2_STAGE_LOCAL_MASK;
    uint32_t local_cpu2_faults = cpu2_fault_flags & CPU2_FAULT_STAGE_LOCAL_MASK;
    uint32_t global_cpu2_faults = cpu2_fault_flags & ~CPU2_FAULT_STAGE_LOCAL_MASK;
    uint16_t local_reset_issued = 0U;
    /* cmd_start_rectifier/cmd_stop_rectifier are no longer written here --
     * the rectifier precharge sequencer is local to CPU2 now, driven
     * directly via g_rectseq.enable_req below (see ipc_shared.h). */
    cmd->cmd_start_inverter  = 0U;
    cmd->cmd_stop_inverter   = 0U;
    cmd->cmd_start_bb        = 0U;
    cmd->cmd_stop_bb         = 0U;
    cmd->cmd_stop_dcbal      = 0U;
    cmd->cmd_fault_reset     = 0U;
    cmd->cmd_emergency_stop  = 0U;

    /* Stage-local faults leave the overall UPS sequencer alive, so their
     * reset must be handled outside the SEQ_FAULT case. */
    if(s_reset_cmd && ((local_cpu1_faults != 0UL) ||
                       (local_cpu1_faults_ext != 0UL) ||
                       (local_cpu2_faults != 0UL)) &&
       (global_cpu1_faults == 0UL) &&
       (global_cpu1_faults_ext == 0UL) &&
       (global_cpu2_faults == 0UL) && (*state != SEQ_FAULT))
    {
        s_reset_cmd = 0U;
        ProtLogic_ResetFaults();
        cpu2_fault_flags &= ~CPU2_FAULT_STAGE_LOCAL_MASK;
        local_cpu2_faults = 0UL;
        local_reset_issued = 1U;
        cmd->cmd_fault_reset = 1U;
        g_pending_cmd = 1U;
    }

    /* -----------------------------------------------------------------------
     * Autonomous rectifier + battery-charging policy -- runs every tick,
     * independent of *state (except INIT/FAULT, where everything must stay
     * off) and independent of the start/stop command below, which now only
     * gates the inverter/output. The rectifier keeps the DC bus and battery
     * maintained whenever grid is present -- even before Start is pressed
     * and even after Stop -- and rect_sequencer.c's own WAIT_GRID state
     * naturally holds (harmlessly) until grid is actually present/locked,
     * so no separate grid-presence check is needed here. Buck-boost
     * charging follows the DC bus the same way, excluded only while
     * SEQ_BATT_MODE has it in DISCHARGE mode instead (driven by
     * ApplyCpu2StageState() on CPU1, reacting to that seq_state).
     * -------------------------------------------------------------------- */
    if((*state != SEQ_INIT) && (*state != SEQ_FAULT) &&
       (g_mb_op_mode.open_loop == 0U))
    {
        g_rectseq.enable_req = 1U;
        /* vdc_ref_V is deliberately NOT written here. Rectifier_Init() on
         * CPU1 already seeds a sane boot default (DC_BUS_DEFAULT_REF_V),
         * and the real, Modbus-settable DC bus reference is
         * rect_dc_voltage_ref_V -> Rectifier_ApplyParams() (relayed on
         * every Modbus write via IPC_FLAG_CPU2_PARAM_UPDATE). An earlier
         * version of this block hardcoded cmd->vdc_ref_V = 800.0f every
         * tick here -- that fed the *other*, legacy vdc_ref_V field via
         * ApplyCpu2CommandUpdate()'s Rectifier_SetVdcRef(), continuously
         * overwriting whatever the operator set via Modbus within ~1ms.
         * The sequencer has no business competing with that path. */

        if((*state != SEQ_BATT_MODE) && (g_rectseq.state == RECT_SEQ_RUNNING))
        {
            cmd->cmd_start_bb        = 1U;
            cmd->batt_chg_curr_ref_A = 10.0f;   /* Default charge current */
            cmd->batt_chg_volt_ref_V = 552.0f;  /* CV charge voltage      */
            g_pending_cmd = 1U;
        }
    }
    else
    {
        g_rectseq.enable_req = 0U;
    }

    s_state_timer_ms++;

    SequencerState_t next_state = *state;

    switch(*state)
    {
        /* ---------------------------------------------------------------
         * INIT: Wait for IPC link established (cpu1->tx_count > 0)
         * ------------------------------------------------------------- */
        case SEQ_INIT:
            if(cpu1->tx_count > 0UL)
            {
                next_state = SEQ_IDLE;
                s_state_timer_ms = 0U;
            }
            break;

        /* ---------------------------------------------------------------
         * IDLE: Wait for start command. The rectifier (and buck-boost
         * charging, once the bus is up) may already be running here --
         * the autonomous policy above runs regardless of this state --
         * so by the time Start is pressed, SEQ_RECT_STARTING below may
         * pass through almost immediately.
         * ------------------------------------------------------------- */
        case SEQ_IDLE:
            /* test_mode==1 is an explicit forced bench-start request.  It
             * must produce inverter PWM without requiring a second HMI
             * Start command; all real stage-local and global trips remain
             * active and are enforced below. */
            if(s_start_cmd || (g_mb_inv_user.test_mode == 1U))
            {
                s_start_cmd = 0U;
                next_state = SEQ_RECT_STARTING;
                s_state_timer_ms = 0U;
            }
            break;

        /* ---------------------------------------------------------------
         * RECT_STARTING: Rectifier PWM on, wait for DC bus to charge
         * ------------------------------------------------------------- */
        case SEQ_RECT_STARTING:
            /* rect_sequencer.c closes the SS then main contactor itself,
             * gated on grid lock and the DC bus actually reaching its
             * precharge threshold, then releases rectifier PWM -- its own
             * RECT_SEQ_RUNNING/RECT_SEQ_TRIP state is the authoritative
             * completion signal, not a raw vdc_total_V read here (which
             * could cross DC_BUS_CHARGED_RATIO before the main contactor
             * has even closed). No outer timeout needed here any more --
             * a precharge timeout is now a real, correctly-latched fault
             * inside rect_sequencer.c itself (precharge_fail_latched), so
             * RECT_SEQ_TRIP is guaranteed within its own bounded worst
             * case; this just has to notice it. */
            /* Inverter test mode is an explicit no-power bench path. Treat
             * the DC bus as qualified so the sequence can reach
             * SEQ_INV_STARTING without grid/precharge. CPU1 publishes the
             * matching DC_BUS_OK status qualification in test mode. */
            if((g_mb_inv_user.test_mode == 1U) ||
               ((g_mb_op_mode.open_loop != 0U) &&
                ((cpu1->status_flags & CPU1_STATUS_DC_BUS_OK) != 0UL)) ||
               (g_rectseq.state == RECT_SEQ_RUNNING))
            {
                next_state = SEQ_DC_BUS_OK;
                s_state_timer_ms = 0U;
            }
            break;

        /* ---------------------------------------------------------------
         * DC_BUS_OK: DC bus stable, start inverter
         * ------------------------------------------------------------- */
        case SEQ_DC_BUS_OK:
            if(s_state_timer_ms > 100U)   /* Settle 100ms */
            {
                cmd->cmd_start_inverter = 1U;
                g_pending_cmd = 1U;
                next_state = SEQ_INV_STARTING;
                s_state_timer_ms = 0U;
            }
            break;

        /* ---------------------------------------------------------------
         * INV_STARTING: Inverter on, wait for output voltage to reach ref
         * ------------------------------------------------------------- */
        case SEQ_INV_STARTING:
            /* Test mode bypasses only the voltage qualification. CPU1 must
             * still confirm that the inverter controller/PWM was actually
             * enabled; a local inverter DSAT deliberately holds this state
             * until the fault is reset and the stage can restart. */
            if(((cpu1->status_flags & CPU1_STATUS_INV_RUNNING) != 0UL) &&
               ((g_mb_inv_user.test_mode == 1U) ||
                (m->vout_avg_rms_V >= OUTPUT_VOLT_OK_V)))
            {
                /* Output OK -- BypassTransferStep() (main_cpu1.c) closes the
                 * real output contactor on its own once it sees g_inv.enabled
                 * && output_ok && bypass off; STSW stays open here since this
                 * is a fresh inverter start, not a transfer from bypass.
                 * Battery charging is already running autonomously by now
                 * (the policy above started it as soon as the DC bus came
                 * up, independent of the inverter) -- nothing to start here. */
                next_state = SEQ_NORMAL;
                s_state_timer_ms = 0U;
            }
            else if((g_mb_inv_user.test_mode != 1U) &&
                    ((cpu1->fault_flags & CPU1_FAULT_INV_LOCAL_MASK) == 0UL) &&
                    ((cpu1->fault_flags_ext & CPU1_FAULT2_WOUND_OT_INV) == 0UL) &&
                    ((cpu2_fault_flags & CPU2_FAULT_INV_LOCAL_MASK) == 0UL) &&
                    (s_state_timer_ms > SEQ_INV_START_TIMEOUT_MS))
            {
                next_state = SEQ_FAULT;
                s_state_timer_ms = 0U;
            }
            break;

        /* ---------------------------------------------------------------
         * NORMAL: Full UPS operation
         * Monitor: input voltage, CPU1 faults, battery SOC, bypass cmd
         * ------------------------------------------------------------- */
        case SEQ_NORMAL:
            /* Mains failure detection */
            if((g_mb_inv_user.test_mode != 1U) &&
               (m->vin_avg_rms_V < INPUT_VOLT_LOST_V))
            {
                /* Mains lost – inverter continues from battery. The
                 * rectifier itself keeps enable_req=1 (autonomous policy
                 * above) and simply sits in RECT_SEQ_WAIT_GRID until grid
                 * returns -- this transition is only about the overall
                 * sequencer/inverter side. */
                next_state = SEQ_BATT_MODE;
                s_state_timer_ms = 0U;
            }
            /* Manual bypass request */
            if(s_bypass_cmd)
            {
                s_bypass_cmd = 0U;
                next_state = SEQ_XFER_TO_BYP;
                s_state_timer_ms = 0U;
            }
            /* Battery low warning */
            if((g_mb_inv_user.test_mode != 1U) &&
               (m->batt_soc_pct < BATT_LOW_SOC_PCT) &&
               (m->batt_soc_pct > 0.0f))
            {
                next_state = SEQ_BATT_LOW;
            }
            /* Stop command */
            if(s_stop_cmd)
            {
                s_stop_cmd = 0U;
                next_state = SEQ_SHUTDOWN;
                s_state_timer_ms = 0U;
            }
            break;

        /* ---------------------------------------------------------------
         * BATT_MODE: Running on battery
         * ------------------------------------------------------------- */
        case SEQ_BATT_MODE:
            /* Battery shutdown */
            if(m->batt_soc_pct < BATT_SHUTDOWN_SOC_PCT || m->vbatt_V < 390.0f)
            {
                next_state = SEQ_SHUTDOWN;
                s_state_timer_ms = 0U;
            }
            /* Mains restored -- the rectifier has been trying continuously
             * the whole time (autonomous policy above), so it may already
             * be at RECT_SEQ_RUNNING by now; this just resumes the overall
             * sequencer/inverter side. */
            if(m->vin_avg_rms_V > INPUT_VOLT_PRESENT_V && s_state_timer_ms > 2000U)
            {
                next_state = SEQ_RECT_STARTING;
                s_state_timer_ms = 0U;
            }
            if(s_stop_cmd)        { s_stop_cmd = 0U; next_state = SEQ_SHUTDOWN; }
            break;

        /* ---------------------------------------------------------------
         * BYPASS: On static bypass; inverter may be off
         * ------------------------------------------------------------- */
        case SEQ_BYPASS:
            /* Return to inverter if bypass sync OK and commanded */
            if(!s_bypass_cmd && m->vin_avg_rms_V > INPUT_VOLT_PRESENT_V)
            {
                next_state = SEQ_XFER_TO_INV;
                s_state_timer_ms = 0U;
            }
            break;

        /* ---------------------------------------------------------------
         * XFER_TO_BYP: Transfer from inverter to bypass (sync first)
         * ------------------------------------------------------------- */
        case SEQ_XFER_TO_BYP:
            /* BypassTransferStep() (main_cpu1.c) runs the actual transfer --
             * it reads this sequencer's own seq_state (published below,
             * every call) as its transfer_request condition, and drives the
             * STSW/output-contactor GPIOs itself with proper bus-confirmation
             * and overlap timing. This state only needs to request sync and
             * wait for CPU1 to report it complete (or time out). */
            cmd->bypass_sync_request = 1U;
            /* Wait for CPU1 to signal sync complete */
            if(cpu1->status_flags & CPU1_STATUS_BYPASS_SYNC)
            {
                cmd->bypass_sync_request = 0U;
                next_state = SEQ_BYPASS;
                s_state_timer_ms = 0U;
            }
            else if(s_state_timer_ms > SEQ_XFER_TIMEOUT_MS)
            {
                /* Sync timed out – force transfer anyway */
                next_state = SEQ_BYPASS;
                s_state_timer_ms = 0U;
            }
            break;

        /* ---------------------------------------------------------------
         * XFER_TO_INV: Transfer from bypass to inverter
         * ------------------------------------------------------------- */
        case SEQ_XFER_TO_INV:
            /* Same note as XFER_TO_BYP -- BypassTransferStep() drives the
             * actual retransfer (output contactor + STSW + overlap timing)
             * from this sequencer's seq_state; nothing to do here but
             * request sync and wait. */
            cmd->bypass_sync_request = 1U;
            if(cpu1->status_flags & CPU1_STATUS_BYPASS_SYNC)
            {
                cmd->bypass_sync_request = 0U;
                next_state = SEQ_NORMAL;
                s_state_timer_ms = 0U;
            }
            else if(s_state_timer_ms > SEQ_XFER_TIMEOUT_MS)
            {
                next_state = SEQ_FAULT;
            }
            break;

        /* ---------------------------------------------------------------
         * BATT_LOW: Low battery warning – continue operation, alert HMI
         * ------------------------------------------------------------- */
        case SEQ_BATT_LOW:
            if(m->batt_soc_pct < BATT_SHUTDOWN_SOC_PCT)
            {
                next_state = SEQ_SHUTDOWN;
                s_state_timer_ms = 0U;
            }
            if(m->batt_soc_pct > BATT_LOW_SOC_PCT + 5.0f)
            {
                next_state = SEQ_BATT_MODE;  /* SOC recovered                */
            }
            break;

        /* ---------------------------------------------------------------
         * SHUTDOWN: Controlled shutdown of the inverter/output only.
         * Stop now only gates the inverter -- the rectifier and buck-
         * boost (battery charging) keep running autonomously (policy
         * above), same as they do in SEQ_IDLE. Previously also stopped
         * the rectifier (old Phase 3) and buck-boost (old Phase 4); both
         * removed.
         * ------------------------------------------------------------- */
        case SEQ_SHUTDOWN:
            if(s_state_timer_ms < 1000U)
            {
                /* Phase 1: settle (1 s). Nothing to do here -- the output
                 * contactor opens as part of Inverter_Disable() in Phase 2
                 * below, not ahead of it; a true break-before-stop sequence
                 * would need a dedicated pre-stop IPC step. */
            }
            else if(s_state_timer_ms < 2000U)
            {
                /* Phase 2: Stop inverter -- Inverter_Disable() (CPU1) opens
                 * the output contactor itself. */
                cmd->cmd_stop_inverter = 1U;
                g_pending_cmd = 1U;
            }
            else
            {
                next_state = SEQ_IDLE;
                s_state_timer_ms = 0U;
            }
            break;

        /* ---------------------------------------------------------------
         * FAULT: All stages off; wait for manual reset
         * ------------------------------------------------------------- */
        case SEQ_FAULT:
            /* Prot_TripAll() (CPU1) opens the output contactor and bypass
             * STSW itself on every fault path, including this emergency-
             * stop command; rect_sequencer.c opens the input-side
             * contactors on any latched fault independently (its own
             * fault check at the top of RectSeq_Step(), same as this one).
             * g_rectseq.enable_req is already forced 0 here by the
             * autonomous policy above (its *state==SEQ_FAULT exclusion). */
            cmd->cmd_emergency_stop = 1U;
            g_pending_cmd = 1U;
            /* TEST_MODE mirrors the reference firmware's forced bench-start
             * behavior: a sequencing timeout with no corresponding fault bit
             * must not leave the UPS permanently stuck in FAULT. Auto-recover
             * only when every real CPU1/CPU2 hardware/software fault word is
             * clear. */
            if(s_reset_cmd ||
               (((g_mb_rect_user.test_mode == 1U) ||
                 (g_mb_inv_user.test_mode == 1U)) &&
                (cpu1->fault_flags == 0UL) &&
                (cpu1->fault_flags_ext == 0UL) &&
                (cpu2_fault_flags == 0UL)))
            {
                s_reset_cmd = 0U;
                ProtLogic_ResetFaults();
                cmd->cmd_fault_reset    = 1U;
                cmd->cmd_emergency_stop = 0U;
                g_pending_cmd = 1U;
                /* Direct equivalent of UPS_Rect_P65x's Reset_cmd handler
                 * clearing FW1.Precharge_Fail (sm_rec.c) -- the one place
                 * this latch is allowed to clear. */
                g_rectseq.precharge_fail_latched = 0U;
                next_state = SEQ_IDLE;
                s_state_timer_ms = 0U;
            }
            break;

        default:
            next_state = SEQ_FAULT;
            break;
    }

    /* Re-assert local stops after state actions, which may have requested a
     * start during this tick. Never emit simultaneous start and stop. */
    if((local_reset_issued == 0U) &&
       (((cpu1->fault_flags & CPU1_FAULT_INV_LOCAL_MASK) != 0UL) ||
       ((cpu1->fault_flags_ext & CPU1_FAULT2_WOUND_OT_INV) != 0UL) ||
       ((cpu2_fault_flags & CPU2_FAULT_INV_LOCAL_MASK) != 0UL)))
    {
        cmd->cmd_start_inverter = 0U;
        cmd->cmd_stop_inverter = 1U;
        g_pending_cmd = 1U;
    }
    /* Battery OV/UV is mode-directional in the reference (UPS_Rect_P65x
     * sm_rec.c): the charger trip checks Batt_OV but never Batt_Low_Trip
     * (charging a low battery is the intended behavior), and the booster/
     * discharge trip checks Batt_Low_Trip but never Batt_OV. *state ==
     * SEQ_BATT_MODE is exactly what drives CPU1's g_bb into a discharge
     * mode via ApplyCpu2StageState() (main_cpu1.c), so it doubles here as
     * the charge/discharge selector without any extra IPC field. BB_OT is
     * unconditional either way -- ref's FW1.BB_OT_Trip appears in both the
     * charger (sm_rec.c:368) and booster (sm_rec.c:425) trip conditions. */
    {
        uint32_t bb_batt_irrelevant = (*state == SEQ_BATT_MODE) ?
            CPU2_FAULT_BATT_OV : CPU2_FAULT_BATT_UV;
        if((local_reset_issued == 0U) &&
           (((cpu1->fault_flags & CPU1_FAULT_BB_LOCAL_MASK) != 0UL) ||
           ((cpu1->fault_flags_ext & CPU1_FAULT2_WOUND_OT_BB) != 0UL) ||
           ((cpu2_fault_flags & (CPU2_FAULT_BB_LOCAL_MASK & ~bb_batt_irrelevant)) != 0UL)))
        {
            cmd->cmd_start_bb = 0U;
            cmd->cmd_stop_bb = 1U;
            g_pending_cmd = 1U;
        }
    }
    if((local_reset_issued == 0U) &&
       (((cpu1->fault_flags & CPU1_FAULT_DCBAL_LOCAL_MASK) != 0UL) ||
       ((cpu1->fault_flags_ext & CPU1_FAULT2_WOUND_OT_DCBAL) != 0UL) ||
       ((cpu2_fault_flags & CPU2_FAULT_DCBAL_LOCAL_MASK) != 0UL)))
    {
        cmd->cmd_stop_dcbal = 1U;
        g_pending_cmd = 1U;
    }

    /* Consolidated fault check -- covers both CPU1's hardware faults
     * (relayed via IPC) and CPU2's own independent fault detection
     * (ProtLogic_Step(), ISR_CPU2_TIMER0 -- DC OV/UV, input/output OV/UV,
     * overload, overtemp, battery OV/UV, CPU1-comms-loss), plus a
     * rectifier precharge timeout specifically (RectSeq_Step() sets only
     * g_rectseq.state = RECT_SEQ_TRIP for that case, no fault-flag bit of
     * its own yet -- see Phase 3's planned cmd_fault_code). SEQ_IDLE is
     * no longer excluded: the rectifier (and battery charging) now run
     * autonomously there too (independent of start/stop), so a fault
     * during that background operation is real and must be visible, not
     * silently left showing "IDLE". Applied uniformly to every state
     * except the terminal ones where it's meaningless (already in FAULT,
     * or still establishing the CPU1 IPC link in INIT). */
    if(((global_cpu1_faults || global_cpu1_faults_ext || global_cpu2_faults ||
         ((g_rectseq.state == RECT_SEQ_TRIP) &&
          (g_mb_rect_user.test_mode != 1U) &&
          ((cpu1->fault_flags & CPU1_FAULT_RECT_LOCAL_MASK) == 0UL) &&
          ((cpu2_fault_flags & CPU2_FAULT_RECT_LOCAL_MASK) == 0UL)))) &&
       *state != SEQ_FAULT && *state != SEQ_INIT)
    {
        next_state = SEQ_FAULT;
    }

    /* Publish sequencer state via IPC for CPU1 */
    if(next_state != *state)
    {
        s_state_timer_ms = 0U;
        *state = next_state;
        cmd->seq_state = (uint16_t)next_state;
        /* Signal state change to CPU1 */
        IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_SEQ_STATE);
    }

}
