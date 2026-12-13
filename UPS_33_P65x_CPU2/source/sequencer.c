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
/* SEQ_RECT_START_TIMEOUT_MS removed. SEQ_RECT_STARTING now waits for the
 * measurement-based CPU1 DC_BUS_OK qualification, matching UPS_Inv_P65x;
 * inverter startup is independent of the rectifier sequencer state. */
#define SEQ_XFER_TIMEOUT_MS          500U   /* Transfer must complete in 500ms */
#define SEQ_SHUTDOWN_TIMEOUT_MS     3000U   /* Shutdown sequence 3 s          */

/* Input voltage 'present' threshold */
#define INPUT_VOLT_PRESENT_V        180.0f  /* Phase RMS must exceed this     */
#define INPUT_VOLT_LOST_V           150.0f  /* Below this = mains failed      */
#define OUTPUT_VOLT_OK_V            200.0f  /* Inverter output OK threshold   */
#define BATT_LOW_SOC_PCT            20.0f   /* Battery low alert threshold    */
#define BATT_SHUTDOWN_SOC_PCT        5.0f   /* Battery shutdown threshold     */

static uint32_t s_state_timer_ms = 0U;     /* Time in current state (ms)     */
static SequencerState_t s_previous_state = SEQ_INIT;
static uint16_t s_last_transition_reason = MB_SEQ_REASON_NONE;
static uint32_t s_trip_reason_flags = 0UL; /* HMI_TRIP_REASON_*; reset-cleared */
static uint16_t s_start_cmd      = 0U;     /* Start UPS command from Modbus  */
static uint16_t s_stop_cmd       = 0U;     /* Stop command                   */
static uint16_t s_bypass_cmd     = 0U;     /* Manual bypass command          */
static uint16_t s_reset_cmd      = 0U;     /* Fault reset command            */

extern volatile uint16_t g_pending_cmd;
extern SequencerState_t  g_seq_state;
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
    s_previous_state = SEQ_INIT;
    s_last_transition_reason = MB_SEQ_REASON_NONE;
    s_trip_reason_flags = 0UL;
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

SequencerState_t Seq_GetPreviousState(void) { return s_previous_state; }
uint32_t Seq_GetStateTimeMs(void) { return s_state_timer_ms; }

uint16_t Seq_GetSystemOperatingMode(void)
{
    switch(g_seq_state)
    {
        case SEQ_INIT:          return MB_SYS_MODE_INITIALIZING;
        case SEQ_IDLE:          return MB_SYS_MODE_STANDBY;
        case SEQ_RECT_STARTING:
        case SEQ_DC_BUS_OK:
        case SEQ_INV_STARTING:  return MB_SYS_MODE_STARTING;
        case SEQ_NORMAL:        return MB_SYS_MODE_ONLINE;
        case SEQ_BATT_MODE:     return MB_SYS_MODE_BATTERY;
        case SEQ_BYPASS:        return MB_SYS_MODE_BYPASS;
        case SEQ_XFER_TO_INV:   return MB_SYS_MODE_XFER_TO_INV;
        case SEQ_XFER_TO_BYP:   return MB_SYS_MODE_XFER_TO_BYP;
        case SEQ_BATT_LOW:      return MB_SYS_MODE_BATTERY_LOW;
        case SEQ_SHUTDOWN:      return MB_SYS_MODE_SHUTDOWN;
        case SEQ_FAULT:
        default:                return MB_SYS_MODE_FAULT;
    }
}

uint16_t Seq_GetConfiguredModeFlags(void)
{
    return ((g_mb_op_mode.open_loop != 0U)   ? MB_CFG_MODE_FLAG_OPEN_LOOP   : 0U) |
           ((g_mb_op_mode.stand_alone != 0U) ? MB_CFG_MODE_FLAG_STAND_ALONE : 0U) |
           ((g_mb_op_mode.grid_tied != 0U)   ? MB_CFG_MODE_FLAG_GRID_TIED   : 0U) |
           ((g_mb_op_mode.dg_mode != 0U)     ? MB_CFG_MODE_FLAG_DG          : 0U) |
           ((g_mb_op_mode.di_mode != 0U)     ? MB_CFG_MODE_FLAG_DI          : 0U) |
           ((g_mb_op_mode.smart_di_mode != 0U) ? MB_CFG_MODE_FLAG_SMART_DI  : 0U) |
           ((g_mb_op_mode.dc_balancer != 0U) ? MB_CFG_MODE_FLAG_DC_BALANCER : 0U);
}

uint16_t Seq_GetConfiguredMode(void)
{
    uint16_t flags = Seq_GetConfiguredModeFlags();
    switch(flags)
    {
        case MB_CFG_MODE_FLAG_OPEN_LOOP:   return MB_CFG_MODE_OPEN_LOOP;
        case MB_CFG_MODE_FLAG_STAND_ALONE: return MB_CFG_MODE_STAND_ALONE;
        case MB_CFG_MODE_FLAG_GRID_TIED:   return MB_CFG_MODE_GRID_TIED;
        case MB_CFG_MODE_FLAG_DG:          return MB_CFG_MODE_DG;
        case MB_CFG_MODE_FLAG_DI:          return MB_CFG_MODE_DI;
        case MB_CFG_MODE_FLAG_SMART_DI:    return MB_CFG_MODE_SMART_DI;
        case MB_CFG_MODE_FLAG_DC_BALANCER: return MB_CFG_MODE_DC_BALANCER;
        default:                           return MB_CFG_MODE_INVALID;
    }
}

uint16_t Seq_GetLastTransitionReason(void)
{
    return s_last_transition_reason;
}

uint32_t Seq_GetTripReasonFlags(void)
{
    return s_trip_reason_flags;
}

static uint16_t Seq_ClassifyTransition(SequencerState_t from,
                                       SequencerState_t to,
                                       uint32_t cpu1_status_flags,
                                       uint16_t stop_was_pending)
{
    if((from == SEQ_XFER_TO_INV) && (to == SEQ_FAULT))
        return MB_SEQ_REASON_TRANSFER_TIMEOUT;
    if((from == SEQ_XFER_TO_BYP) && (to == SEQ_BYPASS))
        return ((cpu1_status_flags & CPU1_STATUS_BYPASS_SYNC) != 0UL) ?
               MB_SEQ_REASON_TRANSFER_COMPLETE : MB_SEQ_REASON_TRANSFER_TIMEOUT;
    if(to == SEQ_FAULT) return MB_SEQ_REASON_FAULT;
    if((from == SEQ_INIT) && (to == SEQ_IDLE)) return MB_SEQ_REASON_INIT_COMPLETE;
    if((from == SEQ_IDLE) && (to == SEQ_RECT_STARTING)) return MB_SEQ_REASON_OPERATOR_START;
    if((from == SEQ_RECT_STARTING) && (to == SEQ_DC_BUS_OK)) return MB_SEQ_REASON_RECTIFIER_READY;
    if((from == SEQ_DC_BUS_OK) && (to == SEQ_INV_STARTING)) return MB_SEQ_REASON_DC_BUS_SETTLED;
    if((from == SEQ_INV_STARTING) && (to == SEQ_NORMAL)) return MB_SEQ_REASON_INVERTER_READY;
    if((from == SEQ_NORMAL) && (to == SEQ_BATT_MODE)) return MB_SEQ_REASON_GRID_LOST;
    if((from == SEQ_BATT_MODE) && (to == SEQ_RECT_STARTING)) return MB_SEQ_REASON_GRID_RESTORED;
    if((to == SEQ_XFER_TO_BYP) || (to == SEQ_XFER_TO_INV)) return MB_SEQ_REASON_BYPASS_REQUEST;
    if((from == SEQ_XFER_TO_INV) && (to == SEQ_NORMAL))
    {
        return MB_SEQ_REASON_TRANSFER_COMPLETE;
    }
    if(to == SEQ_BATT_LOW) return MB_SEQ_REASON_BATTERY_LOW;
    if((from == SEQ_BATT_LOW) && (to == SEQ_BATT_MODE)) return MB_SEQ_REASON_BATTERY_RECOVERED;
    if((to == SEQ_SHUTDOWN) &&
       ((from == SEQ_BATT_MODE) || (from == SEQ_BATT_LOW)))
    {
        return (stop_was_pending != 0U) ? MB_SEQ_REASON_OPERATOR_STOP :
                                         MB_SEQ_REASON_BATTERY_CRITICAL;
    }
    if(to == SEQ_SHUTDOWN) return MB_SEQ_REASON_OPERATOR_STOP;
    if((from == SEQ_SHUTDOWN) && (to == SEQ_IDLE)) return MB_SEQ_REASON_SHUTDOWN_COMPLETE;
    if((from == SEQ_FAULT) && (to == SEQ_IDLE)) return MB_SEQ_REASON_FAULT_RESET;
    return MB_SEQ_REASON_UNKNOWN;
}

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
    uint16_t stop_was_pending = s_stop_cmd;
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
                       (local_cpu2_faults != 0UL) ||
                       (cpu1->trip_reason_flags != 0UL) ||
                       (s_trip_reason_flags != 0UL)) &&
       (global_cpu1_faults == 0UL) &&
       (global_cpu1_faults_ext == 0UL) &&
       (global_cpu2_faults == 0UL) && (*state != SEQ_FAULT))
    {
        s_reset_cmd = 0U;
        ProtLogic_ResetFaults();
        cpu2_fault_flags &= ~CPU2_FAULT_STAGE_LOCAL_MASK;
        local_cpu2_faults = 0UL;
        s_trip_reason_flags = 0UL;
        local_reset_issued = 1U;
        cmd->cmd_fault_reset = 1U;
        g_pending_cmd = 1U;
    }

    /* -----------------------------------------------------------------------
     * Autonomous rectifier + battery-stage policy -- runs every tick,
     * independent of *state (except INIT/FAULT, where everything must stay
     * off) and independent of the start/stop command below, which only gates
     * the inverter/output.  Do not gate the rectifier request on
     * g_mb_op_mode.open_loop or on a transient overall-sequencer state: that
     * can clear enable_req for one CPU2 tick and make RectSeq_Step() enter
     * ordinary IDLE even though mains is healthy.  The reference keeps the
     * rectifier state machine alive and checks mains health in every active
     * rectifier state; RectSeq_Step() does the equivalent here (WAIT_GRID,
     * PRECHARGE, and RUNNING).
     *
     * Buck-boost ENABLE is isolated from the rectifier's own precharge
     * state (g_rectseq.state) -- it used to require RECT_SEQ_RUNNING,
     * which meant a rectifier-only fault (e.g. winding OT) left BB
     * disabled too, even with zero BB-local fault bits set. Ref has no
     * such dependency either: Booster_ON is driven purely by DC-bus
     * voltage, never by SW1.REC_ON. Direction (CHARGE vs DISCHARGE) is
     * fully autonomous now (BuckBoost_Step()'s DC-bus hysteresis selector
     * on CPU1), so BB enable only needs to track the same top-level
     * state gate the rectifier uses, not the rectifier's own sequencer
     * state. SEQ_BATT_MODE is still excluded here only to avoid
     * redundantly re-asserting cmd_start_bb every tick during that state
     * -- ApplyCpu2StageState() on CPU1 already enables BB unconditionally
     * for it. */
    if((*state != SEQ_INIT) && (*state != SEQ_FAULT))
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

        if(*state != SEQ_BATT_MODE)
        {
            cmd->cmd_start_bb        = 1U;
            /* Charge setpoints belong to the FRAM/Modbus parameter path.
             * CPU1 selects float/boost voltage from those parameters. */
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
         * RECT_STARTING: Wait for the measured DC bus to be qualified
         * ------------------------------------------------------------- */
        case SEQ_RECT_STARTING:
            /* UPS_Inv_P65x starts the inverter from its DC-bus OK flags and
             * inverter-fault status; it does not require a rectifier-running
             * indication. CPU1 owns the configured DC-OK threshold and only
             * publishes this status after the measured bus is qualified.
             * Fault gating remains authoritative in the common logic below. */
            if((cpu1->status_flags & CPU1_STATUS_DC_BUS_OK) != 0UL)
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
                s_trip_reason_flags |= HMI_TRIP_REASON_XFER_TO_INV_TIMEOUT;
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
                /* RectSeq_Step() ran earlier this tick, so it could not see
                 * the cleared latch and remains in RECT_SEQ_TRIP.  Explicitly
                 * re-arm the rectifier here; recovery must return through
                 * mains qualification, never depend on a later stale TRIP /
                 * IDLE interaction. */
                g_rectseq.state        = RECT_SEQ_WAIT_GRID;
                g_rectseq.timer_ms     = 0UL;
                g_rectseq.grid_ok_ms   = 0UL;
                g_rectseq.prechg_ok    = 0U;
                g_rectseq.ss_con_cmd   = 1U;
                g_rectseq.main_con_cmd = 1U;
                g_rectseq.enable_req   = 1U;
                s_trip_reason_flags = 0UL;
                next_state = SEQ_IDLE;
                s_state_timer_ms = 0U;
            }
            break;

        default:
            s_trip_reason_flags |= HMI_TRIP_REASON_SEQ_INVALID_STATE;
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
     * discharge trip checks Batt_Low_Trip but never Batt_OV. g_bb's actual
     * charge/discharge direction is now selected locally on CPU1 from the
     * DC-bus hysteresis (BuckBoost_Step()'s automatic selector), not from
     * *state == SEQ_BATT_MODE -- so the real mode is read back here via
     * CPU1_STATUS_BB_DISCHARGE_MODE, a live (non-current-gated) mirror of
     * g_bb.mode published in cpu1->status_flags. BB_OT is unconditional
     * either way -- ref's FW1.BB_OT_Trip appears in both the charger
     * (sm_rec.c:368) and booster (sm_rec.c:425) trip conditions. */
    {
        uint32_t bb_batt_irrelevant =
            ((cpu1->status_flags & CPU1_STATUS_BB_DISCHARGE_MODE) != 0UL) ?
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
        if(g_rectseq.precharge_fail_latched != 0U)
        {
            s_trip_reason_flags |= HMI_TRIP_REASON_RECT_PRECHARGE;
        }
        next_state = SEQ_FAULT;
    }

    /* Publish sequencer state via IPC for CPU1 */
    if(next_state != *state)
    {
        s_last_transition_reason = Seq_ClassifyTransition(*state, next_state,
                                                          cpu1->status_flags,
                                                          stop_was_pending);
        s_previous_state = *state;
        s_state_timer_ms = 0U;
        *state = next_state;
        cmd->seq_state = (uint16_t)next_state;
        /* Signal state change to CPU1 */
        IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_SEQ_STATE);
    }

}
