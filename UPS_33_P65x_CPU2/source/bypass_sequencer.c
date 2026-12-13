/*******************************************************************************
 * bypass_sequencer.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * Static bypass transfer/retransfer orchestration.
 *
 * Ported from CPU1's BypassTransferStep() (main_cpu1.c, see git history) as
 * part of moving all sequencing and slow protection decisions to CPU2.
 * Output contactor (GPIO34) and bypass STSW (GPIO17/48) are CPU2-owned now
 * (gpio_setup_cpu2.c); the wired-AND bus-confirmation feedback pins
 * (GPIO16 = bypass bus status, GPIO33 = output bus status) stay CPU1-
 * configured and are read directly from here with no ownership transfer --
 * GPIO input reads are not core-gated on this device (only writes/mux
 * config are). [Verify this specifically on hardware per the plan's Phase 2
 * verification step -- this was a design assumption, not independently
 * confirmed against the TRM.]
 *
 * The one piece that stays on CPU1: the per-ISR-tick bypass voltage-
 * tracking ramp (g_inv.bypass_vtrack_V), tightly coupled to Inverter_Step()'s
 * per-cycle voltage reference -- see Inverter_BypassTrackStep()
 * (inverter_ctrl.c), gated by the cmd->track_enable level this file drives
 * every tick (consumed in CPU1's ISR_CPUTIMER0, replacing the old direct
 * BypassTransferStep() call there).
 *
 * Stepped every 1 ms by ISR_CPU2_TIMER0, alongside Seq_Step()/RectSeq_Step().
 *
 * Inputs that used to be read directly off CPU1-local state (g_inv, g_cpu1_
 * fault_flags, Cpu1ToCpu2Data.status_flags) are now read off the IPC shadow
 * (cpu1 parameter) instead -- status_flags/fault_flags/fault_flags_ext were
 * already relayed; sync_filt_diff_{u,v,w}_V and bypass_phase_reversed are
 * new relays added for this port (ipc_shared.h). bypass_synced is read via
 * cpu1->status_flags & CPU1_STATUS_BYPASS_SYNC rather than a dedicated
 * field, since that bit already carries it. retransfer_v_diff_V/
 * transfer_delay_ms/retransfer_ovlp_ms are read directly from CPU2's own
 * outgoing Cpu2ToCpu1Data.inv_retransfer_v_diff_V etc. (already populated
 * from Modbus by PublishCpu2ParamsFromModbus() every 10 ms) rather than via
 * a new relay back from CPU1 -- CPU2 already has the source values.
 *
 * Reference: UPS_Inv_P65x check_bypass_transfer_retransfer()
 ******************************************************************************/

#include <string.h>
#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/ipc_shared.h"
#include "../include/ups_metering.h"
#include "../include/modbus_regs.h"

/* Contactor/STSW control macros (active-high: 1 = closed) */
#define OUTPUT_CON_CLOSE()   GPIO_writePin(OUTPUT_CON_GPIO, 1U)
#define OUTPUT_CON_OPEN()    GPIO_writePin(OUTPUT_CON_GPIO, 0U)
#define BYP_STSW_CLOSE()     do { GPIO_writePin(BYP_STSW_GPIO1, 1U); \
                                   GPIO_writePin(BYP_STSW_GPIO2, 1U); } while(0)
#define BYP_STSW_OPEN()      do { GPIO_writePin(BYP_STSW_GPIO1, 0U); \
                                   GPIO_writePin(BYP_STSW_GPIO2, 0U); } while(0)

static uint16_t BypassStswIsOn(void)
{
    return (GPIO_readPin(BYP_STSW_BUS_STATUS_GPIO) != 0U) ? 1U : 0U;
}

static uint16_t OutputContactorIsOn(void)
{
    return (GPIO_readPin(OUTPUT_CON_BUS_STATUS_GPIO) != 0U) ? 1U : 0U;
}

static float Max3F32(float a, float b, float c)
{
    return (a > b) ? ((a > c) ? a : c) : ((b > c) ? b : c);
}

static void SetBypassStsw(StaticSwitchCtrl_t *s, uint16_t on)
{
    if(on) { BYP_STSW_CLOSE(); } else { BYP_STSW_OPEN(); }
    s->bypass_cmd = on ? 1U : 0U;
    s->gpio_cmd   = on ? 1U : 0U;
    s->state      = on ? STSW_STATE_CLOSED : STSW_STATE_OPEN;
}

static void SetOutputContactor(StaticSwitchCtrl_t *s, uint16_t on)
{
    if(on) { OUTPUT_CON_CLOSE(); } else { OUTPUT_CON_OPEN(); }
    s->output_cmd = on ? 1U : 0U;
}

/*============================================================================
 * BypassSeq_Init()
 * Called once from main() before interrupts are enabled, after
 * GPIO_Setup_CPU2() has transferred ownership of GPIO34/17/48 to CPU2.
 *===========================================================================*/
void BypassSeq_Init(StaticSwitchCtrl_t *s)
{
    memset(s, 0, sizeof(*s));
    s->state = STSW_STATE_OPEN;
    OUTPUT_CON_OPEN();
    BYP_STSW_OPEN();
}

/*============================================================================
 * BypassSeq_Step()  –  Called every 1 ms from ISR_CPU2_TIMER0
 *
 * cpu1:      shadow of CPU1's relayed state.
 * cmd:       CPU2->CPU1 command block -- this function sets bypass_sync_
 *            request and track_enable (both level, not one-shot) in it.
 * seq_state: CPU2's own overall sequencer state (g_seq_state), read-only.
 *===========================================================================*/
void BypassSeq_Step(StaticSwitchCtrl_t *s, const Cpu1ToCpu2_t *cpu1,
                     Cpu2ToCpu1_t *cmd, SequencerState_t seq_state)
{
    uint16_t bypass_healthy;
    uint16_t inverter_running;
    uint16_t transfer_request;
    uint16_t release_request;
    uint16_t output_ok;
    uint16_t bypass_synced = ((cpu1->status_flags & CPU1_STATUS_BYPASS_SYNC) != 0UL) ? 1U : 0U;
    float du, dv, dw, max_diff;
    float rdu, rdv, rdw, max_retxfer_diff;
    float retransfer_v_diff_V = cmd->inv_retransfer_v_diff_V;

    /* test_mode==3: grid-tied power export -- there's no "load" to protect
     * via bypass fallback while exporting, so skip transfer/retransfer
     * logic entirely (ref UPS_Inv_P65x's `if(TEST_MODE != 3)
     * check_bypass_transfer_retransfer();`). Read directly from CPU2's own
     * Modbus mirror -- no IPC round trip needed, CPU2 already has it. */
    if(g_mb_inv_user.test_mode == 3U)
    {
        cmd->track_enable = 0U;
        return;
    }

    /* Overall sequencer not running at all (power-up, idle, shutdown, or
     * any latched fault) -- force everything to a known-safe state. This
     * used to be an IPC round trip (CPU1's ApplyCpu2StageState() default
     * branch); now local since the state and the decision live on the
     * same core. */
    if((seq_state == SEQ_INIT) || (seq_state == SEQ_IDLE) ||
       (seq_state == SEQ_SHUTDOWN) || (seq_state == SEQ_FAULT))
    {
        s->bypass_state   = BYPASS_STATE_IDLE;
        s->hold_reason    = BYPASS_HOLD_NONE;
        s->bypass_held    = 0U;
        s->track_enable   = 0U;
        s->transfer_count_ms    = 0U;
        s->retransfer_count_ms  = 0U;
        s->overlap_ms           = 0U;
        s->wait_bus_count_ms    = 0U;
        cmd->track_enable        = 0U;
        cmd->bypass_sync_request = 0U;
        SetBypassStsw(s, 0U);
        SetOutputContactor(s, 0U);
        return;
    }

    du = cpu1->sync_filt_diff_u_V;
    dv = cpu1->sync_filt_diff_v_V;
    dw = cpu1->sync_filt_diff_w_V;
    max_diff = Max3F32(du, dv, dw);

    /* Retransfer check: |Voutput + Vinv| -- a different signal pair from
     * the transfer check above (|Voutput - Vbypass|), matching ref's
     * check_volt_difference() (sm_inv.c:459-474), which computes both
     * independently. Used below to gate BYPASS_STATE_RETRANSFER_TRACK
     * instead of reusing max_diff (the transfer-side diff). */
    rdu = cpu1->sync_retxfer_diff_u_V;
    rdv = cpu1->sync_retxfer_diff_v_V;
    rdw = cpu1->sync_retxfer_diff_w_V;
    max_retxfer_diff = Max3F32(rdu, rdv, rdw);

    s->sync_error_V = max_diff;

    bypass_healthy = ((cpu1->status_flags & CPU1_STATUS_BYP_ON) != 0UL) &&
                      ((cpu1->status_flags & CPU1_STATUS_BYP_UV) == 0UL) &&
                      ((cpu1->status_flags & CPU1_STATUS_BYP_OV) == 0UL) &&
                      ((cpu1->fault_flags & CPU1_FAULT_STSW_OT) == 0UL) &&
                      ((cpu1->fault_flags & CPU1_FAULT_EPO) == 0UL);

    output_ok = ((cpu1->status_flags & CPU1_STATUS_OUT_UV) == 0UL) &&
                ((cpu1->status_flags & CPU1_STATUS_OUT_OV) == 0UL);

    inverter_running = ((cpu1->status_flags & CPU1_STATUS_INV_RUNNING) != 0UL) &&
                       output_ok &&
                       ((cpu1->fault_flags & (CPU1_FAULT_INV_OC |
                                              CPU1_FAULT_INV_OL |
                                              CPU1_FAULT_INV_OT)) == 0UL);

    transfer_request = inverter_running && bypass_healthy &&
                       ((seq_state == SEQ_XFER_TO_BYP) ||
                        (seq_state == SEQ_BYPASS) ||
                        (cmd->cmd_close_stsw != 0U) ||
                        ((cpu1->status_flags & CPU1_STATUS_INV_OL_ALARM) != 0UL));

    release_request = ((seq_state == SEQ_XFER_TO_INV) ||
                       (seq_state == SEQ_NORMAL) ||
                       (cmd->cmd_open_stsw != 0U));

    if((cpu1->fault_flags & (CPU1_FAULT_INV_OC | CPU1_FAULT_INV_OL | CPU1_FAULT_INV_OT)) != 0UL)
    {
        s->bypass_state = BYPASS_STATE_IDLE;
        s->hold_reason = BYPASS_HOLD_NONE;
        s->bypass_held = 0U;
        s->track_enable = 0U;
        s->transfer_count_ms = 0U;
        s->retransfer_count_ms = 0U;
        s->overlap_ms = 0U;
        s->wait_bus_count_ms = 0U;
        cmd->track_enable = 0U;
        cmd->bypass_sync_request = 0U;
        if(bypass_healthy)
        {
            SetBypassStsw(s, 1U);
            SetOutputContactor(s, 0U);
        }
        else
        {
            SetBypassStsw(s, 0U);
        }
        return;
    }

    if(!bypass_healthy)
    {
        s->bypass_state = BYPASS_STATE_IDLE;
        s->hold_reason = BYPASS_HOLD_NONE;
        s->bypass_held = 0U;
        s->track_enable = 0U;
        s->transfer_count_ms = 0U;
        s->retransfer_count_ms = 0U;
        s->overlap_ms = 0U;
        s->wait_bus_count_ms = 0U;
        cmd->track_enable = 0U;
        cmd->bypass_sync_request = 0U;
        SetBypassStsw(s, 0U);
        return;
    }

    /* track_enable is driven below per-state, then published to CPU1 at the
     * end -- Inverter_BypassTrackStep() (CPU1) does the actual ramp. */
    cmd->track_enable = s->track_enable;

    if(bypass_synced && (max_diff <= retransfer_v_diff_V))
    {
        if(s->transfer_count_ms < 0xFFFFU)   { s->transfer_count_ms++; }
    }
    else
    {
        s->transfer_count_ms = 0U;
    }
    if(bypass_synced && (max_retxfer_diff <= retransfer_v_diff_V))
    {
        if(s->retransfer_count_ms < 0xFFFFU) { s->retransfer_count_ms++; }
    }
    else
    {
        s->retransfer_count_ms = 0U;
    }

    switch(s->bypass_state)
    {
        case BYPASS_STATE_IDLE:
            s->track_enable = 0U;
            s->overlap_ms = 0U;
            if(transfer_request)
            {
                s->bypass_state = BYPASS_STATE_TRANSFER_TRACK;
                s->transfer_count_ms = 0U;
                cmd->bypass_sync_request = 1U;
            }
            else if(BypassStswIsOn() && inverter_running && release_request &&
                    !cpu1->bypass_phase_reversed)
            {
                s->bypass_state = BYPASS_STATE_RETRANSFER_TRACK;
                s->retransfer_count_ms = 0U;
                cmd->bypass_sync_request = 1U;
            }
            else if(!BypassStswIsOn() && inverter_running && !OutputContactorIsOn())
            {
                SetOutputContactor(s, 1U);
            }
            break;

        case BYPASS_STATE_TRANSFER_TRACK:
            s->track_enable = 1U;
            cmd->bypass_sync_request = 1U;
            if(!transfer_request)
            {
                s->track_enable = 0U;
                s->bypass_state = BYPASS_STATE_IDLE;
                break;
            }
            if(bypass_synced && (max_diff <= retransfer_v_diff_V) &&
               (s->transfer_count_ms >= cmd->inv_transfer_delay_ms))
            {
                /* Command bypass STSW then wait for wired-AND bus to
                 * confirm all parallel units are ready before opening the
                 * output contactor. */
                SetBypassStsw(s, 1U);
                s->track_enable = 0U;
                s->wait_bus_count_ms = 0U;
                s->bypass_state = BYPASS_STATE_TRANSFER_WAIT_BUS;
            }
            break;

        case BYPASS_STATE_TRANSFER_WAIT_BUS:
            /* Bypass STSW drive is already asserted. Wait for wired-AND bus
             * feedback (GPIO16) to go high, confirming all parallel modules
             * have closed their bypass switches. Timeout handles single-
             * unit or bus-fail scenarios. */
            cmd->bypass_sync_request = 1U;
            if(!transfer_request)
            {
                SetBypassStsw(s, 0U);
                s->bypass_state = BYPASS_STATE_IDLE;
                break;
            }
            s->wait_bus_count_ms++;
            if(BypassStswIsOn() || (s->wait_bus_count_ms >= BYPASS_WAIT_BUS_TIMEOUT_MS))
            {
                SetOutputContactor(s, 0U);
                s->overlap_ms  = 0U;
                s->transfer_ok = 1U;
                s->hold_reason = (cmd->cmd_close_stsw != 0U) ?
                                   BYPASS_HOLD_FORCE : BYPASS_HOLD_OVERLOAD;
                s->bypass_held = (s->hold_reason == BYPASS_HOLD_FORCE) ? 1U : 0U;
                s->bypass_state = BYPASS_STATE_HELD;
            }
            break;

        case BYPASS_STATE_HELD:
            s->track_enable = 0U;
            SetBypassStsw(s, 1U);
            SetOutputContactor(s, 0U);
            if(s->hold_reason == BYPASS_HOLD_FORCE)
            {
                if(release_request && !cpu1->bypass_phase_reversed)
                {
                    s->bypass_held = 0U;
                    s->hold_reason = BYPASS_HOLD_NONE;
                    s->bypass_state = BYPASS_STATE_RETRANSFER_TRACK;
                    s->retransfer_count_ms = 0U;
                    cmd->bypass_sync_request = 1U;
                }
            }
            else if((!transfer_request || release_request) &&
                    !cpu1->bypass_phase_reversed)
            {
                s->hold_reason = BYPASS_HOLD_NONE;
                s->bypass_state = BYPASS_STATE_RETRANSFER_TRACK;
                s->retransfer_count_ms = 0U;
                cmd->bypass_sync_request = 1U;
            }
            break;

        case BYPASS_STATE_RETRANSFER_TRACK:
            if(transfer_request)
            {
                s->bypass_state = BYPASS_STATE_TRANSFER_TRACK;
                s->transfer_count_ms = 0U;
                cmd->bypass_sync_request = 1U;
                break;
            }
            if(cpu1->bypass_phase_reversed)
            {
                /* Bypass phase sequence reversed mid-track -- abort the
                 * retransfer and go back to HELD rather than closing the
                 * output contactor onto a phase-reversed source. */
                s->track_enable = 0U;
                SetOutputContactor(s, 0U);
                s->bypass_state = BYPASS_STATE_HELD;
                break;
            }
            if(!inverter_running)
            {
                s->track_enable = 0U;
                break;
            }
            if(!BypassStswIsOn())
            {
                s->track_enable = 0U;
                s->bypass_state = BYPASS_STATE_IDLE;
                break;
            }
            s->track_enable = 1U;
            cmd->bypass_sync_request = 1U;
            if(bypass_synced && (max_retxfer_diff <= retransfer_v_diff_V) &&
               (s->retransfer_count_ms >= cmd->inv_transfer_delay_ms))
            {
                /* Command output contactor then wait for wired-AND bus to
                 * confirm all parallel modules are ready before opening
                 * the bypass STSW. */
                SetOutputContactor(s, 1U);
                s->overlap_ms = 0U;
                s->wait_bus_count_ms = 0U;
                s->bypass_state = BYPASS_STATE_RETRANSFER_WAIT_BUS;
            }
            break;

        case BYPASS_STATE_RETRANSFER_WAIT_BUS:
            /* Output contactor drive is already asserted. Wait for wired-
             * AND bus feedback (GPIO33) confirming all parallel modules
             * have closed their output contactors. Timeout handles single-
             * unit or bus-fail scenarios. */
            if(transfer_request)
            {
                s->bypass_state = BYPASS_STATE_TRANSFER_TRACK;
                s->transfer_count_ms = 0U;
                cmd->bypass_sync_request = 1U;
                break;
            }
            SetOutputContactor(s, 1U);
            s->wait_bus_count_ms++;
            if(OutputContactorIsOn() || (s->wait_bus_count_ms >= BYPASS_WAIT_BUS_TIMEOUT_MS))
            {
                s->bypass_state = BYPASS_STATE_RETRANSFER_OVERLAP;
            }
            break;

        case BYPASS_STATE_RETRANSFER_OVERLAP:
            if(transfer_request)
            {
                s->bypass_state = BYPASS_STATE_TRANSFER_TRACK;
                s->transfer_count_ms = 0U;
                cmd->bypass_sync_request = 1U;
                break;
            }
            s->track_enable = 1U;
            cmd->bypass_sync_request = 1U;
            SetOutputContactor(s, 1U);
            if(++s->overlap_ms >= cmd->inv_retransfer_ovlp_ms)
            {
                SetBypassStsw(s, 0U);
                s->overlap_ms = 0U;
                s->track_enable = 0U;
                s->bypass_state = BYPASS_STATE_IDLE;
                s->transfer_ok = 1U;
            }
            break;

        default:
            s->bypass_state = BYPASS_STATE_IDLE;
            s->hold_reason = BYPASS_HOLD_NONE;
            s->bypass_held = 0U;
            s->track_enable = 0U;
            s->transfer_count_ms = 0U;
            s->retransfer_count_ms = 0U;
            s->overlap_ms = 0U;
            s->wait_bus_count_ms = 0U;
            break;
    }

    /* Belt-and-suspenders, mirroring a guarantee Inverter_Disable() (CPU1)
     * used to make directly and unconditionally on every inverter stop,
     * independent of this state machine's own state: the output contactor
     * must never be closed while the inverter isn't running. It can no
     * longer write GPIO34 itself (CPU2-owned now); this is the equivalent,
     * applied last so nothing above this point can leave it closed in that
     * case. Not folded into HELD/WAIT_BUS/OVERLAP's own unconditional
     * SetOutputContactor(1) calls -- those only run while a transfer that
     * required inverter_running==true at entry is in progress; this is the
     * catch-all for every other path (plain stop, output fault, etc.). */
    if(!inverter_running && (s->output_cmd != 0U))
    {
        SetOutputContactor(s, 0U);
    }

    cmd->track_enable = s->track_enable;
}
