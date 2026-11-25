/*******************************************************************************
 * sequencer.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * UPS Sequencer State Machine.
 *
 * States:
 *   SEQ_INIT          Power-on; wait for CPU1 IPC handshake
 *   SEQ_IDLE          All power stages off; awaiting start command
 *   SEQ_RECT_STARTING Rectifier enabled; wait for DC bus to charge
 *   SEQ_DC_BUS_OK     DC bus at reference; ready to start inverter
 *   SEQ_INV_STARTING  Inverter enabled; voltage ramp to reference
 *   SEQ_NORMAL        Full UPS operation (inverter on output, battery float)
 *   SEQ_BATT_MODE     Mains failed; inverter running from battery
 *   SEQ_BYPASS        On static bypass (inverter off or in fault)
 *   SEQ_XFER_TO_INV   Transferring from bypass back to inverter (sync required)
 *   SEQ_XFER_TO_BYP   Transferring from inverter to bypass
 *   SEQ_BATT_LOW      Battery near shutdown threshold; send alert
 *   SEQ_SHUTDOWN      Controlled shutdown (inverter ramp-down, open contactor)
 *   SEQ_FAULT         Hard fault; all stages off; wait for manual reset
 *
 * Called from ISR_CPU2_TIMER0 every 1 ms.
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/ups_metering.h"
#include "../include/ipc_shared.h"
#include <string.h>

/* State names for Modbus/HMI */
const char * const SEQ_STATE_NAMES[SEQ_NUM_STATES] = {
    "INIT", "IDLE", "RECT_STARTING", "DC_BUS_OK", "INV_STARTING",
    "NORMAL", "BATT_MODE", "BYPASS", "XFER_TO_INV", "XFER_TO_BYP",
    "BATT_LOW", "SHUTDOWN", "FAULT"
};

/* Timeout counters (in 1ms ticks) */
#define SEQ_RECT_START_TIMEOUT_MS   5000U   /* DC bus must charge in 5 s      */
#define SEQ_INV_START_TIMEOUT_MS    2000U   /* Inverter must start in 2 s     */
#define SEQ_XFER_TIMEOUT_MS          500U   /* Transfer must complete in 500ms */
#define SEQ_SHUTDOWN_TIMEOUT_MS     3000U   /* Shutdown sequence 3 s          */

/* DC bus 'charged' threshold: 95% of reference */
#define DC_BUS_CHARGED_RATIO        0.95f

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

/* GPIO helpers for contactors (CPU1 owns these GPIOs; CPU2 must IPC command) */
/* These direct GPIO calls are valid only if CPU2 takes ownership; else use IPC */
static inline void InputContactor_Close(void)   { GPIO_writePin(86U, 1U); }
static inline void InputContactor_Open(void)    { GPIO_writePin(86U, 0U); }
static inline void OutputContactor_Close(void)  { GPIO_writePin(62U, 1U); }
static inline void OutputContactor_Open(void)   { GPIO_writePin(62U, 0U); }
static inline void STSW_Close(void)             { GPIO_writePin(48U, 1U); }
static inline void STSW_Open(void)              { GPIO_writePin(48U, 0U); }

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
              Cpu2ToCpu1_t         *cmd)
{
    cmd->cmd_start_inverter  = 0U;
    cmd->cmd_stop_inverter   = 0U;
    cmd->cmd_start_rectifier = 0U;
    cmd->cmd_stop_rectifier  = 0U;
    cmd->cmd_start_bb        = 0U;
    cmd->cmd_stop_bb         = 0U;
    cmd->cmd_fault_reset     = 0U;
    cmd->cmd_emergency_stop  = 0U;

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
         * IDLE: Wait for start command
         * ------------------------------------------------------------- */
        case SEQ_IDLE:
            if(s_start_cmd)
            {
                s_start_cmd = 0U;
                /* Open all contactors, then enable rectifier */
                InputContactor_Open();
                OutputContactor_Open();
                STSW_Open();
                /* Command CPU1 to start rectifier */
                cmd->cmd_start_rectifier = 1U;
                cmd->vdc_ref_V           = 800.0f;   /* Default reference     */
                g_pending_cmd = 1U;
                next_state = SEQ_RECT_STARTING;
                s_state_timer_ms = 0U;
            }
            break;

        /* ---------------------------------------------------------------
         * RECT_STARTING: Rectifier PWM on, wait for DC bus to charge
         * ------------------------------------------------------------- */
        case SEQ_RECT_STARTING:
            if(s_state_timer_ms > 200U)   /* Wait 200ms before closing input contactor */
            {
                InputContactor_Close();
            }
            if(m->vdc_total_V >= cmd->vdc_ref_V * DC_BUS_CHARGED_RATIO)
            {
                next_state = SEQ_DC_BUS_OK;
                s_state_timer_ms = 0U;
            }
            else if(s_state_timer_ms > SEQ_RECT_START_TIMEOUT_MS)
            {
                /* DC bus not charged in time – fault */
                next_state = SEQ_FAULT;
                s_state_timer_ms = 0U;
            }
            /* Fault from CPU1 */
            if(cpu1->fault_flags || cpu1->fault_flags_ext)
            {
                next_state = SEQ_FAULT;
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
            if(m->vout_avg_rms_V >= OUTPUT_VOLT_OK_V)
            {
                /* Output OK – close output contactor and switch to output   */
                OutputContactor_Close();
                STSW_Close();
                /* Start battery charger */
                cmd->cmd_start_bb            = 1U;
                cmd->batt_chg_curr_ref_A     = 10.0f;   /* Default charge current */
                cmd->batt_chg_volt_ref_V     = 552.0f;  /* CV charge voltage      */
                g_pending_cmd = 1U;
                next_state = SEQ_NORMAL;
                s_state_timer_ms = 0U;
            }
            else if(s_state_timer_ms > SEQ_INV_START_TIMEOUT_MS)
            {
                next_state = SEQ_FAULT;
                s_state_timer_ms = 0U;
            }
            if(cpu1->fault_flags || cpu1->fault_flags_ext) { next_state = SEQ_FAULT; }
            break;

        /* ---------------------------------------------------------------
         * NORMAL: Full UPS operation
         * Monitor: input voltage, CPU1 faults, battery SOC, bypass cmd
         * ------------------------------------------------------------- */
        case SEQ_NORMAL:
            /* Mains failure detection */
            if(m->vin_avg_rms_V < INPUT_VOLT_LOST_V)
            {
                /* Mains lost – inverter continues from battery */
                cmd->cmd_stop_rectifier = 1U;
                g_pending_cmd = 1U;
                next_state = SEQ_BATT_MODE;
                s_state_timer_ms = 0U;
            }
            /* CPU1 hardware fault */
            if(cpu1->fault_flags || cpu1->fault_flags_ext)
            {
                next_state = SEQ_FAULT;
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
            if(m->batt_soc_pct < BATT_LOW_SOC_PCT && m->batt_soc_pct > 0.0f)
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
            /* Mains restored */
            if(m->vin_avg_rms_V > INPUT_VOLT_PRESENT_V && s_state_timer_ms > 2000U)
            {
                cmd->cmd_start_rectifier = 1U;
                g_pending_cmd = 1U;
                next_state = SEQ_RECT_STARTING;
                s_state_timer_ms = 0U;
            }
            if(cpu1->fault_flags || cpu1->fault_flags_ext) { next_state = SEQ_FAULT; }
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
            cmd->bypass_sync_request = 1U;
            /* Wait for CPU1 to signal sync complete */
            if(cpu1->status_flags & CPU1_STATUS_BYPASS_SYNC)
            {
                STSW_Open();       /* Open inverter static switch            */
                /* TODO: close bypass static switch (if separate GPIO)        */
                cmd->bypass_sync_request = 0U;
                next_state = SEQ_BYPASS;
                s_state_timer_ms = 0U;
            }
            else if(s_state_timer_ms > SEQ_XFER_TIMEOUT_MS)
            {
                /* Sync timed out – force transfer anyway */
                STSW_Open();
                next_state = SEQ_BYPASS;
                s_state_timer_ms = 0U;
            }
            break;

        /* ---------------------------------------------------------------
         * XFER_TO_INV: Transfer from bypass to inverter
         * ------------------------------------------------------------- */
        case SEQ_XFER_TO_INV:
            cmd->bypass_sync_request = 1U;
            if(cpu1->status_flags & CPU1_STATUS_BYPASS_SYNC)
            {
                STSW_Close();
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
            if(cpu1->fault_flags || cpu1->fault_flags_ext) { next_state = SEQ_FAULT; }
            break;

        /* ---------------------------------------------------------------
         * SHUTDOWN: Controlled shutdown sequence
         * ------------------------------------------------------------- */
        case SEQ_SHUTDOWN:
            if(s_state_timer_ms < 1000U)
            {
                /* Phase 1: Open output contactor (disconnect load)          */
                OutputContactor_Open();
                STSW_Open();
            }
            else if(s_state_timer_ms < 2000U)
            {
                /* Phase 2: Stop inverter                                    */
                cmd->cmd_stop_inverter = 1U;
                g_pending_cmd = 1U;
            }
            else if(s_state_timer_ms < 3000U)
            {
                /* Phase 3: Stop rectifier                                   */
                cmd->cmd_stop_rectifier = 1U;
                InputContactor_Open();
                g_pending_cmd = 1U;
            }
            else
            {
                /* Phase 4: Stop buck-boost                                  */
                cmd->cmd_stop_bb = 1U;
                g_pending_cmd = 1U;
                next_state = SEQ_IDLE;
                s_state_timer_ms = 0U;
            }
            break;

        /* ---------------------------------------------------------------
         * FAULT: All stages off; wait for manual reset
         * ------------------------------------------------------------- */
        case SEQ_FAULT:
            cmd->cmd_emergency_stop = 1U;
            g_pending_cmd = 1U;
            OutputContactor_Open();
            InputContactor_Open();
            STSW_Open();
            if(s_reset_cmd)
            {
                s_reset_cmd = 0U;
                cmd->cmd_fault_reset    = 1U;
                cmd->cmd_emergency_stop = 0U;
                g_pending_cmd = 1U;
                next_state = SEQ_IDLE;
                s_state_timer_ms = 0U;
            }
            break;

        default:
            next_state = SEQ_FAULT;
            break;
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
