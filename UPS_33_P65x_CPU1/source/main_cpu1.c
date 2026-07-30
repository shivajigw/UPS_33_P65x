/*******************************************************************************
 * main_cpu1.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * Rectifier / Inverter / Buck-Boost / DC-Balancer Control
 *
 * Execution model:
 * ─────────────────────────────────────────────────────────────────────────────
 *  CLA Task 1  (2×Fsw, ~16 kHz @ 8 kHz default)
 *      Triggered by ADCA INT1 (ADCA SOC0 complete, driven by EPWM1 SOCA at
 *      CTR=0 AND CTR=PRD via ETSOCAMIX for double-update sampling).
 *      Steps: read ADC → fast DC OV check → CPU1/CPU2 heartbeat watchdog.
 *
 *  CPU ISR_EPWM1  (Fsw = 8 kHz default)
 *      Triggered by EPWM1 ET at CTR=PRD.
 *      Steps: read CLA results → rectifier current loop → PWM duty update
 *             (EPWM1-5, EPWM14 for rectifier R/Y/B phases).
 *
 *  CPU ISR_EPWM1  (2×Fsw, variable — 10–20 kHz for Fsw 5–10 kHz)
 *      Fires at CTR=0 AND CTR=PRD (ETINTMIX) for double-update symmetry.
 *      Even calls (CTR=PRD): rectifier step + ADALINE + DC bus read.
 *      All calls: inverter step + ADALINE + DC balancer + protection checks.
 *      p->Ts is updated from EPWM8 period register each call.
 *
 *  CPU ISR_CPUTIMER0  (1 ms)
 *      Steps: DSAT poll →
 *             temperature MUX scan → fan speed update → IPC publish to CPU2 →
 *             CPU2 command receive → heartbeat counter increment.
 *      Note: Rectifier DC bus outer loop (Rectifier_VdcStep) runs at Fsw
 *            inside ISR_EPWM1, not here.
 * ─────────────────────────────────────────────────────────────────────────────
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/cla_shared.h"
#include "../include/ipc_shared.h"
#include "../include/ups_control.h"
#include <string.h>

/*============================================================================
 * LINKER SYMBOL DECLARATIONS  (defined in F28P65x_UPS33_CPU1.cmd)
 *===========================================================================*/
extern uint16_t RamfuncsLoadStart;
extern uint16_t RamfuncsLoadSize;
extern uint16_t RamfuncsRunStart;
extern uint16_t Cla1ProgLoadStart;
extern uint16_t Cla1ProgLoadSize;
extern uint16_t Cla1ProgRunStart;
extern uint16_t Cla1ConstLoadStart;
extern uint16_t Cla1ConstLoadSize;
extern uint16_t Cla1ConstRunStart;

/*============================================================================
 * CLA TASK ENTRY POINTS  (defined in cla_tasks.cla)
 *===========================================================================*/
extern void Cla1Task1(void);
extern void Cla1Task8(void);

/*============================================================================
 * ISR RAMFUNC PRAGMAS  (hot-path code runs from RAMD0)
 *===========================================================================*/
#pragma CODE_SECTION(ISR_EPWM1,      ".TI.ramfunc")
#pragma CODE_SECTION(ISR_CPUTIMER0,  ".TI.ramfunc")

/*============================================================================
 * MESSAGE-RAM STRUCTURES  (shared with CLA / CPU2)
 *===========================================================================*/
#pragma DATA_SECTION(CpuToClaData,      "CpuToClaMsg")
volatile CpuToCla_t  CpuToClaData;

#pragma DATA_SECTION(ClaToCpuData,      "ClaToCpuMsg")
volatile ClaToCpu_t  ClaToCpuData;

#pragma DATA_SECTION(Cpu1ToCpu2Data,    "MSGRAM_CPU1_TO_CPU2")
volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;

#pragma DATA_SECTION(Cpu2ToCpu1Data,    "MSGRAM_CPU2_TO_CPU1")
volatile Cpu2ToCpu1_t Cpu2ToCpu1Data;

/*============================================================================
 * ADC SHADOW  (written by CLA Task1 each 2×Fsw tick)
 *===========================================================================*/
#pragma DATA_SECTION(g_adc_shadow, ".adc_data")
CpuAdcShadow_t g_adc_shadow;

/*============================================================================
 * CONTROL OBJECTS
 *===========================================================================*/
#pragma DATA_SECTION(g_rect,   ".rect_ctrl")
RectifierCtrl_t  g_rect;

#pragma DATA_SECTION(g_inv,    ".inv_ctrl")
InverterCtrl_t   g_inv;

#pragma DATA_SECTION(g_bb,     ".bb_ctrl")
BuckBoostCtrl_t  g_bb;

#pragma DATA_SECTION(g_dcbal,  ".dcbal_ctrl")
DcBalancerCtrl_t g_dcbal;

#pragma DATA_SECTION(g_stsw,   ".prot_data")
StaticSwitchCtrl_t g_stsw;

#pragma DATA_SECTION(g_fan,    ".fan_data")
FanCtrl_t g_fan;

#pragma DATA_SECTION(g_rectseq, ".rect_ctrl")
RectSeqCtrl_t g_rectseq;

/*============================================================================
 * DIAGNOSTIC GLOBALS
 *===========================================================================*/
volatile uint16_t g_fault_pievect      = 0U;
volatile uint32_t g_cpu1_fault_flags   = 0UL;
volatile uint16_t g_cbc_trip_count     = 0U;
volatile uint16_t g_dc_ov_slow_count   = 0U;

/* ISR execution time benchmarks (CPUTIMER2, 1 µs/tick, down-counter) */
volatile uint32_t g_isr_epwm1_us       = 0UL;
volatile uint32_t g_isr_timer0_us      = 0UL;
volatile uint32_t g_isr_epwm1_max_us   = 0UL;
volatile uint32_t g_isr_timer0_max_us  = 0UL;

/*============================================================================
 * DEFAULT ISR  – catches unregistered PIE interrupts
 *===========================================================================*/
__interrupt void UPS_defaultISR(void)
{
    g_fault_pievect = HWREGH(PIECTRL_BASE + PIE_O_CTRL) & 0xFFFEU;
#ifndef NDEBUG
    ESTOP0;
    for(;;) {}
#else
    SysCtl_resetDevice();
#endif
}

void __error__(const char *filename, uint32_t line)
{
    (void)filename;
    (void)line;
#ifndef NDEBUG
    ESTOP0;
    for(;;) {}
#else
    SysCtl_resetDevice();
#endif
}

void Device_init(void)
{
    SysCtl_disableWatchdog();
    SysCtl_setClock(DEVICE_SETCLOCK_CFG);
    SysCtl_setLowSpeedClock(SYSCTL_LSPCLK_PRESCALE_4);
}

void Device_initGPIO(void)
{
    /* GPIO_Setup() performs the project-specific mux and pad configuration. */
}

typedef enum
{
    CPU2_SEQ_INIT          = 0U,
    CPU2_SEQ_IDLE          = 1U,
    CPU2_SEQ_RECT_STARTING = 2U,
    CPU2_SEQ_DC_BUS_OK     = 3U,
    CPU2_SEQ_INV_STARTING  = 4U,
    CPU2_SEQ_NORMAL        = 5U,
    CPU2_SEQ_BATT_MODE     = 6U,
    CPU2_SEQ_BYPASS        = 7U,
    CPU2_SEQ_XFER_TO_INV   = 8U,
    CPU2_SEQ_XFER_TO_BYP   = 9U,
    CPU2_SEQ_BATT_LOW      = 10U,
    CPU2_SEQ_SHUTDOWN      = 11U,
    CPU2_SEQ_FAULT         = 12U
} Cpu2SeqState_t;

static uint16_t s_cpu1_to_cpu2_hb_divider = 0U;
static uint16_t s_cpu2_hb_miss_ms         = 0U;

static uint16_t BypassStswIsOn(void)
{
    return (GPIO_readPin(16U) != 0U) ? 1U : 0U;
}

static uint16_t OutputContactorIsOn(void)
{
    return (GPIO_readPin(33U) != 0U) ? 1U : 0U;
}

static void SetBypassStsw(uint16_t on)
{
    GPIO_writePin(17U, on ? 1U : 0U);
    GPIO_writePin(48U, on ? 1U : 0U);
    g_stsw.bypass_cmd = on ? 1U : 0U;
    g_stsw.gpio_cmd   = on ? 1U : 0U;
    g_stsw.state      = on ? STSW_STATE_CLOSED : STSW_STATE_OPEN;
}

static void SetOutputContactor(uint16_t on)
{
    GPIO_writePin(34U, on ? 1U : 0U);
    g_stsw.output_cmd = on ? 1U : 0U;
}

static float AbsF32(float x)
{
    return (x < 0.0f) ? -x : x;
}

static float Max3F32(float a, float b, float c)
{
    return (a > b) ? ((a > c) ? a : c) : ((b > c) ? b : c);
}

static void BypassTransferStep(void)
{
    uint16_t bypass_healthy;
    uint16_t inverter_running;
    uint16_t transfer_request;
    uint16_t release_request;
    uint16_t output_ok;
    float du;
    float dv;
    float dw;
    float max_diff;
    float track_step_V = 0.5f;
    float track_limit_V = 0.10f * g_inv.vout_ref_amp_V;

    du = AbsF32(g_inv.vout_peak_u_V - g_inv.vbyp_peak_r_V) * 0.70710678f;
    dv = AbsF32(g_inv.vout_peak_v_V - g_inv.vbyp_peak_y_V) * 0.70710678f;
    dw = AbsF32(g_inv.vout_peak_w_V - g_inv.vbyp_peak_b_V) * 0.70710678f;
    max_diff = Max3F32(du, dv, dw);

    g_stsw.sync_error_V   = max_diff;
    g_stsw.sync_error_rad = g_inv.sync_error_rad;

    bypass_healthy = ((Cpu1ToCpu2Data.status_flags & CPU1_STATUS_BYP_ON) != 0UL) &&
                     ((Cpu1ToCpu2Data.status_flags & CPU1_STATUS_BYP_UV) == 0UL) &&
                     ((Cpu1ToCpu2Data.status_flags & CPU1_STATUS_BYP_OV) == 0UL) &&
                     ((g_cpu1_fault_flags & CPU1_FAULT_STSW_OT) == 0UL) &&
                     ((g_cpu1_fault_flags & CPU1_FAULT_EPO) == 0UL);

    output_ok = ((Cpu1ToCpu2Data.status_flags & CPU1_STATUS_OUT_UV) == 0UL) &&
                ((Cpu1ToCpu2Data.status_flags & CPU1_STATUS_OUT_OV) == 0UL);

    inverter_running = g_inv.enabled && output_ok &&
                       ((g_cpu1_fault_flags & (CPU1_FAULT_INV_OC |
                                               CPU1_FAULT_INV_OL |
                                               CPU1_FAULT_INV_OT)) == 0UL);

    transfer_request = inverter_running && bypass_healthy &&
                       (((Cpu2SeqState_t)Cpu2ToCpu1Data.seq_state == CPU2_SEQ_XFER_TO_BYP) ||
                        ((Cpu2SeqState_t)Cpu2ToCpu1Data.seq_state == CPU2_SEQ_BYPASS) ||
                        (Cpu2ToCpu1Data.cmd_close_stsw != 0U) ||
                        ((Cpu1ToCpu2Data.status_flags & CPU1_STATUS_INV_OL_ALARM) != 0UL));

    release_request = (((Cpu2SeqState_t)Cpu2ToCpu1Data.seq_state == CPU2_SEQ_XFER_TO_INV) ||
                       ((Cpu2SeqState_t)Cpu2ToCpu1Data.seq_state == CPU2_SEQ_NORMAL) ||
                       (Cpu2ToCpu1Data.cmd_open_stsw != 0U));

    if((g_cpu1_fault_flags & (CPU1_FAULT_INV_OC | CPU1_FAULT_INV_OL | CPU1_FAULT_INV_OT)) != 0UL)
    {
        g_stsw.bypass_state = BYPASS_STATE_IDLE;
        g_stsw.hold_reason = BYPASS_HOLD_NONE;
        g_stsw.bypass_held = 0U;
        g_stsw.track_enable = 0U;
        g_stsw.transfer_count_ms = 0U;
        g_stsw.retransfer_count_ms = 0U;
        g_stsw.overlap_ms = 0U;
        g_inv.bypass_vtrack_V = 0.0f;
        g_inv.bypass_sync_req = 0U;
        if(bypass_healthy)
        {
            SetBypassStsw(1U);
            SetOutputContactor(0U);
        }
        else
        {
            SetBypassStsw(0U);
        }
        return;
    }

    if(!bypass_healthy)
    {
        g_stsw.bypass_state = BYPASS_STATE_IDLE;
        g_stsw.hold_reason = BYPASS_HOLD_NONE;
        g_stsw.bypass_held = 0U;
        g_stsw.track_enable = 0U;
        g_stsw.transfer_count_ms = 0U;
        g_stsw.retransfer_count_ms = 0U;
        g_stsw.overlap_ms = 0U;
        g_inv.bypass_vtrack_V = 0.0f;
        g_inv.bypass_sync_req = 0U;
        SetBypassStsw(0U);
        return;
    }

    if(g_stsw.track_enable)
    {
        float signed_diff = ((g_inv.vout_peak_u_V - g_inv.vbyp_peak_r_V) +
                             (g_inv.vout_peak_v_V - g_inv.vbyp_peak_y_V) +
                             (g_inv.vout_peak_w_V - g_inv.vbyp_peak_b_V)) / 3.0f;
        if(signed_diff < 0.0f)
        {
            g_inv.bypass_vtrack_V += track_step_V;
        }
        else
        {
            g_inv.bypass_vtrack_V -= track_step_V;
        }
        if(g_inv.bypass_vtrack_V > track_limit_V)  { g_inv.bypass_vtrack_V = track_limit_V; }
        if(g_inv.bypass_vtrack_V < -track_limit_V) { g_inv.bypass_vtrack_V = -track_limit_V; }
    }
    else
    {
        if(g_inv.bypass_vtrack_V > track_step_V)         { g_inv.bypass_vtrack_V -= track_step_V; }
        else if(g_inv.bypass_vtrack_V < -track_step_V)   { g_inv.bypass_vtrack_V += track_step_V; }
        else                                             { g_inv.bypass_vtrack_V = 0.0f; }
    }

    if(g_inv.bypass_synced && (max_diff <= g_inv.retransfer_v_diff_V))
    {
        if(g_stsw.transfer_count_ms < 0xFFFFU)   { g_stsw.transfer_count_ms++; }
        if(g_stsw.retransfer_count_ms < 0xFFFFU) { g_stsw.retransfer_count_ms++; }
    }
    else
    {
        g_stsw.transfer_count_ms = 0U;
        g_stsw.retransfer_count_ms = 0U;
    }

    switch(g_stsw.bypass_state)
    {
        case BYPASS_STATE_IDLE:
            g_stsw.track_enable = 0U;
            g_stsw.overlap_ms = 0U;
            if(transfer_request)
            {
                g_stsw.bypass_state = BYPASS_STATE_TRANSFER_TRACK;
                g_stsw.transfer_count_ms = 0U;
                Inverter_RequestBypassSync(&g_inv);
            }
            else if(BypassStswIsOn() && inverter_running && release_request)
            {
                g_stsw.bypass_state = BYPASS_STATE_RETRANSFER_TRACK;
                g_stsw.retransfer_count_ms = 0U;
                Inverter_RequestBypassSync(&g_inv);
            }
            else if(!BypassStswIsOn() && inverter_running && !OutputContactorIsOn())
            {
                SetOutputContactor(1U);
            }
            break;

        case BYPASS_STATE_TRANSFER_TRACK:
            g_stsw.track_enable = 1U;
            g_inv.bypass_sync_req = 1U;
            if(!transfer_request)
            {
                g_stsw.track_enable = 0U;
                g_stsw.bypass_state = BYPASS_STATE_IDLE;
                break;
            }
            if(g_inv.bypass_synced && (max_diff <= g_inv.retransfer_v_diff_V) &&
               (g_stsw.transfer_count_ms >= g_inv.transfer_delay_ms))
            {
                SetBypassStsw(1U);
                SetOutputContactor(0U);
                g_stsw.track_enable = 0U;
                g_stsw.overlap_ms = 0U;
                g_stsw.transfer_ok = 1U;
                g_stsw.hold_reason = (Cpu2ToCpu1Data.cmd_close_stsw != 0U) ?
                                      BYPASS_HOLD_FORCE : BYPASS_HOLD_OVERLOAD;
                g_stsw.bypass_held = (g_stsw.hold_reason == BYPASS_HOLD_FORCE) ? 1U : 0U;
                g_stsw.bypass_state = BYPASS_STATE_HELD;
            }
            break;

        case BYPASS_STATE_HELD:
            g_stsw.track_enable = 0U;
            SetBypassStsw(1U);
            SetOutputContactor(0U);
            if(g_stsw.hold_reason == BYPASS_HOLD_FORCE)
            {
                if(release_request)
                {
                    g_stsw.bypass_held = 0U;
                    g_stsw.hold_reason = BYPASS_HOLD_NONE;
                    g_stsw.bypass_state = BYPASS_STATE_RETRANSFER_TRACK;
                    g_stsw.retransfer_count_ms = 0U;
                    Inverter_RequestBypassSync(&g_inv);
                }
            }
            else if(!transfer_request || release_request)
            {
                g_stsw.hold_reason = BYPASS_HOLD_NONE;
                g_stsw.bypass_state = BYPASS_STATE_RETRANSFER_TRACK;
                g_stsw.retransfer_count_ms = 0U;
                Inverter_RequestBypassSync(&g_inv);
            }
            break;

        case BYPASS_STATE_RETRANSFER_TRACK:
            if(transfer_request)
            {
                g_stsw.bypass_state = BYPASS_STATE_TRANSFER_TRACK;
                g_stsw.transfer_count_ms = 0U;
                Inverter_RequestBypassSync(&g_inv);
                break;
            }
            if(!inverter_running)
            {
                g_stsw.track_enable = 0U;
                break;
            }
            if(!BypassStswIsOn())
            {
                g_stsw.track_enable = 0U;
                g_stsw.bypass_state = BYPASS_STATE_IDLE;
                break;
            }
            g_stsw.track_enable = 1U;
            g_inv.bypass_sync_req = 1U;
            if(g_inv.bypass_synced && (max_diff <= g_inv.retransfer_v_diff_V) &&
               (g_stsw.retransfer_count_ms >= g_inv.transfer_delay_ms))
            {
                SetOutputContactor(1U);
                g_stsw.overlap_ms = 0U;
                g_stsw.bypass_state = BYPASS_STATE_RETRANSFER_OVERLAP;
            }
            break;

        case BYPASS_STATE_RETRANSFER_OVERLAP:
            if(transfer_request)
            {
                g_stsw.bypass_state = BYPASS_STATE_TRANSFER_TRACK;
                g_stsw.transfer_count_ms = 0U;
                Inverter_RequestBypassSync(&g_inv);
                break;
            }
            g_stsw.track_enable = 1U;
            g_inv.bypass_sync_req = 1U;
            SetOutputContactor(1U);
            if(++g_stsw.overlap_ms >= g_inv.retransfer_ovlp_ms)
            {
                SetBypassStsw(0U);
                g_stsw.overlap_ms = 0U;
                g_stsw.track_enable = 0U;
                g_stsw.bypass_state = BYPASS_STATE_IDLE;
                g_stsw.transfer_ok = 1U;
            }
            break;

        default:
            g_stsw.bypass_state = BYPASS_STATE_IDLE;
            g_stsw.hold_reason = BYPASS_HOLD_NONE;
            g_stsw.bypass_held = 0U;
            g_stsw.track_enable = 0U;
            g_stsw.transfer_count_ms = 0U;
            g_stsw.retransfer_count_ms = 0U;
            g_stsw.overlap_ms = 0U;
            break;
    }
}

static uint32_t BuildCpu1StatusFlags(void)
{
    /* Preserve extended status bits (11–19) written by Prot_Check* functions.
     * Only the operational status bits (0–10) are rebuilt here from live state. */
    uint32_t status = Cpu1ToCpu2Data.status_flags & 0x000FF800UL;

    if(g_inv.enabled)         { status |= CPU1_STATUS_INV_RUNNING; }
    if(g_rect.enabled)        { status |= CPU1_STATUS_RECT_RUNNING; }
    if(g_bb.enabled)          { status |= CPU1_STATUS_BB_RUNNING; }
    if(g_dcbal.enabled)       { status |= CPU1_STATUS_DCBAL_RUNNING; }
    if(GPIO_readPin(90U) || BypassStswIsOn()) { status |= CPU1_STATUS_STSW_CLOSED; }
    if(g_inv.bypass_synced)   { status |= CPU1_STATUS_BYPASS_SYNC; }
    if(g_rect.grid_locked)    { status |= CPU1_STATUS_GRID_LOCKED; }
    if(g_rect.dc_bus_ok)      { status |= CPU1_STATUS_DC_BUS_OK; }
    if(g_cbc_trip_count != 0U){ status |= CPU1_STATUS_CBC_ACTIVE; }

    if((g_bb.mode == BB_MODE_CHARGE_CC || g_bb.mode == BB_MODE_CHARGE_CV) &&
       (g_adc_shadow.ibatt_A > 0.25f))
    {
        status |= CPU1_STATUS_BATT_CHARGING;
    }
    else if((g_bb.mode == BB_MODE_DISCHARGE || g_bb.mode == BB_MODE_TEST) &&
            (g_adc_shadow.ibatt_A < -0.25f))
    {
        status |= CPU1_STATUS_BATT_DISCHARGING;
    }

    return status;
}

static void PublishCpu1Telemetry(void)
{
    Cpu1ToCpu2Data.vout_u_V         = g_adc_shadow.vout_u_V;
    Cpu1ToCpu2Data.vout_v_V         = g_adc_shadow.vout_v_V;
    Cpu1ToCpu2Data.vout_w_V         = g_adc_shadow.vout_w_V;
    Cpu1ToCpu2Data.vin_r_V          = g_adc_shadow.vin_r_V;
    Cpu1ToCpu2Data.vin_y_V          = g_adc_shadow.vin_y_V;
    Cpu1ToCpu2Data.vin_b_V          = g_adc_shadow.vin_b_V;
    Cpu1ToCpu2Data.vbypass_r_V      = g_adc_shadow.vbypass_r_V;
    Cpu1ToCpu2Data.vbypass_y_V      = g_adc_shadow.vbypass_y_V;
    Cpu1ToCpu2Data.vbypass_b_V      = g_adc_shadow.vbypass_b_V;
    Cpu1ToCpu2Data.vdc_pos_V        = g_adc_shadow.vdc_pos_V;
    Cpu1ToCpu2Data.vdc_neg_V        = g_adc_shadow.vdc_neg_V;
    Cpu1ToCpu2Data.vdc_total_V      = g_adc_shadow.vdc_total_V;
    Cpu1ToCpu2Data.vbatt_V          = g_adc_shadow.vbatt_V;
    Cpu1ToCpu2Data.iout_u_A         = g_adc_shadow.iout_u_A;
    Cpu1ToCpu2Data.iout_v_A         = g_adc_shadow.iout_v_A;
    Cpu1ToCpu2Data.iout_w_A         = g_adc_shadow.iout_w_A;
    Cpu1ToCpu2Data.iin_r_A          = g_adc_shadow.iin_r_A;
    Cpu1ToCpu2Data.iin_y_A          = g_adc_shadow.iin_y_A;
    Cpu1ToCpu2Data.iin_b_A          = g_adc_shadow.iin_b_A;
    Cpu1ToCpu2Data.ibatt_A          = g_adc_shadow.ibatt_A;
    Cpu1ToCpu2Data.ibridge_inv_u_A  = g_adc_shadow.ibridge_inv_u_A;
    Cpu1ToCpu2Data.ibridge_inv_v_A  = g_adc_shadow.ibridge_inv_v_A;
    Cpu1ToCpu2Data.ibridge_inv_w_A  = g_adc_shadow.ibridge_inv_w_A;
    Cpu1ToCpu2Data.ibridge_rect_r_A = g_adc_shadow.ibridge_rect_r_A;
    Cpu1ToCpu2Data.ibridge_rect_y_A = g_adc_shadow.ibridge_rect_y_A;
    Cpu1ToCpu2Data.ibridge_rect_b_A = g_adc_shadow.ibridge_rect_b_A;
    Cpu1ToCpu2Data.vdc_ref_V        = g_rect.vdc_ref_V;
    Cpu1ToCpu2Data.inv_mod_u        = g_inv.mod_u;
    Cpu1ToCpu2Data.inv_mod_v        = g_inv.mod_v;
    Cpu1ToCpu2Data.inv_mod_w        = g_inv.mod_w;
    Cpu1ToCpu2Data.rect_mod_d       = g_rect.mod_dq.d;
    Cpu1ToCpu2Data.rect_mod_q       = g_rect.mod_dq.q;
    Cpu1ToCpu2Data.grid_freq_hz     = g_rect.spll_freq_hz;
    Cpu1ToCpu2Data.grid_angle_rad   = g_rect.spll_angle;
    Cpu1ToCpu2Data.bb_duty          = g_bb.duty;
    Cpu1ToCpu2Data.status_flags     = BuildCpu1StatusFlags();
    Cpu1ToCpu2Data.fault_flags      = g_cpu1_fault_flags;
    Cpu1ToCpu2Data.pwm_inv_enabled  = g_inv.enabled;
    Cpu1ToCpu2Data.pwm_rect_enabled = g_rect.enabled;
    Cpu1ToCpu2Data.pwm_bb_enabled   = g_bb.enabled;
    Cpu1ToCpu2Data.pwm_dcbal_enabled = g_dcbal.enabled;
    Cpu1ToCpu2Data.tx_count++;
}

static void PublishCpu1TelemetryAt10kHz(void)
{
    static uint32_t s_telemetry_phase = 0UL;
    uint32_t period = (uint32_t)EPWM_getTimeBasePeriod(EPWM1_BASE);
    uint32_t source_rate_hz;

    if(period == 0UL) { return; }

    /* ISR_EPWM1 fires at 2×Fsw. With up-down PWM, Fsw = CPU_FREQ/(2×TBPRD),
     * so the ISR source rate is CPU_FREQ/TBPRD. Decimate that stream to an
     * average 10 kHz telemetry publish rate for CPU2 metering. */
    source_rate_hz = (uint32_t)(CPU_FREQ_HZ / period);
    if(source_rate_hz == 0UL) { return; }

    s_telemetry_phase += 10000UL;
    if(s_telemetry_phase >= source_rate_hz)
    {
        s_telemetry_phase -= source_rate_hz;
        PublishCpu1Telemetry();
        IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU1_TELEMETRY);
    }
}

static void ApplyCpu2StageState(uint16_t seq_state)
{
    switch((Cpu2SeqState_t)seq_state)
    {
        case CPU2_SEQ_RECT_STARTING:
        case CPU2_SEQ_DC_BUS_OK:
            g_rectseq.enable_req = 1U;   /* Sequencer manages contactor + PWM */
            break;

        case CPU2_SEQ_INV_STARTING:
        case CPU2_SEQ_NORMAL:
        case CPU2_SEQ_XFER_TO_INV:
        case CPU2_SEQ_XFER_TO_BYP:
        case CPU2_SEQ_BATT_LOW:
            g_rectseq.enable_req = 1U;
            if(!g_inv.enabled)   { Inverter_Enable(&g_inv); }
            if(!g_dcbal.enabled) { DcBalancer_Enable(&g_dcbal); }
            break;

        case CPU2_SEQ_BATT_MODE:
            g_rectseq.enable_req = 0U;   /* Sequencer will disable rect + open contactor */
            if(!g_inv.enabled)   { Inverter_Enable(&g_inv); }
            if(!g_bb.enabled)    { BuckBoost_Enable(&g_bb); }
            if(!g_dcbal.enabled) { DcBalancer_Enable(&g_dcbal); }
            BuckBoost_SetMode(&g_bb, BB_MODE_DISCHARGE);
            break;

        case CPU2_SEQ_BYPASS:
            g_stsw.bypass_state = BYPASS_STATE_TRANSFER_TRACK;
            Inverter_RequestBypassSync(&g_inv);
            break;

        case CPU2_SEQ_INIT:
        case CPU2_SEQ_IDLE:
        case CPU2_SEQ_SHUTDOWN:
        case CPU2_SEQ_FAULT:
        default:
            g_rectseq.enable_req = 0U;   /* Sequencer opens contactor + disables rect */
            if(g_dcbal.enabled) { DcBalancer_Disable(&g_dcbal); }
            if(g_bb.enabled)    { BuckBoost_Disable(&g_bb); }
            if(g_inv.enabled)   { Inverter_Disable(&g_inv); }
            SetBypassStsw(0U);
            SetOutputContactor(0U);
            g_stsw.bypass_state = BYPASS_STATE_IDLE;
            g_stsw.hold_reason  = BYPASS_HOLD_NONE;
            g_stsw.bypass_held  = 0U;
            g_stsw.track_enable = 0U;
            g_inv.bypass_sync_req = 0U;
            g_inv.bypass_synced   = 0U;
            break;
    }
}

static void ApplyCpu2CommandUpdate(void)
{
    if(Cpu2ToCpu1Data.cmd_emergency_stop)
    {
        Prot_TripAll(0UL);
    }

    if(Cpu2ToCpu1Data.cmd_fault_reset)
    {
        Prot_Reset();
    }

    Rectifier_SetVdcRef(&g_rect, Cpu2ToCpu1Data.vdc_ref_V);
    CpuToClaData.vdc_ref_V = g_rect.vdc_ref_V;
    g_rect.vdc_variable_mode = (Cpu2ToCpu1Data.vdc_ref_mode != 0.0f) ? 1U : 0U;

    if((Cpu2ToCpu1Data.sw_freq_hz >= (float)SW_FREQ_MIN_HZ) &&
       (Cpu2ToCpu1Data.sw_freq_hz <= (float)SW_FREQ_MAX_HZ) &&
       !g_rect.enabled && !g_inv.enabled && !g_bb.enabled && !g_dcbal.enabled)
    {
        PWM_SetFrequency((uint32_t)Cpu2ToCpu1Data.sw_freq_hz);
        CpuToClaData.sw_freq_hz = Cpu2ToCpu1Data.sw_freq_hz;
    }

    g_bb.ibatt_ref_A   = Cpu2ToCpu1Data.batt_chg_curr_ref_A;
    g_bb.vbatt_ref_V   = Cpu2ToCpu1Data.batt_chg_volt_ref_V;
    g_bb.dod_target_pct = Cpu2ToCpu1Data.batt_test_dod_pct;

    if(Cpu2ToCpu1Data.cmd_start_rectifier)
    {
        g_rectseq.enable_req = 1U;   /* Sequencer manages contactor + PWM enable */
    }
    if(Cpu2ToCpu1Data.cmd_stop_rectifier)
    {
        g_rectseq.enable_req = 0U;   /* Sequencer will disable + open contactor  */
    }
    if(Cpu2ToCpu1Data.cmd_start_inverter && !g_inv.enabled)
    {
        Inverter_Enable(&g_inv);
    }
    if(Cpu2ToCpu1Data.cmd_stop_inverter && g_inv.enabled)
    {
        Inverter_Disable(&g_inv);
    }
    if(Cpu2ToCpu1Data.cmd_start_bb)
    {
        if(!g_bb.enabled) { BuckBoost_Enable(&g_bb); }
        BuckBoost_SetMode(&g_bb, BB_MODE_CHARGE_CC);
    }
    if(Cpu2ToCpu1Data.cmd_stop_bb && g_bb.enabled)
    {
        BuckBoost_Disable(&g_bb);
        BuckBoost_SetMode(&g_bb, BB_MODE_IDLE);
    }

    if(Cpu2ToCpu1Data.cmd_close_stsw)
    {
        if(!g_inv.enabled)
        {
            SetBypassStsw(1U);
        }
    }
    if(Cpu2ToCpu1Data.cmd_open_stsw)
    {
        if(!g_inv.enabled)
        {
            SetBypassStsw(0U);
        }
    }

    if(Cpu2ToCpu1Data.bypass_sync_request)
    {
        Inverter_RequestBypassSync(&g_inv);
    }
    else
    {
        g_inv.bypass_sync_req = 0U;
        g_inv.bypass_synced   = 0U;
    }
}

/*============================================================================
 * ISR_EPWM1  –  Variable-rate control ISR, fires at 2×Fsw (ETINTMIX).
 * PIE group 3, channel 1.
 * Triggers at both CTR=0 and CTR=PRD of EPWM1 for symmetrical double-update.
 *
 * Execution model:
 *   Every call  (2×Fsw): CLA result check, inverter control + ADALINE,
 *                         DC balancer, protection checks.
 *   Even calls  (Fsw)  : rectifier control + ADALINE (divider counter = 0).
 *
 * Budget: < 45 µs per call (half of 2×Fsw period at 8 kHz default = 62.5 µs).
 *===========================================================================*/
static uint16_t s_rect_div = 0U;  /* Divider: run rectifier every 2nd call   */

__interrupt void ISR_EPWM1(void)
{
    uint32_t t_start = CPUTimer_getTimerCount(CPUTIMER2_BASE);

    GPIO_writePin(84U, 1U);

    /* Step 1: Clear EPWM1 interrupt flag */
    EPWM_clearEventTriggerInterruptFlag(EPWM1_BASE);

    /* Step 1a: Refresh the ADC shadow from the latest conversion results. */
    ADC_UpdateShadowFromResults();
    ADC_AutoOffsetService();

    /* Step 2: Check CLA results (fast DC OV, CLA watchdog) */
    if(ClaToCpuData.dc_ov_fast_flag)
    {
        Prot_TripAll(CPU1_FAULT_DC_OV_FAST);
        ClaToCpuData.dc_ov_fast_flag = 0U;
    }
    if(ClaToCpuData.wdg_trip_flag)
    {
        Prot_TripAll(CPU1_FAULT_CLA_WDG);
    }

    /* Step 3: Rectifier + DC bus outer loop – run at Fsw (every other call) */
    s_rect_div++;
    if(s_rect_div >= 2U)
    {
        s_rect_div = 0U;
        if(g_rect.enabled)
        {
            Rectifier_VdcStep(&g_rect);   /* DC bus outer PI → id_ref_A       */
            Rectifier_Step(&g_rect);
            if((g_rect.harm_enable & HARM_ENABLE_MASK_DEFAULT) != 0U)
            {
                Rectifier_AdaptiveStep(&g_rect);
            }
        }
        /* Buck-boost runs at Fsw alongside rectifier (same switching period) */
        BuckBoost_Step(&g_bb);
    }

    /* Step 4: Inverter – runs at 2×Fsw every call                          */
    if(g_inv.enabled)
    {
        Inverter_Step(&g_inv);
    }

    /* Step 5: DC midpoint balancer – at 2×Fsw                              */
    if(g_dcbal.enabled)
    {
        DcBalancer_Step(&g_dcbal);
    }

    /* Step 6: Bypass synchronisation phase-lock */
    if(g_inv.bypass_sync_req)
    {
        Inverter_BypassSyncStep(&g_inv);
    }

    /* Step 7: Slow DC OV check and software OC confirm */
    Prot_CheckDcOvSlow();
    Prot_CheckOcSoft();

    /* Step 7b: Publish metering telemetry to CPU2 at ~10 kHz. */
    PublishCpu1TelemetryAt10kHz();

    /* Step 8: Acknowledge PIE */
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP3);

    GPIO_writePin(84U, 0U);

    uint32_t t_end = CPUTimer_getTimerCount(CPUTIMER2_BASE);
    uint32_t elapsed = t_start - t_end;
    g_isr_epwm1_us = elapsed;
    if(elapsed > g_isr_epwm1_max_us) { g_isr_epwm1_max_us = elapsed; }
}

/*============================================================================
 * ISR_CPUTIMER0  –  1 ms task (CPUTIMER0)
 * PIE group 1, channel 6.
 * Handles slow control, battery management, IPC, protection polling.
 * Budget: < 500 µs (leave room for background in main loop).
 *===========================================================================*/
__interrupt void ISR_CPUTIMER0(void)
{
    uint32_t t_start = CPUTimer_getTimerCount(CPUTIMER2_BASE);

    /* Step 1: DSAT polling and slow protection inputs (GPIO digital inputs)  */
    Prot_CheckDsat();
    Prot_CheckSlowInputs();   /* EPO, winding OT, fan fail (debounced, 1 ms) */

    /* Step 1b: Output and bypass voltage protection (every 1 ms)             */
    Prot_CheckOutputVoltage();
    Prot_CheckBypassVoltage();
    Prot_CheckRectifier();
    BypassTransferStep();

    /* Step 2: Rectifier sequencer (contactor state machine)                 */
    RectSeq_Step(&g_rectseq, &g_rect);

    /* Step 3a: Temperature MUX scan – advances one channel per call (every 1 ms).
     * Full 16-channel scan completes in TMUX_SETTLE_MS × 16 = 32 ms.           */
    TempMux_ScanStep(&g_fan);

    /* Step 3b: Fan speed update – every FAN_UPDATE_MS (100 ms).
     * Populate iout_max_A from the ADC shadow before calling UpdateDuty.        */
    g_fan.update_tick++;
    if(g_fan.update_tick >= (uint16_t)FAN_UPDATE_MS)
    {
        g_fan.update_tick = 0U;
        /* Max output phase current (A) – use largest of the three phases        */
        float iu = g_adc_shadow.iout_u_A;
        float iv = g_adc_shadow.iout_v_A;
        float iw = g_adc_shadow.iout_w_A;
        if(iu < 0.0f) { iu = -iu; }
        if(iv < 0.0f) { iv = -iv; }
        if(iw < 0.0f) { iw = -iw; }
        g_fan.iout_max_A = (iu > iv) ? ((iu > iw) ? iu : iw)
                                      : ((iv > iw) ? iv : iw);
        FanCtrl_UpdateDuty(&g_fan);
        /* 100 ms slow protection checks (OT and OL) */
        Prot_CheckOvertemp();
        Prot_CheckOverload();
        Prot_CheckRectifierSlow();
    }

    /* Step 4: CBC trip count monitoring */
    if(g_cbc_trip_count > CBC_TRIP_COUNT_MAX)
    {
        Prot_TripAll(CPU1_FAULT_CBC_EXCESSIVE);
        g_cbc_trip_count = 0U;
    }

    if(s_cpu2_hb_miss_ms < 0xFFFFU)
    {
        s_cpu2_hb_miss_ms++;
    }

    /* Step 5: Receive commands from CPU2 */
    if(IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_COMMAND))
    {
        IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_COMMAND);
        ApplyCpu2CommandUpdate();
    }

    if(IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_SEQ_STATE))
    {
        IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_SEQ_STATE);
        ApplyCpu2StageState(Cpu2ToCpu1Data.seq_state);
        if(Cpu2ToCpu1Data.bypass_sync_request)
        {
            Inverter_RequestBypassSync(&g_inv);
        }
    }

    if(IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_HEARTBEAT))
    {
        IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_HEARTBEAT);
        CpuToClaData.cpu2_heartbeat_count++;
        s_cpu2_hb_miss_ms = 0U;
    }

    if(IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_ESTOP))
    {
        IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_ESTOP);
        Prot_TripAll(0UL);
    }

    /* Advanced parameter update: PI gains, thresholds, DSAT disable, UV/OV levels */
    if(IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE))
    {
        IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);
        Prot_UpdateAdvParams(&Cpu2ToCpu1Data);
        Inverter_ApplyParams(&g_inv, &Cpu2ToCpu1Data);
        Rectifier_ApplyParams(&g_rect, &g_rectseq, &Cpu2ToCpu1Data);
        BuckBoost_ApplyParams(&g_bb, &Cpu2ToCpu1Data);
        if(!g_rect.enabled && !g_inv.enabled && !g_bb.enabled && !g_dcbal.enabled)
        {
            uint32_t rect_sw_freq_hz = 0U;
            uint16_t rect_dead_band_ns = 0U;

            if((Cpu2ToCpu1Data.rect_sw_freq_hz >= (float)SW_FREQ_MIN_HZ) &&
               (Cpu2ToCpu1Data.rect_sw_freq_hz <= (float)SW_FREQ_MAX_HZ))
            {
                rect_sw_freq_hz = (uint32_t)Cpu2ToCpu1Data.rect_sw_freq_hz;
            }
            if(Cpu2ToCpu1Data.rect_dead_band_ns > 0.0f)
            {
                rect_dead_band_ns = (uint16_t)Cpu2ToCpu1Data.rect_dead_band_ns;
            }

            if((rect_sw_freq_hz != 0U) || (rect_dead_band_ns != 0U))
            {
                PWM_SetRectifierTiming(rect_sw_freq_hz, rect_dead_band_ns);
                if(rect_sw_freq_hz != 0U)
                {
                    CpuToClaData.sw_freq_hz = (float)rect_sw_freq_hz;
                }
            }
        }
    }

    if(s_cpu2_hb_miss_ms > 200U)
    {
        Prot_TripAll(CPU1_FAULT_CPU2_COMMS_LOSS);
        s_cpu2_hb_miss_ms = 200U;
    }

    s_cpu1_to_cpu2_hb_divider++;
    if(s_cpu1_to_cpu2_hb_divider >= 10U)
    {
        s_cpu1_to_cpu2_hb_divider = 0U;
        IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU1_HEARTBEAT);
    }

    /* Step 7: Increment CPU1 heartbeat (CLA monitors) */
    CpuToClaData.cpu1_heartbeat_count++;

    /* Step 8: Acknowledge PIE */
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);

    uint32_t t_end = CPUTimer_getTimerCount(CPUTIMER2_BASE);
    uint32_t elapsed = t_start - t_end;
    g_isr_timer0_us = elapsed;
    if(elapsed > g_isr_timer0_max_us) { g_isr_timer0_max_us = elapsed; }
}

/*============================================================================
 * HELPER: Copy flash sections to RAM at startup
 *===========================================================================*/
static void CopyRamfuncs(void)
{
    memcpy((void *)&RamfuncsRunStart,
           (const void *)&RamfuncsLoadStart,
           (size_t)&RamfuncsLoadSize);
}

static void CopyClaProg(void)
{
    uint16_t *cla_prog_cpu_alias =
        (uint16_t *)((uintptr_t)&Cla1ProgRunStart + 0x1E000UL);
    uint16_t *cla_const_cpu_alias =
        (uint16_t *)((uintptr_t)&Cla1ConstRunStart + 0x1E000UL);

    /* Copy to the CPU alias of LS8/LS9 exactly like the proven AHF path.
     * The linker RUN address is the CLA-space view (0x004000), not directly
     * CPU-addressable data space. */
    memcpy((void *)cla_prog_cpu_alias,
           (const void *)&Cla1ProgLoadStart,
           (size_t)&Cla1ProgLoadSize);
    memcpy((void *)cla_const_cpu_alias,
           (const void *)&Cla1ConstLoadStart,
           (size_t)&Cla1ConstLoadSize);
}

/*============================================================================
 * HELPER: CLA initialisation
 *===========================================================================*/
static void CLA_Init(void)
{
    /* Configure LS0-LS2 as CPU+CLA1 shared RAM */
    MemCfg_setLSRAMControllerSel(MEMCFG_SECT_LS0, MEMCFG_LSRAMCONTROLLER_CPU_CLA1);
    MemCfg_setLSRAMControllerSel(MEMCFG_SECT_LS1, MEMCFG_LSRAMCONTROLLER_CPU_CLA1);
    MemCfg_setLSRAMControllerSel(MEMCFG_SECT_LS2, MEMCFG_LSRAMCONTROLLER_CPU_CLA1);

    /* Configure LS8-LS9 as CLA program RAM, matching the proven AHF path. */
    MemCfg_setLSRAMControllerSel(MEMCFG_SECT_LS8, MEMCFG_LSRAMCONTROLLER_CPU_CLA1);
    MemCfg_setLSRAMControllerSel(MEMCFG_SECT_LS9, MEMCFG_LSRAMCONTROLLER_CPU_CLA1);
    MemCfg_setCLAMemType(MEMCFG_SECT_LS0, MEMCFG_CLA_MEM_DATA);
    MemCfg_setCLAMemType(MEMCFG_SECT_LS1, MEMCFG_CLA_MEM_DATA);
    MemCfg_setCLAMemType(MEMCFG_SECT_LS2, MEMCFG_CLA_MEM_DATA);
    MemCfg_setCLAMemType(MEMCFG_SECT_LS8, MEMCFG_CLA_MEM_PROGRAM);
    MemCfg_setCLAMemType(MEMCFG_SECT_LS9, MEMCFG_CLA_MEM_PROGRAM);

    /* Map CLA tasks. Driverlib takes a 16-bit CLA program-space address. */
#pragma diag_suppress 70
    CLA_mapTaskVector(CLA1_BASE, CLA_MVECT_1, (uint16_t)((uintptr_t)&Cla1Task1));
    CLA_mapTaskVector(CLA1_BASE, CLA_MVECT_8, (uint16_t)((uintptr_t)&Cla1Task8));
#pragma diag_default 70
    CLA_enableIACK(CLA1_BASE);

    /* CLA Task1 trigger: ADCA INT1 (fires when SOC0 completes) */
    CLA_setTriggerSource(CLA_TASK_1, CLA_TRIGGER_ADCA1);

    /* Enable all tasks so future expansion matches the AHF bring-up model. */
    CLA_enableTasks(CLA1_BASE, CLA_TASKFLAG_ALL);

    /* Run CLA init task (Task8) to initialise CLA state variables */
    CLA_forceTasks(CLA1_BASE, CLA_TASKFLAG_8);
    {
        uint32_t timeout = 2000000UL;
        while(CLA_getTaskRunStatus(CLA1_BASE, CLA_TASK_8) && (--timeout != 0UL))
        {
        }
    }
}

/*============================================================================
 * HELPER: CPUTIMER2 benchmark timer setup (1 MHz, free-running down counter)
 *===========================================================================*/
static void BenchTimerSetup(void)
{
    CPUTimer_stopTimer(CPUTIMER2_BASE);
    CPUTimer_setPeriod(CPUTIMER2_BASE, 0xFFFFFFFFUL);
    /* Prescaler: CPU_FREQ_MHZ/1 = 200 → 1 tick = 1 µs at 200 MHz */
    CPUTimer_setPreScaler(CPUTIMER2_BASE, (uint16_t)(CPU_FREQ_MHZ - 1U));
    CPUTimer_reloadTimerCounter(CPUTIMER2_BASE);
    CPUTimer_startTimer(CPUTIMER2_BASE);
}

/*============================================================================
 * HELPER: IPC boot handshake with CPU2
 *===========================================================================*/
static void IPC_BootHandshake(void)
{
    /* Signal CPU1 is initialised, wait for CPU2 ready */
    IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_BOOT_HANDSHAKE);
    while(!IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_BOOT_HANDSHAKE)) {}
    IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_BOOT_HANDSHAKE);
}

/*============================================================================
 * HELPER: Register all ISRs into PIE vector table
 *===========================================================================*/
static void ISR_Register(void)
{
    /* EPWM1 interrupt: PIE group 3, channel 1 (fires at 2×Fsw via ETINTMIX) */
    Interrupt_register(INT_EPWM1, &ISR_EPWM1);
    Interrupt_enable(INT_EPWM1);

    /* CPUTIMER0 interrupt: PIE group 1, channel 6 (1 ms task) */
    Interrupt_register(INT_TIMER0, &ISR_CPUTIMER0);
    Interrupt_enable(INT_TIMER0);
}

/*============================================================================
 * HELPER: CPUTIMER1/0 initialisation
 *===========================================================================*/
static void TimerSetup(void)
{
    /* CPUTIMER1 is not used for control — left stopped (EPWM1 runs at 2×Fsw) */

    /* CPUTIMER0 – 1 ms task (battery management, IPC, protection polling)  */
    CPUTimer_stopTimer(CPUTIMER0_BASE);
    CPUTimer_setPeriod(CPUTIMER0_BASE, CPUTIMER0_PERIOD_CNT);
    CPUTimer_setPreScaler(CPUTIMER0_BASE, 0U);
    CPUTimer_reloadTimerCounter(CPUTIMER0_BASE);
    CPUTimer_enableInterrupt(CPUTIMER0_BASE);
    CPUTimer_startTimer(CPUTIMER0_BASE);
}

/*============================================================================
 * main()
 *===========================================================================*/
int main(void)
{
    /* -----------------------------------------------------------------------
     * 1. Device initialisation (PLL, watchdog disable, clock enables)
     * -------------------------------------------------------------------- */
    Device_init();
    Device_initGPIO();

    /* -----------------------------------------------------------------------
     * 2. Copy hot-path code from flash to RAM and CLA program to CLA RAM
     * -------------------------------------------------------------------- */
    CopyRamfuncs();
    CopyClaProg();

    /* -----------------------------------------------------------------------
     * 3. Initialise PIE and install default ISR for unregistered vectors
     * -------------------------------------------------------------------- */
    Interrupt_initModule();
    Interrupt_initVectorTable();
    /* TODO: install UPS_defaultISR into extended PIE range if required      */

    /* -----------------------------------------------------------------------
     * 4. Benchmark timer (CPUTIMER2 at 1 MHz for µs profiling)
     * -------------------------------------------------------------------- */
    BenchTimerSetup();

    /* -----------------------------------------------------------------------
     * 5. GPIO configuration (mux, direction, pull-ups)
     * -------------------------------------------------------------------- */
    GPIO_Setup();

    /* -----------------------------------------------------------------------
     * 6. ADC and CMPSS setup (all SOCs and trip thresholds)
     * -------------------------------------------------------------------- */
    ADC_Setup();
    CMPSS_Setup();

    /* -----------------------------------------------------------------------
     * 7. PWM setup (all EPWM modules, dead-time, trip zones)
     *    PWMs are initialised but outputs held in safe state until sequencer
     *    commands enable.
     * -------------------------------------------------------------------- */
    PWM_Setup();

    /* -----------------------------------------------------------------------
     * 8. Control object initialisation
     * -------------------------------------------------------------------- */
    memset(&g_rect,  0, sizeof(g_rect));
    memset(&g_inv,   0, sizeof(g_inv));
    memset(&g_bb,    0, sizeof(g_bb));
    memset(&g_dcbal, 0, sizeof(g_dcbal));
    memset(&g_stsw,  0, sizeof(g_stsw));
    /* g_fan is initialised by FanCtrl_Init (not memset) – it sets GPIO MUX   */

    Rectifier_Init(&g_rect, DC_BUS_DEFAULT_REF_V);
    Inverter_Init(&g_inv, GRID_VOLTAGE_PEAK_V, GRID_FREQ_NOM_HZ);
    BuckBoost_Init(&g_bb);
    DcBalancer_Init(&g_dcbal);
    FanCtrl_Init(&g_fan);   /* Sets MUX GPIOs to ch0, starts fan at 25% duty  */
    Prot_Init();
    RectSeq_Init(&g_rectseq);   /* Opens contactors, state = IDLE              */

    /* -----------------------------------------------------------------------
     * 9. CLA message RAM init and CLA start
     * -------------------------------------------------------------------- */
    memset((void *)&CpuToClaData, 0, sizeof(CpuToClaData));
    memset((void *)&ClaToCpuData, 0, sizeof(ClaToCpuData));
    CpuToClaData.vdc_ref_V           = DC_BUS_DEFAULT_REF_V;
    CpuToClaData.sw_freq_hz          = (float)SW_FREQ_DEFAULT_HZ;
    CpuToClaData.dc_ov_fast_thresh_V = OVERVOLT_DC_FAST_V;
    CpuToClaData.enable_dc_ov_check  = 1U;
    CpuToClaData.enable_cpu_watchdog = 1U;

    CLA_Init();

    /* -----------------------------------------------------------------------
     * 10. IPC message RAM init
     * -------------------------------------------------------------------- */
    memset((void *)&Cpu1ToCpu2Data, 0, sizeof(Cpu1ToCpu2Data));
    /* CPU2TOCPU1RAM is written by CPU2 – do NOT memset it */

    /* -----------------------------------------------------------------------
     * 11. Register ISRs and enable timers
     * -------------------------------------------------------------------- */
    ISR_Register();
    TimerSetup();

    /* -----------------------------------------------------------------------
     * 12. IPC boot handshake (wait for CPU2 ready)
     * -------------------------------------------------------------------- */
    IPC_BootHandshake();

    /* -----------------------------------------------------------------------
     * 13. Enable global interrupts
     * -------------------------------------------------------------------- */
    EINT;
    ERTM;

    /* -----------------------------------------------------------------------
     * 14. Background loop
     *     All time-critical work is in ISRs. The background loop handles:
     *       - Watchdog service
     *       - Non-real-time diagnostics
     *       - Temperature MUX cycling (results used in ISR_CPUTIMER0)
     * -------------------------------------------------------------------- */
    for(;;)
    {
        SysCtl_serviceWatchdog();

        /* TODO: cycle temperature MUX GPIO92/82/88/94 and read ADCB11      */
        /* TODO: background FRAM parameter save trigger                      */
        /* TODO: CCS live-watch variables update                             */
    }

#pragma diag_suppress 112
    return 0;   /* unreachable – required by C99 for non-void main */
#pragma diag_default 112
}
