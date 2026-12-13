/*******************************************************************************
 * main_cpu2.c
 * TMS320F28P650DK8  ???  UPS_33_P65x  CPU2
 * Metering / Sequencer / HMI / Fault Diagnosis / Modbus / FRAM / RTC
 *
 * Execution model:
 * ???????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????
 *  IPC receive (interrupt-driven):
 *      IPC_FLAG0 (CPU1 telemetry)  : copy Cpu1ToCpu2Data to local shadow,
 *                                    feed waveform capture circular buffer.
 *      IPC_FLAG1 (CPU1 fault)      : trigger fault log + waveform capture.
 *      IPC_FLAG3 (CPU1 heartbeat)  : reset CPU1 watchdog counter.
 *
 *  CPU2 1 ms task (CPUTIMER2 / CPU INT14):
 *      - Sequencer: state machine step, call Seq_Step()
 *      - Protection logic: call Prot_Step()
 *      - IPC send heartbeat to CPU1 every 10 ticks
 *      - IPC send command if pending
 *
 *  CPU2 10 ms background (from 1ms task tick counter):
 *      - Fault diagnosis parameter logging (every 10 ms)
 *      - FRAM periodic backup
 *      - Temperature MUX channel advance + ADCB11 software-trigger
 *      - HMI_Comm_10ms()
 *
 * CPU2 starts after IPC_FLAG_BOOT_HANDSHAKE from CPU1.
 * ???????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????????
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/ipc_shared.h"
#include "../include/modbus_regs.h"
#include "../include/rtc_ds1390.h"
#include "../include/ups_metering.h"
#include <string.h>

/* RMS_TO_PEAK_F32 now shared via ups_metering.h (also used by
 * protection_logic.c's fast mains-fail check). */

/*============================================================================
 * LINKER SYMBOLS
 *===========================================================================*/
extern uint16_t RamfuncsLoadStart;
extern uint16_t RamfuncsLoadSize;
extern uint16_t RamfuncsRunStart;

/*============================================================================
 * ISR RAMFUNC PRAGMA
 *===========================================================================*/
#pragma CODE_SECTION(ISR_CPU2_TIMER2, ".TI.ramfunc")
#pragma CODE_SECTION(ISR_IPC_CPU1,    ".TI.ramfunc")

/*============================================================================
 * IPC MESSAGE RAM  (same physical RAM as CPU1 side)
 *===========================================================================*/
#pragma DATA_SECTION(Cpu1ToCpu2Data, "MSGRAM_CPU1_TO_CPU2")
volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;

#pragma DATA_SECTION(Cpu2ToCpu1Data, "MSGRAM_CPU2_TO_CPU1")
volatile Cpu2ToCpu1_t Cpu2ToCpu1Data;

/*============================================================================
 * METERING / SEQUENCER / LOGGING OBJECTS
 *===========================================================================*/
#pragma DATA_SECTION(g_meter,      ".meter_data")
MeteringData_t    g_meter;

#pragma DATA_SECTION(g_seq_state,  ".seq_data")
SequencerState_t  g_seq_state;

/* Rectifier precharge/contactor sequencer (ported from CPU1's
 * rect_sequencer.c) -- GPIO85/86 are CPU2-owned now (gpio_setup_cpu2.c). */
#pragma DATA_SECTION(g_rectseq,    ".seq_data")
RectSeqCtrl_t      g_rectseq;

/* Static bypass transfer/retransfer sequencer (ported from CPU1's
 * BypassTransferStep()) -- GPIO34/17/48 are CPU2-owned now
 * (gpio_setup_cpu2.c). */
#pragma DATA_SECTION(g_stsw,       ".seq_data")
StaticSwitchCtrl_t g_stsw;

#pragma DATA_SECTION(g_wave_cap,   ".wave_capture")
WaveCapture_t     g_wave_cap;

#pragma DATA_SECTION(g_param_log,  ".param_log")
ParamLog_t        g_param_log;

/*============================================================================
 * STATE VARIABLES
 *===========================================================================*/
volatile uint32_t g_cpu2_fault_flags    = 0UL;
volatile uint16_t g_cpu1_comms_ok       = 1U;
volatile uint32_t g_task_1ms_count      = 0UL;  /* Total 1ms ticks           */
volatile uint16_t g_cpu1_hb_watchdog    = 0U;   /* Miss count for CPU1 hb    */
volatile uint16_t g_pending_cmd         = 0U;   /* 1 = new command to send   */
volatile uint16_t g_fram_backup_req     = 0U;   /* Set by MB write; serviced in background loop */
volatile uint16_t g_fram_backup_start   = 0U;   /* First holding reg to save */
volatile uint16_t g_fram_backup_count   = 0U;   /* Number of holding regs    */
volatile uint16_t g_cpu2_util_pct10     = 0U;   /* CPU2 ISR utilization (% ?? 10), updated 1/s */

/* IPC telemetry diagnostics for CCS live watch. */
#pragma DATA_SECTION(g_cpu2_ipc_isr_count, ".cpu2_debug")
#pragma DATA_SECTION(g_cpu2_telemetry_count, ".cpu2_debug")
#pragma DATA_SECTION(g_cpu2_flag0_pending_ticks, ".cpu2_debug")
#pragma DATA_SECTION(g_cpu2_flag0_seen_at_entry, ".cpu2_debug")
volatile uint32_t g_cpu2_ipc_isr_count       = 0UL;
volatile uint32_t g_cpu2_telemetry_count     = 0UL;
volatile uint32_t g_cpu2_flag0_pending_ticks = 0UL;
volatile uint16_t g_cpu2_flag0_seen_at_entry = 0U;

/* IPC telemetry diagnostics for CCS live watch. */
#if 0 /* Duplicate debug declarations retained only for source history. */
#pragma DATA_SECTION(g_cpu2_ipc_isr_count, ".cpu2_debug")
#pragma DATA_SECTION(g_cpu2_telemetry_count, ".cpu2_debug")
#pragma DATA_SECTION(g_cpu2_flag0_pending_ticks, ".cpu2_debug")
#pragma DATA_SECTION(g_cpu2_flag0_seen_at_entry, ".cpu2_debug")
volatile uint32_t g_cpu2_ipc_isr_count       = 0UL;
volatile uint32_t g_cpu2_telemetry_count     = 0UL;
volatile uint32_t g_cpu2_flag0_pending_ticks = 0UL;
volatile uint16_t g_cpu2_flag0_seen_at_entry = 0U;
#endif

#define CPU2_RTC_BOOT_INIT_ENABLE 1U  /* Read RTC once during CPU2 boot now that RTC SPI is proven */
#define CPU2_FRAM_BOOT_INIT_ENABLE 1U /* Recovery: keep SCIA Modbus independent of SPI FRAM */
#define CPU2_HMI_BOOT_INIT_ENABLE 1U /* Recovery: isolate SCIA Modbus while debugging */

/* TEMPORARY BENCH PROFILING ONLY.
 * Force safe periodic CPU2 TIMER0 workloads into every GPIO72 pulse. */
#define CPU2_ISR_WORST_CASE_PROFILE_ENABLE  0U

#define AUTO_OFFSET_BOOT_WINDOW_TICKS 60000UL  /* 60 s after CPU2 timer start */

/* Local shadow of latest CPU1 telemetry (copied from IPC RAM in IPC ISR)    */
static Cpu1ToCpu2_t s_cpu1_shadow;
/* Stable copy used by the preemptible 1 ms task. */
static Cpu1ToCpu2_t s_cpu1_1ms_shadow;

/*============================================================================
 * EXTERN FUNCTION PROTOTYPES (defined in other CPU2 source files)
 *===========================================================================*/
/* metering.c */
extern void Meter_Init(MeteringData_t *m);
extern void Meter_Sample10k(MeteringData_t *m, const Cpu1ToCpu2_t *cpu1);
extern void Meter_Publish1ms(MeteringData_t *m, const Cpu1ToCpu2_t *cpu1);

/* sequencer.c */
extern void Seq_Init(void);
extern void Seq_Step(SequencerState_t *state, const MeteringData_t *m,
                     const Cpu1ToCpu2_t *cpu1, Cpu2ToCpu1_t *cmd,
                     uint32_t cpu2_fault_flags);

/* rect_sequencer.c */
extern void RectSeq_Init(RectSeqCtrl_t *s);
extern void RectSeq_Step(RectSeqCtrl_t *s, const Cpu1ToCpu2_t *cpu1,
                         const MeteringData_t *m, Cpu2ToCpu1_t *cmd,
                         uint32_t cpu2_fault_flags);

/* bypass_sequencer.c */
extern void BypassSeq_Init(StaticSwitchCtrl_t *s);
extern void BypassSeq_Step(StaticSwitchCtrl_t *s, const Cpu1ToCpu2_t *cpu1,
                           Cpu2ToCpu1_t *cmd, SequencerState_t seq_state);

/* protection_logic.c */
extern void ProtLogic_Init(void);
extern void ProtLogic_Step(const MeteringData_t *m, const Cpu1ToCpu2_t *cpu1,
                           uint32_t *fault_flags_out);

/* modbus_rtu.c */
extern void MB_Init(uint8_t addr, uint32_t baud);
extern void MB_RxTick(void);
extern void MB_TimeTick1ms(void);
extern void MB_Task(void);

/* hmi_comm.c */
extern void HMI_Init(void);
extern void HMI_Comm_10ms(const MeteringData_t *m, SequencerState_t state);
extern void HMI_Task(void);

/* fault_diagnosis.c */
extern void FaultDiag_Init(WaveCapture_t *wc, ParamLog_t *pl);
extern void FaultDiag_WaveSample(WaveCapture_t *wc, const Cpu1ToCpu2_t *cpu1);
extern void FaultDiag_TriggerFault(WaveCapture_t *wc, ParamLog_t *pl);
extern void FaultDiag_ParamLog_10ms(ParamLog_t *pl, const MeteringData_t *m);


/* fram.c */
extern void FRAM_Init(void);
extern void FRAM_LoadParams(void);
extern void FRAM_BackupParams(void);
extern uint16_t FRAM_WriteParamRange(uint16_t start_reg, uint16_t count);

/* gpio_setup_cpu2.c */
extern void GPIO_Setup_CPU2(void);

/* modbus_rtu.c ??? individual parameter group globals (declared in modbus_regs.h) */

static uint16_t BuildRectHarmEnableMask(const MbRectHarm_t *harm)
{
    uint16_t mask = 0U;
    if(harm->harm_3rd)  { mask |= (1U << 0); }
    if(harm->harm_5th)  { mask |= (1U << 1); }
    if(harm->harm_7th)  { mask |= (1U << 2); }
    if(harm->harm_9th)  { mask |= (1U << 3); }
    if(harm->harm_11th) { mask |= (1U << 4); }
    if(harm->harm_13th) { mask |= (1U << 5); }
    if(harm->harm_15th) { mask |= (1U << 6); }
    if(harm->harm_17th) { mask |= (1U << 7); }
    return mask;
}

static uint16_t BuildInvHarmEnableMask(const MbInvHarm_t *harm)
{
    uint16_t mask = 0U;
    if(harm->harm_3rd)  { mask |= (1U << 0); }
    if(harm->harm_5th)  { mask |= (1U << 1); }
    if(harm->harm_7th)  { mask |= (1U << 2); }
    if(harm->harm_9th)  { mask |= (1U << 3); }
    if(harm->harm_11th) { mask |= (1U << 4); }
    if(harm->harm_13th) { mask |= (1U << 5); }
    if(harm->harm_15th) { mask |= (1U << 6); }
    if(harm->harm_17th) { mask |= (1U << 7); }
    return mask;
}

static float SelectDcRailCal(uint16_t inv_cal, uint16_t rect_cal)
{
    /* Both settings pages expose the same physical DC-rail sensors. Prefer a
     * valid non-default rectifier value, otherwise use the inverter value.
     * Raw 1000 = 1.000; permit 0.100..2.000 so calibration is authoritative
     * and can intentionally correct large divider/scaling differences. */
    uint16_t raw = 1000U;
    if((rect_cal >= 100U) && (rect_cal <= 2000U) && (rect_cal != 1000U))
    {
        raw = rect_cal;
    }
    else if((inv_cal >= 100U) && (inv_cal <= 2000U))
    {
        raw = inv_cal;
    }
    else if((rect_cal >= 100U) && (rect_cal <= 2000U))
    {
        raw = rect_cal;
    }
    return (float)raw * 0.001f;
}

void PublishCpu2ParamsFromModbus(void)
{
    const MbRectUser_t   *u = &g_mb_rect_user;
    const MbRectAlarm_t  *a = &g_mb_rect_alarm;
    const MbRectExpert_t *e = &g_mb_rect_expert;
    const MbRectPid_t    *p = &g_mb_rect_pid;
    const MbRectHarm_t   *h = &g_mb_rect_harm;
    const MbInvUser_t    *iu = &g_mb_inv_user;
    const MbInvAlarm_t   *ia = &g_mb_inv_alarm;
    const MbInvExpert_t  *ie = &g_mb_inv_expert;
    const MbInvPid_t     *ip = &g_mb_inv_pid;
    const MbInvHarm_t    *ih = &g_mb_inv_harm;

    Cpu2ToCpu1Data.dac_a_select =
        (ie->dac_a_select <= (uint16_t)DAC_DIAG_SELECT_MAX) ? ie->dac_a_select : 0U;
    Cpu2ToCpu1Data.dac_c_select =
        (ie->dac_c_select <= (uint16_t)DAC_DIAG_SELECT_MAX) ? ie->dac_c_select : 0U;

    Cpu2ToCpu1Data.parallel_unit_id        = g_mb_op_mode.parallel_unit_id;
    Cpu2ToCpu1Data.inv_test_mode           = iu->test_mode;
    Cpu2ToCpu1Data.inv_open_loop           = g_mb_op_mode.open_loop;
    Cpu2ToCpu1Data.rect_test_mode          = u->test_mode;
    Cpu2ToCpu1Data.bb_buck_test_mode       = u->buck_test_mode;
    Cpu2ToCpu1Data.rect_open_loop          = g_mb_rect_op_mode.open_loop;
    Cpu2ToCpu1Data.inv_active_pwr_ref_kW    = (float)ie->active_pwr_ref   * 0.1f;
    Cpu2ToCpu1Data.inv_reactive_pwr_ref_kvar = (float)ie->reactive_pwr_ref * 0.1f;

    Cpu2ToCpu1Data.inv_dc_voltage_ref_V    = (float)ie->dc_voltage_ref * 0.1f;
    Cpu2ToCpu1Data.inv_rated_current_A     = (float)ie->rated_current * 0.1f;
    Cpu2ToCpu1Data.inv_peak_curr_limit_A   = (float)ie->peak_curr_limit * 0.1f;
    Cpu2ToCpu1Data.inv_voltage_ref_V       = (float)ie->inv_voltage_ref * 0.1f;
    Cpu2ToCpu1Data.inv_sw_freq_hz          = (float)ie->sw_freq_inv;
    Cpu2ToCpu1Data.inv_dead_band_ns        = (float)ie->dead_band;
    Cpu2ToCpu1Data.inv_slew_rate           = (float)ie->slew_rate * 0.1f;
    Cpu2ToCpu1Data.inv_g_vff               = MB_PID_TO_FLOAT(ie->g_vff);
    Cpu2ToCpu1Data.inv_g_hc                = MB_PID_TO_FLOAT(ie->g_hc);
    Cpu2ToCpu1Data.inv_g_vref              = MB_PID_TO_FLOAT(ie->g_vref);
    Cpu2ToCpu1Data.inv_g_delta_i           = MB_PID_TO_FLOAT(ie->g_delta_i);
    Cpu2ToCpu1Data.inv_g_iff               = MB_PID_TO_FLOAT(ie->g_iff);
    Cpu2ToCpu1Data.inv_g_iz                = MB_PID_TO_FLOAT(ie->g_iz);
    Cpu2ToCpu1Data.inv_g_invc              = MB_PID_TO_FLOAT(ie->g_invc);
    Cpu2ToCpu1Data.inv_filter_vdc_ff       = MB_PID_TO_FLOAT(ie->filter_vdc_ff);
    Cpu2ToCpu1Data.inv_inst_curr_gain      = MB_PID_TO_FLOAT(ie->inst_curr_loop_gain);
    Cpu2ToCpu1Data.inv_g_vdc               = MB_PID_TO_FLOAT(ie->g_vdc);
    Cpu2ToCpu1Data.inv_offset_phase1       = MB_PID_TO_FLOAT(ie->offset_phase1);
    Cpu2ToCpu1Data.inv_offset_phase2       = MB_PID_TO_FLOAT(ie->offset_phase2);
    Cpu2ToCpu1Data.inv_offset_phase3       = MB_PID_TO_FLOAT(ie->offset_phase3);
    Cpu2ToCpu1Data.inv_offset_gain         = MB_PID_TO_FLOAT(ie->offset_gain);
    Cpu2ToCpu1Data.inv_retransfer_v_diff_V = (float)ie->retransfer_v_diff * 0.1f;
    Cpu2ToCpu1Data.inv_retransfer_ovlp_ms  = ie->retransfer_overlap_dly;
    Cpu2ToCpu1Data.inv_sync_freq_diff_hz   = (float)ie->sync_freq_diff * 0.1f;
    Cpu2ToCpu1Data.inv_transfer_delay_ms   = ie->transfer_delay;
    Cpu2ToCpu1Data.inv_sync_phase_deg      = (float)ie->sync_phase * 0.1f;
    Cpu2ToCpu1Data.inv_sync_lock_range_deg = (float)ie->sync_phase_lock_range * 0.1f;
    Cpu2ToCpu1Data.inv_line_drop_comp      = MB_PID_TO_FLOAT(ie->line_drop_comp);
    Cpu2ToCpu1Data.inv_async_xfer_delay_ms = ie->async_transfer_delay;
    Cpu2ToCpu1Data.inv_harm_enable         = BuildInvHarmEnableMask(ih);
    Cpu2ToCpu1Data.inv_harm_mu =
        (ih->harm_mu > 0U && ih->harm_mu < 1000U)
        ? (float)ih->harm_mu * 0.001f : 0.1f;

    Cpu2ToCpu1Data.op_v_pos_iq_kp      = MB_PID_TO_FLOAT(ip->op_v_pos_iq.kp);
    Cpu2ToCpu1Data.op_v_pos_iq_ki      = MB_PID_TO_FLOAT(ip->op_v_pos_iq.ki);
    Cpu2ToCpu1Data.op_v_pos_iq_kd      = MB_PID_TO_FLOAT(ip->op_v_pos_iq.kd);
    Cpu2ToCpu1Data.op_v_pos_iq_out_max = MB_PID_TO_FLOAT(ip->op_v_pos_iq.out_max);
    Cpu2ToCpu1Data.op_v_pos_iq_out_min = MB_PID_TO_FLOAT(ip->op_v_pos_iq.out_min);
    Cpu2ToCpu1Data.op_v_pos_id_kp      = MB_PID_TO_FLOAT(ip->op_v_pos_id.kp);
    Cpu2ToCpu1Data.op_v_pos_id_ki      = MB_PID_TO_FLOAT(ip->op_v_pos_id.ki);
    Cpu2ToCpu1Data.op_v_pos_id_kd      = MB_PID_TO_FLOAT(ip->op_v_pos_id.kd);
    Cpu2ToCpu1Data.op_v_pos_id_out_max = MB_PID_TO_FLOAT(ip->op_v_pos_id.out_max);
    Cpu2ToCpu1Data.op_v_pos_id_out_min = MB_PID_TO_FLOAT(ip->op_v_pos_id.out_min);
    Cpu2ToCpu1Data.op_v_neg_iq_kp      = MB_PID_TO_FLOAT(ip->op_v_neg_iq.kp);
    Cpu2ToCpu1Data.op_v_neg_iq_ki      = MB_PID_TO_FLOAT(ip->op_v_neg_iq.ki);
    Cpu2ToCpu1Data.op_v_neg_iq_kd      = MB_PID_TO_FLOAT(ip->op_v_neg_iq.kd);
    Cpu2ToCpu1Data.op_v_neg_iq_out_max = MB_PID_TO_FLOAT(ip->op_v_neg_iq.out_max);
    Cpu2ToCpu1Data.op_v_neg_iq_out_min = MB_PID_TO_FLOAT(ip->op_v_neg_iq.out_min);
    Cpu2ToCpu1Data.op_v_neg_id_kp      = MB_PID_TO_FLOAT(ip->op_v_neg_id.kp);
    Cpu2ToCpu1Data.op_v_neg_id_ki      = MB_PID_TO_FLOAT(ip->op_v_neg_id.ki);
    Cpu2ToCpu1Data.op_v_neg_id_kd      = MB_PID_TO_FLOAT(ip->op_v_neg_id.kd);
    Cpu2ToCpu1Data.op_v_neg_id_out_max = MB_PID_TO_FLOAT(ip->op_v_neg_id.out_max);
    Cpu2ToCpu1Data.op_v_neg_id_out_min = MB_PID_TO_FLOAT(ip->op_v_neg_id.out_min);
    Cpu2ToCpu1Data.dc_v_pos_cal =
        SelectDcRailCal(g_mb_inv_cal.dc_v_pos_cal, g_mb_rect_cal.dc_v_pos_cal);
    Cpu2ToCpu1Data.dc_v_neg_cal =
        SelectDcRailCal(g_mb_inv_cal.dc_v_neg_cal, g_mb_rect_cal.dc_v_neg_cal);

    /* Transducer full-scale ("max sense") calibration -- these registers
     * already existed in the Modbus map (MbRectCal_t/MbInvCal_t), matching
     * ref's own InputVMax/BattVMax/DcVPosMax/RectBridgeIMax/OpVMax/InvVMax/
     * BypVMax/InvIMax naming exactly, but were never relayed to CPU1 or
     * consumed anywhere -- wired up now so current/voltage transducer
     * ratings can actually be calibrated per board, same as ref. */
    Cpu2ToCpu1Data.input_v_fullscale_V      = (float)g_mb_rect_cal.input_v_max * 0.1f;
    Cpu2ToCpu1Data.input_i_fullscale_A      = (float)g_mb_rect_cal.input_i_max * 0.1f;
    Cpu2ToCpu1Data.batt_v_fullscale_V       = (float)g_mb_rect_cal.batt_v_max * 0.1f;
    Cpu2ToCpu1Data.dc_v_fullscale_V         = (float)g_mb_rect_cal.dc_v_pos_max * 0.1f;
    Cpu2ToCpu1Data.rect_bridge_curr_fullscale_A  = (float)g_mb_rect_cal.rect_bridge_i_max * 0.1f;
    Cpu2ToCpu1Data.boost_bridge_curr_fullscale_A = (float)g_mb_rect_cal.boost1_bridge_i_max * 0.1f;
    Cpu2ToCpu1Data.output_v_fullscale_V     = (float)g_mb_inv_cal.out_v_max * 0.1f;
    Cpu2ToCpu1Data.output_i_fullscale_A     = (float)g_mb_inv_cal.out_i_max * 0.1f;
    Cpu2ToCpu1Data.inv_v_fullscale_V        = (float)g_mb_inv_cal.inv_v_max * 0.1f;
    Cpu2ToCpu1Data.inv_bridge_curr_fullscale_A = (float)g_mb_inv_cal.inv_i_max * 0.1f;
    Cpu2ToCpu1Data.bypass_v_fullscale_V     = (float)g_mb_inv_cal.bypass_v_max * 0.1f;

    Cpu2ToCpu1Data.inv_dc_ok_level_V       = (float)ia->dc_ok_level * 0.1f;
    /* dc_ov_level/dc_uv_level are per-capacitor volts x10 directly (matching
     * UPS_Inv_P65x's dcovlevel/dcuvlevel convention -- no halving), same as
     * every other 0.1f-scaled register here. Previously 0.05f, which
     * silently expected the register to hold TOTAL bus volts x10 instead --
     * meant entering the same per-cap trip voltage as the ref project
     * required a register value 20x larger (e.g. 8500 instead of 425 for a
     * 425V/cap trip), a dangerous mismatch for anyone carrying over
     * settings/habits from the reference design. */
    Cpu2ToCpu1Data.inv_dc_ov_level_V       = (float)ia->dc_ov_level * 0.1f;
    Cpu2ToCpu1Data.inv_dc_uv_level_V       = (float)ia->dc_uv_level * 0.1f;
    Cpu2ToCpu1Data.inv_ot_trip_level_C     = (float)ia->ot_trip_level * 0.1f;
    Cpu2ToCpu1Data.inv_ot_alarm_level_C    = (float)ia->ot_alarm_level * 0.1f;
    Cpu2ToCpu1Data.inv_overload_110_time_s = (float)ia->overload_110_time * 0.1f;
    Cpu2ToCpu1Data.inv_overload_125_time_s = (float)ia->overload_125_time * 0.1f;
    Cpu2ToCpu1Data.inv_overload_150_time_s = (float)ia->overload_150_time * 0.1f;
    Cpu2ToCpu1Data.inv_dc_ov_delay_ms      = ia->dc_ov_delay;
    Cpu2ToCpu1Data.inv_dc_uv_delay_ms      = ia->dc_uv_delay;
    Cpu2ToCpu1Data.inv_ot_trip_delay_ms    = ia->ot_trip_delay;
    Cpu2ToCpu1Data.inv_oc_delay_ms         = ia->oc_delay;
    Cpu2ToCpu1Data.inv_dsat_disable        = ia->dsat_disable;
    Cpu2ToCpu1Data.inv_dsat_level_V        = (float)ia->dsat_level * 0.1f;
    Cpu2ToCpu1Data.inv_dsat_delay_ms       = ia->dsat_delay;

    Cpu2ToCpu1Data.rect_sw_freq_hz         = (float)e->sw_freq_rect;
    Cpu2ToCpu1Data.rect_charger_sw_freq_hz = (float)e->sw_freq_charger;
    Cpu2ToCpu1Data.rect_booster_sw_freq_hz = (float)e->sw_freq_booster;
    Cpu2ToCpu1Data.rect_dead_band_ns       = (float)e->dead_band;
    Cpu2ToCpu1Data.rect_g_hc               = MB_PID_TO_FLOAT(e->g_hc);
    Cpu2ToCpu1Data.rect_g_recc             = MB_PID_TO_FLOAT(e->g_recc);
    Cpu2ToCpu1Data.rect_g_vff              = MB_PID_TO_FLOAT(e->g_vff);
    Cpu2ToCpu1Data.rect_g_iz               = MB_PID_TO_FLOAT(e->g_iz);
    Cpu2ToCpu1Data.rect_peak_curr_limit_A  = (float)e->peak_curr_limit * 0.1f;
    Cpu2ToCpu1Data.boost_peak_curr_limit_A = (float)e->boost_peak_curr_limit * 0.1f;
    Cpu2ToCpu1Data.rect_dc_voltage_ref_V   = (float)e->dc_voltage_ref * 0.1f;
    Cpu2ToCpu1Data.boost_voltage_ref_V     = (float)e->boost_voltage_ref * 0.1f;
    Cpu2ToCpu1Data.buck_to_boost_v_V       = (float)e->buck_to_boost_v * 0.1f;
    Cpu2ToCpu1Data.boost_to_buck_v_V       = (float)e->boost_to_buck_v * 0.1f;
    Cpu2ToCpu1Data.rect_rated_current_A    = (float)e->rated_current * 0.1f;
    Cpu2ToCpu1Data.rect_curr_ref_limit_A   = (float)e->rect_curr_ref_limit * 0.1f;
    Cpu2ToCpu1Data.rect_rev_pwr_thresh_kW  = (float)(int16_t)e->rect_rev_pwr_threshold * 0.1f;
    Cpu2ToCpu1Data.rect_rev_pwr_trip_ms    = e->rect_rev_pwr_trip_dly;
    Cpu2ToCpu1Data.rect_harm_enable        = BuildRectHarmEnableMask(h);
    Cpu2ToCpu1Data.rect_harm_mu =
        (h->harm_mu > 0U && h->harm_mu < 1000U)
        ? (float)h->harm_mu * 0.001f : 0.1f;

    Cpu2ToCpu1Data.ip_i_pos_iq_kp      = MB_PID_TO_FLOAT(p->ip_i_pos_iq.kp);
    Cpu2ToCpu1Data.ip_i_pos_iq_ki      = MB_PID_TO_FLOAT(p->ip_i_pos_iq.ki);
    Cpu2ToCpu1Data.ip_i_pos_iq_kd      = MB_PID_TO_FLOAT(p->ip_i_pos_iq.kd);
    Cpu2ToCpu1Data.ip_i_pos_iq_out_min = MB_PID_TO_FLOAT(p->ip_i_pos_iq.out_min);
    Cpu2ToCpu1Data.ip_i_pos_iq_out_max = MB_PID_TO_FLOAT(p->ip_i_pos_iq.out_max);
    Cpu2ToCpu1Data.ip_i_pos_id_kp      = MB_PID_TO_FLOAT(p->ip_i_pos_id.kp);
    Cpu2ToCpu1Data.ip_i_pos_id_ki      = MB_PID_TO_FLOAT(p->ip_i_pos_id.ki);
    Cpu2ToCpu1Data.ip_i_pos_id_kd      = MB_PID_TO_FLOAT(p->ip_i_pos_id.kd);
    Cpu2ToCpu1Data.ip_i_pos_id_out_min = MB_PID_TO_FLOAT(p->ip_i_pos_id.out_min);
    Cpu2ToCpu1Data.ip_i_pos_id_out_max = MB_PID_TO_FLOAT(p->ip_i_pos_id.out_max);
    Cpu2ToCpu1Data.ip_i_neg_iq_kp      = MB_PID_TO_FLOAT(p->ip_i_neg_iq.kp);
    Cpu2ToCpu1Data.ip_i_neg_iq_ki      = MB_PID_TO_FLOAT(p->ip_i_neg_iq.ki);
    Cpu2ToCpu1Data.ip_i_neg_iq_kd      = MB_PID_TO_FLOAT(p->ip_i_neg_iq.kd);
    Cpu2ToCpu1Data.ip_i_neg_iq_out_min = MB_PID_TO_FLOAT(p->ip_i_neg_iq.out_min);
    Cpu2ToCpu1Data.ip_i_neg_iq_out_max = MB_PID_TO_FLOAT(p->ip_i_neg_iq.out_max);
    Cpu2ToCpu1Data.ip_i_neg_id_kp      = MB_PID_TO_FLOAT(p->ip_i_neg_id.kp);
    Cpu2ToCpu1Data.ip_i_neg_id_ki      = MB_PID_TO_FLOAT(p->ip_i_neg_id.ki);
    Cpu2ToCpu1Data.ip_i_neg_id_kd      = MB_PID_TO_FLOAT(p->ip_i_neg_id.kd);
    Cpu2ToCpu1Data.ip_i_neg_id_out_min = MB_PID_TO_FLOAT(p->ip_i_neg_id.out_min);
    Cpu2ToCpu1Data.ip_i_neg_id_out_max = MB_PID_TO_FLOAT(p->ip_i_neg_id.out_max);
    Cpu2ToCpu1Data.dc_v_kp      = MB_PID_TO_FLOAT(p->dc_v.kp);
    Cpu2ToCpu1Data.dc_v_ki      = MB_PID_TO_FLOAT(p->dc_v.ki);
    Cpu2ToCpu1Data.dc_v_kd      = MB_PID_TO_FLOAT(p->dc_v.kd);
    Cpu2ToCpu1Data.dc_v_out_min = MB_PID_TO_FLOAT(p->dc_v.out_min);
    Cpu2ToCpu1Data.dc_v_out_max = MB_PID_TO_FLOAT(p->dc_v.out_max);

    Cpu2ToCpu1Data.batt_v_kp               = MB_PID_TO_FLOAT(p->batt_v.kp);
    Cpu2ToCpu1Data.batt_v_ki               = MB_PID_TO_FLOAT(p->batt_v.ki);
    Cpu2ToCpu1Data.batt_v_kd               = MB_PID_TO_FLOAT(p->batt_v.kd);
    Cpu2ToCpu1Data.batt_v_out_min          = MB_PID_TO_FLOAT(p->batt_v.out_min);
    Cpu2ToCpu1Data.batt_v_out_max          = MB_PID_TO_FLOAT(p->batt_v.out_max);
    Cpu2ToCpu1Data.batt_i_kp               = MB_PID_TO_FLOAT(p->batt_i.kp);
    Cpu2ToCpu1Data.batt_i_ki               = MB_PID_TO_FLOAT(p->batt_i.ki);
    Cpu2ToCpu1Data.batt_i_kd               = MB_PID_TO_FLOAT(p->batt_i.kd);
    Cpu2ToCpu1Data.batt_i_out_min          = MB_PID_TO_FLOAT(p->batt_i.out_min);
    Cpu2ToCpu1Data.batt_i_out_max          = MB_PID_TO_FLOAT(p->batt_i.out_max);
    Cpu2ToCpu1Data.boost_v_kp               = MB_PID_TO_FLOAT(p->boost_v.kp);
    Cpu2ToCpu1Data.boost_v_ki               = MB_PID_TO_FLOAT(p->boost_v.ki);
    Cpu2ToCpu1Data.boost_v_kd               = MB_PID_TO_FLOAT(p->boost_v.kd);
    Cpu2ToCpu1Data.boost_v_out_min          = MB_PID_TO_FLOAT(p->boost_v.out_min);
    Cpu2ToCpu1Data.boost_v_out_max          = MB_PID_TO_FLOAT(p->boost_v.out_max);

    Cpu2ToCpu1Data.rect_dc_ov_level_V      = (float)a->dc_ov_level * 0.1f;
    Cpu2ToCpu1Data.rect_dc_ov_delay_ms     = a->dc_ov_delay;
    Cpu2ToCpu1Data.rect_ot_trip_level_C    = (float)a->ot_trip_level * 0.1f;
    Cpu2ToCpu1Data.rect_ot_alarm_level_C   = (float)a->ot_alarm_level * 0.1f;
    Cpu2ToCpu1Data.boost_ot_trip_level_C   = (float)a->boost_ot_trip_level * 0.1f;
    Cpu2ToCpu1Data.boost_ot_alarm_level_C  = (float)a->boost_ot_alarm_level * 0.1f;
    Cpu2ToCpu1Data.rect_overload_102_time_s =
        (a->overload_102_time > 0U)
        ? (float)a->overload_102_time * 0.1f : 3600.0f;
    Cpu2ToCpu1Data.rect_overload_125_time_s = (float)a->overload_125_time * 0.1f;
    Cpu2ToCpu1Data.rect_overload_150_time_s = (float)a->overload_150_time * 0.1f;
    Cpu2ToCpu1Data.rect_power_import_kW    = (float)a->power_import_limit * 0.1f;
    Cpu2ToCpu1Data.rect_power_export_kW    = (float)a->power_export_limit * 0.1f;
    Cpu2ToCpu1Data.rect_ot_delay_ms        = a->ot_delay;
    Cpu2ToCpu1Data.rect_oc_delay_ms        = a->oc_delay;
    Cpu2ToCpu1Data.rect_precharge_holdoff_ms = a->precharge_holdoff_dly;
    Cpu2ToCpu1Data.rect_dsat_disable       = (a->dsat_enable != 0U) ? 0U : 1U;

    Cpu2ToCpu1Data.batt_float_v_V          = (float)u->batt_float_v * 0.1f;
    Cpu2ToCpu1Data.batt_boost_v_V          = (float)u->batt_boost_v * 0.1f;
    Cpu2ToCpu1Data.batt_ext_boost_v_V      = (float)u->batt_ext_boost_v * 0.1f;
    Cpu2ToCpu1Data.batt_low_trip_v_V       = (float)u->batt_low_trip_v * 0.1f;
    Cpu2ToCpu1Data.batt_nominal_v_V        = (float)u->batt_nominal_v * 0.1f;
    Cpu2ToCpu1Data.batt_test_dod_pct       = (float)u->batt_test_dod_pct * 0.1f;
    Cpu2ToCpu1Data.batt_chg_curr_ref_A     = (float)u->batt_chg_current * 0.1f;
    Cpu2ToCpu1Data.rect_ss_con_on_v_V      = (float)u->ss_con_on_v * 0.1f;
    Cpu2ToCpu1Data.input_uv_V              = (float)u->input_uv * 0.1f * RMS_TO_PEAK_F32;
    Cpu2ToCpu1Data.input_ov_V              = (float)u->input_ov * 0.1f * RMS_TO_PEAK_F32;
    Cpu2ToCpu1Data.input_freq_min_hz       = (float)u->input_freq_min * 0.1f;
    Cpu2ToCpu1Data.input_freq_max_hz       = (float)u->input_freq_max * 0.1f;
    Cpu2ToCpu1Data.input_ok_V              = (float)u->input_ok_v * 0.1f * RMS_TO_PEAK_F32;
    Cpu2ToCpu1Data.input_ok_delay_ms       = u->input_ok_delay;
    Cpu2ToCpu1Data.input_fail_delay_ms     = u->input_fail_delay;
    Cpu2ToCpu1Data.fast_mains_fail_V       = (float)u->fast_mains_fail_level * 0.1f * RMS_TO_PEAK_F32;
    Cpu2ToCpu1Data.fast_mains_fail_delay_ms = u->fast_mains_fail_delay;
    Cpu2ToCpu1Data.fast_mains_ov_V         = (float)u->fast_mains_ov_level * 0.1f * RMS_TO_PEAK_F32;
    Cpu2ToCpu1Data.rect_walk_in_time_ms    = u->walk_in_time;

    Cpu2ToCpu1Data.inv_out_uv_V            = (float)iu->out_uv * 0.1f * RMS_TO_PEAK_F32;
    Cpu2ToCpu1Data.inv_out_ov_V            = (float)iu->out_ov * 0.1f * RMS_TO_PEAK_F32;
    Cpu2ToCpu1Data.inv_out_ok_V            = (float)iu->out_ok_voltage * 0.1f * RMS_TO_PEAK_F32;
    Cpu2ToCpu1Data.inv_voltage_ref_V       = (float)iu->out_voltage_ref * 0.1f;
    Cpu2ToCpu1Data.inv_out_uv_delay_ms     = iu->out_uv_delay;
    Cpu2ToCpu1Data.inv_out_ov_delay_ms     = iu->out_ov_delay;
    Cpu2ToCpu1Data.inv_out_ok_delay_ms     = iu->out_ok_delay;
    Cpu2ToCpu1Data.inv_byp_uv_V            = (float)iu->bypass_uv * 0.1f * RMS_TO_PEAK_F32;
    Cpu2ToCpu1Data.inv_byp_ov_V            = (float)iu->bypass_ov * 0.1f * RMS_TO_PEAK_F32;
    Cpu2ToCpu1Data.inv_byp_ok_V            = (float)iu->bypass_ok_voltage * 0.1f * RMS_TO_PEAK_F32;
    Cpu2ToCpu1Data.inv_byp_freq_min_hz     = (float)iu->bypass_freq_min * 0.1f;
    Cpu2ToCpu1Data.inv_byp_freq_max_hz     = (float)iu->bypass_freq_max * 0.1f;
    Cpu2ToCpu1Data.inv_byp_uv_delay_ms     = iu->bypass_uv_delay;
    Cpu2ToCpu1Data.inv_byp_ov_delay_ms     = iu->bypass_ov_delay;
    Cpu2ToCpu1Data.inv_byp_freq_delay_ms   = iu->bypass_freq_delay;
    Cpu2ToCpu1Data.inv_byp_fail_delay_ms   = iu->bypass_fail_delay;
    Cpu2ToCpu1Data.inv_byp_ok_delay_ms     = iu->bypass_ok_delay;

    memcpy((void *)&Cpu2ToCpu1Data.inv_off_cal, (const void *)&g_mb_inv_off_cal,
           sizeof(Cpu2ToCpu1Data.inv_off_cal));
    memcpy((void *)&Cpu2ToCpu1Data.rect_adc_cal, (const void *)&g_mb_rect_adc_cal,
           sizeof(Cpu2ToCpu1Data.rect_adc_cal));
}

static void AutoOffset_Service(void)
{
    uint16_t changed = 0U;

    /* INV calibration complete: copy results and save to FRAM */
    if((Cpu2ToCpu1Data.inv_auto_offset_req != 0U) &&
       (Cpu1ToCpu2Data.inv_auto_offset_done != 0U))
    {
        memcpy((void *)&g_mb_inv_off_cal,
               (const void *)&Cpu1ToCpu2Data.inv_auto_offset_result,
               sizeof(g_mb_inv_off_cal));
        Cpu2ToCpu1Data.inv_auto_offset_req = 0U;
        PublishCpu2ParamsFromModbus();
        FRAM_BackupParams();
        IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);
        changed = 1U;
    }

    /* RECT calibration complete: copy results and save to FRAM */
    if((Cpu2ToCpu1Data.rect_auto_offset_req != 0U) &&
       (Cpu1ToCpu2Data.rect_auto_offset_done != 0U))
    {
        memcpy((void *)&g_mb_rect_adc_cal,
               (const void *)&Cpu1ToCpu2Data.rect_auto_offset_result,
               sizeof(g_mb_rect_adc_cal));
        Cpu2ToCpu1Data.rect_auto_offset_req = 0U;
        PublishCpu2ParamsFromModbus();
        FRAM_BackupParams();
        IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);
        changed = 1U;
    }

    /* CPU1 reported error ??? abort both captures */
    if((Cpu1ToCpu2Data.auto_offset_error != 0U) &&
       ((Cpu2ToCpu1Data.inv_auto_offset_req != 0U) || (Cpu2ToCpu1Data.rect_auto_offset_req != 0U)))
    {
        Cpu2ToCpu1Data.inv_auto_offset_req = 0U;
        Cpu2ToCpu1Data.rect_auto_offset_req = 0U;
        changed = 1U;
    }

    if(changed != 0U)
    {
        g_pending_cmd = 1U;
    }
}

static uint16_t AutoOffset_BootWindowOpen(void)
{
    return (g_task_1ms_count <= AUTO_OFFSET_BOOT_WINDOW_TICKS) ? 1U : 0U;
}

void AutoOffset_TriggerFromModbus(uint16_t start_reg, uint16_t count)
{
    uint32_t end_reg = (uint32_t)start_reg + (uint32_t)count;
    uint16_t trigger = 0U;

    if((count != 0U) &&
       ((uint32_t)start_reg <= (uint32_t)MB_REG_INV_AUTO_OFFSET_CAL) &&
       (end_reg > (uint32_t)MB_REG_INV_AUTO_OFFSET_CAL) &&
       (g_mb_inv_alarm.auto_offset_cal != 0U))
    {
        trigger = 1U;
        g_mb_inv_alarm.auto_offset_cal = 0U;
        FRAM_WriteParamRange((uint16_t)MB_REG_INV_AUTO_OFFSET_CAL, 1U);
    }

    if((count != 0U) &&
       ((uint32_t)start_reg <= (uint32_t)MB_REG_RECT_AUTO_OFFSET_CAL) &&
       (end_reg > (uint32_t)MB_REG_RECT_AUTO_OFFSET_CAL) &&
       (g_mb_rect_alarm.auto_offset_cal != 0U))
    {
        trigger = 1U;
        g_mb_rect_alarm.auto_offset_cal = 0U;
        FRAM_WriteParamRange((uint16_t)MB_REG_RECT_AUTO_OFFSET_CAL, 1U);
    }

    if(trigger != 0U)
    {
        if((AutoOffset_BootWindowOpen() != 0U) &&
           (Cpu2ToCpu1Data.inv_auto_offset_req == 0U) &&
           (Cpu2ToCpu1Data.rect_auto_offset_req == 0U))
        {
            Cpu2ToCpu1Data.inv_auto_offset_req = 1U;
            Cpu2ToCpu1Data.rect_auto_offset_req = 1U;
        }

        PublishCpu2ParamsFromModbus();
        g_pending_cmd = 1U;
    }
}

void Cpu2_OnHoldingRegsWritten(uint16_t start_reg, uint16_t count)
{
    AutoOffset_TriggerFromModbus(start_reg, count);
}

/*============================================================================
 * DEFAULT ISR
 *===========================================================================*/
#pragma DATA_SECTION(g_fault_pievect_cpu2, ".cpu2_debug")
volatile uint16_t g_fault_pievect_cpu2 = 0U;
#pragma DATA_SECTION(g_fault_vectid_cpu2, ".cpu2_debug")
volatile uint16_t g_fault_vectid_cpu2  = 0U;
#pragma DATA_SECTION(g_fault_pieier_cpu2, ".cpu2_debug")
volatile uint16_t g_fault_pieier_cpu2  = 0U;
#pragma DATA_SECTION(g_fault_pieifr_cpu2, ".cpu2_debug")
volatile uint16_t g_fault_pieifr_cpu2  = 0U;
#pragma DATA_SECTION(g_fault_pie_group_cpu2, ".cpu2_debug")
volatile uint16_t g_fault_pie_group_cpu2 = 0U;
#pragma DATA_SECTION(g_fault_pie_channel_cpu2, ".cpu2_debug")
volatile uint16_t g_fault_pie_channel_cpu2 = 0U;

#define CPU2_FAULT_SRC_UNKNOWN   0U
#define CPU2_FAULT_SRC_TIMER0    1U
#define CPU2_FAULT_SRC_CIPC0     2U
#define CPU2_FAULT_SRC_CIPC1     3U
#define CPU2_FAULT_SRC_CIPC2     4U
#define CPU2_FAULT_SRC_CIPC3     5U
#define CPU2_FAULT_SRC_NMI       6U
#define CPU2_FAULT_SRC_ILLEGAL   7U

#pragma DATA_SECTION(g_fault_source_cpu2, ".cpu2_debug")
volatile uint16_t g_fault_source_cpu2 = CPU2_FAULT_SRC_UNKNOWN;

#pragma DATA_SECTION(g_cpu2_error_file, ".cpu2_debug")
#pragma DATA_SECTION(g_cpu2_error_line, ".cpu2_debug")
volatile const char *g_cpu2_error_file = (const char *)0;
volatile uint32_t g_cpu2_error_line = 0UL;

__interrupt void CPU2_defaultISR(void)
{
    uint16_t pieVect = HWREGH(PIECTRL_BASE + PIE_O_CTRL);
    uint16_t group;
    uint16_t channel;

    g_fault_pievect_cpu2 = pieVect & PIE_CTRL_PIEVECT_M;
    if(g_fault_pievect_cpu2 >= PIEVECTTABLEEXTENSION_BASE)
    {
        g_fault_vectid_cpu2 =
            (uint16_t)(128U + ((g_fault_pievect_cpu2 - PIEVECTTABLEEXTENSION_BASE) / 2U));
    }
    else if(g_fault_pievect_cpu2 >= PIEVECTTABLEMAIN_BASE)
    {
        g_fault_vectid_cpu2 =
            (uint16_t)((g_fault_pievect_cpu2 - PIEVECTTABLEMAIN_BASE) / 2U);
    }
    else
    {
        g_fault_vectid_cpu2 = 0U;
    }
    g_fault_source_cpu2 = CPU2_FAULT_SRC_UNKNOWN;

    if((g_fault_vectid_cpu2 >= 0x20U) && (g_fault_vectid_cpu2 <= 0x7FU))
    {
        group = (uint16_t)(((g_fault_vectid_cpu2 - 0x20U) / 8U) + 1U);
        channel = (uint16_t)(((g_fault_vectid_cpu2 - 0x20U) % 8U) + 1U);

        g_fault_pie_group_cpu2 = group;
        g_fault_pie_channel_cpu2 = channel;
        g_fault_pieier_cpu2 =
            HWREGH(PIECTRL_BASE + PIE_O_IER1 + ((uint32_t)(group - 1U) * 2UL));
        g_fault_pieifr_cpu2 =
            HWREGH(PIECTRL_BASE + PIE_O_IFR1 + ((uint32_t)(group - 1U) * 2UL));

        if((group == 1U) && (channel == 7U))  { g_fault_source_cpu2 = CPU2_FAULT_SRC_TIMER0; }
    }
    else if(g_fault_vectid_cpu2 == (uint16_t)(INT_CIPC0 >> 16U))
    {
        g_fault_pie_group_cpu2 = 1U;
        g_fault_pie_channel_cpu2 = 13U;
        g_fault_pieier_cpu2 = HWREGH(PIECTRL_BASE + PIE_O_IER1);
        g_fault_pieifr_cpu2 = HWREGH(PIECTRL_BASE + PIE_O_IFR1);
        g_fault_source_cpu2 = CPU2_FAULT_SRC_CIPC0;
    }
    else if(g_fault_vectid_cpu2 == (uint16_t)(INT_CIPC1 >> 16U))
    {
        g_fault_pie_group_cpu2 = 1U;
        g_fault_pie_channel_cpu2 = 14U;
        g_fault_pieier_cpu2 = HWREGH(PIECTRL_BASE + PIE_O_IER1);
        g_fault_pieifr_cpu2 = HWREGH(PIECTRL_BASE + PIE_O_IFR1);
        g_fault_source_cpu2 = CPU2_FAULT_SRC_CIPC1;
    }
    else if(g_fault_vectid_cpu2 == (uint16_t)(INT_CIPC2 >> 16U))
    {
        g_fault_pie_group_cpu2 = 1U;
        g_fault_pie_channel_cpu2 = 15U;
        g_fault_pieier_cpu2 = HWREGH(PIECTRL_BASE + PIE_O_IER1);
        g_fault_pieifr_cpu2 = HWREGH(PIECTRL_BASE + PIE_O_IFR1);
        g_fault_source_cpu2 = CPU2_FAULT_SRC_CIPC2;
    }
    else if(g_fault_vectid_cpu2 == (uint16_t)(INT_CIPC3 >> 16U))
    {
        g_fault_pie_group_cpu2 = 1U;
        g_fault_pie_channel_cpu2 = 16U;
        g_fault_pieier_cpu2 = HWREGH(PIECTRL_BASE + PIE_O_IER1);
        g_fault_pieifr_cpu2 = HWREGH(PIECTRL_BASE + PIE_O_IFR1);
        g_fault_source_cpu2 = CPU2_FAULT_SRC_CIPC3;
    }
    else if(g_fault_vectid_cpu2 == (uint16_t)(INT_NMI >> 16U))
    {
        g_fault_source_cpu2 = CPU2_FAULT_SRC_NMI;
    }
    else if(g_fault_vectid_cpu2 == (uint16_t)(INT_ILLEGAL >> 16U))
    {
        g_fault_source_cpu2 = CPU2_FAULT_SRC_ILLEGAL;
    }
#ifndef NDEBUG
    ESTOP0;
    for(;;) {}
#else
    SysCtl_resetDevice();
#endif
}

static void CPU2_InstallDefaultVectorCatch(void)
{
    uint16_t i;

    EALLOW;
    for(i = 3U; i < 224U; i++)
    {
        HWREG(PIEVECTTABLE_BASE + (2U * i)) = (uint32_t)CPU2_defaultISR;
    }
    EDIS;
}

void __error__(const char *filename, uint32_t line)
{
    g_cpu2_error_file = filename;
    g_cpu2_error_line = line;
#ifndef NDEBUG
    ESTOP0;
    for(;;) {}
#else
    SysCtl_resetDevice();
#endif
}

/*============================================================================
 * ISR_IPC_CPU1  ???  IPC interrupt from CPU1 (PIE group 1, channel 13)
 * Fired when CPU1 sets any of the IPC flags CPU2 is listening to.
 *===========================================================================*/
__interrupt void ISR_IPC_CPU1(void)
{
    GPIO_writePin(72U, 1U);

    g_cpu2_ipc_isr_count++;
    g_cpu2_flag0_seen_at_entry =
        IPC_isFlagBusyRtoL(IPC_CPU2_L_CPU1_R_BASE,
                           IPC_FLAG_CPU1_TELEMETRY) ? 1U : 0U;

    /* Service SCIA before the high-rate metering work.  CPU1 telemetry
     * drives this ISR once per CPU1 EPWM ISR. */
    MB_RxTick();

    /* --- Telemetry update (IPC_FLAG0) ------------------------------------ */
    if(IPC_isFlagBusyRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU1_TELEMETRY))
    {
        g_cpu2_telemetry_count++;
        /* Copy IPC RAM to local shadow (avoid race on multi-word struct)     */
        memcpy(&s_cpu1_shadow, (const void *)&Cpu1ToCpu2Data, sizeof(Cpu1ToCpu2_t));
        IPC_ackFlagRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU1_TELEMETRY);

        /* Preserve the 10 kHz measurement bandwidth, but do only analyzer
         * accumulation here.  Derived results are published at 1 kHz. */
        Meter_Sample10k(&g_meter, &s_cpu1_shadow);

        /* Preserve high-rate pre/post-fault waveform capture. */
        FaultDiag_WaveSample(&g_wave_cap, &s_cpu1_shadow);

        /* Reset CPU1 comms watchdog */
        g_cpu1_comms_ok    = 1U;
        g_cpu1_hb_watchdog = 0U;
    }

    /* --- Fault event from CPU1 (IPC_FLAG1) -------------------------------- */
    if(IPC_isFlagBusyRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU1_FAULT))
    {
        IPC_ackFlagRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU1_FAULT);
        /* Trigger waveform + parameter log capture */
        FaultDiag_TriggerFault(&g_wave_cap, &g_param_log);
        /* Seq_Step() applies the fault policy at 1 ms.  In particular,
         * bridge DSAT faults are stage-local and must not force every power
         * stage into SEQ_FAULT from this transport-level interrupt. */
    }

    if(IPC_isFlagBusyRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU1_PWM_STATUS))
    {
        IPC_ackFlagRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU1_PWM_STATUS);
    }

    /* --- CPU1 heartbeat (IPC_FLAG3) --------------------------------------- */
    if(IPC_isFlagBusyRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU1_HEARTBEAT))
    {
        IPC_ackFlagRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU1_HEARTBEAT);
        g_cpu1_hb_watchdog = 0U;
    }

    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
    GPIO_writePin(72U, 0U);
}

/*============================================================================
 * ISR_CPU2_TIMER2  -  1 ms task (CPU INT14)
 *===========================================================================*/
__interrupt void ISR_CPU2_TIMER2(void)
{
    static uint32_t s_cpu2_util_acc = 0UL;
    static uint16_t s_cpu2_util_cnt = 0U;

    CPUTimer_clearOverflowFlag(CPUTIMER2_BASE);
    /* Timer2 is CPU INT14, so CIPC0/CPU INT1 can preempt after EINT. */
    EINT;

    uint32_t cpu2_t0 = CPUTimer_getTimerCount(CPUTIMER1_BASE);

    /* Take a coherent input snapshot before allowing the fast IPC ISR to
     * preempt and refresh s_cpu1_shadow. */
    memcpy(&s_cpu1_1ms_shadow, &s_cpu1_shadow, sizeof(Cpu1ToCpu2_t));

    g_task_1ms_count++;

    if(IPC_isFlagBusyRtoL(IPC_CPU2_L_CPU1_R_BASE,
                          IPC_FLAG_CPU1_TELEMETRY))
    {
        g_cpu2_flag0_pending_ticks++;
    }

    /* Step 1: Publish derived metering at 1 kHz from the analyzers that are
     * accumulated at 10 kHz in the telemetry IPC ISR. */
    Meter_Publish1ms(&g_meter, &s_cpu1_1ms_shadow);

    /* Step 2: Protection logic -- runs first so this tick's fault flags are
     * fresh by the time the sequencer reads them below (previously ran
     * after the sequencer and was never read by it at all). */
    ProtLogic_Step(&g_meter, &s_cpu1_1ms_shadow, &g_cpu2_fault_flags);

    /* Step 2b: Overall sequencer/policy.  This must run before the rectifier
     * step: it owns g_rectseq.enable_req, so the rectifier must consume this
     * tick's request rather than observing a one-tick-old zero and entering
     * IDLE before the policy can restore it. */
    Seq_Step(&g_seq_state, &g_meter, &s_cpu1_1ms_shadow, (Cpu2ToCpu1_t *)&Cpu2ToCpu1Data,
             g_cpu2_fault_flags);

    /* Step 2c: Rectifier precharge/contactor sequencer.  Mains qualification
     * and fault checks are evaluated after the current enable policy, so a
     * transient policy update cannot be misinterpreted as an operator stop. */
    RectSeq_Step(&g_rectseq, &s_cpu1_1ms_shadow, &g_meter,
                 (Cpu2ToCpu1_t *)&Cpu2ToCpu1Data, g_cpu2_fault_flags);

    /* Step 3: Static bypass transfer/retransfer sequencer -- runs after
     * Seq_Step() so it reads this tick's g_seq_state, not last tick's. */
    BypassSeq_Step(&g_stsw, &s_cpu1_1ms_shadow, (Cpu2ToCpu1_t *)&Cpu2ToCpu1Data,
                   g_seq_state);

    /* Stable Modbus service independent of CPU1 PWM/IPC frequency.  The IPC
     * ISR provides additional low-latency RX polling, but never its timebase. */
    MB_RxTick();
    MB_TimeTick1ms();

#if CPU2_HMI_BOOT_INIT_ENABLE
    /* Step 3: HMI RS-485 tick.  Drain SCIB every 1 ms so the RX FIFO cannot
     * overflow between slower 10 ms background tasks. */
    HMI_Comm_10ms(&g_meter, g_seq_state);
#endif

    /* Step 4: CPU1 comms watchdog */
    g_cpu1_hb_watchdog++;
    if(g_cpu1_hb_watchdog > CPU1_HB_TIMEOUT_MS)   /* real CPU1 comms loss */
    {
#if BENCH_DISABLE_ALL_WATCHDOGS || BENCH_DISABLE_ALL_FAULTS
        /* Unpowered table test: keep the PWM sequencer available even if
         * the other core is briefly halted by the debugger. */
        g_cpu1_hb_watchdog = CPU1_HB_TIMEOUT_MS;
#else
        g_cpu1_comms_ok    = 0U;
        g_cpu1_hb_watchdog = CPU1_HB_TIMEOUT_MS;  /* Clamp                 */
        g_seq_state        = SEQ_FAULT;
#endif
    }

    /* Step 5: Send CPU2 heartbeat to CPU1 every 10 ms */
    if(((g_task_1ms_count % 10UL) == 0UL)
#if CPU2_ISR_WORST_CASE_PROFILE_ENABLE
       || 1U
#endif
      )
    {
        Cpu2ToCpu1Data.tx_count++;
        IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_HEARTBEAT);
    }

    /* Step 6: Send pending command to CPU1 */
    if(g_pending_cmd)
    {
        IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_COMMAND);
        g_pending_cmd = 0U;
    }

    /* Step 7: 10 ms background tasks */
    if(((g_task_1ms_count % 10UL) == 0UL)
#if CPU2_ISR_WORST_CASE_PROFILE_ENABLE
       || 1U
#endif
      )
    {
        /* Fault diagnosis parameter log */
        FaultDiag_ParamLog_10ms(&g_param_log, &g_meter);

        /* Temperature MUX scanning (GPIO92/82/88/94 + ADCB11) is owned and
         * driven entirely by CPU1 -- see TempMux_ScanStep() in fan_ctrl.c,
         * called from ISR_CPUTIMER0. CPU2 has no part in it. */
    }

    /* CPU2 ISR utilization measurement */
    s_cpu2_util_acc += cpu2_t0 - CPUTimer_getTimerCount(CPUTIMER1_BASE);
    s_cpu2_util_cnt++;
    if(s_cpu2_util_cnt >= 1000U)
    {
        uint32_t avg = s_cpu2_util_acc / 1000UL;
        g_cpu2_util_pct10 = (uint16_t)((avg * 1000UL) / 200000UL);
        s_cpu2_util_acc = 0UL;
        s_cpu2_util_cnt = 0U;
    }

}

/*============================================================================
 * HELPER: Copy flash ??? RAM
 *===========================================================================*/
static void CopyRamfuncs_CPU2(void)
{
    memcpy((void *)&RamfuncsRunStart,
           (const void *)&RamfuncsLoadStart,
           (size_t)&RamfuncsLoadSize);
}

/*============================================================================
 * HELPER: Timer setup (CPUTIMER2 = 1 ms)
 *===========================================================================*/
static void Timer_Setup_CPU2(void)
{
    /* CPUTIMER1 ??? free-running 200 MHz counter for ISR utilization measure   */
    CPUTimer_stopTimer(CPUTIMER1_BASE);
    CPUTimer_setPeriod(CPUTIMER1_BASE, 0xFFFFFFFFUL);
    CPUTimer_setPreScaler(CPUTIMER1_BASE, 0U);
    CPUTimer_reloadTimerCounter(CPUTIMER1_BASE);
    /* No interrupt ??? used as a read-only cycle counter                        */
    CPUTimer_startTimer(CPUTIMER1_BASE);

    /* CPUTIMER2 / CPU INT14: low-priority 1 ms scheduler. */
    CPUTimer_stopTimer(CPUTIMER2_BASE);
    CPUTimer_setPeriod(CPUTIMER2_BASE, 200000UL - 1UL);  /* 200 MHz/1000-1 */
    CPUTimer_setPreScaler(CPUTIMER2_BASE, 0U);
    CPUTimer_reloadTimerCounter(CPUTIMER2_BASE);
    CPUTimer_clearOverflowFlag(CPUTIMER2_BASE);
    CPUTimer_enableInterrupt(CPUTIMER2_BASE);
    CPUTimer_startTimer(CPUTIMER2_BASE);
}

/*============================================================================
 * main()  ???  CPU2 entry point
 *===========================================================================*/
int main(void)
{
    /* -----------------------------------------------------------------------
     * 1. Device init (CPU2 side ??? clock already configured by CPU1)
     * -------------------------------------------------------------------- */
    /* CPU1 already performs system-level device init before CPU2 starts. */
#if BENCH_DISABLE_ALL_WATCHDOGS
    /* CPU2 owns a separate watchdog instance from CPU1. */
    SysCtl_disableWatchdog();
#endif

    /* -----------------------------------------------------------------------
     * 2. Copy .TI.ramfunc section from flash to RAM
     * -------------------------------------------------------------------- */
    CopyRamfuncs_CPU2();

    /* -----------------------------------------------------------------------
     * 3. PIE init and default ISR
     * -------------------------------------------------------------------- */
    Interrupt_initModule();
    Interrupt_initVectorTable();
    CPU2_InstallDefaultVectorCatch();

    /* -----------------------------------------------------------------------
     * 4. GPIO for CPU2 peripherals (SCI Modbus/HMI, SPI FRAM/RTC, USB, CAN) */
    GPIO_Setup_CPU2();

    /* -----------------------------------------------------------------------
     * 5. Peripheral init
     * -------------------------------------------------------------------- */
    /* RTC boot init is disabled until RTC/SPI timing is proven non-blocking. */
#if (CPU2_RTC_BOOT_INIT_ENABLE || CPU2_FRAM_BOOT_INIT_ENABLE)
    RTC_SPI_Init();
#endif
#if CPU2_RTC_BOOT_INIT_ENABLE
    RTC_Init();
#endif
#if CPU2_FRAM_BOOT_INIT_ENABLE
    FRAM_Init();
    FRAM_LoadParams();    /* Load Modbus holding registers from FRAM          */
#endif
    MB_Init(1U, 38400UL);
#if CPU2_HMI_BOOT_INIT_ENABLE
    HMI_Init();
#endif

    /* -----------------------------------------------------------------------
     * 6. Data structure init
     * -------------------------------------------------------------------- */
    memset(&g_meter,     0, sizeof(g_meter));
    memset(&g_wave_cap,  0, sizeof(g_wave_cap));
    memset(&g_param_log, 0, sizeof(g_param_log));
    memset(&s_cpu1_shadow, 0, sizeof(s_cpu1_shadow));
    memset(&s_cpu1_1ms_shadow, 0, sizeof(s_cpu1_1ms_shadow));
    memset((void *)&Cpu2ToCpu1Data, 0, sizeof(Cpu2ToCpu1Data));

    Meter_Init(&g_meter);
    Seq_Init();
    RectSeq_Init(&g_rectseq);
    BypassSeq_Init(&g_stsw);
    ProtLogic_Init();
    FaultDiag_Init(&g_wave_cap, &g_param_log);

#if BENCH_DISABLE_ALL_FAULTS
    /* Unpowered PCB test build: protection-input bypasses remain active, but
     * test mode and open loop must come from their Modbus/FRAM registers so
     * the complete parameter path is exercised by the pulse test. */
    g_mb_inv_alarm.dsat_disable  = 1U;
    g_mb_rect_alarm.dsat_enable  = 0U;
#endif

    PublishCpu2ParamsFromModbus();

    g_seq_state = SEQ_INIT;

    /* -----------------------------------------------------------------------
     * 7. Register ISRs
     * -------------------------------------------------------------------- */
    Interrupt_register(INT_ILLEGAL, &CPU2_defaultISR);
    Interrupt_enable(INT_ILLEGAL);

    Interrupt_register(INT_NMI, &CPU2_defaultISR);

    Interrupt_register(INT_TIMER2, &ISR_CPU2_TIMER2);
    Interrupt_enable(INT_TIMER2);

    /* Use one IPC interrupt source for all CPU1 -> CPU2 events.  The
     * per-EPWM-ISR telemetry interrupt polls and acknowledges fault,
     * PWM-status and heartbeat flags as well, avoiding back-to-back entries from four
     * independently latched CIPC vectors. */
    IPC_registerInterrupt(IPC_CPU2_L_CPU1_R_BASE, IPC_INT0, &ISR_IPC_CPU1);
    IPC_clearFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_ALL);
    IPC_ackFlagRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU1_TELEMETRY |
                                             IPC_FLAG_CPU1_FAULT |
                                             IPC_FLAG_CPU1_PWM_STATUS |
                                             IPC_FLAG_CPU1_HEARTBEAT);

    /* -----------------------------------------------------------------------
     * 8. IPC boot handshake: wait for CPU1, then signal CPU2 ready.
     *    Timeout (~25 ms at 200 MHz) allows CPU2 to proceed alone in a
     *    debug session where CPU1 is halted or not loaded.
     * -------------------------------------------------------------------- */
    {
        uint32_t timeout = 5000000UL;
        while(!IPC_isFlagBusyRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_BOOT_HANDSHAKE) &&
              (--timeout != 0UL)) {}
    }
#if CPU2_RTC_BOOT_INIT_ENABLE
    (void)MB_RTC_RefreshReadback();    /* Read initial RTC time after peripheral init */
#endif

    if(IPC_isFlagBusyRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_BOOT_HANDSHAKE))
    {
        IPC_ackFlagRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_BOOT_HANDSHAKE);
        IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_BOOT_HANDSHAKE);
        IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);
    }

    /* -----------------------------------------------------------------------
     * 10. Start 1ms timer and enable interrupts
     * -------------------------------------------------------------------- */
    Timer_Setup_CPU2();
    g_seq_state = SEQ_IDLE;

    EINT;
    ERTM;

    /* -----------------------------------------------------------------------
     * 11. Background loop
     * -------------------------------------------------------------------- */
    for(;;)
    {
        SysCtl_serviceWatchdog();

        /* Modbus: feed TX FIFO and process completed RX frames              */
        MB_Task();
#if CPU2_HMI_BOOT_INIT_ENABLE
        HMI_Task();
#endif

#if CPU2_FRAM_BOOT_INIT_ENABLE
        /* FRAM backup: deferred from Modbus write handlers                  */
        if(g_fram_backup_req)
        {
            uint16_t start = g_fram_backup_start;
            uint16_t count = g_fram_backup_count;
            g_fram_backup_req = 0U;
            g_fram_backup_count = 0U;

            if((count == 0U) || (FRAM_WriteParamRange(start, count) == 0U))
            {
                FRAM_BackupParams();
            }
        }

#endif

        if((Cpu2ToCpu1Data.inv_auto_offset_req != 0U) ||
           (Cpu2ToCpu1Data.rect_auto_offset_req != 0U) ||
           (Cpu1ToCpu2Data.inv_auto_offset_done != 0U) ||
           (Cpu1ToCpu2Data.rect_auto_offset_done != 0U) ||
           (Cpu1ToCpu2Data.auto_offset_error != 0U))
        {
            AutoOffset_Service();
        }

        /* TODO: USB HMI background processing                               */
    }

    return 0;
}

