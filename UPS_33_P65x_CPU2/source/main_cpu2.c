/*******************************************************************************
 * main_cpu2.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * Metering / Sequencer / HMI / Fault Diagnosis / Modbus / FRAM / RTC
 *
 * Execution model:
 * ─────────────────────────────────────────────────────────────────────────────
 *  IPC receive (interrupt-driven):
 *      IPC_FLAG0 (CPU1 telemetry)  : copy Cpu1ToCpu2Data to local shadow,
 *                                    feed waveform capture circular buffer.
 *      IPC_FLAG1 (CPU1 fault)      : trigger fault log + waveform capture.
 *      IPC_FLAG3 (CPU1 heartbeat)  : reset CPU1 watchdog counter.
 *
 *  CPU2 1 ms task (CPUTIMER0):
 *      - Sequencer: state machine step, call Seq_Step()
 *      - Modbus tick: silence timer, call MB_RxTick()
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
 * ─────────────────────────────────────────────────────────────────────────────
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/ipc_shared.h"
#include "../include/modbus_regs.h"
#include "../include/ups_metering.h"
#include <string.h>

/*============================================================================
 * LINKER SYMBOLS
 *===========================================================================*/
extern uint16_t RamfuncsLoadStart;
extern uint16_t RamfuncsLoadSize;
extern uint16_t RamfuncsRunStart;

/*============================================================================
 * ISR RAMFUNC PRAGMA
 *===========================================================================*/
#pragma CODE_SECTION(ISR_CPU2_TIMER0, ".TI.ramfunc")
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

/* Local shadow of latest CPU1 telemetry (copied from IPC RAM in IPC ISR)    */
static Cpu1ToCpu2_t s_cpu1_shadow;

/* Temperature MUX channel currently selected (cycles 0..15 in 10ms task)   */
static uint16_t s_tmux_ch = 0U;

/*============================================================================
 * EXTERN FUNCTION PROTOTYPES (defined in other CPU2 source files)
 *===========================================================================*/
/* metering.c */
extern void Meter_Init(MeteringData_t *m);
extern void Meter_Sample(MeteringData_t *m, const Cpu1ToCpu2_t *cpu1);

/* sequencer.c */
extern void Seq_Init(void);
extern void Seq_Step(SequencerState_t *state, const MeteringData_t *m,
                     const Cpu1ToCpu2_t *cpu1, Cpu2ToCpu1_t *cmd);

/* protection_logic.c */
extern void ProtLogic_Init(void);
extern void ProtLogic_Step(const MeteringData_t *m, const Cpu1ToCpu2_t *cpu1,
                           uint32_t *fault_flags_out);

/* modbus_rtu.c */
extern void MB_Init(void);
extern void MB_RxTick(void);
extern void MB_ProcessFrame(void);

/* hmi_comm.c */
extern void HMI_Init(void);
extern void HMI_Comm_10ms(const MeteringData_t *m, SequencerState_t state);

/* fault_diagnosis.c */
extern void FaultDiag_Init(WaveCapture_t *wc, ParamLog_t *pl);
extern void FaultDiag_WaveSample(WaveCapture_t *wc, const Cpu1ToCpu2_t *cpu1);
extern void FaultDiag_TriggerFault(WaveCapture_t *wc, ParamLog_t *pl);
extern void FaultDiag_ParamLog_10ms(ParamLog_t *pl, const MeteringData_t *m);

/* rtc_comm.c */
extern void RTC_Init(void);
extern void RTC_ReadTime(void);

/* fram.c */
extern void FRAM_Init(void);
extern void FRAM_LoadParams(void);
extern void FRAM_BackupParams(void);

/* gpio_setup_cpu2.c */
extern void GPIO_Setup_CPU2(void);

/* modbus_rtu.c */
extern MbParams_t g_mb_params;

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

static void PublishCpu2ParamsFromModbus(void)
{
    const MbRectUser_t   *u = &g_mb_params.f.rect_user;
    const MbRectAlarm_t  *a = &g_mb_params.f.rect_alarm;
    const MbRectExpert_t *e = &g_mb_params.f.rect_expert;
    const MbRectPid_t    *p = &g_mb_params.f.rect_pid;
    const MbRectHarm_t   *h = &g_mb_params.f.rect_harm;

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

    Cpu2ToCpu1Data.rect_dc_ov_level_V      = (float)a->dc_ov_level * 0.1f;
    Cpu2ToCpu1Data.rect_dc_ov_delay_ms     = a->dc_ov_delay;
    Cpu2ToCpu1Data.rect_ot_trip_level_C    = (float)a->ot_trip_level * 0.1f;
    Cpu2ToCpu1Data.rect_ot_alarm_level_C   = (float)a->ot_alarm_level * 0.1f;
    Cpu2ToCpu1Data.boost_ot_trip_level_C   = (float)a->boost_ot_trip_level * 0.1f;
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
    Cpu2ToCpu1Data.input_uv_V              = (float)u->input_uv * 0.1f;
    Cpu2ToCpu1Data.input_ov_V              = (float)u->input_ov * 0.1f;
    Cpu2ToCpu1Data.input_freq_min_hz       = (float)u->input_freq_min * 0.1f;
    Cpu2ToCpu1Data.input_freq_max_hz       = (float)u->input_freq_max * 0.1f;
    Cpu2ToCpu1Data.rect_walk_in_time_ms    = u->walk_in_time;
    memcpy((void *)&Cpu2ToCpu1Data.inv_off_cal, (const void *)&g_mb_params.f.inv_off_cal,
           sizeof(Cpu2ToCpu1Data.inv_off_cal));
    memcpy((void *)&Cpu2ToCpu1Data.rect_adc_cal, (const void *)&g_mb_params.f.rect_adc_cal,
           sizeof(Cpu2ToCpu1Data.rect_adc_cal));
}

static void AutoOffset_Service(void)
{
    uint16_t changed = 0U;

    if((g_mb_params.f.inv_alarm.auto_offset_cal != 0U) &&
       (Cpu2ToCpu1Data.inv_auto_offset_req == 0U) &&
       (Cpu2ToCpu1Data.rect_auto_offset_req == 0U))
    {
        Cpu2ToCpu1Data.inv_auto_offset_req = 1U;
        changed = 1U;
    }
    else if((g_mb_params.f.rect_alarm.auto_offset_cal != 0U) &&
            (Cpu2ToCpu1Data.inv_auto_offset_req == 0U) &&
            (Cpu2ToCpu1Data.rect_auto_offset_req == 0U))
    {
        Cpu2ToCpu1Data.rect_auto_offset_req = 1U;
        changed = 1U;
    }

    if((Cpu2ToCpu1Data.inv_auto_offset_req != 0U) &&
       (Cpu1ToCpu2Data.inv_auto_offset_done != 0U))
    {
        memcpy((void *)&g_mb_params.f.inv_off_cal,
               (const void *)&Cpu1ToCpu2Data.inv_auto_offset_result,
               sizeof(g_mb_params.f.inv_off_cal));
        Cpu2ToCpu1Data.inv_auto_offset_req = 0U;
        g_mb_params.f.inv_alarm.auto_offset_cal = 0U;
        PublishCpu2ParamsFromModbus();
        FRAM_BackupParams();
        IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);
        changed = 1U;
    }

    if((Cpu2ToCpu1Data.rect_auto_offset_req != 0U) &&
       (Cpu1ToCpu2Data.rect_auto_offset_done != 0U))
    {
        memcpy((void *)&g_mb_params.f.rect_adc_cal,
               (const void *)&Cpu1ToCpu2Data.rect_auto_offset_result,
               sizeof(g_mb_params.f.rect_adc_cal));
        Cpu2ToCpu1Data.rect_auto_offset_req = 0U;
        g_mb_params.f.rect_alarm.auto_offset_cal = 0U;
        PublishCpu2ParamsFromModbus();
        FRAM_BackupParams();
        IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);
        changed = 1U;
    }

    if((Cpu1ToCpu2Data.auto_offset_error != 0U) &&
       ((Cpu2ToCpu1Data.inv_auto_offset_req != 0U) || (Cpu2ToCpu1Data.rect_auto_offset_req != 0U)))
    {
        Cpu2ToCpu1Data.inv_auto_offset_req = 0U;
        Cpu2ToCpu1Data.rect_auto_offset_req = 0U;
        g_mb_params.f.inv_alarm.auto_offset_cal = 0U;
        g_mb_params.f.rect_alarm.auto_offset_cal = 0U;
        changed = 1U;
    }

    if(changed != 0U)
    {
        g_pending_cmd = 1U;
    }
}

/*============================================================================
 * DEFAULT ISR
 *===========================================================================*/
volatile uint16_t g_fault_pievect_cpu2 = 0U;

__interrupt void CPU2_defaultISR(void)
{
    g_fault_pievect_cpu2 = HWREGH(PIECTRL_BASE + PIE_O_CTRL) & 0xFFFEU;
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

/*============================================================================
 * ISR_IPC_CPU1  –  IPC interrupt from CPU1 (PIE group 1, channel 13)
 * Fired when CPU1 sets any of the IPC flags CPU2 is listening to.
 *===========================================================================*/
__interrupt void ISR_IPC_CPU1(void)
{
    /* --- Telemetry update (IPC_FLAG0) ------------------------------------ */
    if(IPC_isFlagBusyRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU1_TELEMETRY))
    {
        /* Copy IPC RAM to local shadow (avoid race on multi-word struct)     */
        memcpy(&s_cpu1_shadow, (const void *)&Cpu1ToCpu2Data, sizeof(Cpu1ToCpu2_t));
        IPC_ackFlagRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU1_TELEMETRY);

        /* Metering now runs directly on the high-rate telemetry samples. */
        Meter_Sample(&g_meter, &s_cpu1_shadow);

        /* Feed waveform capture buffer every 10 kHz sample (1ms IPC → 1 sample here) */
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
        /* Transition sequencer to fault state */
        g_seq_state = SEQ_FAULT;
    }

    /* --- CPU1 heartbeat (IPC_FLAG3) --------------------------------------- */
    if(IPC_isFlagBusyRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU1_HEARTBEAT))
    {
        IPC_ackFlagRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU1_HEARTBEAT);
        g_cpu1_hb_watchdog = 0U;
    }

    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}

/*============================================================================
 * ISR_CPU2_TIMER0  –  1 ms task
 *===========================================================================*/
__interrupt void ISR_CPU2_TIMER0(void)
{
    g_task_1ms_count++;

    /* Step 1: Sequencer */
    Seq_Step(&g_seq_state, &g_meter, &s_cpu1_shadow, (Cpu2ToCpu1_t *)&Cpu2ToCpu1Data);

    /* Step 2: Protection logic */
    ProtLogic_Step(&g_meter, &s_cpu1_shadow, &g_cpu2_fault_flags);

    /* Step 3: Modbus tick */
    MB_RxTick();

    /* Step 4: CPU1 comms watchdog */
    g_cpu1_hb_watchdog++;
    if(g_cpu1_hb_watchdog > 200U)   /* 200 ms without IPC → CPU1 comms loss  */
    {
        g_cpu1_comms_ok    = 0U;
        g_cpu1_hb_watchdog = 200U;  /* Clamp                                  */
        g_seq_state        = SEQ_FAULT;
    }

    /* Step 5: Send CPU2 heartbeat to CPU1 every 10 ms */
    if((g_task_1ms_count % 10UL) == 0UL)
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
    if((g_task_1ms_count % 10UL) == 0UL)
    {
        /* Fault diagnosis parameter log */
        FaultDiag_ParamLog_10ms(&g_param_log, &g_meter);

        /* FRAM backup (every 1000 ms) */
        if((g_task_1ms_count % 1000UL) == 0UL)
        {
            FRAM_BackupParams();
        }

        /* Temperature MUX: advance channel, trigger ADCB11 SW conversion   */
        s_tmux_ch = (s_tmux_ch + 1U) % 16U;
        /* Write channel to GPIO92/82/88/94 – CPU2 requests CPU1 to do this  */
        /* via IPC command, or CPU2 owns these GPIOs after handshake          */
        /* TODO: GPIO_writePin for TMUX S0-S3 and trigger ADCB11 SW SOC      */

        /* HMI 10ms update */
        HMI_Comm_10ms(&g_meter, g_seq_state);
    }

    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}

/*============================================================================
 * HELPER: Copy flash → RAM
 *===========================================================================*/
static void CopyRamfuncs_CPU2(void)
{
    memcpy((void *)&RamfuncsRunStart,
           (const void *)&RamfuncsLoadStart,
           (size_t)&RamfuncsLoadSize);
}

/*============================================================================
 * HELPER: Timer setup (CPUTIMER0 = 1 ms)
 *===========================================================================*/
static void Timer_Setup_CPU2(void)
{
    /* CPU2 has its own CPUTIMER0 instance */
    CPUTimer_stopTimer(CPUTIMER0_BASE);
    CPUTimer_setPeriod(CPUTIMER0_BASE, 200000UL - 1UL);  /* 200 MHz/1000-1   */
    CPUTimer_setPreScaler(CPUTIMER0_BASE, 0U);
    CPUTimer_reloadTimerCounter(CPUTIMER0_BASE);
    CPUTimer_enableInterrupt(CPUTIMER0_BASE);
    CPUTimer_startTimer(CPUTIMER0_BASE);
}

/*============================================================================
 * main()  –  CPU2 entry point
 *===========================================================================*/
int main(void)
{
    /* -----------------------------------------------------------------------
     * 1. Device init (CPU2 side – clock already configured by CPU1)
     * -------------------------------------------------------------------- */
    /* CPU1 already performs system-level device init before CPU2 starts. */

    /* -----------------------------------------------------------------------
     * 2. Copy .TI.ramfunc section from flash to RAM
     * -------------------------------------------------------------------- */
    CopyRamfuncs_CPU2();

    /* -----------------------------------------------------------------------
     * 3. PIE init and default ISR
     * -------------------------------------------------------------------- */
    Interrupt_initModule();
    Interrupt_initVectorTable();

    /* -----------------------------------------------------------------------
     * 4. GPIO for CPU2 peripherals (SCI Modbus/HMI, SPI FRAM/RTC, USB, CAN) */
    GPIO_Setup_CPU2();

    /* -----------------------------------------------------------------------
     * 5. Peripheral init
     * -------------------------------------------------------------------- */
    RTC_Init();
    FRAM_Init();
    FRAM_LoadParams();    /* Load Modbus holding registers from FRAM          */
    MB_Init();
    HMI_Init();

    /* -----------------------------------------------------------------------
     * 6. Data structure init
     * -------------------------------------------------------------------- */
    memset(&g_meter,     0, sizeof(g_meter));
    memset(&g_wave_cap,  0, sizeof(g_wave_cap));
    memset(&g_param_log, 0, sizeof(g_param_log));
    memset(&s_cpu1_shadow, 0, sizeof(s_cpu1_shadow));
    memset((void *)&Cpu2ToCpu1Data, 0, sizeof(Cpu2ToCpu1Data));

    Meter_Init(&g_meter);
    Seq_Init();
    ProtLogic_Init();
    FaultDiag_Init(&g_wave_cap, &g_param_log);
    PublishCpu2ParamsFromModbus();

    g_seq_state = SEQ_INIT;

    /* -----------------------------------------------------------------------
     * 7. Register ISRs
     * -------------------------------------------------------------------- */
    Interrupt_register(INT_TIMER0, &ISR_CPU2_TIMER0);
    Interrupt_enable(INT_TIMER0);

    /* IPC interrupt – CPU2 listens to CPU1 flags */
    Interrupt_register(INT_IPC_1, &ISR_IPC_CPU1);
    Interrupt_enable(INT_IPC_1);
    IPC_clearFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_ALL);

    /* -----------------------------------------------------------------------
     * 8. IPC boot handshake: wait for CPU1, then signal CPU2 ready
     * -------------------------------------------------------------------- */
    while(!IPC_isFlagBusyRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_BOOT_HANDSHAKE)) {}
    IPC_ackFlagRtoL(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_BOOT_HANDSHAKE);
    IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_BOOT_HANDSHAKE);
    IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);

    /* -----------------------------------------------------------------------
     * 9. Read initial RTC time
     * -------------------------------------------------------------------- */
    RTC_ReadTime();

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

        /* Process completed Modbus frames (received via SCIB interrupt)     */
        MB_ProcessFrame();
        AutoOffset_Service();

        /* TODO: USB HMI background processing                               */
    }

    return 0;
}
