/*******************************************************************************
 * fault_diagnosis.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * Advanced Fault Diagnosis.
 *
 * Features:
 *   1. Pre-fault waveform capture: circular buffer of 200 samples (20 ms at
 *      10 kHz equivalent, achieved by sampling from 1ms IPC telemetry – 20
 *      samples cover one 20ms grid cycle).
 *      Channels: vout_u/v/w, vin_r, vdc, iout_u, ibatt, vbatt.
 *
 *   2. Post-fault waveform capture: 200 additional samples after fault trigger.
 *
 *   3. Parameter log: every 10 ms, keep a circular buffer of 10 pre-fault
 *      entries (100 ms) and capture 10 post-fault entries (100 ms).
 *      Values: RMS voltages, currents, power, DC bus, battery, temperature.
 *
 *   4. Fault log: persistent ring buffer in FRAM (via fram.c).
 *      Each entry includes a CPU2 tick snapshot, fault codes, and key parameter snapshot.
 *
 * FaultDiag_WaveSample() called every IPC telemetry update (1 ms in ISR).
 * FaultDiag_TriggerFault() called on fault event.
 * FaultDiag_ParamLog_10ms() called every 10 ms from background.
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/ups_metering.h"
#include "../include/rtc_ds1390.h"
#include "../include/ipc_shared.h"
#include <string.h>

/* External fault log write function (defined in fram.c) */
extern void FRAM_WriteFaultLog(const FaultLog_t *entry);


/* External fault flags */
extern volatile uint32_t g_cpu2_fault_flags;
extern volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;
extern MeteringData_t g_meter;
extern SequencerState_t g_seq_state;

/* Static fault log ring buffer */
static FaultLog_t  s_fault_log[FAULT_LOG_MAX_ENTRIES];
static uint16_t    s_fault_log_idx = 0U;
static uint16_t    s_total_faults  = 0U;

/* ============================================================================
 * FaultDiag_Init()
 * ========================================================================== */
void FaultDiag_Init(WaveCapture_t *wc, ParamLog_t *pl)
{
    memset(wc, 0, sizeof(WaveCapture_t));
    memset(pl, 0, sizeof(ParamLog_t));
    memset(s_fault_log, 0, sizeof(s_fault_log));
    s_fault_log_idx = 0U;
    s_total_faults  = 0U;
}

/* ============================================================================
 * FaultDiag_WaveSample()
 * Called from ISR_IPC_CPU1 on every CPU1 telemetry update (nominally 10 kHz).
 * Maintains a rolling pre-fault circular buffer.
 * After fault trigger, captures post-fault samples.
 * ========================================================================== */
void FaultDiag_WaveSample(WaveCapture_t *wc, const Cpu1ToCpu2_t *cpu1)
{
    if(wc->capture_done) { return; }   /* Buffer full – don't overwrite       */

    if(!wc->fault_triggered)
    {
        /* Pre-fault: write to circular buffer (overwrites oldest entry)     */
        uint16_t idx = wc->write_idx % WAVE_CAP_SAMPLES_PRE;
        wc->data[idx][WCAP_CH_VOUT_U] = cpu1->vout_u_V;
        wc->data[idx][WCAP_CH_VOUT_V] = cpu1->vout_v_V;
        wc->data[idx][WCAP_CH_VOUT_W] = cpu1->vout_w_V;
        wc->data[idx][WCAP_CH_VIN_R]  = cpu1->vin_r_V;
        wc->data[idx][WCAP_CH_VDC]    = cpu1->vdc_total_V;
        wc->data[idx][WCAP_CH_IOUT_U] = cpu1->iout_u_A;
        wc->data[idx][WCAP_CH_IBATT]  = cpu1->ibatt_A;
        wc->data[idx][WCAP_CH_VBATT]  = cpu1->vbatt_V;
        wc->write_idx = (wc->write_idx + 1U) % WAVE_CAP_SAMPLES_PRE;
    }
    else
    {
        /* Post-fault: write sequentially into second half of buffer         */
        if(wc->post_count < WAVE_CAP_SAMPLES_POST)
        {
            uint16_t idx = WAVE_CAP_SAMPLES_PRE + wc->post_count;
            wc->data[idx][WCAP_CH_VOUT_U] = cpu1->vout_u_V;
            wc->data[idx][WCAP_CH_VOUT_V] = cpu1->vout_v_V;
            wc->data[idx][WCAP_CH_VOUT_W] = cpu1->vout_w_V;
            wc->data[idx][WCAP_CH_VIN_R]  = cpu1->vin_r_V;
            wc->data[idx][WCAP_CH_VDC]    = cpu1->vdc_total_V;
            wc->data[idx][WCAP_CH_IOUT_U] = cpu1->iout_u_A;
            wc->data[idx][WCAP_CH_IBATT]  = cpu1->ibatt_A;
            wc->data[idx][WCAP_CH_VBATT]  = cpu1->vbatt_V;
            wc->post_count++;
        }
        else
        {
            wc->capture_done = 1U;   /* Post-fault capture complete          */
        }
    }
}

/* ============================================================================
 * FaultDiag_TriggerFault()
 * Called from ISR_IPC_CPU1 when CPU1 sends fault flag.
 * Freezes pre-fault buffer in place and starts post-fault capture.
 * Also writes a fault log entry to FRAM.
 * ========================================================================== */
void FaultDiag_TriggerFault(WaveCapture_t *wc, ParamLog_t *pl)
{
    if(wc->fault_triggered) { return; }   /* Already in fault capture        */

    wc->fault_triggered = 1U;
    wc->post_count      = 0U;
    wc->capture_done    = 0U;
    RTC_GetTimestamp(&wc->fault_time);

    /* Mark parameter log fault trigger */
    pl->fault_triggered = 1U;
    pl->post_count      = 0U;
    pl->log_done        = 0U;

    /* Write fault log entry to FRAM */
    FaultLog_t entry;
    memset(&entry, 0, sizeof(FaultLog_t));
    RTC_GetTimestamp(&entry.timestamp);
    entry.cpu1_fault_flags     = Cpu1ToCpu2Data.fault_flags;
    entry.cpu1_fault_flags_ext = Cpu1ToCpu2Data.fault_flags_ext;
    entry.cpu2_fault_flags     = g_cpu2_fault_flags;
    entry.seq_state         = g_seq_state;
    entry.vout_u_V          = Cpu1ToCpu2Data.vout_u_V;
    entry.vout_v_V          = Cpu1ToCpu2Data.vout_v_V;
    entry.vout_w_V          = Cpu1ToCpu2Data.vout_w_V;
    entry.vin_r_V           = Cpu1ToCpu2Data.vin_r_V;
    entry.vdc_total_V       = Cpu1ToCpu2Data.vdc_total_V;
    entry.vbatt_V           = Cpu1ToCpu2Data.vbatt_V;
    entry.iout_u_A          = Cpu1ToCpu2Data.iout_u_A;
    entry.ibatt_A           = Cpu1ToCpu2Data.ibatt_A;
    entry.temp_max_c        = g_meter.temp_max_c;
    entry.fault_index       = s_total_faults;

    s_fault_log[s_fault_log_idx] = entry;
    s_fault_log_idx = (s_fault_log_idx + 1U) % FAULT_LOG_MAX_ENTRIES;
    s_total_faults++;

    FRAM_WriteFaultLog(&entry);
}

/* ============================================================================
 * FaultDiag_ParamLog_10ms()
 * Called every 10 ms from the 1ms task tick counter.
 * Maintains a rolling pre-fault parameter log and captures post-fault entries.
 * ========================================================================== */
void FaultDiag_ParamLog_10ms(ParamLog_t *pl, const MeteringData_t *m)
{
    if(pl->log_done) { return; }

    ParamLogEntry_t entry;
    entry.vout_u_rms_V  = m->vout_u_rms_V;
    entry.vout_v_rms_V  = m->vout_v_rms_V;
    entry.vout_w_rms_V  = m->vout_w_rms_V;
    entry.vin_r_rms_V   = m->vin_r_rms_V;
    entry.vdc_total_V   = m->vdc_total_V;
    entry.vbatt_V       = m->vbatt_V;
    entry.iout_u_rms_A  = m->iout_u_rms_A;
    entry.iout_v_rms_A  = m->iout_v_rms_A;
    entry.iout_w_rms_A  = m->iout_w_rms_A;
    entry.ibatt_A       = m->ibatt_A;
    entry.pout_total_kW = m->pout_total_kW;
    entry.temp_max_c    = m->temp_max_c;
    RTC_GetTimestamp(&entry.timestamp);

    if(!pl->fault_triggered)
    {
        /* Pre-fault: circular overwrite of first PARAM_LOG_ENTRIES_PRE entries */
        uint16_t idx = pl->write_idx % PARAM_LOG_ENTRIES_PRE;
        pl->entries[idx] = entry;
        pl->write_idx = (pl->write_idx + 1U) % PARAM_LOG_ENTRIES_PRE;
    }
    else
    {
        /* Post-fault: write sequentially into second half */
        if(pl->post_count < PARAM_LOG_ENTRIES_POST)
        {
            pl->entries[PARAM_LOG_ENTRIES_PRE + pl->post_count] = entry;
            pl->post_count++;
        }
        else
        {
            pl->log_done = 1U;
        }
    }
}
