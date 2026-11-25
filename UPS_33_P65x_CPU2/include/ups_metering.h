/*******************************************************************************
 * ups_metering.h
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * Metering, sequencer, fault logging and waveform capture type definitions.
 ******************************************************************************/
#ifndef UPS_METERING_H
#define UPS_METERING_H

#include <stdint.h>
#include "rtc_ds1390.h"

/*============================================================================
 * METERING DATA
 * Populated by metering.c every 1 ms; full RMS over one grid cycle (20 ms).
 *===========================================================================*/
typedef struct
{
    /* --- Output voltages (RMS, V) ---------------------------------------- */
    float   vout_u_rms_V;       /* Output phase U RMS voltage (V)            */
    float   vout_v_rms_V;       /* Output phase V RMS voltage (V)            */
    float   vout_w_rms_V;       /* Output phase W RMS voltage (V)            */
    float   vout_avg_rms_V;     /* Average of U/V/W RMS (V)                  */
    float   vout_unbal_pct;     /* Output voltage unbalance (%)              */

    /* --- Input voltages (RMS, V) ----------------------------------------- */
    float   vin_r_rms_V;
    float   vin_y_rms_V;
    float   vin_b_rms_V;
    float   vin_avg_rms_V;

    /* --- Bypass voltages (RMS, V) ---------------------------------------- */
    float   vbypass_r_rms_V;
    float   vbypass_y_rms_V;
    float   vbypass_b_rms_V;

    /* --- Inverter voltages (RMS, V) ------------------------------------- */
    float   vinv_u_rms_V;
    float   vinv_v_rms_V;
    float   vinv_w_rms_V;

    /* --- Output currents (RMS, A) ---------------------------------------- */
    float   iout_u_rms_A;
    float   iout_v_rms_A;
    float   iout_w_rms_A;
    float   iout_avg_rms_A;

    /* --- Input currents (RMS, A) ----------------------------------------- */
    float   iin_r_rms_A;
    float   iin_y_rms_A;
    float   iin_b_rms_A;

    /* --- Bypass and bridge currents (RMS, A) ----------------------------- */
    float   ibypass_r_rms_A;
    float   ibypass_y_rms_A;
    float   ibypass_b_rms_A;
    float   ibridge_inv_u_rms_A;
    float   ibridge_inv_v_rms_A;
    float   ibridge_inv_w_rms_A;
    float   ibridge_rect_r_rms_A;
    float   ibridge_rect_y_rms_A;
    float   ibridge_rect_b_rms_A;

    /* --- DC bus ---------------------------------------------------------- */
    float   vdc_total_V;        /* DC bus total (V)                          */
    float   vdc_pos_V;          /* DC bus positive rail (V)                  */
    float   vdc_neg_V;          /* DC bus negative rail (V)                  */

    /* --- Battery --------------------------------------------------------- */
    float   vbatt_V;            /* Battery voltage (V)                       */
    float   ibatt_A;            /* Battery current (A, + charge)             */
    float   batt_soc_pct;       /* Estimated battery SOC (%)                 */
    float   batt_power_kW;      /* Battery power (kW, + charging)            */

    /* --- Power (per phase and total) ------------------------------------- */
    float   pout_u_kW;          /* Output active power U (kW)                */
    float   pout_v_kW;
    float   pout_w_kW;
    float   pout_total_kW;      /* Total output active power (kW)            */
    float   qout_total_kVAR;    /* Total output reactive power (kVAR)        */
    float   sout_total_kVA;     /* Total output apparent power (kVA)         */
    float   pout_pf;            /* Output power factor                       */
    float   pout_load_pct;      /* Output load as % of rated kVA             */

    float   pin_total_kW;       /* Total input active power (kW)             */
    float   efficiency_pct;     /* UPS efficiency (%)                        */

    /* --- Frequency ------------------------------------------------------- */
    float   grid_freq_hz;       /* Measured grid frequency (Hz)              */
    float   output_freq_hz;     /* Inverter output frequency (Hz)            */
    float   bypass_freq_hz;     /* Bypass voltage frequency (Hz)             */

    /* --- Temperatures (from CPU2 MUX read via IPC or direct ADCB11) ----- */
    float   temp_c[16];         /* All 16 MUX channels in °C (TempMuxCh_t)  */
    float   temp_max_c;         /* Maximum temperature across all channels   */
    uint16_t temp_max_ch;       /* Channel with maximum temperature          */

    /* --- Accumulator state (for RMS running sum) ------------------------- */
    float   acc_vout_u;         /* Running sum of vout_u² for RMS            */
    float   acc_vout_v;
    float   acc_vout_w;
    float   acc_iout_u;
    float   acc_iout_v;
    float   acc_iout_w;
    float   acc_vin_r;
    float   acc_vin_y;
    float   acc_vin_b;
    float   acc_vbypass_r;
    float   acc_vbypass_y;
    float   acc_vbypass_b;
    float   acc_vinv_u;
    float   acc_vinv_v;
    float   acc_vinv_w;
    float   acc_iin_r;
    float   acc_iin_y;
    float   acc_iin_b;
    float   acc_ibypass_r;
    float   acc_ibypass_y;
    float   acc_ibypass_b;
    float   acc_ibridge_inv_u;
    float   acc_ibridge_inv_v;
    float   acc_ibridge_inv_w;
    float   acc_ibridge_rect_r;
    float   acc_ibridge_rect_y;
    float   acc_ibridge_rect_b;
    float   acc_pout_u;         /* Running sum of v×i for active power       */
    float   acc_pout_v;
    float   acc_pout_w;
    float   acc_pin_r;          /* Running sum of input v×i for active power */
    float   acc_pin_y;
    float   acc_pin_b;
    uint16_t acc_count;         /* Samples accumulated in current cycle      */
    uint16_t acc_cycle_samples; /* Target samples per cycle (e.g. 20 @ 1kHz)*/
    uint16_t rms_step;          /* 0=idle, 1–6: deferred sqrtf phase        */
    uint16_t _pad;

    /* --- Mean-square snapshots for deferred sqrtf (set at cycle end) ------ */
    float    ms_vout_u,    ms_vout_v,    ms_vout_w;
    float    ms_iout_u,    ms_iout_v,    ms_iout_w;
    float    ms_vin_r,     ms_vin_y,     ms_vin_b;
    float    ms_vbypass_r, ms_vbypass_y, ms_vbypass_b;
    float    ms_vinv_u,    ms_vinv_v,    ms_vinv_w;
    float    ms_iin_r,     ms_iin_y,     ms_iin_b;
    float    ms_ibypass_r, ms_ibypass_y, ms_ibypass_b;
    float    ms_ibridge_inv_u,  ms_ibridge_inv_v,  ms_ibridge_inv_w;
    float    ms_ibridge_rect_r, ms_ibridge_rect_y, ms_ibridge_rect_b;
} MeteringData_t;

/*============================================================================
 * SEQUENCER STATE
 *===========================================================================*/
typedef enum
{
    SEQ_INIT          = 0,   /* Power-on initialisation                      */
    SEQ_IDLE          = 1,   /* Standby – all power stages off               */
    SEQ_RECT_STARTING = 2,   /* Rectifier starting, DC bus charging          */
    SEQ_DC_BUS_OK     = 3,   /* DC bus charged, ready for inverter           */
    SEQ_INV_STARTING  = 4,   /* Inverter starting, output ramping            */
    SEQ_NORMAL        = 5,   /* Normal operation: inverter on, battery float */
    SEQ_BATT_MODE     = 6,   /* On battery: input lost, inverter from battery*/
    SEQ_BYPASS        = 7,   /* On bypass (manual or auto)                   */
    SEQ_XFER_TO_INV   = 8,   /* Transferring from bypass back to inverter    */
    SEQ_XFER_TO_BYP   = 9,   /* Transferring from inverter to bypass         */
    SEQ_BATT_LOW      = 10,  /* Battery near shutdown – alert                */
    SEQ_SHUTDOWN      = 11,  /* Controlled shutdown sequence                 */
    SEQ_FAULT         = 12,  /* Fault state – all stages off, awaiting reset */
    SEQ_NUM_STATES    = 13
} SequencerState_t;

/* Sequencer state names (for Modbus input register and HMI display) */
extern const char * const SEQ_STATE_NAMES[SEQ_NUM_STATES];

/*============================================================================
 * FAULT LOG ENTRY
 * One entry per fault event; stored in FRAM ring buffer.
 *===========================================================================*/

/** Single fault log entry */
typedef struct
{
    RtcTimestamp_t timestamp;
    uint32_t        cpu1_fault_flags;   /* CPU1 fault flags at time of trip   */
    uint32_t        cpu1_fault_flags_ext; /* CPU1 extended fault flags (CPU1_FAULT2_*) */
    uint32_t        cpu2_fault_flags;   /* CPU2 protection fault flags        */
    SequencerState_t seq_state;         /* Sequencer state at fault           */
    float           vout_u_V;           /* Snapshot of key values at fault    */
    float           vout_v_V;
    float           vout_w_V;
    float           vin_r_V;
    float           vdc_total_V;
    float           vbatt_V;
    float           iout_u_A;
    float           ibatt_A;
    float           temp_max_c;
    uint16_t        fault_index;        /* Log entry index (ring buffer)      */
    uint16_t        _pad;
} FaultLog_t;

#define FAULT_LOG_MAX_ENTRIES   32U     /* Ring buffer size in FRAM           */

/*============================================================================
 * WAVEFORM CAPTURE
 * 20 ms pre-fault + 20 ms post-fault capture at 10 kHz (200 samples each).
 * 8 channels captured per sample (from CPU1 IPC telemetry snapshots).
 *===========================================================================*/
#define WAVE_CAP_CHANNELS       8U      /* Number of captured channels        */
#define WAVE_CAP_SAMPLES_PRE    200U    /* 20 ms at 10 kHz                    */
#define WAVE_CAP_SAMPLES_POST   200U    /* 20 ms post-fault                   */
#define WAVE_CAP_TOTAL_SAMPLES  (WAVE_CAP_SAMPLES_PRE + WAVE_CAP_SAMPLES_POST)

/** Channel index in WaveCapture_t.data[][ch] */
typedef enum
{
    WCAP_CH_VOUT_U = 0,
    WCAP_CH_VOUT_V = 1,
    WCAP_CH_VOUT_W = 2,
    WCAP_CH_VIN_R  = 3,
    WCAP_CH_VDC    = 4,
    WCAP_CH_IOUT_U = 5,
    WCAP_CH_IBATT  = 6,
    WCAP_CH_VBATT  = 7
} WaveCapCh_t;

typedef struct
{
    float    data[WAVE_CAP_TOTAL_SAMPLES][WAVE_CAP_CHANNELS]; /* [sample][ch] */
    uint16_t write_idx;         /* Circular buffer write index (0..PRE-1)    */
    uint16_t fault_triggered;   /* 1 = fault triggered, capturing post-fault  */
    uint16_t post_count;        /* Post-fault samples captured so far         */
    uint16_t capture_done;      /* 1 = full pre+post capture complete         */
    RtcTimestamp_t fault_time;  /* RTC timestamp of fault trigger              */
} WaveCapture_t;

/*============================================================================
 * PARAMETER LOG  (10 ms interval, 100 ms before and after fault = 20 entries)
 *===========================================================================*/
#define PARAM_LOG_ENTRIES_PRE   10U     /* 100 ms pre-fault @ 10 ms interval  */
#define PARAM_LOG_ENTRIES_POST  10U     /* 100 ms post-fault                   */
#define PARAM_LOG_TOTAL         (PARAM_LOG_ENTRIES_PRE + PARAM_LOG_ENTRIES_POST)

typedef struct
{
    float   vout_u_rms_V;
    float   vout_v_rms_V;
    float   vout_w_rms_V;
    float   vin_r_rms_V;
    float   vdc_total_V;
    float   vbatt_V;
    float   iout_u_rms_A;
    float   iout_v_rms_A;
    float   iout_w_rms_A;
    float   ibatt_A;
    float   pout_total_kW;
    float   temp_max_c;
    RtcTimestamp_t timestamp;
} ParamLogEntry_t;

typedef struct
{
    ParamLogEntry_t entries[PARAM_LOG_TOTAL];
    uint16_t        write_idx;
    uint16_t        fault_triggered;
    uint16_t        post_count;
    uint16_t        log_done;
} ParamLog_t;

#endif /* UPS_METERING_H */
