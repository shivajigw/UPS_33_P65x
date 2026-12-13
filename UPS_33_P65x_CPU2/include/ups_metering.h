/*******************************************************************************
 * ups_metering.h
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * Metering, sequencer, fault logging and waveform capture type definitions.
 ******************************************************************************/
#ifndef UPS_METERING_H
#define UPS_METERING_H

#include <stdint.h>
#include "rtc_ds1390.h"
#include "power_meas_sine_analyzer.h"  /* POWER_MEAS_SINE_ANALYZER -- matches
                                        * UPS_Rect_P65x/UPS_Inv_P65x's modified
                                        * copy (zero-crossing-synchronized RMS,
                                        * adds line-to-line voltage) */

/* RMS-to-peak conversion for a sinusoid (sqrt(2)) -- shared between
 * main_cpu2.c (relaying Modbus RMS-volts thresholds to CPU1 in peak volts)
 * and protection_logic.c (comparing against instantaneous/peak quantities
 * directly, e.g. the fast mains-fail Clarke-magnitude check). */
#define RMS_TO_PEAK_F32    1.41421356f

/*============================================================================
 * METERING DATA
 * Populated by metering.c every 1 ms; full RMS over one grid cycle (20 ms).
 *===========================================================================*/
typedef struct
{
    /* --- Per-channel sine analyzers (TI POWER_MEAS_SINE_ANALYZER, matching
     * UPS_Rect_P65x/UPS_Inv_P65x's modified copy exactly) -- zero-crossing-
     * synchronized RMS/power/frequency per channel: correct at any grid
     * frequency within range, not just exactly 50 Hz (unlike the old fixed-
     * 200-sample-window approach this replaces). sa_vin/sa_vout additionally
     * populate .vll (line-to-line); sa_vbypass/sa_vinv/sa_rect don't, same
     * as ref. sa_rect reuses sa_vin's voltage (ref's sine_rec_* pattern). */
    POWER_MEAS_SINE_ANALYZER sa_vin[3];     /* R/Y/B: v=vin,     i=iin          */
    POWER_MEAS_SINE_ANALYZER sa_vout[3];    /* U/V/W: v=vout,    i=iout         */
    POWER_MEAS_SINE_ANALYZER sa_vbypass[3]; /* R/Y/B: v=vbypass, i=ibypass      */
    POWER_MEAS_SINE_ANALYZER sa_vinv[3];    /* U/V/W: v=vinv,    i=ibridge_inv  */
    POWER_MEAS_SINE_ANALYZER sa_rect[3];    /* R/Y/B: v=vin,     i=ibridge_rect */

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
    /* Buck-boost bridge/inductor current -- a different physical sensor
     * (ADCB4/CMPSS-5 on CPU1) than ibatt_A (battery terminal current). Not
     * a sinusoidal AC quantity, so it's a direct passthrough like ibatt_A,
     * not routed through the sine analyzer like ibridge_inv/rect above. */
    float   ibridge_bb_A;       /* Buck-boost bridge current (A)             */
    float   batt_soc_pct;       /* Estimated battery SOC (%)                 */
    float   batt_power_kW;      /* Battery power (kW, + charging)            */

    /* --- Line-to-line voltage (RMS, V) -- NEW, matches ref's .vllRms.
     * Only mains/output get this, same as ref (sine_mains and sine_output
     * populate .vll; sine_bypass, sine_inv, sine_rec don't). ------------ */
    float   vin_ry_vll_rms_V;   /* Mains R-Y line voltage (V)                */
    float   vin_yb_vll_rms_V;   /* Mains Y-B line voltage (V)                */
    float   vin_br_vll_rms_V;   /* Mains B-R line voltage (V)                */
    float   vout_uv_vll_rms_V;  /* Output U-V line voltage (V)               */
    float   vout_vw_vll_rms_V;  /* Output V-W line voltage (V)               */
    float   vout_wu_vll_rms_V;  /* Output W-U line voltage (V)               */

    /* --- Power (per phase and total) ------------------------------------- */
    float   pout_u_kW;          /* Output active power U (kW)                */
    float   pout_v_kW;
    float   pout_w_kW;
    float   pout_total_kW;      /* Total output active power (kW)            */
    float   qout_total_kVAR;    /* Total output reactive power (kVAR)        */
    float   sout_total_kVA;     /* Total output apparent power (kVA)         */
    float   pout_pf;            /* Output power factor                       */
    float   pout_load_pct;      /* Output load as % of rated kVA             */

    /* Per-phase power factor -- NEW, matches ref's ACTUAL_VALS.Output_PF_*ph
     * (sm_inv.c) / Input_PF_*ph (sm_rec.c). Available "for free" from the
     * sine analyzers' own .powerFactor (updated every 100 cycles, same as
     * ref). */
    float   pout_u_pf, pout_v_pf, pout_w_pf;

    float   pin_total_kW;       /* Total input active power (kW)             */
    float   efficiency_pct;     /* UPS efficiency (%)                        */

    /* Per-phase input power/PF -- NEW, matches ref's ACTUAL_VALS.Input_KW_*ph/
     * Input_PF_*ph (sm_rec.c). */
    float   pin_r_kW, pin_y_kW, pin_b_kW;
    float   pin_r_pf, pin_y_pf, pin_b_pf;

    /* --- Frequency ------------------------------------------------------- */
    float   grid_freq_hz;       /* Measured grid frequency (Hz)              */
    float   output_freq_hz;     /* Inverter output frequency (Hz)            */
    float   bypass_freq_hz;     /* Bypass voltage frequency (Hz)             */

    /* --- Temperatures (from CPU2 MUX read via IPC or direct ADCB11) ----- */
    float   temp_c[16];         /* All 16 MUX channels in °C (TempMuxCh_t)  */
    float   temp_max_c;         /* Maximum temperature across all channels   */
    uint16_t temp_max_ch;       /* Channel with maximum temperature          */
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

/* Live diagnostics exported through the HMI/Modbus input-register map. */
SequencerState_t Seq_GetPreviousState(void);
uint32_t Seq_GetStateTimeMs(void);
uint16_t Seq_GetSystemOperatingMode(void);
uint16_t Seq_GetConfiguredMode(void);
uint16_t Seq_GetConfiguredModeFlags(void);
uint16_t Seq_GetLastTransitionReason(void);
uint32_t Seq_GetTripReasonFlags(void);

/* CPU2 software-protection fault ownership. Stage-local faults stop only
 * their associated converter; faults without an unambiguous stage owner
 * remain system-wide and drive SEQ_FAULT. */
#define CPU2_FAULT_INPUT_OV          (1UL << 0)
#define CPU2_FAULT_INPUT_UV          (1UL << 1)
#define CPU2_FAULT_OUTPUT_OV         (1UL << 2)
#define CPU2_FAULT_OUTPUT_UV         (1UL << 3)
#define CPU2_FAULT_OVERLOAD          (1UL << 4)
#define CPU2_FAULT_OVER_TEMP         (1UL << 5)
#define CPU2_FAULT_BATT_OV           (1UL << 6)
#define CPU2_FAULT_BATT_UV           (1UL << 7)
#define CPU2_FAULT_CPU1_COMMS        (1UL << 8)
#define CPU2_FAULT_DC_OV             (1UL << 9)
#define CPU2_FAULT_DC_UV             (1UL << 10)
#define CPU2_FAULT_RECT_OT           (1UL << 11)
#define CPU2_FAULT_INV_OT            (1UL << 12)
#define CPU2_FAULT_BB_OT             (1UL << 13)
#define CPU2_FAULT_DCBAL_OT          (1UL << 14)
/* Rectifier precharge timeout (g_rectseq.precharge_fail_latched,
 * rect_sequencer.c). Previously had no HMI-visible indication at all --
 * only escalated the top-level sequencer to SEQ_FAULT, with no fault bit
 * to explain why. Sticky, matching the latch's own semantics -- requires
 * an explicit fault reset, same as the latch itself. */
#define CPU2_FAULT_PRECHARGE_FAIL    (1UL << 15)
/* Fast mains UV/OV (instantaneous Clarke-magnitude path, protection_logic.c's
 * ProtLogic_Step(), ~fast_mains_fail_delay_ms confirm) -- set ALONGSIDE
 * CPU2_FAULT_INPUT_OV/UV (the shared bit that actually gates the rectifier
 * trip via CPU2_FAULT_RECT_LOCAL_MASK below), never instead of it, purely
 * so the HMI/Monitor can tell which of the two independent checks (this
 * fast one, or the slower RMS one) actually fired, and in which direction
 * -- matches ref's UPS_Rect_P65x, which shows SW1.Fast_Input_Fail as its
 * own separate status bit from Input_Volt.UV_Flag/OV_Flag (ref only has a
 * fast UV equivalent; this port's own fast-OV addition gets the same
 * separate-alarm treatment for consistency). Before this, all four cases
 * (fast/slow x UV/OV) were indistinguishable on the HMI. */
#define CPU2_FAULT_FAST_MAINS_UV     (1UL << 16)
#define CPU2_FAULT_FAST_MAINS_OV     (1UL << 17)

#define CPU2_FAULT_RECT_LOCAL_MASK  (CPU2_FAULT_INPUT_OV | CPU2_FAULT_INPUT_UV | \
                                     CPU2_FAULT_RECT_OT)
#define CPU2_FAULT_INV_LOCAL_MASK   (CPU2_FAULT_OUTPUT_OV | CPU2_FAULT_OUTPUT_UV | \
                                     CPU2_FAULT_OVERLOAD | CPU2_FAULT_INV_OT | \
                                     CPU2_FAULT_DC_UV)
#define CPU2_FAULT_BB_LOCAL_MASK    (CPU2_FAULT_BATT_OV | CPU2_FAULT_BATT_UV | \
                                     CPU2_FAULT_BB_OT)
#define CPU2_FAULT_DCBAL_LOCAL_MASK (CPU2_FAULT_DCBAL_OT)
#define CPU2_FAULT_STAGE_LOCAL_MASK (CPU2_FAULT_RECT_LOCAL_MASK | \
                                     CPU2_FAULT_INV_LOCAL_MASK | \
                                     CPU2_FAULT_BB_LOCAL_MASK | \
                                     CPU2_FAULT_DCBAL_LOCAL_MASK)

/*============================================================================
 * RECTIFIER PRECHARGE/CONTACTOR SEQUENCER STATE
 * Ported from CPU1's rect_sequencer.c -- see UPS_33_P65x_CPU2/source/
 * rect_sequencer.c. Contactor GPIOs (85/86) are CPU2-owned (transferred via
 * GPIO_setControllerCore(), gpio_setup_cpu2.c); Rectifier_Enable/Disable()
 * and Rectifier_DetectGridNominal() stay CPU1-side control-loop functions,
 * triggered from here via one-shot IPC commands (cmd_rect_pwm_enable/
 * cmd_rect_pwm_disable/cmd_detect_grid_nominal, Cpu2ToCpu1_t).
 *===========================================================================*/
typedef enum
{
    RECT_SEQ_IDLE        = 0,   /* Waiting for enable request                   */
    RECT_SEQ_WAIT_GRID   = 1,   /* Waiting for SPLL to lock (1 s qualify)       */
    RECT_SEQ_PRECHARGE   = 2,   /* SS contactor closed, DC charging             */
    RECT_SEQ_CLOSE_MAIN  = 3,   /* SS open + main contactor close + settle      */
    RECT_SEQ_PWM_DELAY   = 4,   /* PWM release delay (2 s)                      */
    RECT_SEQ_RUNNING     = 5,   /* Normal operation                             */
    RECT_SEQ_TRIP         = 6   /* Fault – contactors open, PWM inhibited       */
} RectSeqState_t;

typedef struct
{
    RectSeqState_t  state;
    uint32_t        timer_ms;
    uint32_t        grid_ok_ms;
    uint16_t        enable_req;
    uint16_t        ss_con_cmd;      /* 1 = open (telemetry only)              */
    uint16_t        main_con_cmd;    /* 1 = open (telemetry only)              */
    uint16_t        prechg_ok;
    uint16_t        auto_retry;
    /* Dedicated sticky latch for precharge timeout specifically -- direct
     * equivalent of UPS_Rect_P65x's FW1.Precharge_Fail. Set only by the
     * precharge timeout in RectSeq_Step(); cleared only by an explicit
     * fault-reset (Seq_Step()'s SEQ_FAULT reset branch, sequencer.c) --
     * never on its own, regardless of enable_req or whether the
     * underlying cpu1/cpu2 fault flags (which a pure precharge timeout
     * never sets) happen to be clear. */
    uint16_t        precharge_fail_latched;
} RectSeqCtrl_t;

/*============================================================================
 * STATIC BYPASS TRANSFER/RETRANSFER SEQUENCER STATE
 * Ported from CPU1's BypassTransferStep() -- see UPS_33_P65x_CPU2/source/
 * bypass_sequencer.c. Output contactor (GPIO34) and bypass STSW (GPIO17/48)
 * are CPU2-owned (gpio_setup_cpu2.c); the per-ISR-tick voltage-tracking ramp
 * (bypass_vtrack_V) stays CPU1-side (Inverter_BypassTrackStep(),
 * inverter_ctrl.c), gated by the track_enable level this sequencer drives
 * over IPC (Cpu2ToCpu1_t.track_enable).
 *===========================================================================*/
typedef enum
{
    STSW_STATE_OPEN      = 0,
    STSW_STATE_CLOSING   = 1,
    STSW_STATE_CLOSED    = 2,
    STSW_STATE_OPENING   = 3,
    STSW_STATE_FAULT     = 4
} StswState_t;

typedef enum
{
    BYPASS_STATE_IDLE                = 0,
    BYPASS_STATE_TRANSFER_TRACK      = 1,
    BYPASS_STATE_TRANSFER_WAIT_BUS   = 2,  /* Wait wired-AND bus before opening output */
    BYPASS_STATE_HELD                = 3,
    BYPASS_STATE_RETRANSFER_TRACK    = 4,
    BYPASS_STATE_RETRANSFER_WAIT_BUS = 5,  /* Wait wired-AND bus before opening bypass */
    BYPASS_STATE_RETRANSFER_OVERLAP  = 6
} BypassState_t;

typedef enum
{
    BYPASS_HOLD_NONE      = 0,
    BYPASS_HOLD_OVERLOAD  = 1,
    BYPASS_HOLD_FORCE     = 2
} BypassHoldReason_t;

typedef struct
{
    StswState_t         state;
    float               sync_error_V;   /* Voltage error at transfer instant (V) */
    uint16_t            transfer_ok;    /* 1 = last transfer was within window   */
    uint16_t            gpio_cmd;       /* GPIO48 command state                   */
    uint16_t            output_cmd;     /* GPIO34 inverter output contactor cmd   */
    uint16_t            bypass_cmd;     /* GPIO17 bypass STSW command             */
    BypassState_t       bypass_state;
    BypassHoldReason_t  hold_reason;
    uint16_t            bypass_held;
    uint16_t            track_enable;
    uint16_t            transfer_count_ms;
    uint16_t            retransfer_count_ms;
    uint16_t            overlap_ms;
    uint16_t            wait_bus_count_ms;
} StaticSwitchCtrl_t;

/*============================================================================
 * RECTIFIER PRECHARGE/CONTACTOR SEQUENCER STATE
 * Ported from CPU1's rect_sequencer.c -- see UPS_33_P65x_CPU2/source/
 * rect_sequencer.c. Contactor GPIOs (85/86) are CPU2-owned (transferred via
 * GPIO_setControllerCore(), gpio_setup_cpu2.c); Rectifier_Enable/Disable()
 * and Rectifier_DetectGridNominal() stay CPU1-side control-loop functions,
 * triggered from here via one-shot IPC commands (cmd_rect_pwm_enable/
 * cmd_rect_pwm_disable/cmd_detect_grid_nominal, Cpu2ToCpu1_t).
 *===========================================================================*/
#if 0 /* Duplicate sequencer declarations retained only for source history. */
typedef enum
{
    RECT_SEQ_IDLE        = 0,   /* Waiting for enable request                   */
    RECT_SEQ_WAIT_GRID   = 1,   /* Waiting for SPLL to lock (1 s qualify)       */
    RECT_SEQ_PRECHARGE   = 2,   /* SS contactor closed, DC charging             */
    RECT_SEQ_CLOSE_MAIN  = 3,   /* SS open + main contactor close + settle      */
    RECT_SEQ_PWM_DELAY   = 4,   /* PWM release delay (2 s)                      */
    RECT_SEQ_RUNNING     = 5,   /* Normal operation                             */
    RECT_SEQ_TRIP         = 6   /* Fault – contactors open, PWM inhibited       */
} RectSeqState_t;

typedef struct
{
    RectSeqState_t  state;
    uint32_t        timer_ms;
    uint32_t        grid_ok_ms;
    uint16_t        enable_req;
    uint16_t        ss_con_cmd;      /* 1 = open (telemetry only)              */
    uint16_t        main_con_cmd;    /* 1 = open (telemetry only)              */
    uint16_t        prechg_ok;
    uint16_t        auto_retry;
    /* Dedicated sticky latch for precharge timeout specifically -- direct
     * equivalent of UPS_Rect_P65x's FW1.Precharge_Fail. Set only by the
     * precharge timeout in RectSeq_Step(); cleared only by an explicit
     * fault-reset (Seq_Step()'s SEQ_FAULT reset branch, sequencer.c) --
     * never on its own, regardless of enable_req or whether the
     * underlying cpu1/cpu2 fault flags (which a pure precharge timeout
     * never sets) happen to be clear. */
    uint16_t        precharge_fail_latched;
} RectSeqCtrl_t;

/*============================================================================
 * STATIC BYPASS TRANSFER/RETRANSFER SEQUENCER STATE
 * Ported from CPU1's BypassTransferStep() -- see UPS_33_P65x_CPU2/source/
 * bypass_sequencer.c. Output contactor (GPIO34) and bypass STSW (GPIO17/48)
 * are CPU2-owned (gpio_setup_cpu2.c); the per-ISR-tick voltage-tracking ramp
 * (bypass_vtrack_V) stays CPU1-side (Inverter_BypassTrackStep(),
 * inverter_ctrl.c), gated by the track_enable level this sequencer drives
 * over IPC (Cpu2ToCpu1_t.track_enable).
 *===========================================================================*/
typedef enum
{
    STSW_STATE_OPEN      = 0,
    STSW_STATE_CLOSING   = 1,
    STSW_STATE_CLOSED    = 2,
    STSW_STATE_OPENING   = 3,
    STSW_STATE_FAULT     = 4
} StswState_t;

typedef enum
{
    BYPASS_STATE_IDLE                = 0,
    BYPASS_STATE_TRANSFER_TRACK      = 1,
    BYPASS_STATE_TRANSFER_WAIT_BUS   = 2,  /* Wait wired-AND bus before opening output */
    BYPASS_STATE_HELD                = 3,
    BYPASS_STATE_RETRANSFER_TRACK    = 4,
    BYPASS_STATE_RETRANSFER_WAIT_BUS = 5,  /* Wait wired-AND bus before opening bypass */
    BYPASS_STATE_RETRANSFER_OVERLAP  = 6
} BypassState_t;

typedef enum
{
    BYPASS_HOLD_NONE      = 0,
    BYPASS_HOLD_OVERLOAD  = 1,
    BYPASS_HOLD_FORCE     = 2
} BypassHoldReason_t;

typedef struct
{
    StswState_t         state;
    float               sync_error_V;   /* Voltage error at transfer instant (V) */
    uint16_t            transfer_ok;    /* 1 = last transfer was within window   */
    uint16_t            gpio_cmd;       /* GPIO48 command state                   */
    uint16_t            output_cmd;     /* GPIO34 inverter output contactor cmd   */
    uint16_t            bypass_cmd;     /* GPIO17 bypass STSW command             */
    BypassState_t       bypass_state;
    BypassHoldReason_t  hold_reason;
    uint16_t            bypass_held;
    uint16_t            track_enable;
    uint16_t            transfer_count_ms;
    uint16_t            retransfer_count_ms;
    uint16_t            overlap_ms;
    uint16_t            wait_bus_count_ms;
} StaticSwitchCtrl_t;
#endif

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
