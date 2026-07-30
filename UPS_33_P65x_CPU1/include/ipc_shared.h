/*******************************************************************************
 * ipc_shared.h
 * TMS320F28P650DK8  –  UPS_33_P65x
 * CPU1 ↔ CPU2 IPC shared data structures.
 *
 * This file is identical on both CPU1 and CPU2 projects.
 *
 * IPC Message RAM:
 *   CPU1TOCPU2RAM (0x03A000, 1 KB): Cpu1ToCpu2_t  – CPU1 writes, CPU2 reads
 *   CPU2TOCPU1RAM (0x03B000, 1 KB): Cpu2ToCpu1_t  – CPU2 writes, CPU1 reads
 *
 * IPC Flag Usage:
 *   IPC_FLAG0  : CPU1 → CPU2  Telemetry update ready (every 1 ms)
 *   IPC_FLAG1  : CPU1 → CPU2  Fault event (immediate)
 *   IPC_FLAG2  : CPU1 → CPU2  PWM status change
 *   IPC_FLAG3  : CPU1 → CPU2  Heartbeat (every 10 ms)
 *   IPC_FLAG8  : CPU2 → CPU1  Command update (new setpoints/enable)
 *   IPC_FLAG9  : CPU2 → CPU1  Sequencer state update
 *   IPC_FLAG10 : CPU2 → CPU1  Heartbeat (every 10 ms)
 *   IPC_FLAG11 : CPU2 → CPU1  Emergency stop
 *   IPC_FLAG12 : CPU2 → CPU1  Advanced parameter update (PI gains, thresholds)
 *   IPC_FLAG31 : Both         Boot handshake (CPU2 ready)
 ******************************************************************************/
#ifndef IPC_SHARED_H
#define IPC_SHARED_H

#include <stdint.h>
#include "modbus_regs.h"

/*============================================================================
 * IPC FLAG NUMBERS (use with IPC_setFlagLtoR / IPC_waitForAck etc.)
 *===========================================================================*/
#define IPC_FLAG_CPU1_TELEMETRY     0U   /* CPU1→CPU2: new telemetry data      */
#define IPC_FLAG_CPU1_FAULT         1U   /* CPU1→CPU2: fault event             */
#define IPC_FLAG_CPU1_PWM_STATUS    2U   /* CPU1→CPU2: PWM on/off change       */
#define IPC_FLAG_CPU1_HEARTBEAT     3U   /* CPU1→CPU2: heartbeat               */
#define IPC_FLAG_CPU2_COMMAND       8U   /* CPU2→CPU1: new command/setpoint    */
#define IPC_FLAG_CPU2_SEQ_STATE     9U   /* CPU2→CPU1: sequencer state update  */
#define IPC_FLAG_CPU2_HEARTBEAT     10U  /* CPU2→CPU1: heartbeat               */
#define IPC_FLAG_CPU2_ESTOP         11U  /* CPU2→CPU1: emergency stop          */
#define IPC_FLAG_CPU2_PARAM_UPDATE  12U  /* CPU2→CPU1: advanced param update   */
#define IPC_FLAG_BOOT_HANDSHAKE     31U  /* Boot: CPU2 signals ready           */

/*============================================================================
 * CPU1 → CPU2 TELEMETRY  (placed in MSGRAM_CPU1_TO_CPU2)
 * CPU1 writes at every 1 ms task; CPU2 reads on IPC_FLAG0.
 *===========================================================================*/
typedef struct
{
    /* --- Measured voltages (scaled, floating point) ----------------------- */
    float   vout_u_V;           /* Output voltage U phase (V, instantaneous)  */
    float   vout_v_V;           /* Output voltage V phase (V)                 */
    float   vout_w_V;           /* Output voltage W phase (V)                 */
    float   vin_r_V;            /* Input voltage R phase (V, instantaneous)   */
    float   vin_y_V;            /* Input voltage Y phase (V)                  */
    float   vin_b_V;            /* Input voltage B phase (V)                  */
    float   vbypass_r_V;        /* Bypass voltage R phase (V)                 */
    float   vbypass_y_V;        /* Bypass voltage Y phase (V)                 */
    float   vbypass_b_V;        /* Bypass voltage B phase (V)                 */
    float   vdc_pos_V;          /* DC bus positive rail (V)                   */
    float   vdc_neg_V;          /* DC bus negative rail (V)                   */
    float   vdc_total_V;        /* DC bus total (pos + |neg|) (V)             */
    float   vbatt_V;            /* Battery voltage (V)                        */

    /* --- Measured currents ----------------------------------------------- */
    float   iout_u_A;           /* Output current U phase (A)                 */
    float   iout_v_A;           /* Output current V phase (A)                 */
    float   iout_w_A;           /* Output current W phase (A)                 */
    float   iin_r_A;            /* Input current R phase (A)                  */
    float   iin_y_A;            /* Input current Y phase (A)                  */
    float   iin_b_A;            /* Input current B phase (A)                  */
    float   ibatt_A;            /* Battery current (A, +charge, −discharge)   */
    float   ibridge_inv_u_A;    /* Inverter bridge current U (A)              */
    float   ibridge_inv_v_A;    /* Inverter bridge current V (A)              */
    float   ibridge_inv_w_A;    /* Inverter bridge current W (A)              */
    float   ibridge_rect_r_A;   /* Rectifier bridge current R (A)             */
    float   ibridge_rect_y_A;   /* Rectifier bridge current Y (A)             */
    float   ibridge_rect_b_A;   /* Rectifier bridge current B (A)             */

    /* --- Control references (for metering/display) ----------------------- */
    float   vdc_ref_V;          /* Active DC bus reference (V)                */
    float   inv_mod_u;          /* Inverter modulation index U (−1..+1)       */
    float   inv_mod_v;          /* Inverter modulation index V                */
    float   inv_mod_w;          /* Inverter modulation index W                */
    float   rect_mod_d;         /* Rectifier d-axis modulation                */
    float   rect_mod_q;         /* Rectifier q-axis modulation                */
    float   grid_freq_hz;       /* Measured grid frequency (Hz) from SPLL     */
    float   grid_angle_rad;     /* Grid angle from SPLL (0..2π)               */
    float   bb_duty;            /* Buck-boost duty cycle (0..1)               */

    /* --- Status flags (bitfield) ----------------------------------------- */
    uint32_t status_flags;      /* See CPU1_STATUS_* defines below            */
    uint32_t fault_flags;       /* See CPU1_FAULT_* defines below             */

    /* --- PWM enable status ----------------------------------------------- */
    uint16_t pwm_inv_enabled;   /* Inverter PWM active                        */
    uint16_t pwm_rect_enabled;  /* Rectifier PWM active                       */
    uint16_t pwm_bb_enabled;    /* Buck-Boost PWM active                      */
    uint16_t pwm_dcbal_enabled; /* DC Balancer PWM active                     */

    /* --- Auto offset calibration handshake/result ------------------------ */
    MbInvOffCal_t  inv_auto_offset_result;   /* Captured inverter offsets      */
    MbRectAdcCal_t rect_auto_offset_result;  /* Captured rectifier offsets     */
    uint16_t auto_offset_busy;    /* 1 while CPU1 is sampling offset values   */
    uint16_t auto_offset_error;   /* 1 if request was rejected/aborted        */
    uint16_t inv_auto_offset_done;/* 1 when inverter offset result is ready   */
    uint16_t rect_auto_offset_done;/*1 when rectifier offset result is ready  */

    /* --- Sequence counter (for loss-of-comms detection) ------------------ */
    uint32_t tx_count;          /* Incremented each CPU1 1ms task             */
} Cpu1ToCpu2_t;

/* CPU1 Status Flags (status_flags bitfield) */
#define CPU1_STATUS_INV_RUNNING     (1UL << 0)
#define CPU1_STATUS_RECT_RUNNING    (1UL << 1)
#define CPU1_STATUS_BB_RUNNING      (1UL << 2)
#define CPU1_STATUS_DCBAL_RUNNING   (1UL << 3)
#define CPU1_STATUS_STSW_CLOSED     (1UL << 4)
#define CPU1_STATUS_BYPASS_SYNC     (1UL << 5)
#define CPU1_STATUS_GRID_LOCKED     (1UL << 6)
#define CPU1_STATUS_BATT_CHARGING   (1UL << 7)
#define CPU1_STATUS_BATT_DISCHARGING (1UL << 8)
#define CPU1_STATUS_DC_BUS_OK       (1UL << 9)
#define CPU1_STATUS_CBC_ACTIVE      (1UL << 10)
/* Extended status flags (bits 11–19) */
#define CPU1_STATUS_BYP_ON          (1UL << 11) /* Bypass voltage healthy        */
#define CPU1_STATUS_INV_OL_ALARM    (1UL << 12) /* Inverter overload alarm (pre-trip)*/
#define CPU1_STATUS_INV_OT_ALARM    (1UL << 13) /* Inverter IGBT OT alarm       */
#define CPU1_STATUS_STSW_OT_ALARM   (1UL << 14) /* Static switch OT alarm       */
#define CPU1_STATUS_BYP_UV          (1UL << 15) /* Bypass undervoltage          */
#define CPU1_STATUS_BYP_OV          (1UL << 16) /* Bypass overvoltage           */
#define CPU1_STATUS_OUT_UV          (1UL << 17) /* Output undervoltage (latched)*/
#define CPU1_STATUS_OUT_OV          (1UL << 18) /* Output overvoltage (latched) */
#define CPU1_STATUS_REV_PWR         (1UL << 19) /* Reverse active power detected*/

/* CPU1 Fault Flags (fault_flags bitfield) */
#define CPU1_FAULT_DC_OV_FAST       (1UL << 0)
#define CPU1_FAULT_DC_OV_SLOW       (1UL << 1)
#define CPU1_FAULT_DC_UV            (1UL << 2)
#define CPU1_FAULT_INV_OC           (1UL << 3)
#define CPU1_FAULT_RECT_OC          (1UL << 4)
#define CPU1_FAULT_BB_OC            (1UL << 5)
#define CPU1_FAULT_DCBAL_OC         (1UL << 6)
#define CPU1_FAULT_DSAT_INV_U       (1UL << 7)
#define CPU1_FAULT_DSAT_INV_V       (1UL << 8)
#define CPU1_FAULT_DSAT_INV_W       (1UL << 9)
#define CPU1_FAULT_DSAT_RECT_R      (1UL << 10)
#define CPU1_FAULT_DSAT_RECT_Y      (1UL << 11)
#define CPU1_FAULT_DSAT_RECT_B      (1UL << 12)
#define CPU1_FAULT_DSAT_BB          (1UL << 13)
#define CPU1_FAULT_DSAT_DCBAL       (1UL << 14)
#define CPU1_FAULT_CBC_EXCESSIVE    (1UL << 15)
#define CPU1_FAULT_CLA_WDG          (1UL << 16)
#define CPU1_FAULT_CPU2_COMMS_LOSS  (1UL << 17)
#define CPU1_FAULT_PRECHARGE_FAIL   (1UL << 18)  /* SS precharge timed out      */
#define CPU1_FAULT_EPO              (1UL << 19)  /* Emergency power-off         */
#define CPU1_FAULT_WOUND_OT_RECT    (1UL << 20)  /* Rectifier winding OT        */
#define CPU1_FAULT_FAN_FAIL_1       (1UL << 21)  /* Fan 1 failure               */
#define CPU1_FAULT_FAN_FAIL_BB      (1UL << 22)  /* Buck-boost fan failure      */
/* Extended fault flags (bits 23–27) */
#define CPU1_FAULT_OUT_UV           (1UL << 23)  /* Output UV trip (sustained)  */
#define CPU1_FAULT_OUT_OV           (1UL << 24)  /* Output OV trip              */
#define CPU1_FAULT_INV_OL           (1UL << 25)  /* Inverter overload trip      */
#define CPU1_FAULT_INV_OT           (1UL << 26)  /* Inverter IGBT OT trip       */
#define CPU1_FAULT_STSW_OT          (1UL << 27)  /* Static switch OT trip       */
#define CPU1_FAULT_RECT_REV_PWR     (1UL << 28)  /* Rectifier reverse power     */
#define CPU1_FAULT_RECT_OL          (1UL << 29)  /* Rectifier overload trip     */
#define CPU1_FAULT_RECT_OT          (1UL << 30)  /* Rectifier OT trip           */
#define CPU1_FAULT_RECT_CUR_IMBAL   (1UL << 31)  /* Rectifier current imbalance */

/*============================================================================
 * CPU2 → CPU1 COMMANDS  (placed in MSGRAM_CPU2_TO_CPU1)
 * CPU2 writes; CPU1 reads on IPC_FLAG8.
 *===========================================================================*/
typedef struct
{
    /* --- Control commands ------------------------------------------------ */
    uint16_t cmd_start_inverter;    /* 1 = start inverter PWM                 */
    uint16_t cmd_stop_inverter;     /* 1 = stop inverter PWM                  */
    uint16_t cmd_start_rectifier;   /* 1 = start rectifier PWM                */
    uint16_t cmd_stop_rectifier;    /* 1 = stop rectifier PWM                 */
    uint16_t cmd_start_bb;          /* 1 = start buck-boost                   */
    uint16_t cmd_stop_bb;           /* 1 = stop buck-boost                    */
    uint16_t cmd_close_stsw;        /* 1 = close static switch                */
    uint16_t cmd_open_stsw;         /* 1 = open static switch                 */
    uint16_t cmd_fault_reset;       /* 1 = reset latched faults (one-shot)    */
    uint16_t cmd_emergency_stop;    /* 1 = immediate all-off                  */

    /* --- Basic Modbus-settable parameters (legacy, keep for compatibility) */
    float   vdc_ref_V;              /* DC bus reference (V)                   */
    float   vdc_ref_mode;           /* 0 = fixed, 1 = variable per input V    */
    float   sw_freq_hz;             /* Default switching frequency (Hz)       */
    float   batt_chg_curr_ref_A;    /* Battery charge current reference (A)   */
    float   batt_chg_volt_ref_V;    /* Battery charge voltage reference (V)   */
    float   batt_test_dod_pct;      /* Battery test depth of discharge (%)    */
    float   dc_ov_slow_thresh_V;    /* Slow DC OV threshold per cap (V)       */
    uint16_t dc_ov_slow_cycles;     /* Slow DC OV confirmation cycles          */

    /* --- Sequencer state (for CPU1 to adapt control mode) --------------- */
    uint16_t seq_state;             /* SequencerState_t value from CPU2       */
    uint16_t bypass_sync_request;   /* 1 = CPU2 requests sync to bypass       */

    /* =========================================================================
     * INVERTER CONTROL PARAMETERS  (from Inv Expert + Op Mode groups)
     * ======================================================================= */
    float   inv_sw_freq_hz;         /* Inverter switching frequency (Hz)      */
    float   inv_dead_band_ns;       /* Inverter gate dead-band (ns)           */
    float   inv_slew_rate;          /* Output voltage slew rate (V/s)         */
    float   inv_g_vff;              /* Voltage feed-forward gain              */
    float   inv_g_hc;               /* Harmonic compensator gain              */
    float   inv_g_vref;             /* Voltage reference scaling gain         */
    float   inv_g_delta_i;          /* Delta-current injector gain            */
    float   inv_g_iff;              /* Current feed-forward gain              */
    float   inv_g_iz;               /* Zero-sequence current gain             */
    float   inv_g_invc;             /* Inverter controller gain               */
    float   inv_filter_vdc_ff;      /* VDC feed-forward filter constant       */
    float   inv_inst_curr_gain;     /* Instantaneous current loop gain        */
    float   inv_g_vdc;              /* DC bus voltage regulator gain          */
    float   inv_dc_voltage_ref_V;   /* Inverter-side DC voltage reference (V) */
    float   inv_rated_current_A;    /* Inverter rated current (A)             */
    float   inv_peak_curr_limit_A;  /* Inverter peak current limit (A)        */
    float   inv_voltage_ref_V;      /* Inverter output voltage reference (V)  */
    float   inv_offset_phase1;      /* Phase 1 angle offset (rad)             */
    float   inv_offset_phase2;
    float   inv_offset_phase3;
    float   inv_offset_gain;        /* Phase offset injection gain            */
    float   inv_retransfer_v_diff_V;/* Retransfer max voltage difference (V)  */
    float   inv_sync_freq_diff_hz;  /* Max synchronisation frequency diff (Hz)*/
    float   inv_sync_phase_deg;     /* Sync phase target (deg)                */
    float   inv_sync_lock_range_deg;/* Sync phase lock band (deg)             */
    float   inv_line_drop_comp;     /* Line drop compensation gain            */
    uint16_t inv_retransfer_ovlp_ms;/* Retransfer overlap delay (ms)          */
    uint16_t inv_transfer_delay_ms; /* Pre-transfer synchronisation time (ms) */
    uint16_t inv_async_xfer_delay_ms;/* Async (fast) transfer delay (ms)      */
    uint16_t inv_op_mode;           /* Operating mode bitmask (see INV_MODE_*)*/

    /* Harmonic injection enable: bit 0=3rd, 1=5th, 2=7th, 3=9th slot,
     * 4=11th, 5=13th, 6=15th, 7=17th. Active compensation uses
     * 3rd, 5th, 7th, 11th and 13th.                                        */
    uint16_t inv_harm_enable;

    /* =========================================================================
     * INVERTER PID PARAMETERS  (from Inv PID group)
     * Gains in p.u.; out_max/out_min in p.u. of rated quantities
     * ======================================================================= */
    /* Output voltage positive sequence – iq loop */
    float   op_v_pos_iq_kp;
    float   op_v_pos_iq_ki;
    float   op_v_pos_iq_kd;
    float   op_v_pos_iq_out_max;
    float   op_v_pos_iq_out_min;
    /* Output voltage positive sequence – id loop */
    float   op_v_pos_id_kp;
    float   op_v_pos_id_ki;
    float   op_v_pos_id_kd;
    float   op_v_pos_id_out_max;
    float   op_v_pos_id_out_min;
    /* Output voltage negative sequence – iq loop */
    float   op_v_neg_iq_kp;
    float   op_v_neg_iq_ki;
    float   op_v_neg_iq_kd;
    float   op_v_neg_iq_out_max;
    float   op_v_neg_iq_out_min;
    /* Output voltage negative sequence – id loop */
    float   op_v_neg_id_kp;
    float   op_v_neg_id_ki;
    float   op_v_neg_id_kd;
    float   op_v_neg_id_out_max;
    float   op_v_neg_id_out_min;

    /* =========================================================================
     * INVERTER PROTECTION THRESHOLDS  (from Inv Alarm group)
     * ======================================================================= */
    float   inv_dc_ok_level_V;      /* DC OK confirm level (V)                */
    float   inv_dc_ov_level_V;      /* DC OV trip level per cap (V)           */
    float   inv_dc_uv_level_V;      /* DC UV trip level per cap (V)           */
    float   inv_ot_trip_level_C;    /* Over-temperature trip (°C)             */
    float   inv_ot_alarm_level_C;   /* Over-temperature alarm (°C)            */
    float   inv_overload_110_time_s;/* Overload 110% trip time (s)            */
    float   inv_overload_125_time_s;/* Overload 125% trip time (s)            */
    float   inv_overload_150_time_s;/* Overload 150% trip time (s)            */
    uint16_t inv_dc_ov_delay_ms;
    uint16_t inv_dc_uv_delay_ms;
    uint16_t inv_ot_trip_delay_ms;
    uint16_t inv_oc_delay_ms;

    /* =========================================================================
     * RECTIFIER CONTROL PARAMETERS  (from Rect Expert group)
     * ======================================================================= */
    float   rect_sw_freq_hz;        /* Rectifier switching frequency (Hz)     */
    float   rect_charger_sw_freq_hz;/* Charger switching frequency (Hz)       */
    float   rect_booster_sw_freq_hz;/* Booster switching frequency (Hz)       */
    float   rect_dead_band_ns;      /* Rectifier gate dead-band (ns)          */
    float   rect_g_hc;              /* Harmonic compensator gain              */
    float   rect_g_recc;            /* Rectifier controller gain              */
    float   rect_g_vff;             /* Voltage feed-forward gain              */
    float   rect_g_iz;              /* Zero-sequence current gain             */
    float   rect_peak_curr_limit_A; /* Rectifier peak current limit (A)       */
    float   boost_peak_curr_limit_A;/* Booster peak current limit (A)         */
    float   rect_dc_voltage_ref_V;  /* Rectifier DC bus reference (V)         */
    float   boost_voltage_ref_V;    /* Booster output voltage reference (V)   */
    float   buck_to_boost_v_V;      /* Buck→boost mode switch threshold (V)   */
    float   boost_to_buck_v_V;      /* Boost→buck mode switch threshold (V)   */
    float   rect_rated_current_A;   /* Rectifier rated current (A)            */
    float   rect_curr_ref_limit_A;  /* Current reference clamp (A)            */
    float   rect_rev_pwr_thresh_kW; /* Reverse power threshold (kW)           */
    uint16_t rect_rev_pwr_trip_ms;  /* Reverse power trip delay (ms)          */
    /* Harmonic injection enable: bit 0=3rd, 1=5th, … 7=17th                 */
    uint16_t rect_harm_enable;

    /* =========================================================================
     * RECTIFIER PID PARAMETERS  (from Rect PID group)
     * ======================================================================= */
    /* Positive sequence iq current loop */
    float   ip_i_pos_iq_kp;
    float   ip_i_pos_iq_ki;
    float   ip_i_pos_iq_kd;
    float   ip_i_pos_iq_out_min;
    float   ip_i_pos_iq_out_max;
    /* Positive sequence id current loop */
    float   ip_i_pos_id_kp;
    float   ip_i_pos_id_ki;
    float   ip_i_pos_id_kd;
    float   ip_i_pos_id_out_min;
    float   ip_i_pos_id_out_max;
    /* Negative sequence iq current loop */
    float   ip_i_neg_iq_kp;
    float   ip_i_neg_iq_ki;
    float   ip_i_neg_iq_kd;
    float   ip_i_neg_iq_out_min;
    float   ip_i_neg_iq_out_max;
    /* Negative sequence id current loop */
    float   ip_i_neg_id_kp;
    float   ip_i_neg_id_ki;
    float   ip_i_neg_id_kd;
    float   ip_i_neg_id_out_min;
    float   ip_i_neg_id_out_max;
    /* DC bus voltage outer loop */
    float   dc_v_kp;
    float   dc_v_ki;
    float   dc_v_kd;
    float   dc_v_out_min;
    float   dc_v_out_max;
    /* Battery voltage loop */
    float   batt_v_kp;
    float   batt_v_ki;
    float   batt_v_kd;
    float   batt_v_out_min;
    float   batt_v_out_max;
    /* Battery current loop */
    float   batt_i_kp;
    float   batt_i_ki;
    float   batt_i_kd;
    float   batt_i_out_min;
    float   batt_i_out_max;

    /* =========================================================================
     * RECTIFIER PROTECTION THRESHOLDS  (from Rect Alarm group)
     * ======================================================================= */
    float   rect_dc_ov_level_V;     /* Rectifier DC OV trip level per cap (V) */
    float   rect_ot_trip_level_C;   /* Rectifier OT trip temperature (°C)     */
    float   rect_ot_alarm_level_C;  /* Rectifier OT alarm temperature (°C)    */
    float   boost_ot_trip_level_C;  /* Booster OT trip temperature (°C)       */
    float   rect_overload_125_time_s;
    float   rect_overload_150_time_s;
    float   rect_power_import_kW;   /* Power import limit (kW)                */
    float   rect_power_export_kW;   /* Power export limit (kW)                */
    uint16_t rect_dc_ov_delay_ms;
    uint16_t rect_ot_delay_ms;
    uint16_t rect_oc_delay_ms;
    uint16_t rect_precharge_holdoff_ms; /* Pre-charge hold-off delay (ms)      */

    /* =========================================================================
     * RECTIFIER USER PARAMETERS forwarded to CPU1
     * ======================================================================= */
    float   batt_float_v_V;         /* Battery float charge voltage (V)       */
    float   batt_boost_v_V;         /* Battery boost charge voltage (V)       */
    float   batt_ext_boost_v_V;     /* Battery extended boost voltage (V)     */
    float   batt_low_trip_v_V;      /* Battery low trip voltage (V)           */
    float   batt_nominal_v_V;       /* Battery nominal voltage (V)            */
    float   rect_ss_con_on_v_V;     /* Rectifier SS contactor threshold (V)   */
    float   input_uv_V;             /* Input UV threshold (V)                 */
    float   input_ov_V;             /* Input OV threshold (V)                 */
    float   input_freq_min_hz;      /* Input frequency minimum (Hz)           */
    float   input_freq_max_hz;      /* Input frequency maximum (Hz)           */
    uint16_t rect_walk_in_time_ms;  /* Rectifier walk-in ramp time (ms)       */

    /* =========================================================================
     * OUTPUT VOLTAGE PROTECTION THRESHOLDS
     * Peak values (V).  CPU1 compares decaying peak track from Inverter_Step().
     * ======================================================================= */
    float   inv_out_uv_V;           /* Output UV trip level (V peak)          */
    float   inv_out_ov_V;           /* Output OV trip level (V peak)          */
    float   inv_out_ok_V;           /* Output OK re-arm level (V peak)        */
    uint16_t inv_out_uv_delay_ms;   /* Output UV confirmation delay (ms)      */
    uint16_t inv_out_ov_delay_ms;   /* Output OV confirmation delay (ms)      */
    uint16_t inv_out_ok_delay_ms;   /* Output OK re-arm delay (ms)            */

    /* =========================================================================
     * BYPASS VOLTAGE PROTECTION THRESHOLDS
     * ======================================================================= */
    float   inv_byp_uv_V;           /* Bypass UV threshold (V peak)           */
    float   inv_byp_ov_V;           /* Bypass OV threshold (V peak)           */
    float   inv_byp_ok_V;           /* Bypass OK re-arm level (V peak)        */
    uint16_t inv_byp_uv_delay_ms;   /* Bypass UV confirmation delay (ms)      */
    uint16_t inv_byp_ov_delay_ms;   /* Bypass OV confirmation delay (ms)      */
    uint16_t inv_byp_ok_delay_ms;   /* Bypass OK re-arm delay (ms)            */

    /* =========================================================================
     * DSAT DISABLE FLAGS
     * ======================================================================= */
    uint16_t inv_dsat_disable;      /* 1 = disable inverter DSAT detection    */
    uint16_t rect_dsat_disable;     /* 1 = disable rectifier DSAT detection   */

    /* =========================================================================
     * ADC OFFSET REGISTERS + AUTO-CAL REQUESTS
     * CPU2 owns the Modbus/FRAM image and mirrors the active offset registers
     * into this shared struct so CPU1 can apply them directly in the ADC path.
     * ======================================================================= */
    MbInvOffCal_t   inv_off_cal;
    MbRectAdcCal_t  rect_adc_cal;
    uint16_t inv_auto_offset_req;   /* 1 = capture inverter offset registers  */
    uint16_t rect_auto_offset_req;  /* 1 = capture rectifier offset registers */

    /* --- Sequence counter ----------------------------------------------- */
    uint32_t tx_count;              /* Incremented each CPU2 update           */
} Cpu2ToCpu1_t;

/*============================================================================
 * EXTERN DECLARATIONS (storage is defined in main files)
 *===========================================================================*/
extern volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;
extern volatile Cpu2ToCpu1_t Cpu2ToCpu1Data;

#endif /* IPC_SHARED_H */
