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
 *   0x00000001UL  : CPU1 → CPU2  Telemetry update ready (every 1 ms)
 *   0x00000002UL  : CPU1 → CPU2  Fault event (immediate)
 *   0x00000004UL  : CPU1 → CPU2  PWM status change
 *   0x00000008UL  : CPU1 → CPU2  Heartbeat (every 10 ms)
 *   0x00000100UL  : CPU2 → CPU1  Command update (new setpoints/enable)
 *   0x00000200UL  : CPU2 → CPU1  Sequencer state update
 *   0x00000002UL0 : CPU2 → CPU1  Heartbeat (every 10 ms)
 *   0x00000002UL1 : CPU2 → CPU1  Emergency stop
 *   0x00000002UL2 : CPU2 → CPU1  Advanced parameter update (PI gains, thresholds)
 *   0x00000008UL1 : Both         Boot handshake (CPU2 ready)
 ******************************************************************************/
#ifndef IPC_SHARED_H
#define IPC_SHARED_H

#include <stdint.h>
#include "modbus_regs.h"

/*============================================================================
 * IPC FLAG MASKS (use with IPC_setFlagLtoR / IPC_waitForAck etc.)
 *===========================================================================*/
#define IPC_FLAG_CPU1_TELEMETRY     0x00000001UL   /* CPU1→CPU2: new telemetry data      */
#define IPC_FLAG_CPU1_FAULT         0x00000002UL   /* CPU1→CPU2: fault event             */
#define IPC_FLAG_CPU1_PWM_STATUS    0x00000004UL   /* CPU1→CPU2: PWM on/off change       */
#define IPC_FLAG_CPU1_HEARTBEAT     0x00000008UL   /* CPU1→CPU2: heartbeat               */
#define IPC_FLAG_CPU2_COMMAND       0x00000100UL   /* CPU2→CPU1: new command/setpoint    */
#define IPC_FLAG_CPU2_SEQ_STATE     0x00000200UL   /* CPU2→CPU1: sequencer state update  */
#define IPC_FLAG_CPU2_HEARTBEAT     0x00000400UL  /* CPU2→CPU1: heartbeat               */
#define IPC_FLAG_CPU2_ESTOP         0x00000800UL  /* CPU2→CPU1: emergency stop          */
#define IPC_FLAG_CPU2_PARAM_UPDATE  0x00001000UL  /* CPU2→CPU1: advanced param update   */
#define IPC_FLAG_BOOT_HANDSHAKE     0x80000000UL  /* Boot: CPU2 signals ready           */

/*============================================================================
 * CPU1 → CPU2 TELEMETRY  (placed in MSGRAM_CPU1_TO_CPU2)
 * CPU1 writes at every 1 ms task; CPU2 reads on 0x00000001UL.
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
    float   vinv_u_V;           /* Inverter voltage U phase (V)               */
    float   vinv_v_V;           /* Inverter voltage V phase (V)               */
    float   vinv_w_V;           /* Inverter voltage W phase (V)               */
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
    float   ibypass_r_A;        /* Bypass current R phase (A)                 */
    float   ibypass_y_A;        /* Bypass current Y phase (A)                 */
    float   ibypass_b_A;        /* Bypass current B phase (A)                 */
    float   ibatt_A;            /* Battery current (A, +charge, −discharge)   */
    float   ibridge_inv_u_A;    /* Inverter bridge current U (A)              */
    float   ibridge_inv_v_A;    /* Inverter bridge current V (A)              */
    float   ibridge_inv_w_A;    /* Inverter bridge current W (A)              */
    float   ibridge_rect_r_A;   /* Rectifier bridge current R (A)             */
    float   ibridge_rect_y_A;   /* Rectifier bridge current Y (A)             */
    float   ibridge_rect_b_A;   /* Rectifier bridge current B (A)             */
    /* Buck-boost bridge/inductor current -- a single combined sensor
     * (ADCB4/CMPSS-5), distinct from ibatt_A (battery terminal current).
     * Only one physical channel exists on this board -- no ibridge_bb2_A. */
    float   ibridge_bb_A;       /* Buck-boost bridge current (A)              */

    /* --- Control references (for metering/display) ----------------------- */
    float   vdc_ref_V;          /* Active DC bus reference (V)                */
    float   inv_mod_u;          /* Inverter modulation index U (−1..+1)       */
    float   inv_mod_v;          /* Inverter modulation index V                */
    float   inv_mod_w;          /* Inverter modulation index W                */
    float   rect_mod_d;         /* Rectifier d-axis modulation                */
    float   rect_mod_q;         /* Rectifier q-axis modulation                */
    float   grid_freq_hz;       /* Measured grid frequency (Hz) from SPLL     */
    float   grid_angle_rad;     /* Grid angle from SPLL (0..2π)               */
    float   grid_freq_nom_hz;   /* Auto-detected grid nominal (50.0/60.0 Hz)  */
    /* Live ISR_EPWM1 call rate (Hz) = PWM_GetIsrRateHz() -- 2*Fsw in double-
     * update mode, 1*Fsw in single-update. This is also CPU2's telemetry/
     * metering ISR rate exactly (Meter_Sample10k() is driven once per this
     * same ISR via IPC_FLAG_CPU1_TELEMETRY) -- relayed so metering.c's sine
     * analyzers can be reconfigured to the real rate instead of assuming a
     * fixed compiled constant, which goes wrong the moment Fsw is changed
     * from its compiled default (e.g. via the Modbus-settable sw_freq_rect
     * register). */
    float   isr_rate_hz;
    float   bb_duty;            /* Buck-boost duty cycle (0..1)               */
    /* Rectifier input-voltage/frequency window qualified (RectifierCtrl_t's
     * own input_ok) -- the precharge sequencer (now CPU2-side, sequencer.c's
     * rect_sequencer.c) needs this to decide when to start precharge. */
    uint16_t rect_input_ok;
    /* PLL lock confirmed for 1 s (RectifierCtrl_t's own sync_ok, matching
     * UPS_Rect_P65x's SW1.Sync_ok) -- ADDITIONAL to rect_input_ok, both
     * required before rect_sequencer.c starts precharge. */
    uint16_t rect_sync_ok;

    /* --- Bypass transfer orchestration (now CPU2-side, bypass_sequencer.c) --
     * sync_filt_diff_*: IIR-filtered (alpha=0.98) per-phase bypass/inverter
     * voltage sync error, computed every 2xFsw tick in Inverter_BypassSyncStep().
     * bypass_phase_reversed: A4 bypass phase-sequence-reversal detection latch.
     * Both were previously read directly off g_inv (same core as the state
     * machine); relayed now that the state machine moved to CPU2. */
    float    sync_filt_diff_u_V;
    float    sync_filt_diff_v_V;
    float    sync_filt_diff_w_V;
    uint16_t bypass_phase_reversed;
    /* Retransfer check: |Voutput + Vinv| (ADC-inverted vout, non-inverted
     * vinv -- see Inverter_BypassSyncStep()) -- separate signal pair from
     * sync_filt_diff_* (the transfer check, |Voutput - Vbypass|). Matches
     * ref's check_volt_difference() computing both (sm_inv.c:459-474);
     * bypass_sequencer.c (CPU2) now gates BYPASS_STATE_RETRANSFER_TRACK on
     * this instead of reusing the transfer diff. */
    float    sync_retxfer_diff_u_V;
    float    sync_retxfer_diff_v_V;
    float    sync_retxfer_diff_w_V;

    /* --- Temperature MUX channels (°C) -- relayed from g_fan.temp_C[]/
     * temp_max_all_C/temp_max_all_ch (fan_ctrl.c) so CPU2 can populate
     * its own g_meter.temp_c[]/temp_max_c/temp_max_ch (metering.c) -- those
     * already feed the existing Modbus temp_ch[16]/temp_max/temp_max_ch
     * registers (modbus_regs.h 48-63/22-23) and the HMI, but were never
     * actually written before this, so both always read back 0. */
    float    temp_c[16];
    float    temp_max_all_C;
    uint16_t temp_max_all_ch;

    /* --- Status flags (bitfield) ----------------------------------------- */
    uint32_t status_flags;      /* See CPU1_STATUS_* defines below            */
    uint32_t fault_flags;       /* See CPU1_FAULT_* defines below             */
    /* Extended words -- CPU1_FAULT_ and CPU1_STATUS_ (32 bits each) are
     * full; these extend the fault/status space to 64 bits total without
     * retyping the existing fields. New bits start at bit 0 of each. */
    uint32_t fault_flags_ext;   /* See CPU1_FAULT2_* defines below            */
    uint32_t status_flags_ext;  /* See CPU1_STATUS2_* defines below           */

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
    /* F4: 1 = calibration registers are all factory-default zeros; CPU2 should
     *     trigger auto-offset (set inv_auto_offset_req/rect_auto_offset_req)
     *     and persist the results to FRAM.                                   */
    uint16_t cal_default_active;

    /* --- CPU utilization (updated once per second by CPU1 ISR) ----------- */
    uint16_t cpu1_isr_util_pct10;  /* CPU1 ISR_EPWM1 utilization (% × 10)   */
    uint16_t cla_util_pct10;       /* CLA Task1 utilization (% × 10)         */

    /* --- Battery management (C4/C7: updated every 1 s by BuckBoost_Step) -- */
    float    soc_est_pct;          /* Battery SOC 0–100 % (for CPU2 FRAM checkpoint) */
    float    estimated_runtime_min;/* Peukert-estimated remaining runtime (min)      */
    uint16_t batt_pre_alarm;       /* C7: 1 = battery voltage pre-alarm active       */
    uint16_t _batt_pad;

    /* --- Temporary no-power PWM bench diagnostics ----------------------- */
    uint32_t bench_pwm_calls;
    uint16_t bench_rect_tbctr;
    uint16_t bench_rect_tbprd;
    uint16_t bench_rect_cmpa;
    uint16_t bench_rect_tzflg;
    uint16_t bench_rect_aqcsfrc;
    uint16_t bench_inv_tbctr;
    uint16_t bench_inv_tbprd;
    uint16_t bench_inv_cmpa;
    uint16_t bench_inv_tzflg;
    uint16_t bench_inv_aqcsfrc;
    uint16_t bench_block_levels;   /* gate enables: bit0=rect, bit1=inverter */
    uint16_t bench_rect_pin_levels;/* bit0=GPIO0/A, bit1=GPIO1/B */
    uint16_t bench_inv_pin_levels; /* bit0=GPIO74/A, bit1=GPIO75/B */

    /* --- Buck-boost live diagnostics ----------------------------------- */
    uint16_t bb_debug_flags;       /* Test/enabled/mode/hardware-state bits */
    uint16_t bb_epwm15_cmpa;       /* EPWM15 CMPA live value                */
    uint16_t bb_epwm15_tzflg;      /* EPWM15 trip-zone flags                */
    uint16_t bb_gpio38_level;      /* BB_BLOCK GPIO38 output readback       */
    uint16_t cpu1_fw_marker;       /* Confirms matching CPU1 diagnostic FW  */

    /* --- Live per-stage CBC event counts (Prot_CheckCbcExcessive()'s own
     * s_cbc_inv_count/s_cbc_rect_count/s_cbc_bb_count, via
     * Prot_GetCbcCounts()) -- previously only visible as the single
     * combined CPU1_STATUS_CBC_ACTIVE boolean, with no per-stage count or
     * visibility into how close any stage is to its oc_delay_ms-derived
     * trip threshold. Decay to 0 every 500 ms regardless of trip state
     * (see that function's own header comment), so a steady nonzero
     * reading means events are actively recurring, not a one-time latch. */
    uint16_t cbc_inv_count;
    uint16_t cbc_rect_count;
    uint16_t cbc_bb_count;

    /* --- State-machine diagnostics for HMI/Modbus ---------------------- */
    uint16_t bb_mode;              /* BbMode_t: IDLE/CC/CV/DISCHARGE/TEST/FAULT */
    uint16_t bb_hw_state;          /* BbHwState_t: DEAD/BUCK/BOOST          */
    uint16_t bb_charge_phase;      /* BbChargePhase_t: CC/BOOST/FLOAT       */
    uint16_t protection_state;     /* ProtState_t: IDLE/ARMED/TRIPPED/LOCKOUT */
    uint16_t parallel_sync_state;  /* 0=FREQ_ACQUIRE, 1=PHASE_LOCK          */
    uint16_t parallel_sync_flags;  /* b0=locked, b1=cable, b2=carrier valid */

    /* Latched causes for shutdown paths that are intentionally not members
     * of fault_flags/fault_flags_ext. Cleared only by fault reset. */
    uint32_t trip_reason_flags;    /* See HMI_TRIP_REASON_* defines below    */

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
/* Buck-boost IGBT/heatsink OT alarm (pre-trip warning) -- bit 25, one of
 * the free bits noted below; kept apart from the 11-19 "extended status"
 * run since those were already allocated contiguously. Was bit 24 until
 * found colliding with CPU1_STATUS_INV_DC_UV_TRIP below (both independently
 * set/cleared in protection_cpu1.c) -- relocated here. */
#define CPU1_STATUS_BB_OT_ALARM     (1UL << 25)
#define CPU1_STATUS_BYP_UV          (1UL << 15) /* Bypass undervoltage          */
#define CPU1_STATUS_BYP_OV          (1UL << 16) /* Bypass overvoltage           */
#define CPU1_STATUS_OUT_UV          (1UL << 17) /* Output undervoltage (latched)*/
#define CPU1_STATUS_OUT_OV          (1UL << 18) /* Output overvoltage (latched) */
#define CPU1_STATUS_REV_PWR         (1UL << 19) /* Reverse active power detected*/
#define CPU1_STATUS_BYP_FREQ        (1UL << 20) /* Bypass frequency out of range*/
#define CPU1_STATUS_BYP_FAIL        (1UL << 21) /* Bypass source unavailable    */
#define CPU1_STATUS_GRID_PHASE_REV  (1UL << 22) /* D3: grid phase sequence reversed */
#define CPU1_STATUS_DC_EARTH_FAULT  (1UL << 23) /* D6: DC earth fault (framework)   */
/* Inverter-only DC bus undervoltage trip (Prot_CheckInverterDcUv(),
 * protection_cpu1.c). Status-only, deliberately NOT a fault_flags bit --
 * self-recovering, mirrors UPS_Inv_P65x's FW1.Inv_DCUV being excluded from
 * FW1.Inv_Fault. Must stay out of fault_flags/fault_flags_ext: those drive
 * CPU2's Seq_Step() consolidated fault check straight into a full
 * Prot_TripAll() via cmd_emergency_stop, which this is explicitly meant to
 * avoid. */
#define CPU1_STATUS_INV_DC_UV_TRIP  (1UL << 24)

/* Live mirror of g_bb.mode == DISCHARGE/BATT_DISCHARGE_TEST_MODE, rebuilt
 * fresh every BuildCpu1StatusFlags() call -- unlike CPU1_STATUS_BATT_
 * CHARGING/DISCHARGING above (bits 7/8), this is NOT gated on a current
 * threshold. Lets CPU2's sequencer know the real, locally-decided buck<->
 * boost direction (sequencer.c's Batt_OV/Batt_UV fault-relevance selector). */
#define CPU1_STATUS_BB_DISCHARGE_MODE (1UL << 26)

/* Latched HMI trip reasons. These supplement, rather than replace, the CPU1
 * and CPU2 fault words. They cover state-machine and self-recovering trips
 * that otherwise leave no persistent cause for a slowly-polled HMI. */
/* Bit 0 reserved: inverter DC UV is live/self-recovering status bit 24. */
#define HMI_TRIP_REASON_RECT_PRECHARGE     (1UL << 1)
#define HMI_TRIP_REASON_BB_BATT_OV         (1UL << 2)
#define HMI_TRIP_REASON_BB_BATT_UV         (1UL << 3)
#define HMI_TRIP_REASON_XFER_TO_INV_TIMEOUT (1UL << 4)
#define HMI_TRIP_REASON_SEQ_INVALID_STATE  (1UL << 5)

/* CPU1 Fault Flags (fault_flags bitfield) */
#define CPU1_FAULT_DC_OV_FAST       (1UL << 0)
#define CPU1_FAULT_DC_OV_SLOW       (1UL << 1)
/* CPU1_FAULT_DC_UV (bit 2) is no longer set anywhere -- DC bus
 * undervoltage trips only the inverter now, via CPU1_STATUS_INV_DC_UV_TRIP
 * (status-only, self-recovering), not this fault bit. Left defined,
 * unused, rather than removed/renumbered. */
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
#define CPU1_FAULT_DSAT_INV_MASK    (CPU1_FAULT_DSAT_INV_U  | \
                                     CPU1_FAULT_DSAT_INV_V  | \
                                     CPU1_FAULT_DSAT_INV_W)
#define CPU1_FAULT_DSAT_RECT_MASK   (CPU1_FAULT_DSAT_RECT_R | \
                                     CPU1_FAULT_DSAT_RECT_Y | \
                                     CPU1_FAULT_DSAT_RECT_B)
#define CPU1_FAULT_DSAT_LOCAL_MASK  (CPU1_FAULT_DSAT_INV_MASK  | \
                                     CPU1_FAULT_DSAT_RECT_MASK | \
                                     CPU1_FAULT_DSAT_BB        | \
                                     CPU1_FAULT_DSAT_DCBAL)
/* Fan-fail (bits 21/22) is deliberately NOT in CPU1_FAULT_INV_LOCAL_MASK /
 * CPU1_FAULT_BB_LOCAL_MASK below -- matching UPS_Rect_P65x/sm_rec.c and
 * UPS_Inv_P65x/sm_inv.c, both of which detect and report fan failure
 * (Fan_fail/Fan_fail_Alarm) but never include it in their trip-condition
 * checks. It is still folded directly into CPU1_FAULT_STAGE_LOCAL_MASK so
 * it stays excluded from the sequencer's "global" fault check (alarm-only
 * must not trip the whole UPS either), without gating any stage's actual
 * enable/disable decision. */
#define CPU1_FAULT_INV_LOCAL_MASK   (CPU1_FAULT_INV_OC        | \
                                     CPU1_FAULT_DSAT_INV_MASK | \
                                     CPU1_FAULT_OUT_UV        | \
                                     CPU1_FAULT_OUT_OV        | \
                                     CPU1_FAULT_INV_OL        | \
                                     CPU1_FAULT_INV_OT)
#define CPU1_FAULT_RECT_LOCAL_MASK  (CPU1_FAULT_RECT_OC          | \
                                     CPU1_FAULT_DSAT_RECT_MASK   | \
                                     CPU1_FAULT_PRECHARGE_FAIL   | \
                                     CPU1_FAULT_WOUND_OT_RECT    | \
                                     CPU1_FAULT_RECT_REV_PWR     | \
                                     CPU1_FAULT_RECT_OL          | \
                                     CPU1_FAULT_RECT_OT          | \
                                     CPU1_FAULT_RECT_CUR_IMBAL)
#define CPU1_FAULT_BB_LOCAL_MASK    (CPU1_FAULT_BB_OC       | \
                                     CPU1_FAULT_DSAT_BB)
#define CPU1_FAULT_DCBAL_LOCAL_MASK (CPU1_FAULT_DCBAL_OC | CPU1_FAULT_DSAT_DCBAL)
#define CPU1_FAULT_STAGE_LOCAL_MASK (CPU1_FAULT_INV_LOCAL_MASK   | \
                                     CPU1_FAULT_RECT_LOCAL_MASK  | \
                                     CPU1_FAULT_BB_LOCAL_MASK    | \
                                     CPU1_FAULT_DCBAL_LOCAL_MASK | \
                                     CPU1_FAULT_FAN_FAIL_1       | \
                                     CPU1_FAULT_FAN_FAIL_BB)
#define CPU1_FAULT_CBC_EXCESSIVE    (1UL << 15)
/* Bit 16 retired: was CPU1_FAULT_CLA_WDG (CLA unused for now). */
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

/* CPU1 Extended Fault Flags (fault_flags_ext bitfield) -- fault_flags above
 * is a full 32-bit word; new fault bits go here instead, starting at bit 0. */
#define CPU1_FAULT2_WOUND_OT_BB     (1UL << 0)   /* Buck-boost winding OT       */
#define CPU1_FAULT2_WOUND_OT_INV    (1UL << 1)   /* Inverter winding OT          */
#define CPU1_FAULT2_WOUND_OT_DCBAL  (1UL << 2)   /* DC-balancer winding OT        */
/* Buck-boost IGBT/heatsink OT -- matches UPS_Rect_P65x's FW1.BB_OT_Trip
 * (Max_BB_Temp = max(BB_HS_Temp1, BB_HS_Temp2) vs BB_OT_TRIP_LEVEL, 1s
 * debounce), distinct from CPU1_FAULT2_WOUND_OT_BB (the choke/winding NTC
 * comparator input). The sensor data (TMUX_BB_IGBT_TEMP1/2, g_fan.temp_C[])
 * was already being measured for fan-speed control, but nothing compared
 * it against a trip threshold or latched a fault -- this was a real,
 * previously-missing protection gap, not a deliberate omission. See
 * Prot_CheckOvertemp() (protection_cpu1.c). */
#define CPU1_FAULT2_BB_OT           (1UL << 3)
#define CPU1_FAULT2_STAGE_LOCAL_MASK (CPU1_FAULT2_WOUND_OT_BB | \
                                      CPU1_FAULT2_WOUND_OT_INV | \
                                      CPU1_FAULT2_WOUND_OT_DCBAL | \
                                      CPU1_FAULT2_BB_OT)
/* Both buck-boost-local extended faults -- use this (not the single
 * CPU1_FAULT2_WOUND_OT_BB bit) everywhere BB enable/re-enable is gated on
 * the extended fault word, so the new BB_OT trip is honored everywhere
 * the winding-OT trip already was. */
#define CPU1_FAULT2_BB_LOCAL_MASK   (CPU1_FAULT2_WOUND_OT_BB | CPU1_FAULT2_BB_OT)

/* CPU1 Extended Status Flags (status_flags_ext bitfield) -- reserved for the
 * next status-side need; status_flags above still has bits 24-31 free. */

/*============================================================================
 * CPU2 → CPU1 COMMANDS  (placed in MSGRAM_CPU2_TO_CPU1)
 * CPU2 writes; CPU1 reads on 0x00000100UL.
 *===========================================================================*/
typedef struct
{
    /* --- Control commands ------------------------------------------------ */
    uint16_t cmd_start_inverter;    /* 1 = start inverter PWM                 */
    uint16_t cmd_stop_inverter;     /* 1 = stop inverter PWM                  */
    uint16_t cmd_start_rectifier;   /* 1 = start rectifier PWM                */
    uint16_t cmd_stop_rectifier;    /* 1 = stop rectifier PWM                 */
    /* One-shot commands from the CPU2-side rectifier precharge sequencer
     * (rect_sequencer.c, ported from CPU1 -- see ApplyCpu2CommandUpdate()):
     * the sequencer itself, its timing, and its contactor GPIOs (85/86) are
     * entirely CPU2-side now; only these three control-loop actions still
     * need to cross back to CPU1. cmd_start_rectifier/cmd_stop_rectifier
     * above are unused by this path (left declared, harmless) -- the ported
     * sequencer drives Rectifier_Enable/Disable directly via the two
     * cmd_rect_pwm_* commands instead. */
    uint16_t cmd_detect_grid_nominal; /* 1 = call Rectifier_DetectGridNominal() */
    uint16_t cmd_rect_pwm_enable;      /* 1 = Rectifier_Enable() (one-shot)     */
    uint16_t cmd_rect_pwm_disable;     /* 1 = Rectifier_Disable() (one-shot)    */
    uint16_t cmd_start_bb;          /* 1 = start buck-boost                   */
    uint16_t cmd_stop_bb;           /* 1 = stop buck-boost                    */
    uint16_t cmd_stop_dcbal;        /* 1 = stop DC balancer                   */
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
    /* Level (not one-shot): 1 = ramp bypass_vtrack_V toward the bypass
     * voltage match -- Inverter_BypassTrackStep() (inverter_ctrl.c), called
     * from ISR_CPUTIMER0. Driven every tick by BypassSeq_Step() (CPU2,
     * bypass_sequencer.c), the only remaining consumer of the old
     * StaticSwitchCtrl_t.track_enable field (now CPU2-local). Not zeroed by
     * Seq_Step()'s one-shot-command reset block. */
    uint16_t track_enable;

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
    float   inv_bridge_curr_fullscale_A; /* Inv bridge current xducer FS (A)  */
    float   inv_v_fullscale_V;      /* Inv bridge voltage xducer FS (V)       */
    float   output_v_fullscale_V;   /* Output voltage xducer FS (V)           */
    float   output_i_fullscale_A;   /* Output current xducer FS (A)           */
    float   bypass_v_fullscale_V;   /* Bypass voltage xducer FS (V)           */
    float   inv_voltage_ref_V;      /* Inverter output voltage reference (V)  */
    float   dc_v_pos_cal;           /* Positive DC-rail calibration multiplier*/
    float   dc_v_neg_cal;           /* Negative DC-rail calibration multiplier*/
    float   inv_offset_phase1;      /* Phase 1 angle offset (rad)             */
    float   inv_offset_phase2;
    float   inv_offset_phase3;
    float   inv_offset_gain;        /* Phase offset injection gain            */
    float   inv_retransfer_v_diff_V;/* Retransfer max voltage difference (V)  */
    float   inv_sync_freq_diff_hz;  /* RESERVED -- fed the removed sync_pi   */
    float   inv_sync_phase_deg;     /* Sync phase target (deg)                */
    float   inv_sync_lock_range_deg;/* Sync phase lock band (deg)             */
    float   inv_line_drop_comp;     /* Line drop compensation gain            */
    uint16_t inv_retransfer_ovlp_ms;/* Retransfer overlap delay (ms)          */
    uint16_t inv_transfer_delay_ms; /* Pre-transfer synchronisation time (ms) */
    uint16_t inv_async_xfer_delay_ms;/* Async (fast) transfer delay (ms)      */
    /* test_mode: 0=normal, 1=forced bench start, 3=grid-tied power export.
     * open_loop: independent flag, composable with either test_mode value.
     * See InverterCtrl_t (ups_control.h) and Inverter_Step(). */
    uint16_t inv_test_mode;
    uint16_t inv_open_loop;
    float    inv_active_pwr_ref_kW;     /* Grid-export active power target  */
    float    inv_reactive_pwr_ref_kvar; /* Grid-export reactive power target*/
    uint16_t parallel_unit_id;      /* This unit's ID within a parallel group */

    /* Harmonic injection enable: bit 0=3rd, 1=5th, 2=7th, 3=9th slot,
     * 4=11th, 5=13th, 6=15th, 7=17th. Active compensation uses
     * 3rd, 5th, 7th, 11th and 13th.                                        */
    uint16_t inv_harm_enable;
    float    inv_harm_mu;          /* E_mu: ADALINE learning rate all orders (0 < μ < 1); 0=keep default */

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
    float   rect_bridge_curr_fullscale_A;  /* Rect bridge current xducer FS (A) */
    float   boost_bridge_curr_fullscale_A; /* BB bridge current xducer FS (A)   */
    float   input_v_fullscale_V;    /* Input voltage xducer FS (V)            */
    float   input_i_fullscale_A;    /* Input current xducer FS (A)            */
    float   batt_v_fullscale_V;     /* Battery voltage xducer FS (V)          */
    float   dc_v_fullscale_V;       /* DC bus (pos/neg) xducer FS (V)         */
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
    float    rect_harm_mu;         /* E_mu: ADALINE learning rate all orders (0 < μ < 1); 0=keep default */
    /* test_mode: 0=normal, 1=forced bench start. See RectifierCtrl_t's own
     * comment (ups_control.h) and Rectifier_Step()/BuckBoost_Step(). */
    uint16_t rect_test_mode;
    /* Does NOT force any BB mode -- normal operation already charges the
     * battery (buck) whenever the rectifier is running, which is all a
     * buck bench test needs. Only disables non-latched, battery-voltage-
     * based trips (the OV check in BuckBoost_Step()) so a bench test
     * without a real battery connected doesn't spuriously fault. Lets
     * pulses and the buck output voltage be checked directly (e.g. while
     * slowly ramping the input DC voltage). */
    uint16_t bb_buck_test_mode;
    /* Global open-loop bench command, relayed separately so the rectifier
     * does not silently remain in closed-loop while the inverter obeys it. */
    uint16_t rect_open_loop;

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
    /* Boost/discharge DC-bus voltage loop (buck-boost's boost_vdc_pi) --
     * previously compile-time-only, no Modbus path existed for it. */
    float   boost_v_kp;
    float   boost_v_ki;
    float   boost_v_kd;
    float   boost_v_out_min;
    float   boost_v_out_max;

    /* =========================================================================
     * RECTIFIER PROTECTION THRESHOLDS  (from Rect Alarm group)
     * ======================================================================= */
    float   rect_dc_ov_level_V;     /* Rectifier DC OV trip level per cap (V) */
    float   rect_ot_trip_level_C;   /* Rectifier OT trip temperature (°C)     */
    float   rect_ot_alarm_level_C;  /* Rectifier OT alarm temperature (°C)    */
    float   boost_ot_trip_level_C;  /* Booster OT trip temperature (°C)       */
    float   boost_ot_alarm_level_C; /* Booster OT alarm temperature (°C)      */
    float   rect_overload_125_time_s;
    float   rect_overload_150_time_s;
    float   rect_overload_102_time_s;  /* D2: Rectifier 102–110% band trip time (s) */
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
    /* C1: Float/Boost state machine */
    uint32_t batt_boost_timeout_ms; /* Max boost phase duration (ms); 0=no timeout */
    /* C2: Temperature-compensated charge voltage */
    float   batt_temp_comp_mv_per_C; /* Charge voltage temp comp (mV/°C); e.g. 3.0 */
    uint16_t batt_temp_sensor_enable;/* 1=apply temp compensation; 0=disabled */
    uint16_t _batt_c2_pad;
    /* C3/C4: Peukert's Law autonomy and Coulomb counting */
    float   batt_capacity_ah;       /* Nameplate battery capacity (Ah)        */
    float   batt_peukert_n;         /* Peukert exponent (default 1.2)         */
    /* C5: Battery discharge test */
    float   batt_test_current_A;    /* Test discharge current (A); 0=C/5 default */
    /* C7: Battery pre-alarm */
    float   batt_pre_alarm_v_V;     /* Pre-alarm threshold (V); 0=disabled    */
    float   rect_ss_con_on_v_V;     /* Rectifier SS contactor threshold (V)   */
    float   input_uv_V;             /* Input UV threshold (V)                 */
    float   input_ov_V;             /* Input OV threshold (V)                 */
    float   input_freq_min_hz;      /* Input frequency minimum (Hz)           */
    float   input_freq_max_hz;      /* Input frequency maximum (Hz)           */
    float   input_ok_V;             /* Input OK confirm voltage (V peak)      */
    uint16_t input_ok_delay_ms;      /* Input OK confirm delay (ms)            */
    uint16_t input_fail_delay_ms;    /* Input fail confirm delay (ms)          */
    float   fast_mains_fail_V;       /* Fast mains fail level (V peak)         */
    uint16_t fast_mains_fail_delay_ms; /* Fast mains fail delay (ms)           */
    float   fast_mains_ov_V;         /* Fast mains OV level (V peak)           */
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
    float   inv_byp_freq_min_hz;    /* Bypass frequency minimum (Hz)          */
    float   inv_byp_freq_max_hz;    /* Bypass frequency maximum (Hz)          */
    uint16_t inv_byp_uv_delay_ms;   /* Bypass UV confirmation delay (ms)      */
    uint16_t inv_byp_ov_delay_ms;   /* Bypass OV confirmation delay (ms)      */
    uint16_t inv_byp_freq_delay_ms; /* Bypass frequency confirmation delay    */
    uint16_t inv_byp_fail_delay_ms; /* Bypass unavailable confirmation delay  */
    uint16_t inv_byp_ok_delay_ms;   /* Bypass OK re-arm delay (ms)            */

    /* =========================================================================
     * DSAT DISABLE FLAGS
     * ======================================================================= */
    uint16_t inv_dsat_disable;      /* 1 = disable inverter DSAT detection    */
    float    inv_dsat_level_V;      /* Inverter DSAT level setting (V)        */
    uint16_t inv_dsat_delay_ms;     /* Inverter DSAT confirmation delay (ms)  */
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

    /* --- Diagnostic DAC selections (from Modbus 1034/1035) ------------- */
    uint16_t dac_a_select;
    uint16_t dac_c_select;

    /* --- Sequence counter ----------------------------------------------- */
    uint32_t tx_count;              /* Incremented each CPU2 update           */
} Cpu2ToCpu1_t;

/*============================================================================
 * EXTERN DECLARATIONS (storage is defined in main files)
 *===========================================================================*/
extern volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;
extern volatile Cpu2ToCpu1_t Cpu2ToCpu1Data;

#endif /* IPC_SHARED_H */
