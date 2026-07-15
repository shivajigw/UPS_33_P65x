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
 *   IPC_FLAG31 : Both         Boot handshake (CPU2 ready)
 ******************************************************************************/
#ifndef IPC_SHARED_H
#define IPC_SHARED_H

#include <stdint.h>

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

    /* --- Sequence counter (for loss-of-comms detection) ------------------ */
    uint32_t tx_count;          /* Incremented each CPU1 1ms task             */

    uint16_t _pad[2];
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

    /* --- Modbus-settable parameters (CPU2 relays to CPU1) --------------- */
    float   vdc_ref_V;              /* DC bus reference (700–900 V)           */
    float   vdc_ref_mode;           /* 0 = fixed, 1 = variable per input V    */
    float   sw_freq_hz;             /* Switching frequency (5000–10000 Hz)    */
    float   batt_chg_curr_ref_A;    /* Battery charge current reference (A)   */
    float   batt_chg_volt_ref_V;    /* Battery charge voltage reference (V)   */
    float   batt_test_dod_pct;      /* Battery test depth of discharge (%)    */
    float   dc_ov_slow_thresh_V;    /* Slow DC OV threshold (Modbus-settable) */
    uint16_t dc_ov_slow_cycles;     /* Slow DC OV confirmation cycles          */

    /* --- Sequencer state (for CPU1 to adapt control mode) --------------- */
    uint16_t seq_state;             /* SequencerState_t value from CPU2       */
    uint16_t bypass_sync_request;   /* 1 = CPU2 requests sync to bypass       */

    /* --- Sequence counter ----------------------------------------------- */
    uint32_t tx_count;              /* Incremented each CPU2 update           */

    uint16_t _pad[2];
} Cpu2ToCpu1_t;

/*============================================================================
 * EXTERN DECLARATIONS (storage is defined in main files)
 *===========================================================================*/
extern volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;
extern volatile Cpu2ToCpu1_t Cpu2ToCpu1Data;

#endif /* IPC_SHARED_H */
