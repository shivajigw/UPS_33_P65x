/*******************************************************************************
 * ipc_shared.h  (CPU2 copy – identical content to CPU1 version)
 * TMS320F28P650DK8  –  UPS_33_P65x
 * CPU1 ↔ CPU2 IPC shared data structures.
 *
 * Both CPU1 and CPU2 projects include this same file.
 * See CPU1 include/ipc_shared.h for full documentation.
 ******************************************************************************/
#ifndef IPC_SHARED_H
#define IPC_SHARED_H

#include <stdint.h>

/*============================================================================
 * IPC FLAG NUMBERS
 *===========================================================================*/
#define IPC_FLAG_CPU1_TELEMETRY     0U
#define IPC_FLAG_CPU1_FAULT         1U
#define IPC_FLAG_CPU1_PWM_STATUS    2U
#define IPC_FLAG_CPU1_HEARTBEAT     3U
#define IPC_FLAG_CPU2_COMMAND       8U
#define IPC_FLAG_CPU2_SEQ_STATE     9U
#define IPC_FLAG_CPU2_HEARTBEAT     10U
#define IPC_FLAG_CPU2_ESTOP         11U
#define IPC_FLAG_BOOT_HANDSHAKE     31U

/*============================================================================
 * CPU1 → CPU2 TELEMETRY
 *===========================================================================*/
typedef struct
{
    float   vout_u_V;
    float   vout_v_V;
    float   vout_w_V;
    float   vin_r_V;
    float   vin_y_V;
    float   vin_b_V;
    float   vbypass_r_V;
    float   vbypass_y_V;
    float   vbypass_b_V;
    float   vdc_pos_V;
    float   vdc_neg_V;
    float   vdc_total_V;
    float   vbatt_V;
    float   iout_u_A;
    float   iout_v_A;
    float   iout_w_A;
    float   iin_r_A;
    float   iin_y_A;
    float   iin_b_A;
    float   ibatt_A;
    float   ibridge_inv_u_A;
    float   ibridge_inv_v_A;
    float   ibridge_inv_w_A;
    float   ibridge_rect_r_A;
    float   ibridge_rect_y_A;
    float   ibridge_rect_b_A;
    float   vdc_ref_V;
    float   inv_mod_u;
    float   inv_mod_v;
    float   inv_mod_w;
    float   rect_mod_d;
    float   rect_mod_q;
    float   grid_freq_hz;
    float   grid_angle_rad;
    float   bb_duty;
    uint32_t status_flags;
    uint32_t fault_flags;
    uint16_t pwm_inv_enabled;
    uint16_t pwm_rect_enabled;
    uint16_t pwm_bb_enabled;
    uint16_t pwm_dcbal_enabled;
    uint32_t tx_count;
    uint16_t _pad[2];
} Cpu1ToCpu2_t;

/* CPU1 Status Flags */
#define CPU1_STATUS_INV_RUNNING      (1UL << 0)
#define CPU1_STATUS_RECT_RUNNING     (1UL << 1)
#define CPU1_STATUS_BB_RUNNING       (1UL << 2)
#define CPU1_STATUS_DCBAL_RUNNING    (1UL << 3)
#define CPU1_STATUS_STSW_CLOSED      (1UL << 4)
#define CPU1_STATUS_BYPASS_SYNC      (1UL << 5)
#define CPU1_STATUS_GRID_LOCKED      (1UL << 6)
#define CPU1_STATUS_BATT_CHARGING    (1UL << 7)
#define CPU1_STATUS_BATT_DISCHARGING (1UL << 8)
#define CPU1_STATUS_DC_BUS_OK        (1UL << 9)
#define CPU1_STATUS_CBC_ACTIVE       (1UL << 10)

/* CPU1 Fault Flags */
#define CPU1_FAULT_DC_OV_FAST        (1UL << 0)
#define CPU1_FAULT_DC_OV_SLOW        (1UL << 1)
#define CPU1_FAULT_DC_UV             (1UL << 2)
#define CPU1_FAULT_INV_OC            (1UL << 3)
#define CPU1_FAULT_RECT_OC           (1UL << 4)
#define CPU1_FAULT_BB_OC             (1UL << 5)
#define CPU1_FAULT_DCBAL_OC          (1UL << 6)
#define CPU1_FAULT_DSAT_INV_U        (1UL << 7)
#define CPU1_FAULT_DSAT_INV_V        (1UL << 8)
#define CPU1_FAULT_DSAT_INV_W        (1UL << 9)
#define CPU1_FAULT_DSAT_RECT_R       (1UL << 10)
#define CPU1_FAULT_DSAT_RECT_Y       (1UL << 11)
#define CPU1_FAULT_DSAT_RECT_B       (1UL << 12)
#define CPU1_FAULT_DSAT_BB           (1UL << 13)
#define CPU1_FAULT_DSAT_DCBAL        (1UL << 14)
#define CPU1_FAULT_CBC_EXCESSIVE     (1UL << 15)
#define CPU1_FAULT_CLA_WDG           (1UL << 16)
#define CPU1_FAULT_CPU2_COMMS_LOSS   (1UL << 17)

/*============================================================================
 * CPU2 → CPU1 COMMANDS
 *===========================================================================*/
typedef struct
{
    uint16_t cmd_start_inverter;
    uint16_t cmd_stop_inverter;
    uint16_t cmd_start_rectifier;
    uint16_t cmd_stop_rectifier;
    uint16_t cmd_start_bb;
    uint16_t cmd_stop_bb;
    uint16_t cmd_close_stsw;
    uint16_t cmd_open_stsw;
    uint16_t cmd_fault_reset;
    uint16_t cmd_emergency_stop;
    float   vdc_ref_V;
    float   vdc_ref_mode;
    float   sw_freq_hz;
    float   batt_chg_curr_ref_A;
    float   batt_chg_volt_ref_V;
    float   batt_test_dod_pct;
    float   dc_ov_slow_thresh_V;
    uint16_t dc_ov_slow_cycles;
    uint16_t seq_state;
    uint16_t bypass_sync_request;
    uint32_t tx_count;
    uint16_t _pad[2];
} Cpu2ToCpu1_t;

/*============================================================================
 * EXTERN DECLARATIONS (storage is defined in main_cpu2.c)
 *===========================================================================*/
extern volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;
extern volatile Cpu2ToCpu1_t Cpu2ToCpu1Data;

#endif /* IPC_SHARED_H */
