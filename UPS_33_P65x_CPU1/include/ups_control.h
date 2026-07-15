/*******************************************************************************
 * ups_control.h
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * Control loop type definitions and function prototypes for all CPU1 controllers.
 *
 * Topology: 3-level NPC (Neutral Point Clamped) for rectifier and inverter.
 *           3-level DC-DC (buck-boost) for battery interface.
 *           DC midpoint balancer.
 *           Static transfer switch controller.
 ******************************************************************************/
#ifndef UPS_CONTROL_H
#define UPS_CONTROL_H

#include <stdint.h>
#include "cla_shared.h"     /* Vec3ph_t, VecAlBe_t, VecDQ_t, PICtrl_t        */
#include "system_params.h"

/*============================================================================
 * RECTIFIER CONTROLLER
 * 3-phase 3-wire, 3-level NPC, voltage-mode outer / current-mode inner (dq).
 * Input: 3-phase AC (R/Y/B), Output: DC Bus (pos+neg rails).
 *===========================================================================*/
typedef struct
{
    /* --- SPLL (Software Phase-Locked Loop for grid sync) ----------------- */
    float   spll_angle;         /* Estimated grid angle (rad, 0..2π)          */
    float   spll_freq_hz;       /* Estimated grid frequency (Hz)              */
    float   spll_omega;         /* Angular frequency (rad/s)                  */
    float   spll_sin;           /* sin(angle) for dq transform                */
    float   spll_cos;           /* cos(angle) for dq transform                */
    PICtrl_t spll_pi;           /* SPLL phase error PI controller             */

    /* --- Measured quantities (from ADC shadow) --------------------------- */
    Vec3ph_t  vin_V;            /* Input voltages R/Y/B (V)                   */
    Vec3ph_t  iin_A;            /* Input currents R/Y/B (A)                   */
    Vec3ph_t  ibridge_A;        /* Rectifier bridge currents R/Y/B (A)        */
    VecAlBe_t vin_ab_V;         /* Clarke-transformed input voltage           */
    VecAlBe_t iin_ab_A;         /* Clarke-transformed input current           */
    VecDQ_t   vin_dq_V;         /* Park-transformed input voltage             */
    VecDQ_t   iin_dq_A;         /* Park-transformed input current             */
    VecDQ_t   iin_dq_ref_A;     /* Current reference from voltage loop        */

    /* --- DC Bus voltage outer loop --------------------------------------- */
    float   vdc_ref_V;          /* DC bus reference (Modbus-settable, 700–900V)*/
    float   vdc_meas_V;         /* Measured DC bus total voltage (V)          */
    PICtrl_t vdc_pi;            /* DC bus voltage PI controller               */

    /* --- Variable DC bus mode ------------------------------------------- */
    uint16_t vdc_variable_mode; /* 0=fixed, 1=variable as per input voltage   */
    float   vdc_vin_ratio;      /* Ratio: vdc_ref = K × |Vin_peak|            */

    /* --- Inner current loop (dq-axis) ------------------------------------ */
    PICtrl_t id_pi;             /* d-axis current PI (active power)           */
    PICtrl_t iq_pi;             /* q-axis current PI (reactive power)         */
    float   id_ref_A;           /* d-axis current reference (A)               */
    float   iq_ref_A;           /* q-axis current reference (A, 0=unity PF)   */

    /* --- Modulation (output to PWM module) -------------------------------- */
    VecDQ_t  mod_dq;            /* Modulation in dq frame                     */
    VecAlBe_t mod_ab;           /* Modulation after inverse Park              */
    Vec3ph_t  mod_3ph;          /* Per-phase modulation index (−1..+1)        */
    float    mod_r;             /* Modulation index R phase                   */
    float    mod_y;             /* Modulation index Y phase                   */
    float    mod_b;             /* Modulation index B phase                   */

    /* --- Feed-forward and decoupling ------------------------------------- */
    float   ff_vd_V;            /* d-axis voltage feed-forward                */
    float   ff_vq_V;            /* q-axis voltage feed-forward                */

    /* --- State flags ------------------------------------------------------ */
    uint16_t enabled;           /* Controller enabled (PWM running)           */
    uint16_t grid_locked;       /* SPLL locked to grid                        */
    uint16_t dc_bus_ok;         /* DC bus charged to reference                */
    uint16_t _pad;
} RectifierCtrl_t;

/*============================================================================
 * INVERTER CONTROLLER
 * 3-phase 4-wire, 3-level NPC, cascaded voltage (outer) + current (inner).
 * 100% unbalanced load capability; harmonic compensation (3rd–13th).
 * Sync to bypass for static transfer.
 *===========================================================================*/

/** Harmonic resonant controller for one order */
typedef struct
{
    uint16_t order;             /* Harmonic order (3, 5, 7, 9, 11, 13)        */
    float    kh;                /* Resonant gain                              */
    float    omega_h;           /* Resonant frequency (rad/s) = order×ω₀     */
    float    x1;                /* Resonant integrator state 1                */
    float    x2;                /* Resonant integrator state 2                */
    float    output;            /* Resonant controller output                 */
} HarmCtrl_t;

typedef struct
{
    /* --- Measured quantities (from ADC shadow) --------------------------- */
    Vec3ph_t  vout_V;           /* Total output voltages U/V/W post-filter (V)*/
    Vec3ph_t  iout_A;           /* Output currents U/V/W (A)                  */
    Vec3ph_t  vinv_V;           /* Inverter mid-point voltages U/V/W (V)      */
    Vec3ph_t  delta_i_A;        /* Filter inductor delta-currents U/V/W (A)   */
    Vec3ph_t  ibridge_A;        /* Inverter bridge currents U/V/W (A)         */

    /* --- References ------------------------------------------------------- */
    Vec3ph_t  vout_ref_V;       /* Output voltage reference (V peak, sinusoidal)*/
    float     vout_ref_amp_V;   /* Amplitude of output voltage reference (V)  */
    float     vout_freq_hz;     /* Output frequency reference (Hz)            */
    float     vout_angle;       /* Output voltage angle (rad)                 */
    float     vout_sin;         /* sin(vout_angle) for synthesis              */
    float     vout_cos;         /* cos(vout_angle)                            */

    /* --- Voltage outer loop (per-phase for unbalanced load support) ------ */
    PICtrl_t  vu_pi;            /* U-phase voltage PI                         */
    PICtrl_t  vv_pi;            /* V-phase voltage PI                         */
    PICtrl_t  vw_pi;            /* W-phase voltage PI                         */

    /* --- Current inner loop (per-phase) ---------------------------------- */
    PICtrl_t  iu_pi;            /* U-phase current PI                         */
    PICtrl_t  iv_pi;            /* V-phase current PI                         */
    PICtrl_t  iw_pi;            /* W-phase current PI                         */
    float     iu_ref_A;         /* U-phase current reference from voltage loop */
    float     iv_ref_A;
    float     iw_ref_A;

    /* --- Harmonic compensation (3rd, 5th, 7th, 9th, 11th, 13th) --------- */
    HarmCtrl_t harm_u[HARM_NUM_ORDERS]; /* U-phase harmonic controllers       */
    HarmCtrl_t harm_v[HARM_NUM_ORDERS]; /* V-phase harmonic controllers       */
    HarmCtrl_t harm_w[HARM_NUM_ORDERS]; /* W-phase harmonic controllers       */
    uint16_t   harm_enable;     /* Bitfield: bit N enables order (3,5,7,9,11,13)*/

    /* --- Bypass synchronisation ------------------------------------------ */
    float     bypass_angle;     /* Bypass voltage angle (from SPLL on bypass) */
    float     bypass_freq_hz;   /* Bypass frequency (Hz)                      */
    float     sync_error_rad;   /* Phase error: vout_angle − bypass_angle     */
    PICtrl_t  sync_pi;          /* Sync phase-lock PI (adjusts vout_freq)     */
    uint16_t  bypass_sync_req;  /* 1 = sync to bypass requested               */
    uint16_t  bypass_synced;    /* 1 = phase locked to bypass                 */

    /* --- Modulation output (to PWM module) -------------------------------- */
    float     mod_u;            /* Modulation index U (−1..+1)                */
    float     mod_v;
    float     mod_w;

    /* --- State flags ------------------------------------------------------ */
    uint16_t  enabled;
    uint16_t  _pad[1];
} InverterCtrl_t;

/*============================================================================
 * BUCK-BOOST CONTROLLER
 * 3-level DC-DC converter for battery interface.
 * Modes: CHARGE (CC/CV), DISCHARGE (current control to support DC bus).
 * Battery test: programmable depth of discharge.
 *===========================================================================*/
typedef enum
{
    BB_MODE_IDLE         = 0,
    BB_MODE_CHARGE_CC    = 1,   /* Constant current charging                  */
    BB_MODE_CHARGE_CV    = 2,   /* Constant voltage charging                  */
    BB_MODE_DISCHARGE    = 3,   /* Discharging to support DC bus              */
    BB_MODE_TEST         = 4,   /* Battery test (controlled discharge)        */
    BB_MODE_FAULT        = 5
} BbMode_t;

typedef struct
{
    /* --- Measured quantities --------------------------------------------- */
    float   ibatt_A;            /* Battery current (A, + = charging)          */
    float   vbatt_V;            /* Battery voltage (V)                        */
    float   ibridge_bb_A;       /* Buck-Boost bridge current (A) CMPSS-5      */
    float   vdc_total_V;        /* DC bus total voltage (from ADC shadow)     */

    /* --- Mode and references --------------------------------------------- */
    BbMode_t mode;
    float   ibatt_ref_A;        /* Battery current reference (A)              */
    float   vbatt_ref_V;        /* Battery voltage reference (V) for CV mode  */
    float   dod_target_pct;     /* Depth of discharge for battery test (%)    */
    float   dod_current_pct;    /* Estimated current DOD (%)                  */
    float   soc_est_pct;        /* Estimated state of charge (%)              */

    /* --- PI controllers -------------------------------------------------- */
    PICtrl_t ibatt_pi;          /* Battery current PI (inner loop)            */
    PICtrl_t vbatt_pi;          /* Battery voltage PI (outer, CV mode)        */
    PICtrl_t vdc_pi;            /* DC bus current demand PI (discharge mode)  */

    /* --- Modulation output ----------------------------------------------- */
    float   duty;               /* Duty cycle (0..1) for EPWM15-16            */
    float   mod_t1;             /* T1 modulation (buck switch)                */
    float   mod_t2;             /* T2 modulation (boost switch)               */

    /* --- State flags ------------------------------------------------------ */
    uint16_t enabled;
    uint16_t charge_complete;   /* Battery fully charged                      */
    uint16_t test_complete;     /* Battery test completed                     */
    uint16_t _pad[1];
} BuckBoostCtrl_t;

/*============================================================================
 * DC MIDPOINT BALANCER CONTROLLER
 * Maintains balance between DC bus positive and negative rails.
 * Uses EPWM17 (DC_Balancer T1/T2, GPIO67/68).
 *===========================================================================*/
typedef struct
{
    /* --- Measured quantities --------------------------------------------- */
    float   vdc_pos_V;          /* DC bus positive rail (V)                   */
    float   vdc_neg_V;          /* DC bus negative rail (V)                   */
    float   vdc_imbalance_V;    /* vdc_pos_V − |vdc_neg_V| (V)               */
    float   ibridge_dcbal_A;    /* DC balance bridge current (A) CMPSS-4     */

    /* --- PI controller --------------------------------------------------- */
    PICtrl_t balance_pi;        /* Imbalance voltage PI                       */
    float   balance_ref_V;      /* Reference imbalance (0 V = balanced)       */

    /* --- Modulation output ----------------------------------------------- */
    float   duty;               /* Duty cycle for EPWM17                      */

    /* --- State flags ------------------------------------------------------ */
    uint16_t enabled;
    uint16_t _pad[1];
} DcBalancerCtrl_t;

/*============================================================================
 * STATIC SWITCH CONTROLLER
 * Controls the output static transfer switch (IGBT-based).
 *===========================================================================*/
typedef enum
{
    STSW_STATE_OPEN      = 0,
    STSW_STATE_CLOSING   = 1,
    STSW_STATE_CLOSED    = 2,
    STSW_STATE_OPENING   = 3,
    STSW_STATE_FAULT     = 4
} StswState_t;

typedef struct
{
    StswState_t state;
    float       sync_error_V;   /* Voltage error at transfer instant (V)      */
    float       sync_error_rad; /* Phase error at transfer instant (rad)      */
    uint16_t    transfer_ok;    /* 1 = last transfer was within window        */
    uint16_t    gpio_cmd;       /* GPIO48 command state                       */
    uint16_t    _pad[2];
} StaticSwitchCtrl_t;

/*============================================================================
 * FAN CONTROLLER
 * Temperature-proportional PWM speed control with load override and hysteresis.
 *
 * Fan PWM  : EPWM18A/GPIO104 (pin 147), EPWM18B/GPIO105 (pin 106) — same duty.
 * Temp feed: max of rectifier R/Y/B, inverter U/V/W, BB IGBT, STSW channels
 *            from the 16-channel temperature MUX (ADCB11, GPIO92/82/88/94).
 * Fan fail : GPIO40 (Fan Fail_1, pin 87), GPIO224 (Fan Fail_2, pin 92).
 *===========================================================================*/
typedef struct
{
    /* --- Filtered temperatures for all 16 MUX channels (°C) --------------- */
    float    temp_C[TMUX_NUM_CHANNELS];

    /* --- Derived temperatures used by fan logic ---------------------------- */
    float    temp_max_igbt_C;   /* Max across Rect R/Y/B, Inv U/V/W, BB, STSW */
    float    temp_max_all_C;    /* Max across all 16 channels (for HMI/fault)  */

    /* --- Load input -------------------------------------------------------- */
    float    iout_max_A;        /* Peak output phase current (A)               */
    float    load_pct;          /* load_pct = iout_max_A / rated × 100 (%)    */

    /* --- Fan duty output --------------------------------------------------- */
    uint16_t duty_target_pct;   /* Computed target duty before hysteresis (%) */
    uint16_t duty_cur_pct;      /* Running duty after hysteresis filter (%)   */
    uint16_t duty_cmpa;         /* EPWM18 CMPA/CMPB register value            */

    /* --- Fan fail monitoring ----------------------------------------------- */
    uint16_t fan1_fail;         /* 1 = Fan 1 fail latched (GPIO40)            */
    uint16_t fan2_fail;         /* 1 = Fan 2 fail latched (GPIO224)           */
    uint16_t fan1_fail_count;   /* Debounce counter (units: FAN_UPDATE_MS)    */
    uint16_t fan2_fail_count;

    /* --- Hysteresis state -------------------------------------------------- */
    uint16_t at_full_speed;     /* 1 = currently running at 100% duty         */

    /* --- Scan state (used by TempMux_ScanStep) ----------------------------- */
    uint16_t mux_channel;       /* Current MUX channel being scanned (0–15)   */
    uint16_t mux_settle_tick;   /* Counts up to TMUX_SETTLE_MS then reads ADC */

    /* --- 1ms fan update counter -------------------------------------------- */
    uint16_t update_tick;       /* Counts to FAN_UPDATE_MS, then calls Update  */
} FanCtrl_t;

/*============================================================================
 * FUNCTION PROTOTYPES
 *===========================================================================*/

/* --- adc_setup.c --------------------------------------------------------- */
void ADC_Setup(void);
void CMPSS_Setup(void);

/* --- pwm_setup.c --------------------------------------------------------- */
void PWM_Setup(void);
void PWM_SetFrequency(uint32_t sw_freq_hz);
void PWM_ForceOST(void);           /* Force all PWM outputs to safe state    */
void PWM_ClearOST(void);           /* Clear one-shot trip                     */
void PWM_EnableInverter(void);
void PWM_DisableInverter(void);
void PWM_EnableRectifier(void);
void PWM_DisableRectifier(void);
void PWM_EnableBuckBoost(void);
void PWM_DisableBuckBoost(void);
void PWM_EnableDcBalancer(void);
void PWM_DisableDcBalancer(void);

/* --- gpio_setup.c -------------------------------------------------------- */
void GPIO_Setup(void);

/* --- rectifier_ctrl.c ---------------------------------------------------- */
void Rectifier_Init(RectifierCtrl_t *p, float vdc_ref_V);
void Rectifier_Step(RectifierCtrl_t *p);   /* Called in ISR_EPWM1 at Fsw     */
void Rectifier_SetVdcRef(RectifierCtrl_t *p, float vdc_ref_V);
void Rectifier_Enable(RectifierCtrl_t *p);
void Rectifier_Disable(RectifierCtrl_t *p);

/* --- inverter_ctrl.c ----------------------------------------------------- */
void Inverter_Init(InverterCtrl_t *p, float vout_ref_amp_V, float freq_hz);
void Inverter_Step(InverterCtrl_t *p);     /* Called in ISR_CPUTIMER1 at 10kHz*/
void Inverter_HarmStep(InverterCtrl_t *p); /* Harmonic compensator step       */
void Inverter_Enable(InverterCtrl_t *p);
void Inverter_Disable(InverterCtrl_t *p);
void Inverter_RequestBypassSync(InverterCtrl_t *p);

/* --- buckboost_ctrl.c ---------------------------------------------------- */
void BuckBoost_Init(BuckBoostCtrl_t *p);
void BuckBoost_Step(BuckBoostCtrl_t *p);   /* Called in ISR_CPUTIMER0 at 1ms  */
void BuckBoost_SetMode(BuckBoostCtrl_t *p, BbMode_t mode);
void BuckBoost_Enable(BuckBoostCtrl_t *p);
void BuckBoost_Disable(BuckBoostCtrl_t *p);

/* --- dcbalancer_ctrl.c --------------------------------------------------- */
void DcBalancer_Init(DcBalancerCtrl_t *p);
void DcBalancer_Step(DcBalancerCtrl_t *p); /* Called in ISR_CPUTIMER1         */
void DcBalancer_Enable(DcBalancerCtrl_t *p);
void DcBalancer_Disable(DcBalancerCtrl_t *p);

/* --- protection_cpu1.c --------------------------------------------------- */
void Prot_Init(void);
void Prot_CheckDsat(void);         /* Poll DSAT GPIO inputs in ISR_CPUTIMER0  */
void Prot_CheckOcSoft(void);       /* Software OC confirm in ISR_CPUTIMER1    */
void Prot_CheckDcOvSlow(void);     /* Slow DC OV in ISR_CPUTIMER1            */
void Prot_TripAll(uint32_t fault); /* Force all PWMs off, latch fault flag    */
void Prot_Reset(void);             /* Clear latched faults (guarded by seq)   */

/* --- fan_ctrl.c ---------------------------------------------------------- */
void FanCtrl_Init(FanCtrl_t *p);
/* TempMux_ScanStep: call every 1 ms. Steps MUX one channel per TMUX_SETTLE_MS
 * ticks; reads ADCB SOC11 result and applies IIR filter into p->temp_C[].   */
void TempMux_ScanStep(FanCtrl_t *p);
/* FanCtrl_UpdateDuty: call every FAN_UPDATE_MS (100 ms). Computes duty from
 * max IGBT temp and load; applies hysteresis; writes EPWM18 CMPA/CMPB;
 * checks fan fail GPIO40/224.                                                */
void FanCtrl_UpdateDuty(FanCtrl_t *p);
/* PWM_SetFanDuty: write duty_pct (0–100) directly to EPWM18 CMPA/CMPB.     */
void PWM_SetFanDuty(uint16_t duty_pct);

#endif /* UPS_CONTROL_H */
