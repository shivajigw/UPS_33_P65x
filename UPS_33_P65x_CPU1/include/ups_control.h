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
#include "ipc_shared.h"     /* Cpu2ToCpu1_t — needed for ApplyParams/UpdateAdvParams */
#include "spll_3ph_srf.h"   /* SPLL_3PH_SRF — TI library, matches UPS_Rect_P65x's PLL */

/*============================================================================
 * CPU2's SequencerState_t, mirrored for CPU1's own use decoding the relayed
 * Cpu2ToCpu1Data.seq_state field. Shared (moved here from main_cpu1.c) so
 * ApplyCpu2StageState() (main_cpu1.c) and Prot_CheckInverterDcUv()
 * (protection_cpu1.c) can't drift apart on what "CPU2 wants the inverter
 * running" means -- both switch on this same type.
 *===========================================================================*/
typedef enum
{
    CPU2_SEQ_INIT          = 0U,
    CPU2_SEQ_IDLE          = 1U,
    CPU2_SEQ_RECT_STARTING = 2U,
    CPU2_SEQ_DC_BUS_OK     = 3U,
    CPU2_SEQ_INV_STARTING  = 4U,
    CPU2_SEQ_NORMAL        = 5U,
    CPU2_SEQ_BATT_MODE     = 6U,
    CPU2_SEQ_BYPASS        = 7U,
    CPU2_SEQ_XFER_TO_INV   = 8U,
    CPU2_SEQ_XFER_TO_BYP   = 9U,
    CPU2_SEQ_BATT_LOW      = 10U,
    CPU2_SEQ_SHUTDOWN      = 11U,
    CPU2_SEQ_FAULT         = 12U
} Cpu2SeqState_t;

/*============================================================================
 * ADALINE HARMONIC ESTIMATOR  (shared by rectifier and inverter)
 * Adaptive Linear Neuron for one harmonic order.
 * Widrow-Hoff update: W += μ × e × X  where X = [sin(hθ), cos(hθ)].
 * μ is dimensionless — tracks correctly at any switching frequency.
 *
 * Matches UPS_Inv_P65x/UPS_Rect_P65x's harmonic_controller()/ANN_struct:
 * the trig basis is delayed by 3 samples before use in the weight update
 * (sin_dly/cos_dly shift register, [0]=current...[3]=3-sample-old) while
 * the compensation output uses the current (undelayed) basis; weights are
 * clamped to ±lim (anti-windup).
 *===========================================================================*/
typedef struct
{
    uint16_t order;             /* Harmonic order slot (3, 5, 7, 9, 11, 13)   */
    float    mu;                /* Learning rate (dimensionless, 0 < μ < 1)   */
    float    lim;               /* Weight clamp, ± lim (anti-windup)           */
    float    sin_dly[4];        /* Trig-basis shift register — sin(h×θ)        */
    float    cos_dly[4];        /* Trig-basis shift register — cos(h×θ)        */
    float    W_sin;             /* Adaptive weight — sin(h×θ) component        */
    float    W_cos;             /* Adaptive weight — cos(h×θ) component        */
    float    y_h;               /* Estimated harmonic output (compensation)    */
} AdalineHarm_t;

typedef struct
{
    float x1;
    float x2;
    float v_bp;
    float v_qp;
} SogiState_t;

typedef struct
{
    SogiState_t sogi_a;
    SogiState_t sogi_b;
    SogiState_t sogi_c;

    float v_alpha_pos;
    float v_beta_pos;
    float v_alpha_neg;
    float v_beta_neg;
    float v_neg_ratio;

    float theta;
    float omega;
    float omega_filtered;
    float freq_hz;
    float vd_pos;
    float vq_pos;
    float vq_error;

    float fll_ef;
    float fll_gamma;
    float omega_prev;
    float omega_dot_filtered;
    float vnorm_sq_filtered;

    float grid_freq_prev;
    float rocof_hz_s;
    uint16_t grid_valid;
    uint16_t locked;

    uint16_t stage;
    uint16_t fll_lock_count;
    uint16_t fll_unlock_count;

    uint16_t islanded;
    uint16_t re_entry_slew;
    float theta_internal;
    float omega_internal;
    float omega_nom;
    float slew_rate;

    PICtrl_t pi;
} SogiPll_t;

/*============================================================================
 * RECTIFIER CONTROLLER
 * 3-phase 3-wire, 3-level NPC, voltage-mode outer / current-mode inner (dq).
 * Input: 3-phase AC (R/Y/B), Output: DC Bus (pos+neg rails).
 *===========================================================================*/
typedef struct
{
    /* --- SPLL (Software Phase-Locked Loop for grid sync) -----------------
     * TI's SPLL_3PH_SRF library (spll_3ph_srf.h), matching UPS_Rect_P65x's
     * actual PLL exactly -- not a hand-rolled PI+integrator. */
    SPLL_3PH_SRF spll_lib;      /* TI library state (loop filter, VCO)        */
    float   spll_angle;         /* Estimated grid angle (rad, 0..2π) = spll_lib.theta[1] */
    float   spll_freq_hz;       /* Estimated grid frequency (Hz) = spll_lib.fo */
    float   spll_omega;         /* Angular frequency (rad/s) = spll_freq_hz × 2π */
    float   spll_sin;           /* sin(angle) for dq transform                */
    float   spll_cos;           /* cos(angle) for dq transform                */
    /* Lock confirmation (ref's SW1.Sync_ok) -- ADDITIONAL to input_ok/
     * grid_locked (the existing frequency-window check), not a replacement. */
    float    filtered_pll_q;    /* EMA of vin_dq_V.q (ref's filtered_pll_q)   */
    uint16_t sync_ok;           /* 1 = PLL lock confirmed for 1 s             */
    uint32_t sync_ok_count;     /* 1 s confirm counter, at Fsw tick rate      */

    /* --- Measured quantities (from ADC shadow) --------------------------- */
    Vec3ph_t  vin_V;            /* Input voltages R/Y/B (V)                   */
    Vec3ph_t  iin_A;            /* Input currents R/Y/B (A)                   */
    Vec3ph_t  ibridge_A;        /* Rectifier bridge currents R/Y/B (A)        */
    VecAlBe_t vin_ab_V;         /* Clarke-transformed input voltage           */
    VecAlBe_t iin_ab_A;         /* Clarke-transformed input current           */
    VecDQ_t   vin_dq_V;         /* Park-transformed input voltage             */
    VecDQ_t   iin_dq_A;         /* Park-transformed input current             */
    VecDQ_t   vin_dq_neg_V;     /* Negative-sequence input voltage            */
    VecDQ_t   iin_dq_neg_A;     /* Negative-sequence input current            */
    VecDQ_t   iin_dq_ref_A;     /* Current reference from voltage loop        */

    /* --- DC Bus voltage outer loop --------------------------------------- */
    float   vdc_ref_V;          /* DC bus reference (Modbus-settable, 700–900V)*/
    float   vdc_meas_V;         /* Measured DC bus total voltage (V)          */
    PICtrl_t vdc_pi;            /* DC bus voltage PI controller               */

    /* --- Variable DC bus mode ------------------------------------------- */
    uint16_t vdc_variable_mode; /* 0=fixed, 1=variable as per input voltage   */
    float   vdc_vin_ratio;      /* Ratio: vdc_ref = K × |Vin_peak|            */
    float   input_peak_V;       /* Estimated input phase peak magnitude (V)   */
    float   input_uv_V;         /* Input UV threshold (V peak)                */
    float   input_ov_V;         /* Input OV threshold (V peak)                */
    float   input_freq_min_hz;  /* Input frequency minimum (Hz)               */
    float   input_freq_max_hz;  /* Input frequency maximum (Hz)               */
    uint16_t input_freq_window_custom; /* 1 = technician set min/max via Modbus;
                                 * blocks Rectifier_DetectGridNominal() from
                                 * overwriting them with the auto-detected
                                 * tight window.                              */
    float   grid_freq_nom_hz;   /* Detected grid nominal (50.0/60.0), see
                                 * Rectifier_DetectGridNominal() -- called
                                 * once per grid-acquisition cycle from
                                 * rect_sequencer.c's WAIT_GRID exit         */
    float   input_ok_V;         /* Input OK confirm threshold (V peak)        */
    uint16_t input_ok_delay_ms; /* Input OK confirmation delay                */
    uint16_t input_fail_delay_ms; /* Input fail confirmation delay             */
    float   fast_mains_fail_V;  /* Fast mains fail threshold (V peak)         */
    uint16_t fast_mains_fail_delay_ms; /* Fast mains fail confirmation delay     */
    float   fast_mains_ov_V;    /* Fast mains OV threshold (V peak)           */
    uint32_t input_ok_count;    /* Fsw ticks toward input OK                  */
    uint32_t input_fail_count;  /* Fsw ticks toward input fail                */
    uint32_t fast_mains_fail_count;
    uint32_t fast_mains_ov_count;

    /* --- Inner current loop (dq-axis) ------------------------------------ */
    PICtrl_t id_pi;             /* d-axis current PI (active power)           */
    PICtrl_t iq_pi;             /* q-axis current PI (reactive power)         */
    PICtrl_t id_neg_pi;         /* negative-sequence d-axis PI                */
    PICtrl_t iq_neg_pi;         /* negative-sequence q-axis PI                */
    float   id_ref_A;           /* d-axis current reference (A) from VdcStep  */
    float   iq_ref_A;           /* q-axis current reference (A, 0=unity PF)   */
    float   id_neg_ref_A;       /* negative-sequence d-axis current ref       */
    float   iq_neg_ref_A;       /* negative-sequence q-axis current ref       */
    float   id_walkin_limit_A;  /* Walk-in ramp limit (A), increases to max   */
    float   iin_filt_d;         /* EMAVG-filtered d-axis current (A)          */
    float   iin_filt_q;         /* EMAVG-filtered q-axis current (A)          */
    float   iin_neg_filt_d;     /* EMAVG-filtered negative d current (A)      */
    float   iin_neg_filt_q;     /* EMAVG-filtered negative q current (A)      */

    /* --- Active damping (LCL filter) ------------------------------------- */
    /* Bridge current feedback added to per-phase modulation to damp LCL     */
    /* resonance. ginvc < 0: typical −0.003 (A⁻¹); tune to ≈ R_damp/Vdc.  */
    float   ginvc;              /* Active damping gain (A⁻¹, negative)        */

    /* --- Modulation (output to PWM module) -------------------------------- */
    VecDQ_t  mod_dq;            /* Modulation in dq frame                     */
    VecDQ_t  mod_neg_dq;        /* Negative-sequence modulation               */
    VecAlBe_t mod_ab;           /* Modulation after inverse Park              */
    Vec3ph_t  mod_3ph;          /* Per-phase modulation index (−1..+1)        */
    float    mod_r;             /* Modulation index R phase                   */
    float    mod_y;             /* Modulation index Y phase                   */
    float    mod_b;             /* Modulation index B phase                   */

    /* --- Feed-forward and decoupling ------------------------------------- */
    float   ff_vd_V;            /* d-axis voltage feed-forward                */
    float   ff_vq_V;            /* q-axis voltage feed-forward                */
    float   vff_gain;           /* Feed-forward gain (ramped toward vff_target) */
    float   vff_target;         /* B4: Target VFF gain set by Modbus params   */
    float   dvdt_ff;            /* B1: DC bus dV/dt feedforward term (A)      */
    float   vdc_prev_V;         /* B1: Previous DC bus sample for derivative  */
    float   dvdt_ff_gain;       /* B1: dV/dt feedforward gain coefficient     */
    float   vbus_dvdt_deadband_V; /* B1: Deadband for integrator decay (V)    */
    float   rect_q_ref_pu;      /* B3: Reactive power ref, ramped (pu)        */
    float   rect_q_ref_target_pu; /* B3: Target reactive power ref (pu)       */
    float   dc_ff_gain;         /* B9: Inverter current feedforward gain      */
    float   harm_gain;          /* Harmonic correction gain                   */
    float   ctrl_gain;          /* Current-loop controller gain trim          */
    float   zero_seq_gain;      /* DC midpoint balance bias gain              */
    float   curr_ref_limit_A;   /* Current reference clamp (A)                */
    float   rated_current_A;    /* Rated input current (A)                    */
    float   power_import_limit_kW; /* Forward power import limit (kW)         */
    float   power_export_limit_kW; /* Reverse power export limit (kW)         */
    float   rev_pwr_thresh_kW;  /* Reverse power threshold (kW)               */
    uint16_t rev_pwr_trip_ms;   /* Reverse power confirmation delay (ms)      */
    uint16_t walkin_time_ms;    /* Current walk-in time (ms)                  */
    uint16_t oc_delay_ms;       /* Rectifier OC confirm delay (ms)            */

    /* --- ADALINE harmonic current compensation (abc frame) --------------- */
    /* Reduces input current THD by estimating and injecting harmonic refs.  */
    AdalineHarm_t harm_r[HARM_NUM_ORDERS]; /* R-phase ADALINE harmonic ctrl  */
    AdalineHarm_t harm_y[HARM_NUM_ORDERS]; /* Y-phase ADALINE harmonic ctrl  */
    AdalineHarm_t harm_b[HARM_NUM_ORDERS]; /* B-phase ADALINE harmonic ctrl  */
    uint16_t harm_enable;       /* Bitfield: bit N enables order              */
    /* test_mode: 0=normal, 1=forced bench start (ref UPS_Rect_P65x
     * TEST_MODE) -- forces input_ok=1 regardless of measured input
     * voltage/UV/OV/fast-mains-fail (Rectifier_Step()), and suppresses the
     * battery low-trip in BuckBoost_Step() (BB_MODE_DISCHARGE), mirroring
     * the reference's single shared TEST_MODE flag across both checks.
     * Does not fake the DC bus voltage -- RECT_SEQ_PRECHARGE still needs
     * the real bus to charge, matching the reference's own intent of
     * skipping input qualification, not physics. */
    uint16_t test_mode;
    uint16_t open_loop;          /* 1 = clean nominal-frequency bench PWM     */

    /* --- State flags ------------------------------------------------------ */
    uint16_t enabled;           /* Controller enabled (PWM running)           */
    uint16_t grid_locked;       /* SPLL locked to grid                        */
    uint16_t input_ok;          /* Input voltage/frequency window healthy     */
    uint16_t dc_bus_ok;         /* DC bus charged to reference                */
    float    active_power_kW;   /* Instantaneous active power import (+)      */

    /* --- D3: Grid phase sequence detection ---------------------------------- */
    /* atan2 of input αβ voltage tracked each Fsw call. Negative angular
     * progression (delta < 0) indicates reversed phase sequence.
     * Asymmetric counter: +100 confirm (12.5 ms @ 8 kHz), −300 clear (37.5 ms). */
    uint16_t input_phase_reversed;    /* 1 = grid phase sequence reversed       */
    int16_t  input_phase_rev_count;   /* Signed confirm/clear counter           */
} RectifierCtrl_t;

/*============================================================================
 * RECTIFIER SEQUENCER
 * Manages soft-start, contactor sequencing, and fault recovery.
 * State machine stepped at 1 ms (ISR_CPUTIMER0).
 *
 * State flow:
 *   IDLE → WAIT_GRID (PLL qualify 1 s) → PRECHARGE (SS contactor closed,
 *   DC charges through SS resistor, max 5 s) → CLOSE_MAIN (open SS + close
 *   main simultaneously, 100 ms settle) → PWM_DELAY (2 s stabilise) →
 *   RUNNING → TRIP (any fault, contactors open)
 *===========================================================================*/
typedef enum
{
    RECT_SEQ_IDLE        = 0,   /* Waiting for enable request                   */
    RECT_SEQ_WAIT_GRID   = 1,   /* Waiting for SPLL to lock (1 s qualify)       */
    RECT_SEQ_PRECHARGE   = 2,   /* SS contactor closed, DC charging             */
    RECT_SEQ_CLOSE_MAIN  = 3,   /* SS open + main contactor close + settle      */
    RECT_SEQ_PWM_DELAY   = 4,   /* PWM release delay (2 s)                      */
    RECT_SEQ_RUNNING     = 5,   /* Normal operation                             */
    RECT_SEQ_TRIP        = 6    /* Fault – contactors open, PWM inhibited       */
} RectSeqState_t;

typedef struct
{
    RectSeqState_t  state;          /* Current sequencer state                  */
    uint32_t        timer_ms;       /* General purpose state timer (ms)         */
    uint32_t        grid_ok_ms;     /* Consecutive ms with SPLL locked          */
    float           precharge_thresh_V; /* DC bus threshold to confirm charged  */
    uint16_t        enable_req;     /* 1 = operator/CPU2 requested run          */
    uint16_t        ss_con_cmd;     /* Current soft-start contactor GPIO state  */
    uint16_t        main_con_cmd;   /* Current main contactor GPIO state        */
    uint16_t        prechg_ok;      /* DC bus rose above threshold              */
    uint16_t        auto_retry;     /* 1 = auto-retry from TRIP after 5 s       */
    uint32_t        grid_qual_ms_cfg;         /* Grid qualify delay          */
    uint32_t        precharge_timeout_ms_cfg; /* Precharge timeout          */
    uint32_t        precharge_hold_ms_cfg;    /* Hold above threshold       */
    uint32_t        main_cont_delay_ms_cfg;   /* Main contactor settle      */
    uint32_t        pwm_delay_ms_cfg;         /* PWM release delay          */
} RectSeqCtrl_t;

/*============================================================================
 * INVERTER CONTROLLER
 * 3-phase 4-wire, 3-level NPC, cascaded voltage (outer) + current (inner).
 * 100% unbalanced load capability; harmonic compensation with active
 * 3rd, 5th, 7th, 11th and 13th orders.
 * Sync to bypass for static transfer.
 *===========================================================================*/

typedef struct
{
    /* --- Measured quantities (from ADC shadow) --------------------------- */
    Vec3ph_t  vout_V;           /* Total output voltages U/V/W post-filter (V)*/
    Vec3ph_t  iout_A;           /* Output currents U/V/W (A)                  */
    Vec3ph_t  vinv_V;           /* Inverter mid-point voltages U/V/W (V)      */
    Vec3ph_t  delta_i_A;        /* Parallel-module current sharing error (A)  */
    Vec3ph_t  ibridge_A;        /* Inverter bridge currents U/V/W (A)         */
    VecDQ_t   vout_dq_pos_V;    /* Output voltage positive-sequence dq        */
    VecDQ_t   vout_dq_neg_V;    /* Output voltage negative-sequence dq        */
    VecDQ_t   vinv_dq_pos_V;    /* Inverter phase voltage positive dq         */
    VecDQ_t   vinv_dq_neg_V;    /* Inverter phase voltage negative dq         */
    VecDQ_t   iout_dq_pos_A;    /* Output current positive dq                 */
    VecDQ_t   iout_dq_neg_A;    /* Output current negative dq                 */
    float     filt_vinv_pos_d;
    float     filt_vinv_pos_q;
    float     filt_vinv_neg_d;
    float     filt_vinv_neg_q;
    float     filt_iout_pos_d;
    float     filt_iout_pos_q;
    float     filt_iout_neg_d;
    float     filt_iout_neg_q;
    float     filt_vout_pos_d;  /* Output (PCC) voltage, filtered -- used by  */
    float     filt_vout_pos_q;  /* grid-export mode's power calc/feedforward  */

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
    PICtrl_t  gv_pos_id_pi;     /* UPS_Inv positive-sequence d-axis voltage   */
    PICtrl_t  gv_pos_iq_pi;     /* UPS_Inv positive-sequence q-axis voltage   */
    PICtrl_t  gv_neg_id_pi;     /* UPS_Inv negative-sequence d-axis voltage   */
    PICtrl_t  gv_neg_iq_pi;     /* UPS_Inv negative-sequence q-axis voltage   */
    VecDQ_t   vcmd_pos_dq;      /* Positive-sequence command                  */
    VecDQ_t   vcmd_neg_dq;      /* Negative-sequence command                  */

    /* --- Grid-export current loop (test_mode==3 only) --------------------
     * Replaces gv_pos_id_pi/gv_pos_iq_pi's role when active -- same tuning
     * (Inverter_Init()/Inverter_RescaleGains()) as the dead iu_pi/iv_pi/iw_pi
     * current-loop gains below, just actually used. */
    PICtrl_t  gi_id_pi;         /* Grid-export active-power (d-axis) current  */
    PICtrl_t  gi_iq_pi;         /* Grid-export reactive-power (q-axis) current*/
    float     active_pwr_ref_kW;     /* Ramped active power export target    */
    float     active_pwr_ref_target_kW;
    float     reactive_pwr_ref_kvar; /* Ramped reactive power export target  */
    float     reactive_pwr_ref_target_kvar;

    /* --- Current inner loop (per-phase) ---------------------------------- */
    PICtrl_t  iu_pi;            /* U-phase current PI                         */
    PICtrl_t  iv_pi;            /* V-phase current PI                         */
    PICtrl_t  iw_pi;            /* W-phase current PI                         */
    float     iu_ref_A;         /* U-phase current reference from voltage loop */
    float     iv_ref_A;
    float     iw_ref_A;

    /* --- ADALINE harmonic compensation slots (active: 3rd,5th,7th,11th,13th) */
    AdalineHarm_t harm_u[HARM_NUM_ORDERS]; /* U-phase ADALINE estimators     */
    AdalineHarm_t harm_v[HARM_NUM_ORDERS]; /* V-phase ADALINE estimators     */
    AdalineHarm_t harm_w[HARM_NUM_ORDERS]; /* W-phase ADALINE estimators     */
    uint16_t   harm_enable;     /* Bitfield slots map to 3,5,7,9,11,13         */

    /* --- Legacy gain trims / bypass tracking ---------------------------- */
    float      vff_gain;        /* UPS_Inv feed-forward trim                  */
    float      harm_gain;       /* Harmonic compensation trim                 */
    float      iff_gain;        /* Output-current feed-forward (GIFF)         */
    float      iz_gain;         /* Zero-sequence current gain (GIZ)           */
    float      invc_gain;       /* Bridge-current damping / injector gain     */
    float      share_delta_gain;/* Parallel-module current sharing trim       */
    float      line_drop_gain;  /* Output voltage drop compensation gain      */
    Vec3ph_t   vc_prev;         /* Reference gPL=2 predictive modulator state */
    float      bypass_vtrack_V; /* Amplitude trim during bypass tracking      */
    float      retransfer_v_diff_V; /* RMS/peak match window for transfer     */
    float      sync_phase_rad;  /* Desired phase offset to bypass             */
    float      sync_lock_rad;   /* Phase lock band for bypass sync            */
    uint16_t   retransfer_ovlp_ms; /* Retransfer overlap delay               */
    uint16_t   transfer_delay_ms;  /* Minimum sync hold before transfer      */
    uint16_t   async_xfer_delay_ms;/* Reserved async transfer delay          */
    uint16_t   _gain_pad;

    /* --- Sample period (set at runtime from PWM period register) ---------- */
    float      Ts;              /* 1/(2×Fsw) — updated each ISR call (s)      */

    /* --- Bypass synchronisation ------------------------------------------ */
    float     bypass_angle;     /* Bypass voltage angle (from SPLL on bypass) */
    float     bypass_freq_hz;   /* Bypass frequency (Hz)                      */
    float     sync_error_rad;   /* Phase error: vout_angle − bypass_angle     */
    SogiPll_t bypass_pll;       /* Continuous bypass SOGI PLL + island mode   */
    PICtrl_t  sync_pi;          /* Sync phase-lock PI (adjusts vout_freq)     */
    uint16_t  bypass_sync_req;  /* 1 = sync to bypass requested               */
    uint16_t  bypass_synced;    /* 1 = phase locked to bypass                 */

    /* --- Parallel-unit low-frequency bus sync (see parallel_sync.h) ------- */
    uint16_t  parallel_sync_locked; /* 1 = islanded freq/phase locked to the
                                      * parallel bus master (GPIO35/41)       */
    uint16_t  parallel_steck_ok;    /* 1 = parallel cable connected (GPIO31) */
    uint16_t  parallel_carrier_ok;  /* 1 = valid PWM-carrier edges seen on
                                      * GPIO103/ECAP4 (monitor-only, see
                                      * parallel_sync.c)                      */

    /* --- Decaying-peak voltage tracking (updated each Inverter_Step call) -- */
    /* Exponential decay: peak = max(|vsample|, α×peak), α = 0.998            */
    /* These are safe to read in the 1ms tick for UV/OV comparisons.          */
    float     vout_peak_u_V;    /* Output peak tracking – U phase (V)         */
    float     vout_peak_v_V;    /* Output peak tracking – V phase (V)         */
    float     vout_peak_w_V;    /* Output peak tracking – W phase (V)         */
    float     vbyp_peak_r_V;    /* Bypass peak tracking – R phase (V)         */
    float     vbyp_peak_y_V;    /* Bypass peak tracking – Y phase (V)         */
    float     vbyp_peak_b_V;    /* Bypass peak tracking – B phase (V)         */

    /* --- Modulation output (to PWM module) -------------------------------- */
    float     mod_u;            /* Modulation index U (−1..+1)                */
    float     mod_v;
    float     mod_w;
    float     open_loop_mod_amp;/* Ramped TEST_MODE-2 modulation amplitude   */

    /* --- A4: Bypass phase reversal detection -------------------------------- */
    /* Angular progression of bypass positive-sequence vector tracked each 2×Fsw.
     * Normal sequence advances (delta > 0); reversed sequence retreats (delta < 0).
     * Signed counter range −300..100: set flag at +100 (100-sample confirm),
     * clear flag at −300 (400-sample clear after flag set).                    */
    uint16_t  bypass_phase_reversed; /* 1 = bypass phase sequence is reversed   */
    int16_t   phase_rev_count;       /* Signed confirm/clear counter            */

    /* --- A5: Per-phase IIR-filtered voltage sync differences (V) ------------ */
    /* α = 0.98 (≈25 ms TC at 16 kHz). Computed in Inverter_BypassSyncStep;
     * used by BypassTransferStep instead of raw decaying-peak deltas.          */
    float     sync_filt_diff_u_V;    /* |vout_peak_u − vbyp_peak_r| × 0.707    */
    float     sync_filt_diff_v_V;    /* |vout_peak_v − vbyp_peak_y| × 0.707    */
    float     sync_filt_diff_w_V;    /* |vout_peak_w − vbyp_peak_b| × 0.707    */

    /* --- A8: VFF gain soft ramp-in ----------------------------------------- */
    /* Inverter_ApplyParams sets vff_target; Inverter_Step ramps vff_gain toward
     * it at 0.0001 pu/sample. Inverter_Enable() resets vff_gain to 0.         */
    float     vff_target;            /* Target VFF gain (set by params)         */

    /* --- A9: Reactive power reference ramp ---------------------------------- */
    /* q_ref_target_pu set by params; q_ref_pu ramps at 0.00001 pu/sample.
     * Used as per-unit q-axis voltage reference: q_ref_V = q_ref_pu × Vref.
     * Reset to 0 on Inverter_Enable().                                         */
    float     q_ref_pu;              /* Current ramped Q reference (pu)         */
    float     q_ref_target_pu;       /* Target Q reference (pu)                 */

    /* --- State flags ------------------------------------------------------ */
    uint16_t  enabled;
    /* test_mode: 0=normal, 1=forced bench start (suppresses output UV/OV
     * trip, Prot_CheckOutputVoltage()), 3=grid-tied active/reactive power
     * export (replaces the voltage loop with gi_id_pi/gi_iq_pi, suppresses
     * BypassTransferStep()). open_loop: independent flag, 1=drive the
     * voltage command open-loop (no feedback) -- composable with either
     * test_mode value. See Inverter_ApplyParams()/Inverter_Step(). */
    uint16_t  test_mode;
    uint16_t  open_loop;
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
    BB_MODE_CHARGE_CV    = 2,   /* Constant voltage charging (Boost or Float) */
    BB_MODE_DISCHARGE    = 3,   /* Discharging to support DC bus              */
    BB_MODE_TEST         = 4,   /* Battery test (controlled discharge)        */
    BB_MODE_FAULT        = 5
} BbMode_t;

/* C1: Charge sub-phase within BB_MODE_CHARGE_CC and BB_MODE_CHARGE_CV */
typedef enum
{
    BB_CHARGE_PHASE_CC    = 0,  /* Bulk constant current                       */
    BB_CHARGE_PHASE_BOOST = 1,  /* Absorption/Boost CV — high voltage          */
    BB_CHARGE_PHASE_FLOAT = 2   /* Maintenance Float CV — lower voltage        */
} BbChargePhase_t;

/* Hardware drive state for the buck/boost half-bridge (EPWM15/16).
 * EPWMA is the permanent compare-driven master; EPWMB is always its
 * hardware dead-band complement -- never reconfigured between modes.
 * Switching BUCK<->BOOST passes through DEAD (both outputs forced low)
 * for one tick so the discontinuous duty-cycle jump never has both
 * roles active at once. See EPWM_ConfigBuckBoost() (pwm_setup.c) and
 * BuckBoost_Step() (buckboost_ctrl.c). Ported from
 * UPS_Rect_P65x_BB_Refractor's BB_HW_State/HAL_BB_PWMDuty(). */
typedef enum
{
    BB_HW_STATE_DEAD  = 0,
    BB_HW_STATE_BUCK  = 1,
    BB_HW_STATE_BOOST = 2
} BbHwState_t;

typedef struct
{
    /* --- Measured quantities --------------------------------------------- */
    float   ibatt_A;            /* Battery current (A, + = charging)          */
    float   vbatt_V;            /* Battery voltage (V)                        */
    float   ibridge_bb_A;       /* Buck-Boost bridge current (A) CMPSS-5      */
    float   vdc_total_V;        /* DC bus total voltage (from ADC shadow)     */

    /* --- Mode and references --------------------------------------------- */
    BbMode_t mode;
    BbHwState_t hw_state;        /* DEAD/BUCK/BOOST -- see BbHwState_t above  */
    BbChargePhase_t charge_phase; /* C1: charge sub-phase (CC/Boost/Float)    */
    float   ibatt_ref_A;        /* Battery current reference (A)              */
    float   vbatt_ref_V;        /* Battery voltage reference target (V)       */
    float   vbatt_ref_ramp_V;   /* C1: soft-ramped vbatt_ref (tracks target)  */
    float   vdc_ref_V;          /* DC bus reference (V) for discharge PI      */
    float   dod_target_pct;     /* Depth of discharge for battery test (%)    */
    float   dod_current_pct;    /* Estimated current DOD (%)                  */
    float   soc_est_pct;        /* Estimated state of charge (%)              */
    float   batt_float_v_V;     /* Battery float voltage target (V)           */
    float   batt_boost_v_V;     /* Battery boost voltage target (V)           */
    float   batt_ext_boost_v_V; /* Battery extended boost target (V)          */
    float   batt_low_trip_v_V;  /* Battery low trip voltage (V)               */
    float   batt_nominal_v_V;   /* Battery nominal voltage (V)                */
    float   charge_curr_limit_A;/* Max charging current (A)                   */
    float   discharge_curr_limit_A; /* Max discharge current (A)             */
    float   boost_voltage_ref_V;/* DC bus support / boost target (V)          */
    float   buck_to_boost_v_V;  /* Enable support below this DC level (V)     */
    float   boost_to_buck_v_V;  /* Disable support above this DC level (V)    */
    float   batt_share_droop_gain; /* B5: Battery share droop (V/A); reduces vbatt_ref in CV mode */
    float   boost_ff_gain;      /* B6: Boost duty feedforward gain (inv current) */
    uint16_t support_active;    /* Hysteresis latch for discharge support     */
    uint16_t buck_to_boost_count; /* F3: Debounce counter — ticks below buck_to_boost_v_V */
    uint16_t boost_to_buck_count; /* F3: Debounce counter — ticks above boost_to_buck_v_V */

    /* --- C1: Float/Boost state machine ----------------------------------- */
    uint32_t boost_timer_ticks;     /* Elapsed ticks in Boost CV phase        */
    uint32_t boost_timeout_ticks;   /* Max Boost phase duration (0=unlimited) */

    /* --- C2: Temperature-compensated charge voltage ---------------------- */
    float    batt_temp_C;           /* Battery block temperature (°C, TMUX ch14) */
    float    batt_temp_comp_mv_per_C; /* Comp coefficient (mV/°C); e.g. 3.0   */
    uint16_t batt_temp_sensor_enable; /* 1=apply compensation; 0=disabled     */

    /* --- C3: Peukert's Law autonomy estimation --------------------------- */
    float    batt_capacity_ah;      /* Nameplate battery capacity (Ah)        */
    float    peukert_n;             /* Peukert exponent (default 1.2)         */
    float    batt_temp_factor;      /* Temperature derating factor (0.20–1.05)*/
    float    estimated_runtime_min; /* Peukert-corrected remaining runtime    */

    /* --- C4: Coulomb counting SOC (1 s update) --------------------------- */
    float    batt_remaining_ah;     /* Coulomb-counted remaining capacity (Ah)*/
    uint32_t soc_timer_ticks;       /* Counts toward 1 s SOC update interval  */

    /* --- C5: Battery discharge test -------------------------------------- */
    float    test_current_A;        /* Test discharge rate (A); 0 = C/5 default */

    /* --- C6: Charge current soft-start ramp ------------------------------ */
    uint32_t charge_walkin_ticks;   /* Ticks elapsed in settle+ramp phase     */
    uint16_t charge_walkin_done;    /* 1 = ramp complete, running at full ref */
    float    ibatt_ramp_A;          /* Ramped current reference during soft-start */

    /* --- C7: Battery pre-alarm ------------------------------------------- */
    float    batt_pre_alarm_v_V;    /* Pre-alarm threshold (V); 0=disabled    */
    uint32_t batt_pre_alarm_count;  /* Debounce counter (ticks)               */
    uint16_t batt_pre_alarm;        /* 1 = pre-alarm active                   */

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
 * Moved to CPU2 -- see UPS_33_P65x_CPU2/source/bypass_sequencer.c and the
 * matching type definitions in ups_metering.h there. These type definitions
 * (not the g_stsw instance, which is gone) are deliberately left in place
 * here, unused but harmless, matching the same pattern RectSeqCtrl_t/
 * RectSeqState_t followed in Phase 1 -- pending further cleanup.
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

typedef enum
{
    BYPASS_STATE_IDLE                = 0,
    BYPASS_STATE_TRANSFER_TRACK      = 1,
    BYPASS_STATE_TRANSFER_WAIT_BUS   = 2,  /* A7: wait wired-AND bus before opening output */
    BYPASS_STATE_HELD                = 3,
    BYPASS_STATE_RETRANSFER_TRACK    = 4,
    BYPASS_STATE_RETRANSFER_WAIT_BUS = 5,  /* A7: wait wired-AND bus before opening bypass */
    BYPASS_STATE_RETRANSFER_OVERLAP  = 6
} BypassState_t;

typedef enum
{
    BYPASS_HOLD_NONE = 0,
    BYPASS_HOLD_OVERLOAD = 1,
    BYPASS_HOLD_FORCE = 2
} BypassHoldReason_t;

typedef struct
{
    StswState_t state;
    float       sync_error_V;   /* Voltage error at transfer instant (V)      */
    float       sync_error_rad; /* Phase error at transfer instant (rad)      */
    uint16_t    transfer_ok;    /* 1 = last transfer was within window        */
    uint16_t    gpio_cmd;       /* GPIO48 command state                       */
    uint16_t    output_cmd;     /* GPIO34 inverter output contactor command   */
    uint16_t    bypass_cmd;     /* GPIO17 bypass STSW command                 */
    BypassState_t bypass_state; /* UPS_Inv-style transfer/retransfer machine  */
    BypassHoldReason_t hold_reason;
    uint16_t    bypass_held;
    uint16_t    track_enable;
    uint16_t    transfer_count_ms;
    uint16_t    retransfer_count_ms;
    uint16_t    overlap_ms;
    uint16_t    wait_bus_count_ms;  /* A7: timeout counter for WAIT_BUS states */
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

    /* --- Scan state (used by TempMux_ScanStep) -----------------------------
     * Pipelined, one ISR_EPWM1 tick per channel: this call reads the result
     * triggered last call (for mux_channel, not yet advanced), then advances
     * and triggers the next channel's conversion -- no explicit settle wait,
     * matching UPS_Inv_P65x's readTempratureSignals(). */
    uint16_t mux_channel;       /* Current MUX channel being scanned (0–15)   */

    /* --- 1ms fan update counter -------------------------------------------- */
    uint16_t update_tick;       /* Counts to FAN_UPDATE_MS, then calls Update  */
} FanCtrl_t;

/*============================================================================
 * FUNCTION PROTOTYPES
 *===========================================================================*/

/* --- adc_setup.c --------------------------------------------------------- */
void ADC_Setup(void);
void DAC_DiagSetup(void);
void DAC_DiagUpdate(void);
void CMPSS_Setup(void);
void CMPSS_SetOcThreshold(uint32_t base, float trip_limit_A, float fullscale_A);
void ADC_UpdateShadowFromResults(void);
void ADC_AutoOffsetService(void);

/* --- pwm_setup.c --------------------------------------------------------- */
void PWM_Setup(void);
void PWM_SetFrequency(uint32_t sw_freq_hz);
void PWM_SetRectifierTiming(uint32_t sw_freq_hz, uint16_t dead_band_ns);
uint16_t PWM_IsSingleUpdateMode(void);  /* 1 = EPWM1 ISR/ADC fires at 1×Fsw */
uint32_t PWM_GetIsrRateHz(void);        /* Live ISR_EPWM1 call rate (Hz)     */
void PWM_ForceOST(void);           /* Force all PWM outputs to safe state    */
void PWM_ClearOST(void);           /* Clear one-shot trip                     */
void PWM_EnableInverter(void);
void PWM_BenchForcePulses(void);
void PWM_BenchCaptureStatus(void);
void PWM_DisableInverter(void);
void PWM_EnableRectifier(void);
void PWM_DisableRectifier(void);
void PWM_EnableBuckBoost(void);
void PWM_DisableBuckBoost(void);
void PWM_EnableDcBalancer(void);
void PWM_DisableDcBalancer(void);

/* --- gpio_setup.c -------------------------------------------------------- */
void GPIO_Setup(void);
void GPIO_Setup_CPU2(void);
/* --- rectifier_ctrl.c ---------------------------------------------------- */
void Rectifier_Init(RectifierCtrl_t *p, float vdc_ref_V);
/* Rescale vdc/id/iq/spll_lib gains for a newly-applied Fsw -- call once,
 * right after PWM_SetRectifierTiming() changes it (main_cpu1.c). See the
 * function's own header comment in rectifier_ctrl.c. */
void Rectifier_RescaleGains(RectifierCtrl_t *p);
void Rectifier_SenseGrid(RectifierCtrl_t *p);  /* ISR_EPWM1 at Fsw, unconditional */
void Rectifier_Step(RectifierCtrl_t *p);       /* Called in ISR_EPWM1 at Fsw  */
void Rectifier_AdaptiveStep(RectifierCtrl_t *p); /* ADALINE harmonic comp.    */
void Rectifier_VdcStep(RectifierCtrl_t *p);    /* Outer voltage loop, Fsw     */
void Rectifier_SetVdcRef(RectifierCtrl_t *p, float vdc_ref_V);
/* Classify the settled SPLL frequency as 50 Hz or 60 Hz nominal and snap
 * input_freq_min/max_hz to a tight window around it, unless the technician
 * has already set a custom window via Modbus. Call once per grid-
 * acquisition cycle (rect_sequencer.c, on WAIT_GRID -> PRECHARGE exit). */
void Rectifier_DetectGridNominal(RectifierCtrl_t *p);
void Rectifier_ApplyParams(RectifierCtrl_t *p,
                           const volatile Cpu2ToCpu1_t *par);
void Rectifier_Enable(RectifierCtrl_t *p);
void Rectifier_Disable(RectifierCtrl_t *p);

/* --- inverter_ctrl.c ----------------------------------------------------- */
void Inverter_Init(InverterCtrl_t *p, float vout_ref_amp_V, float freq_hz);
/* Rescale every voltage/current/sync/bypass-PLL ki (and the PLL's
 * slew_rate) for a newly-applied Fsw -- call once, right after
 * PWM_SetRectifierTiming() changes it (main_cpu1.c). See the function's
 * own header comment in inverter_ctrl.c. */
void Inverter_RescaleGains(InverterCtrl_t *p);
void Inverter_Step(InverterCtrl_t *p);          /* Called in ISR_EPWM1 at 2×Fsw */
void Inverter_AdaptiveStep(InverterCtrl_t *p);  /* ADALINE harmonic compensator  */
void Inverter_BypassSyncStep(InverterCtrl_t *p);/* Bypass phase-lock (2×Fsw)     */
void Inverter_Enable(InverterCtrl_t *p);
void Inverter_Disable(InverterCtrl_t *p);
void Inverter_RequestBypassSync(InverterCtrl_t *p);
void Inverter_BypassTrackStep(InverterCtrl_t *p, uint16_t track_enable); /* 1 ms, CPU2-gated */
void Inverter_RampStep(InverterCtrl_t *p); /* 1 ms -- VFF/Q/grid-export power ref ramps */
/* Apply advanced parameters received from CPU2 via IPC_FLAG_CPU2_PARAM_UPDATE */
void Inverter_ApplyParams(InverterCtrl_t *p, const volatile Cpu2ToCpu1_t *par);

/* rect_sequencer.c (precharge/contactor state machine) moved to CPU2 --
 * see UPS_33_P65x_CPU2/source/rect_sequencer.c. RectSeqCtrl_t/RectSeqState_t
 * stay defined below since other CPU1 code still references the type name
 * in a couple of places pending further cleanup; RectSeq_Init()/
 * RectSeq_Step() themselves no longer exist on CPU1. */

/* --- buckboost_ctrl.c ---------------------------------------------------- */
void BuckBoost_Init(BuckBoostCtrl_t *p);
/* Rescale ibatt/vbatt/vdc_pi.ki for a newly-applied Fsw -- call once, right
 * after PWM_SetRectifierTiming() changes it (main_cpu1.c). See the
 * function's own header comment in buckboost_ctrl.c. */
void BuckBoost_RescaleGains(BuckBoostCtrl_t *p);
void BuckBoost_Step(BuckBoostCtrl_t *p);   /* Called in ISR_EPWM1 at Fsw      */
void check_buck_boost_transition(void);
void BuckBoost_ApplyParams(BuckBoostCtrl_t *p,
                           const volatile Cpu2ToCpu1_t *par);
void BuckBoost_SetMode(BuckBoostCtrl_t *p, BbMode_t mode);
void BuckBoost_Enable(BuckBoostCtrl_t *p);
void BuckBoost_Disable(BuckBoostCtrl_t *p);

/* --- dcbalancer_ctrl.c --------------------------------------------------- */
void DcBalancer_Init(DcBalancerCtrl_t *p);
/* Rescale balance_pi.ki for a newly-applied Fsw -- call once, right after
 * PWM_SetRectifierTiming() changes it (main_cpu1.c). See the function's
 * own header comment in dcbalancer_ctrl.c. */
void DcBalancer_RescaleGains(DcBalancerCtrl_t *p);
void DcBalancer_Step(DcBalancerCtrl_t *p); /* Called in ISR_EPWM1 at 2×Fsw   */
void DcBalancer_Enable(DcBalancerCtrl_t *p);
void DcBalancer_Disable(DcBalancerCtrl_t *p);

/* --- protection_cpu1.c --------------------------------------------------- */
void Prot_Init(void);
void Prot_CheckDsat(void);         /* Poll DSAT GPIOs; trip affected stage    */
void Prot_CheckOcSoft(void);       /* Software OC confirm in ISR_EPWM1        */
void Prot_CheckCbcExcessive(void); /* Route excessive CBC to owning stage     */
void Prot_CheckDcOvFast(void);     /* Fast DC OV in ISR_EPWM1 (was CLA)      */
void Prot_CheckDcOvSlow(void);     /* Slow DC OV in ISR_EPWM1                */
void Prot_CheckInverterDcUv(void); /* Inverter-only DC UV, self-recovering, ISR_EPWM1 */
void Prot_TripAll(uint32_t fault, uint32_t fault_ext); /* Force all PWMs off, latch fault flags (fault_ext: see CPU1_FAULT2_*) */
void Prot_Reset(void);             /* Clear global or stage-local latches     */
/* Prot_CheckSlowInputs: call every 1 ms. Debounces EPO (GPIO91), rectifier /
 * inverter / BB winding OT (GPIO76/77/99), and fan fail inputs. Winding OT
 * trips only its own power stage; EPO and fan faults retain global policy. */
void Prot_CheckSlowInputs(void);
/* Apply updated protection thresholds from CPU2 (call on IPC_FLAG_CPU2_PARAM_UPDATE) */
void Prot_UpdateAdvParams(const volatile Cpu2ToCpu1_t *par);
/* Output UV/OV check – call every 1 ms. Compares vout_peak from InverterCtrl_t.
 * Calls Prot_TripAll(CPU1_FAULT_OUT_UV/OV) on confirmed trip.
 * UV detection gated by 10 s startup inhibit after inverter enable. */
void Prot_CheckOutputVoltage(void);
/* Bypass UV/OV check – call every 1 ms. Sets CPU1_STATUS_BYP_ON/UV/OV in
 * Cpu1ToCpu2Data.status_flags. Does NOT trip; CPU2 sequencer acts on status. */
void Prot_CheckBypassVoltage(void);
void Prot_CheckRectifier(void);      /* Rectifier input/reverse-power checks  */
/* Overtemperature check – call every 100 ms. Uses g_fan.temp_C[].
 * Sets CPU1_STATUS_INV_OT_ALARM / CPU1_STATUS_STSW_OT_ALARM;
 * calls Prot_TripAll on sustained trip (10 × 100 ms delay). */
void Prot_CheckOvertemp(void);
/* Overload check – call every 100 ms. Multi-level 110/125/150% timers.
 * Sets CPU1_STATUS_INV_OL_ALARM; calls Prot_TripAll(CPU1_FAULT_INV_OL) on trip.*/
void Prot_CheckOverload(void);
void Prot_CheckRectifierSlow(void);  /* Rectifier OT/overload checks          */
void Prot_CheckDcEarth(void);        /* D6: DC earth fault monitor (framework stub) */

/* --- fan_ctrl.c ---------------------------------------------------------- */
void FanCtrl_Init(FanCtrl_t *p);
/* TempMux_ScanStep: call every ISR_EPWM1 tick. Pipelined -- advances the MUX
 * by one channel per call (~16 channels per full sweep), reads ADCB SOC11
 * result and applies IIR filter into p->temp_C[].                          */
void TempMux_ScanStep(FanCtrl_t *p);
/* FanCtrl_UpdateDuty: call every FAN_UPDATE_MS (100 ms). Computes duty from
 * max IGBT temp and load; applies hysteresis; writes EPWM18 CMPA/CMPB;
 * checks fan fail GPIO40/224.                                                */
void FanCtrl_UpdateDuty(FanCtrl_t *p);
/* PWM_SetFanDuty: write duty_pct (0–100) directly to EPWM18 CMPA/CMPB.     */
void PWM_SetFanDuty(uint16_t duty_pct);

#endif /* UPS_CONTROL_H */
