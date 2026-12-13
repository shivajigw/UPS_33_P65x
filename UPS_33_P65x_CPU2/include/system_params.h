/*******************************************************************************
 * system_params.h
 * TMS320F28P650DK8 - UPS_33_P65x CPU2
 * Shared clock definitions needed by CPU2 communication/peripheral modules.
 ******************************************************************************/
#ifndef SYSTEM_PARAMS_H
#define SYSTEM_PARAMS_H

/* TEMPORARY UNPOWERED TABLE TEST ONLY.
 * Must match CPU1's system_params.h.  Set to 0 before applying any power. */
#define BENCH_DISABLE_ALL_FAULTS     0U

#define CPU_FREQ_MHZ    200UL
#define CPU_FREQ_HZ     (CPU_FREQ_MHZ * 1000000UL)
#define LSPCLK_HZ       (CPU_FREQ_HZ / 4UL)

/* Rectifier input contactors -- ownership transferred from CPU1 via
 * GPIO_setControllerCore() in gpio_setup_cpu2.c. Active-low: 0 = closed.
 * Same pin numbers/polarity as CPU1's old RECT_SS_CON_GPIO/
 * RECT_MAIN_CON_GPIO (system_params.h there) -- kept in sync by comment,
 * not by a shared header, since the two projects don't share one. */
#define RECT_SS_CON_GPIO        85U
#define RECT_MAIN_CON_GPIO      86U

/* Rectifier precharge sequencer timing (rect_sequencer.c) -- fixed, not
 * Modbus-settable, matching the original CPU1 constants of the same name. */
#define RECT_GRID_QUAL_MS           1000UL
#define RECT_PRECHARGE_TIMEOUT_MS   6000UL   /* 6 s – precharge fault if exceeded */
#define RECT_MAIN_CONT_DELAY_MS     100UL    /* Main contactor arc/settle delay   */
#define RECT_PWM_DELAY_MS           2000UL   /* DC bus settle before PWM release  */
/* How long RECT_SEQ_PWM_DELAY retries cmd_rect_pwm_enable waiting for CPU1's
 * pwm_rect_enabled confirmation before giving up and tripping. Covers a
 * one-shot command landing on a tick where a since-cleared CPU1-local fault
 * was transiently true -- without this, that single missed tick left the
 * sequencer claiming RECT_SEQ_RUNNING with no actual PWM, permanently. */
#define RECT_PWM_ENABLE_CONFIRM_TIMEOUT_MS 500UL
/* Precharge threshold/hold-time ARE Modbus-settable (g_mb_rect_user.ss_con_on_v,
 * g_mb_rect_alarm.precharge_holdoff_dly) -- these are just the fallback
 * defaults used when the register reads 0, matching the original
 * RECT_PRECHARGE_THRESH_V/RECT_PRECHARGE_HOLD_MS values. */
#define RECT_PRECHARGE_THRESH_V_DEFAULT   250.0f
#define RECT_PRECHARGE_HOLD_MS_DEFAULT    3000UL

/* CPU1<->CPU2 heartbeat watchdog -- new to this dual-CPU port, no single-CPU
 * reference equivalent. CPU1 sends its heartbeat every 10 ms (matches
 * CPU1's IPC_WATCHDOG_TIMEOUT_MS, system_params.h); 200 ms was needlessly
 * tight against that cadence -- a brief scheduling/debug-halt blip could
 * trip it, and once tripped it's deliberately sticky, so a short transient
 * became a hard SEQ_FAULT. Nothing on this link needs a sub-second
 * reaction; widened to a few seconds of real silence. */
#define CPU1_HB_TIMEOUT_MS          3000U

/* Temporary PCB bench setting. Must be cleared before powered testing. */
#define BENCH_DISABLE_ALL_WATCHDOGS  1U

/* Output contactor / bypass STSW -- ownership transferred from CPU1 via
 * GPIO_setControllerCore() in gpio_setup_cpu2.c. Same pin numbers/polarity
 * as CPU1's old OUTPUT_CON_GPIO/BYP_STSW_GPIO1/BYP_STSW_GPIO2
 * (system_params.h there), both active-high (1=closed, 0=open). */
#define OUTPUT_CON_GPIO         34U
#define BYP_STSW_GPIO1          17U
#define BYP_STSW_GPIO2          48U

/* Wired-AND bus-confirmation feedback (inputs only -- stay CPU1-configured;
 * GPIO input reads are not core-gated on this device, only writes/mux
 * config are, so bypass_sequencer.c reads these directly with no ownership
 * transfer needed). Same pins as CPU1's old BypassStswIsOn()/
 * OutputContactorIsOn() (main_cpu1.c). */
#define BYP_STSW_BUS_STATUS_GPIO    16U
#define OUTPUT_CON_BUS_STATUS_GPIO  33U

/* Bypass transfer/retransfer orchestration timing (bypass_sequencer.c) --
 * matching the original CPU1 BypassTransferStep() constants of the same
 * meaning. */
#define BYPASS_WAIT_BUS_TIMEOUT_MS  200U    /* Wired-AND bus confirm timeout */

#endif /* SYSTEM_PARAMS_H */
