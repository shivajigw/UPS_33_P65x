/*******************************************************************************
 * main_cpu1.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * Rectifier / Inverter / Buck-Boost / DC-Balancer Control
 *
 * Execution model:
 * ─────────────────────────────────────────────────────────────────────────────
 *  CLA Task 1  (same rate as ISR_EPWM1 below -- 2×Fsw or 1×Fsw)
 *      Triggered by ADCA INT1 (ADCA SOC0 complete, driven by EPWM1 SOCA via
 *      ETSOCAMIX, mix bits selected by PWM_IsSingleUpdateMode()).
 *      Steps: read ADC → fast DC OV check → CPU1/CPU2 heartbeat watchdog.
 *
 *  CPU ISR_EPWM1  (variable: 2×Fsw for Fsw <= 10 kHz, 1×Fsw for Fsw > 10 kHz)
 *      Fires via ETINTMIX; EPWM1_SetUpdateMode() (pwm_setup.c) selects
 *      double-update (CTR=0 AND CTR=PRD) for the Si band (Fsw <= 10 kHz,
 *      e.g. the 6.4 kHz default) or single-update (CTR=PRD only) for the
 *      SiC band (Fsw > 10 kHz, 12-20 kHz) -- keeps the worst-case ISR
 *      period at ~50 µs at both band edges instead of letting double-
 *      update run to 20 kHz (25 µs, below budget -- see ISR_EPWM1 below).
 *      Rectifier + buck-boost run at Fsw: every call in single-update mode
 *        (ISR already fires at 1×Fsw), every other call in double-update
 *        mode (s_rect_div, PWM_IsSingleUpdateMode() gates the divide).
 *      All calls: inverter step + ADALINE + DC balancer + protection checks.
 *      p->Ts is updated from EPWM8 period register each call, doubled in
 *        single-update mode to track the ISR's real (halved) call rate.
 *
 *  CPU ISR_CPUTIMER2  (1 ms)
 *      Steps: DSAT poll →
 *             temperature MUX scan → fan speed update → IPC publish to CPU2 →
 *             CPU2 command receive → heartbeat counter increment.
 *      Note: Rectifier DC bus outer loop (Rectifier_VdcStep) runs at Fsw
 *            inside ISR_EPWM1, not here.
 * ─────────────────────────────────────────────────────────────────────────────
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/cla_shared.h"
#include "../include/ipc_shared.h"
#include "../include/ups_control.h"
#include "../include/parallel_sync.h"
#include <string.h>

/*============================================================================
 * LINKER SYMBOL DECLARATIONS  (defined in F28P65x_UPS33_CPU1.cmd)
 *===========================================================================*/
extern uint16_t RamfuncsLoadStart;
extern uint16_t RamfuncsLoadSize;
extern uint16_t RamfuncsRunStart;

/*============================================================================
 * ISR RAMFUNC PRAGMAS  (hot-path code runs from RAMD0)
 * Only ISR_EPWM1 needs RAM execution – it fires at 2×Fsw (16kHz) and every
 * microsecond of latency matters for the control loop.
 * ISR_CPUTIMER2 runs at 1ms; flash execution is adequate and avoids the ITRAP
 * caused by RAMD0 being zeroed at the second .TI.ramfunc occupant's address.
 *===========================================================================*/
#pragma CODE_SECTION(ISR_EPWM1,      ".TI.ramfunc")

/*============================================================================
 * MESSAGE-RAM STRUCTURES  (shared with CLA / CPU2)
 *===========================================================================*/
/* CLA is unused for now (see Prot_CheckDcOvFast(), protection_cpu1.c), but
 * cla_tasks.cla still compiles as part of the project and its Cla1Task1/
 * Cla1Task8 reference these two by name -- storage must stay defined for
 * the link to succeed, even though nothing on the active CPU1 code path
 * reads or writes them anymore. Neither task actually runs (CLA_Init()'s
 * trigger/enable calls are removed), so this is inert, zero-initialised
 * storage only. */
#pragma DATA_SECTION(CpuToClaData,      "CpuToClaMsg")
volatile CpuToCla_t  CpuToClaData;

#pragma DATA_SECTION(ClaToCpuData,      "ClaToCpuMsg")
volatile ClaToCpu_t  ClaToCpuData;

#pragma DATA_SECTION(Cpu1ToCpu2Data,    "MSGRAM_CPU1_TO_CPU2")
volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;

#pragma DATA_SECTION(Cpu2ToCpu1Data,    "MSGRAM_CPU2_TO_CPU1")
volatile Cpu2ToCpu1_t Cpu2ToCpu1Data;

/*============================================================================
 * ADC SHADOW  (written by CLA Task1 each 2×Fsw tick)
 *===========================================================================*/
#pragma DATA_SECTION(g_adc_shadow, ".adc_data")
CpuAdcShadow_t g_adc_shadow;

/*============================================================================
 * CONTROL OBJECTS
 *===========================================================================*/
#pragma DATA_SECTION(g_rect,   ".rect_ctrl")
RectifierCtrl_t  g_rect;

#pragma DATA_SECTION(g_inv,    ".inv_ctrl")
InverterCtrl_t   g_inv;

#pragma DATA_SECTION(g_bb,     ".bb_ctrl")
BuckBoostCtrl_t  g_bb;

#pragma DATA_SECTION(g_dcbal,  ".dcbal_ctrl")
DcBalancerCtrl_t g_dcbal;

/* g_stsw (StaticSwitchCtrl_t) moved to CPU2 -- see bypass_sequencer.c. */

#pragma DATA_SECTION(g_fan,    ".fan_data")
FanCtrl_t g_fan;

/*============================================================================
 * SHARED FAULT / PROTECTION GLOBALS
 *===========================================================================*/
volatile uint32_t g_cpu1_fault_flags   = 0UL;
volatile uint32_t g_cpu1_fault_flags_ext = 0UL;
volatile uint16_t g_cbc_trip_count     = 0U;
volatile uint16_t g_dc_ov_slow_count   = 0U;

/* IPC telemetry diagnostics for CCS live watch. */
volatile uint32_t g_cpu1_telemetry_request_count = 0UL;
volatile uint32_t g_cpu1_telemetry_busy_count    = 0UL;
volatile uint16_t g_cpu1_telemetry_flag_busy     = 0U;

#pragma DATA_SECTION(g_cpu1_fault_pievect, ".prot_data")
#pragma DATA_SECTION(g_cpu1_fault_vectid,  ".prot_data")
volatile uint16_t g_cpu1_fault_pievect = 0U;
volatile uint16_t g_cpu1_fault_vectid  = 0U;

/* Set CPU1_MONITOR_TEST_BITS_ENABLE to 1 only for UPS Monitor display checks.
 * The fixed patterns are published to CPU2 Modbus without forcing a real trip. */
#define CPU1_MONITOR_TEST_BITS_ENABLE   0U

/* TEMPORARY BENCH PROFILING ONLY.
 * Force the expensive normal-control paths to execute inside the GPIO84
 * timing pulse without enabling any power-stage output. */
#define CPU1_ISR_WORST_CASE_PROFILE_ENABLE  0U
#define CPU1_MONITOR_TEST_STATUS_FLAGS  (CPU1_STATUS_INV_RUNNING | \
                                         CPU1_STATUS_RECT_RUNNING | \
                                         CPU1_STATUS_BB_RUNNING | \
                                         CPU1_STATUS_BYPASS_SYNC | \
                                         CPU1_STATUS_GRID_LOCKED | \
                                         CPU1_STATUS_DC_BUS_OK | \
                                         CPU1_STATUS_INV_OL_ALARM | \
                                         CPU1_STATUS_BYP_UV | \
                                         CPU1_STATUS_OUT_OV)
#define CPU1_MONITOR_TEST_FAULT_FLAGS   (CPU1_FAULT_INV_OC | \
                                         CPU1_FAULT_DSAT_INV_U | \
                                         CPU1_FAULT_OUT_UV | \
                                         CPU1_FAULT_INV_OL | \
                                         CPU1_FAULT_RECT_CUR_IMBAL)


/*============================================================================
 * DEFAULT ISR  – catches unregistered PIE interrupts
 *===========================================================================*/
__interrupt void UPS_defaultISR(void)
{
    uint16_t pieVect = HWREGH(PIECTRL_BASE + PIE_O_CTRL);

    g_cpu1_fault_pievect = pieVect & 0xFFFEU;
    g_cpu1_fault_vectid  = (pieVect & 0x00FEU) >> 1U;
    if(pieVect >= 0x0E00U)
    {
        g_cpu1_fault_vectid += 128U;
    }

#ifndef NDEBUG
    ESTOP0;
    for(;;) {}
#else
    SysCtl_resetDevice();
#endif
}

static void UPS_InstallDefaultVectorCatch(void)
{
    uint16_t i;

    EALLOW;
    for(i = 0x20U; i < 224U; i++)
    {
        HWREG(PIEVECTTABLE_BASE + (2U * i)) = (uint32_t)UPS_defaultISR;
    }
    EDIS;
}

__interrupt void UPS_illegalISR(void)
{

#ifndef NDEBUG
    ESTOP0;
    for(;;) {}
#else
    SysCtl_resetDevice();
#endif
}

/*============================================================================
 * NMI handler
 * CPU2WDRSN is expected when running CPU1 alone (CPU2 Boot ROM does not
 * service CPU2 watchdog while waiting for the IPC boot signal). Acknowledge
 * and return so CPU1 continues.  Any other NMI source is a real fault.
 *===========================================================================*/
__interrupt void UPS_nmiISR(void)
{
    uint16_t flags = SysCtl_getNMIFlagStatus();

    /* Clear the source flag(s) and re-arm NMIINT. */
    SysCtl_clearNMIStatus(flags & ~NMI_FLG_NMIINT);

    /* Any flag other than CPU2WDRSN is a real hardware fault. */
    if((flags & ~(NMI_FLG_NMIINT | NMI_FLG_CPU2WDRSN)) != 0U)
    {
#ifndef NDEBUG
        ESTOP0;
        for(;;) {}
#else
        SysCtl_resetDevice();
#endif
    }
    /* CPU2WDRSN only: CPU2 watchdog expired while waiting for IPC boot.
     * CPU1 continues normally; CPU2 will be re-initialised on next boot. */
}

void __error__(const char *filename, uint32_t line)
{
    (void)filename;
    (void)line;
#ifndef NDEBUG
    ESTOP0;
    for(;;) {}
#else
    SysCtl_resetDevice();
#endif
}

#ifdef __TI_COMPILER_VERSION__
/* Match the working AHF_P65x clock setup in C:\Workspace\AHF_P65x\include\device.h:
 * 20 MHz XTAL -> PLL x40 / (REFDIV 2 * ODIV 2 * SYSDIV 1) = 200 MHz SYSCLK. */
#define UPS_AHF_P65X_CLOCK_CFG   (SYSCTL_OSCSRC_XTAL_SE | SYSCTL_IMULT(40) | \
                                  SYSCTL_REFDIV(2) | SYSCTL_ODIV(2) | \
                                  SYSCTL_SYSDIV(1) | SYSCTL_PLL_ENABLE)
/* Match AHF_P65x auxiliary PLL configuration for USB:
 * 20 MHz XTAL * 48 / (REFDIV 2 * ODIV 4 * DIV_2) = 60 MHz. */
#define UPS_AHF_P65X_AUXCLOCK_CFG_USB  (SYSCTL_AUXPLL_OSCSRC_XTAL  | \
                                        SYSCTL_AUXPLL_IMULT(48)    | \
                                        SYSCTL_REFDIV(2U)          | \
                                        SYSCTL_ODIV(4U)            | \
                                        SYSCTL_AUXPLL_DIV_2        | \
                                        SYSCTL_AUXPLL_ENABLE       | \
                                        SYSCTL_DCC_BASE_0)
#endif

/*============================================================================
 * Device_enableAllPeripherals()
 * Matches AHF_P65x device.c – enables peripheral clocks in one place so
 * each setup function does not have to track its own SysCtl_enablePeripheral
 * call.  DCC modules are immediately disabled after clocking to prevent a
 * warm-reset NMI.CLOCKFAIL (DCC_O_GCTRL bits survive CPU-only resets).
 *===========================================================================*/
#ifdef __TI_COMPILER_VERSION__
void Device_enableAllPeripherals(void)
{
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_DMA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TIMER0);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TIMER1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TIMER2);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CPUBGCRC);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ERAD);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CLA1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CLA1BGCRC);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_GTBCLKSYNC);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EMIF1);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM2);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM3);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM4);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM5);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM6);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM7);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM8);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM9);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM10);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM11);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM12);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM13);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM14);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM15);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM16);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM17);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM18);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ECAP1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ECAP2);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ECAP3);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ECAP4);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ECAP5);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ECAP6);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ECAP7);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EQEP1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EQEP2);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EQEP3);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EQEP4);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EQEP5);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EQEP6);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_SD1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_SD2);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_SD3);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_SD4);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_SCIA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_SCIB);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_UARTA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_UARTB);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_SPIA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_SPIB);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_SPIC);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_SPID);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_I2CA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_I2CB);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_PMBUSA);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CANA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_MCANA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_MCANB);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_USBA);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCB);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCC);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CMPSS1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CMPSS2);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CMPSS3);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CMPSS4);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CMPSS5);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CMPSS6);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CMPSS7);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CMPSS8);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CMPSS9);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CMPSS10);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CMPSS11);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_DACA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_DACC);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CLB1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CLB2);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CLB3);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CLB4);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CLB5);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_CLB6);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_FSITXA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_FSITXB);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_FSIRXA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_FSIRXB);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_FSIRXC);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_FSIRXD);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_LINA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_LINB);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_DCC0);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_DCC1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_DCC2);
    /* Immediately disable DCC after clocking it.  A warm reset (CCS CPU-only
     * reload) leaves DCC_O_GCTRL intact; re-clocking a configured DCC
     * restarts its comparison and can immediately set NMI.CLOCKFAIL.         */
    EALLOW;
    HWREG(DCC0_BASE + DCC_O_GCTRL) = DCC_DISABLE_VALUE;
    HWREG(DCC1_BASE + DCC_O_GCTRL) = DCC_DISABLE_VALUE;
    HWREG(DCC2_BASE + DCC_O_GCTRL) = DCC_DISABLE_VALUE;
    EDIS;

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ECAT);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_HRCAL0);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_HRCAL1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_HRCAL2);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_AESA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPG1);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCCHECKER1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCCHECKER2);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCCHECKER3);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCCHECKER4);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCCHECKER5);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCCHECKER6);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCCHECKER7);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCCHECKER8);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCSEAGGRCPU1);
}
#endif /* __TI_COMPILER_VERSION__ */

void Device_init(void)
{
#ifdef __TI_COMPILER_VERSION__
    /* -----------------------------------------------------------------------
     * Matches AHF_P65x device.c:
     *   1. Disable NMI and clear all flags FIRST (survives CPU-only reset).
     *   2. Disable WD, copy ramfuncs, set PLL.
     *   3. Clear NMI flags again after PLL (DCC/BGCRC may have fired).
     *   4. Enable all peripheral clocks; disable DCC to avoid CLOCKFAIL NMI.
     *   5. Clear NMI flags a third time.
     *
     * NOTE – unlike AHF, we do NOT re-enable NMIE here.  On the dual-core
     * F28P650DK8, CPU2 Boot ROM starts automatically and its watchdog can
     * fire CPU2WDRSN before our UPS_nmiISR is installed.  NMIE is re-enabled
     * in main() immediately after ISR_Register() installs the handler.
     * -------------------------------------------------------------------- */
    EALLOW;
    HWREGH(NMI_BASE + NMI_O_CFG)    = 0U;        /* NMIE = 0: mask all NMIs  */
    HWREGH(NMI_BASE + NMI_O_FLGCLR) = 0xFFFFU;   /* clear all NMI flags      */
    EDIS;

    SysCtl_disableWatchdog();

#ifdef _FLASH
    memcpy((void *)&RamfuncsRunStart,
           (const void *)&RamfuncsLoadStart,
           (size_t)&RamfuncsLoadSize);
    Flash_initModule(FLASH0CTRL_BASE, FLASH0ECC_BASE, 4U);
#endif

    SysCtl_setClock(UPS_AHF_P65X_CLOCK_CFG);
    SysCtl_setAuxClock(UPS_AHF_P65X_AUXCLOCK_CFG_USB);

    /* Clear flags that SysCtl_setClock/setAuxClock may have accumulated     */
    EALLOW;
    HWREGH(NMI_BASE + NMI_O_FLGCLR) = 0xFFFFU;
    EDIS;

    SysCtl_setLowSpeedClock(SYSCTL_LSPCLK_PRESCALE_4);

    /* Enable all peripheral clocks (DCC immediately disabled inside)        */
    Device_enableAllPeripherals();

    /* Final flag clear after peripheral enable (BGCRC/DCC may have fired)   */
    EALLOW;
    HWREGH(NMI_BASE + NMI_O_FLGCLR) = 0xFFFFU;
    /* NMIE deliberately left 0 — re-enabled in main() after ISR_Register(). */
    EDIS;
#endif /* __TI_COMPILER_VERSION__ */
}

void Device_initGPIO(void)
{
    /* GPIO_Setup() performs the project-specific mux and pad configuration. */
}

/* Cpu2SeqState_t moved to ups_control.h -- shared with protection_cpu1.c's
 * Prot_CheckInverterDcUv(). */

static uint16_t s_cpu1_to_cpu2_hb_divider = 0U;
static uint16_t s_cpu2_hb_miss_ms         = 0U;
static volatile uint16_t s_bb_fast_override_seen = 0U;
static volatile uint16_t s_bb_fast_enable_seen   = 0U;

/* CPU2-dead fallback (user-confirmed requirement): once CPU2 is declared
 * unreachable (below), reclaim the contactor/STSW GPIOs it owns and force
 * them open, exactly once, so CPU1 can always get the contactors open even
 * if CPU2 is the thing that failed. Latched so the reclaim (and the write
 * storm it would otherwise cause every tick alongside the repeating
 * Prot_TripAll() call below) only happens once per CPU2-comms-loss event;
 * cleared when CPU2 comms recover (s_cpu2_hb_miss_ms reset to 0 below). */
static uint16_t s_cpu2_dead_contactors_reclaimed = 0U;

/* BypassStswIsOn()/OutputContactorIsOn()/SetBypassStsw()/SetOutputContactor()/
 * BypassTransferStep() moved to CPU2 (bypass_sequencer.c) -- GPIO34/17/48 are
 * CPU2-owned now (gpio_setup_cpu2.c). GPIO16/33 (wired-AND bus-confirmation
 * feedback) stay CPU1-configured; bypass_sequencer.c reads them directly
 * (GPIO input reads are not core-gated, only writes/mux config are). The one
 * piece that stays here: the per-ISR-tick voltage-tracking ramp -- see
 * Inverter_BypassTrackStep() (inverter_ctrl.c), called from ISR_CPUTIMER0
 * below, gated by Cpu2ToCpu1Data.track_enable (CPU2-driven level). */

static uint32_t BuildCpu1StatusFlags(void)
{
    /* Preserve extended status bits (11–19) written by Prot_Check* functions,
     * bit 23 (D6: DC earth fault) managed by Prot_CheckDcEarth(), bit 24
     * (inverter-only DC UV trip) managed by Prot_CheckInverterDcUv(), and
     * bit 25 (BB OT alarm) managed by Prot_CheckOvertemp().
     * Bits 0–10 and bit 22 (D3: grid phase reversal) are rebuilt from live
     * state, as is bit 26 (BB discharge-mode mirror) below. */
    uint32_t status = Cpu1ToCpu2Data.status_flags & 0x039FF800UL;
    if(g_inv.enabled)         { status |= CPU1_STATUS_INV_RUNNING; }
    if(g_rect.enabled)        { status |= CPU1_STATUS_RECT_RUNNING; }
    if(g_bb.enabled)          { status |= CPU1_STATUS_BB_RUNNING; }
    if(g_dcbal.enabled)       { status |= CPU1_STATUS_DCBAL_RUNNING; }
    {
        uint16_t slow_input_stsw = GPIO_readPin(90U);
        /* GPIO16 = bypass STSW wired-AND bus status. Read-only feedback,
         * not core-gated -- still readable directly here even though
         * GPIO17/48 (the STSW drive pins themselves) are CPU2-owned now
         * (see bypass_sequencer.c, which reads this same pin). */
        uint16_t bypass_stsw = (GPIO_readPin(16U) != 0U) ? 1U : 0U;
        if(slow_input_stsw || bypass_stsw) { status |= CPU1_STATUS_STSW_CLOSED; }
    }
    if(g_inv.bypass_synced)   { status |= CPU1_STATUS_BYPASS_SYNC; }
    if(g_rect.grid_locked)    { status |= CPU1_STATUS_GRID_LOCKED; }
    if(g_rect.dc_bus_ok)      { status |= CPU1_STATUS_DC_BUS_OK; }
    if(g_cbc_trip_count != 0U){ status |= CPU1_STATUS_CBC_ACTIVE; }
    /* D3: Grid phase reversal — mirror from rectifier controller */
    if(g_rect.input_phase_reversed) { status |= CPU1_STATUS_GRID_PHASE_REV; }
    else                            { status &= ~CPU1_STATUS_GRID_PHASE_REV; }
    if((g_bb.mode == BB_MODE_CHARGE) &&
       (g_adc_shadow.ibatt_A > 0.25f))
    {
        status |= CPU1_STATUS_BATT_CHARGING;
    }
    else if((g_bb.mode == BB_MODE_DISCHARGE || g_bb.mode == BATT_DISCHARGE_TEST_MODE) &&
            (g_adc_shadow.ibatt_A < -0.25f))
    {
        status |= CPU1_STATUS_BATT_DISCHARGING;
    }
    /* Live mirror of g_bb.mode -- not current-gated like the two bits above,
     * so CPU2's sequencer can read the real, locally-decided buck<->boost
     * direction (its Batt_OV/Batt_UV fault-relevance selector). */
    if(g_bb.mode == BB_MODE_DISCHARGE || g_bb.mode == BATT_DISCHARGE_TEST_MODE)
    {
        status |= CPU1_STATUS_BB_DISCHARGE_MODE;
    }
    return status;
}

/* Low-pass filter for ibridge_bb_A's HMI/Modbus display value only --
 * this signal is a switching-inductor current (genuine Fsw-rate ripple,
 * unlike ibatt_A's naturally-smooth battery-terminal reading), and this
 * function runs every Fsw/2xFsw ISR tick (see PublishCpu1TelemetryEachIsr()),
 * so relaying the raw sample would flicker on the HMI. buckboost_ctrl.c's
 * own protection/clamp use of g_adc_shadow.ibridge_bb_A is untouched --
 * only the telemetry copy below is filtered. ~20 ms time constant at the
 * ~200 us ISR rate (alpha = 0.01) -- smooth for display, still tracks real
 * load current changes well within HMI update latency. */
static float s_ibridge_bb_filt_A = 0.0f;

/* Ref's second, slower display-only EMA stage (isr.h:
 * EMAVG_MACRO(vBus_Pos_sensed_Volts, Disp_vBus_Pos_AVG, 0.999),
 * EMAVG_MACRO(vBus_Neg_sensed_Volts, Disp_vBus_Neg_AVG, 0.999),
 * EMAVG_MACRO(vBatt_sensed_Volts,    Disp_vBatt_AVG,    0.999),
 * EMAVG_MACRO(iBatt_sensed_Amps,     Disp_iBatt_AVG,    0.999); //80ms filter).
 * Cascaded on top of g_adc_shadow's already-filtered values (the primary,
 * faster EMA every control loop reads) -- this slower stage only smooths
 * what gets relayed to CPU2 for HMI/Modbus display, same split as ref:
 * control keeps reading the faster-filtered value directly, display reads
 * this one. multiplier=0.999 -> alpha=0.001, matching ref exactly. */
static float s_vdc_pos_disp_V = 0.0f;
static float s_vdc_neg_disp_V = 0.0f;
static float s_vbatt_disp_V   = 0.0f;
static float s_ibatt_disp_A   = 0.0f;

static void PublishCpu1Telemetry(void)
{
    float dc_v_pos_cal = Cpu2ToCpu1Data.dc_v_pos_cal;
    float dc_v_neg_cal = Cpu2ToCpu1Data.dc_v_neg_cal;
    float dc_v_pos_display;
    float dc_v_neg_display;

    s_ibridge_bb_filt_A += 0.01f * (g_adc_shadow.ibridge_bb_A - s_ibridge_bb_filt_A);

    if((dc_v_pos_cal < 0.1f) || (dc_v_pos_cal > 2.0f)) { dc_v_pos_cal = 1.0f; }
    if((dc_v_neg_cal < 0.1f) || (dc_v_neg_cal > 2.0f)) { dc_v_neg_cal = 1.0f; }
    dc_v_pos_display = g_adc_shadow.vdc_pos_V * dc_v_pos_cal;
    dc_v_neg_display = g_adc_shadow.vdc_neg_V * dc_v_neg_cal;

    s_vdc_pos_disp_V += 0.001f * (dc_v_pos_display     - s_vdc_pos_disp_V);
    s_vdc_neg_disp_V += 0.001f * (dc_v_neg_display     - s_vdc_neg_disp_V);
    s_vbatt_disp_V   += 0.001f * (g_adc_shadow.vbatt_V - s_vbatt_disp_V);
    s_ibatt_disp_A   += 0.001f * (g_adc_shadow.ibatt_A - s_ibatt_disp_A);

    Cpu1ToCpu2Data.vout_u_V         = g_adc_shadow.vout_u_V;
    Cpu1ToCpu2Data.vout_v_V         = g_adc_shadow.vout_v_V;
    Cpu1ToCpu2Data.vout_w_V         = g_adc_shadow.vout_w_V;
    Cpu1ToCpu2Data.vin_r_V          = g_adc_shadow.vin_r_V;
    Cpu1ToCpu2Data.vin_y_V          = g_adc_shadow.vin_y_V;
    Cpu1ToCpu2Data.vin_b_V          = g_adc_shadow.vin_b_V;
    Cpu1ToCpu2Data.vbypass_r_V      = g_adc_shadow.vbypass_r_V;
    Cpu1ToCpu2Data.vbypass_y_V      = g_adc_shadow.vbypass_y_V;
    Cpu1ToCpu2Data.vbypass_b_V      = g_adc_shadow.vbypass_b_V;
    Cpu1ToCpu2Data.vinv_u_V         = g_adc_shadow.vinv_u_V;
    Cpu1ToCpu2Data.vinv_v_V         = g_adc_shadow.vinv_v_V;
    Cpu1ToCpu2Data.vinv_w_V         = g_adc_shadow.vinv_w_V;
    /* DC calibration is display/metering-only.  Keep it out of g_adc_shadow:
     * that structure feeds the fast rectifier, inverter, balancing and
     * protection loops, whose behaviour must not change with HMI calibration. */
    Cpu1ToCpu2Data.vdc_pos_V        = s_vdc_pos_disp_V;
    Cpu1ToCpu2Data.vdc_neg_V        = s_vdc_neg_disp_V;
    Cpu1ToCpu2Data.vdc_total_V      = s_vdc_pos_disp_V + s_vdc_neg_disp_V;
    Cpu1ToCpu2Data.vbatt_V          = s_vbatt_disp_V;
    Cpu1ToCpu2Data.iout_u_A         = g_adc_shadow.iout_u_A;
    Cpu1ToCpu2Data.iout_v_A         = g_adc_shadow.iout_v_A;
    Cpu1ToCpu2Data.iout_w_A         = g_adc_shadow.iout_w_A;
    Cpu1ToCpu2Data.iin_r_A          = g_adc_shadow.iin_r_A;
    Cpu1ToCpu2Data.iin_y_A          = g_adc_shadow.iin_y_A;
    Cpu1ToCpu2Data.iin_b_A          = g_adc_shadow.iin_b_A;
    Cpu1ToCpu2Data.ibypass_r_A      = g_adc_shadow.ibypass_r_A;
    Cpu1ToCpu2Data.ibypass_y_A      = g_adc_shadow.ibypass_y_A;
    Cpu1ToCpu2Data.ibypass_b_A      = g_adc_shadow.ibypass_b_A;
    Cpu1ToCpu2Data.ibatt_A          = s_ibatt_disp_A;
    Cpu1ToCpu2Data.ibridge_inv_u_A  = g_adc_shadow.ibridge_inv_u_A;
    Cpu1ToCpu2Data.ibridge_inv_v_A  = g_adc_shadow.ibridge_inv_v_A;
    Cpu1ToCpu2Data.ibridge_inv_w_A  = g_adc_shadow.ibridge_inv_w_A;
    Cpu1ToCpu2Data.ibridge_rect_r_A = g_adc_shadow.ibridge_rect_r_A;
    Cpu1ToCpu2Data.ibridge_rect_y_A = g_adc_shadow.ibridge_rect_y_A;
    Cpu1ToCpu2Data.ibridge_rect_b_A = g_adc_shadow.ibridge_rect_b_A;
    Cpu1ToCpu2Data.ibridge_bb_A     = s_ibridge_bb_filt_A;
    Cpu1ToCpu2Data.vdc_ref_V        = g_rect.vdc_ref_V;
    Cpu1ToCpu2Data.inv_mod_u        = g_inv.mod_u;
    Cpu1ToCpu2Data.inv_mod_v        = g_inv.mod_v;
    Cpu1ToCpu2Data.inv_mod_w        = g_inv.mod_w;
    Cpu1ToCpu2Data.rect_mod_d       = g_rect.mod_dq.d;
    Cpu1ToCpu2Data.rect_mod_q       = g_rect.mod_dq.q;
    Cpu1ToCpu2Data.grid_freq_hz     = g_rect.spll_freq_hz;
    Cpu1ToCpu2Data.grid_angle_rad   = g_rect.spll_angle;
    Cpu1ToCpu2Data.grid_freq_nom_hz = g_rect.grid_freq_nom_hz;
    Cpu1ToCpu2Data.isr_rate_hz      = (float)PWM_GetIsrRateHz();
    Cpu1ToCpu2Data.bb_duty          = g_bb.duty;
    Cpu1ToCpu2Data.rect_input_ok    = g_rect.input_ok;
    Cpu1ToCpu2Data.rect_sync_ok     = g_rect.sync_ok;
    Cpu1ToCpu2Data.sync_filt_diff_u_V    = g_inv.sync_filt_diff_u_V;
    Cpu1ToCpu2Data.sync_filt_diff_v_V    = g_inv.sync_filt_diff_v_V;
    Cpu1ToCpu2Data.sync_filt_diff_w_V    = g_inv.sync_filt_diff_w_V;
    Cpu1ToCpu2Data.sync_retxfer_diff_u_V = g_inv.sync_retxfer_diff_u_V;
    Cpu1ToCpu2Data.sync_retxfer_diff_v_V = g_inv.sync_retxfer_diff_v_V;
    Cpu1ToCpu2Data.sync_retxfer_diff_w_V = g_inv.sync_retxfer_diff_w_V;
    Cpu1ToCpu2Data.bypass_phase_reversed = g_inv.bypass_phase_reversed;
    {
        uint16_t tch;
        for(tch = 0U; tch < 16U; tch++)
        {
            Cpu1ToCpu2Data.temp_c[tch] = g_fan.temp_C[tch];
        }
    }
    Cpu1ToCpu2Data.temp_max_all_C  = g_fan.temp_max_all_C;
    Cpu1ToCpu2Data.temp_max_all_ch = g_fan.temp_max_all_ch;
#if CPU1_MONITOR_TEST_BITS_ENABLE
    Cpu1ToCpu2Data.status_flags     = CPU1_MONITOR_TEST_STATUS_FLAGS;
    Cpu1ToCpu2Data.fault_flags      = CPU1_MONITOR_TEST_FAULT_FLAGS;
    Cpu1ToCpu2Data.fault_flags_ext  = 0UL;
    Cpu1ToCpu2Data.status_flags_ext = 0UL;
#else
    Cpu1ToCpu2Data.status_flags     = BuildCpu1StatusFlags();
    Cpu1ToCpu2Data.fault_flags      = g_cpu1_fault_flags;
    Cpu1ToCpu2Data.fault_flags_ext  = g_cpu1_fault_flags_ext;
    Cpu1ToCpu2Data.status_flags_ext = 0UL;  /* reserved, no bits allocated yet */
#endif
    Cpu1ToCpu2Data.pwm_inv_enabled  = g_inv.enabled;
    Cpu1ToCpu2Data.pwm_rect_enabled = g_rect.enabled;
    Cpu1ToCpu2Data.pwm_bb_enabled   = g_bb.enabled;
    Cpu1ToCpu2Data.pwm_dcbal_enabled = g_dcbal.enabled;

    /* Live BB start-chain diagnostics.  Keep these outside the temporary
     * all-fault bench guard so a normal build exposes the actual blocker. */
    Cpu1ToCpu2Data.bb_debug_flags =
        ((Cpu2ToCpu1Data.rect_test_mode != 0U) ? 0x0001U : 0U) |
        ((g_rect.test_mode != 0U)              ? 0x0002U : 0U) |
        ((g_rect.enabled != 0U)                ? 0x0004U : 0U) |
        ((g_bb.enabled != 0U)                  ? 0x0008U : 0U) |
        (((uint16_t)g_bb.mode & 0x0007U) << 4U) |
        (((uint16_t)g_bb.hw_state & 0x0003U) << 8U) |
        ((g_bb.support_active != 0U)            ? 0x0400U : 0U) |
        (((g_cpu1_fault_flags & CPU1_FAULT_BB_LOCAL_MASK) == 0UL)
                                                 ? 0x0800U : 0U) |
        (((g_cpu1_fault_flags_ext & CPU1_FAULT2_BB_LOCAL_MASK) == 0UL)
                                                 ? 0x1000U : 0U) |
        ((s_bb_fast_override_seen != 0U)         ? 0x4000U : 0U) |
        ((s_bb_fast_enable_seen != 0U)           ? 0x8000U : 0U);
    /* Report whichever compare register actually drives the active leg --
     * buck boost now uses two independently-driven channels (CMPA=buck,
     * CMPB=boost, EPWM_ConfigBuckBoost()/pwm_setup.c), not a single shared
     * CMPA, so reading CMPA unconditionally would show a stale/irrelevant
     * value while in boost mode. */
    Cpu1ToCpu2Data.bb_epwm15_cmpa =
        (g_bb.hw_state == BB_HW_STATE_BOOST)
            ? EPWM_getCounterCompareValue(EPWM15_BASE, EPWM_COUNTER_COMPARE_B)
            : EPWM_getCounterCompareValue(EPWM15_BASE, EPWM_COUNTER_COMPARE_A);
    Cpu1ToCpu2Data.bb_epwm15_tzflg =
        EPWM_getTripZoneFlagStatus(EPWM15_BASE);
    Cpu1ToCpu2Data.bb_gpio38_level = GPIO_readPin(BB_BLOCK);
    Cpu1ToCpu2Data.cpu1_fw_marker  = 0x0027U;
    Prot_GetCbcCounts(&Cpu1ToCpu2Data.cbc_inv_count,
                      &Cpu1ToCpu2Data.cbc_rect_count,
                      &Cpu1ToCpu2Data.cbc_bb_count);

    /* F4: Signal to CPU2 when ADC calibration registers are at factory defaults
     * (all zeros = no FRAM calibration loaded).  CPU2 should respond by
     * triggering inv_auto_offset_req / rect_auto_offset_req and persisting
     * the captured offsets to FRAM so they survive the next power cycle.     */
    {
        const volatile MbInvOffCal_t  *ic = &Cpu2ToCpu1Data.inv_off_cal;
        const volatile MbRectAdcCal_t *rc = &Cpu2ToCpu1Data.rect_adc_cal;
        Cpu1ToCpu2Data.cal_default_active =
            ((ic->out_v_u_off  == 0) && (ic->out_i_u_off  == 0) &&
             (rc->input_i_r_off == 0) && (rc->input_v_r_off == 0)) ? 1U : 0U;
    }

    Cpu1ToCpu2Data.tx_count++;
}

static void PublishCpu1TelemetryEachIsr(void)
{
    /* Publish and trigger CPU2 once per CPU1 EPWM ISR.  CPU2 acknowledges
     * this flag after copying the snapshot, so its IPC ISR follows the live
     * CPU1 ISR cadence (2×Fsw double-update or 1×Fsw single-update). */
    g_cpu1_telemetry_flag_busy =
        IPC_isFlagBusyLtoR(IPC_CPU1_L_CPU2_R_BASE,
                           IPC_FLAG_CPU1_TELEMETRY) ? 1U : 0U;
    if(g_cpu1_telemetry_flag_busy != 0U)
    {
        g_cpu1_telemetry_busy_count++;
        return;
    }

    PublishCpu1Telemetry();
    g_cpu1_telemetry_request_count++;
    IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU1_TELEMETRY);
}

static void ApplyCpu2StageState(uint16_t seq_state)
{
    switch((Cpu2SeqState_t)seq_state)
    {
        case CPU2_SEQ_RECT_STARTING:
        case CPU2_SEQ_DC_BUS_OK:
            /* Rectifier precharge sequencing is entirely CPU2-side now
             * (rect_sequencer.c there) -- it reacts to its own *state
             * transitions directly (no IPC round-trip needed for that),
             * not to this relayed copy of its own state. Nothing to do
             * here for the rectifier. */
            break;

        case CPU2_SEQ_INV_STARTING:
        case CPU2_SEQ_NORMAL:
        case CPU2_SEQ_XFER_TO_INV:
        case CPU2_SEQ_XFER_TO_BYP:
        case CPU2_SEQ_BATT_LOW:
            if(!g_inv.enabled &&
               ((g_cpu1_fault_flags & CPU1_FAULT_INV_LOCAL_MASK) == 0UL) &&
               ((g_cpu1_fault_flags_ext & CPU1_FAULT2_WOUND_OT_INV) == 0UL))
            {
                Inverter_Enable(&g_inv);
            }
            if(!g_dcbal.enabled &&
               ((g_cpu1_fault_flags & CPU1_FAULT_DCBAL_LOCAL_MASK) == 0UL) &&
               ((g_cpu1_fault_flags_ext & CPU1_FAULT2_WOUND_OT_DCBAL) == 0UL))
            {
                DcBalancer_Enable(&g_dcbal);
            }
            break;

        case CPU2_SEQ_BATT_MODE:
            if(!g_inv.enabled &&
               ((g_cpu1_fault_flags & CPU1_FAULT_INV_LOCAL_MASK) == 0UL) &&
               ((g_cpu1_fault_flags_ext & CPU1_FAULT2_WOUND_OT_INV) == 0UL))
            {
                Inverter_Enable(&g_inv);
            }
            if(!g_bb.enabled &&
               ((g_cpu1_fault_flags & CPU1_FAULT_BB_LOCAL_MASK) == 0UL) &&
               ((g_cpu1_fault_flags_ext & CPU1_FAULT2_BB_LOCAL_MASK) == 0UL))
            {
                BuckBoost_Enable(&g_bb);
            }
            if(!g_dcbal.enabled &&
               ((g_cpu1_fault_flags & CPU1_FAULT_DCBAL_LOCAL_MASK) == 0UL) &&
               ((g_cpu1_fault_flags_ext & CPU1_FAULT2_WOUND_OT_DCBAL) == 0UL))
            {
                DcBalancer_Enable(&g_dcbal);
            }
            /* Direction (CHARGE vs DISCHARGE) is no longer forced from here --
             * BuckBoost_Step()'s automatic selector picks it every tick from
             * the DC-bus hysteresis (support_active), matching ref's
             * check_buck_boost_transition(). This case only needs to ensure
             * the stage is enabled; the bus sag that caused CPU2 to enter
             * this state is what will drive g_bb.mode to DISCHARGE on its
             * own, independent of this IPC relay. */
            break;

        case CPU2_SEQ_BYPASS:
            /* Bypass transfer orchestration (CPU2-side) reacts to its own
             * seq_state directly now -- see bypass_sequencer.c's
             * transfer_request check. Nothing to do here. */
            break;

        case CPU2_SEQ_INIT:
        case CPU2_SEQ_IDLE:
        case CPU2_SEQ_SHUTDOWN:
        case CPU2_SEQ_FAULT:
        default:
            /* Rectifier precharge sequencer and bypass transfer sequencer
             * (both CPU2-side) react to these states on their own -- see
             * the RECT_STARTING/DC_BUS_OK case above and bypass_sequencer.c's
             * own SEQ_INIT/IDLE/SHUTDOWN/FAULT guard. */
            /* HMI ON/OFF is an inverter/output command only.  The
             * rectifier and buck-boost are managed autonomously by CPU2
             * from grid/DC-bus/battery conditions, so do not stop the
             * buck-boost merely because the overall sequencer is in IDLE,
             * SHUTDOWN, or BYPASS.  CPU2's autonomous policy will issue the
             * appropriate buck-boost command when required. */
            if(g_dcbal.enabled) { DcBalancer_Disable(&g_dcbal); }
            if(g_inv.enabled)   { Inverter_Disable(&g_inv); }
            break;
    }
}

/* Rectifier switching-frequency changes require a control-supply reset to
 * take effect: this is naturally false exactly once per power-cycle, and
 * is never cleared afterward -- see the param-update handler below. */
static uint16_t s_rect_sw_freq_applied = 0U;

static void ApplyCpu2CommandUpdate(void)
{
    if(Cpu2ToCpu1Data.cmd_emergency_stop)
    {
        Prot_TripAll(0UL, 0UL);
    }

    if(Cpu2ToCpu1Data.cmd_fault_reset)
    {
        Prot_Reset();
        /* A local DSAT/winding-OT reset leaves the overall sequencer in its
         * current state. Re-apply it so only the cleared stage is restarted. */
        ApplyCpu2StageState(Cpu2ToCpu1Data.seq_state);
    }

    /* The active rectifier DC reference is the Modbus-mapped
     * Cpu2ToCpu1Data.rect_dc_voltage_ref_V, applied by Rectifier_ApplyParams()
     * on IPC_FLAG_CPU2_PARAM_UPDATE. Do not use the legacy vdc_ref_V or
     * vdc_ref_mode fields here; they are not populated by the current Modbus
     * parameter map. This prevents a command update from competing with the
     * real rectifier parameter path.
     *
     * NOTE: Cpu2ToCpu1Data.rect_sw_freq_hz (populated from the Modbus
     * sw_freq_rect register) is the one real switching-frequency path --
     * see the param-update handler below. CPU2 never writes the generic
     * sw_freq_hz field this used to check, and switching-frequency changes
     * now require a control-supply reset to take effect (see
     * s_rect_sw_freq_applied below), so there is nothing to do here. */

    g_bb.ibatt_ref_A   = Cpu2ToCpu1Data.batt_chg_curr_ref_A;
    /* BuckBoost_SetMode/ApplyParams and the charge-phase transitions own
     * the voltage reference, using CPU2's float/boost settings. */
    g_bb.dod_target_pct = Cpu2ToCpu1Data.batt_test_dod_pct;

    /* Rectifier precharge sequencing moved to CPU2 (rect_sequencer.c there);
     * cmd_start_rectifier/cmd_stop_rectifier are no longer consumed here --
     * the ported sequencer drives these three control-loop actions directly
     * via its own one-shot commands instead. */
    if(Cpu2ToCpu1Data.cmd_detect_grid_nominal)
    {
        Rectifier_DetectGridNominal(&g_rect);
    }
    if(Cpu2ToCpu1Data.cmd_rect_pwm_enable && !g_rect.enabled &&
       ((g_cpu1_fault_flags & CPU1_FAULT_RECT_LOCAL_MASK) == 0UL))
    {
        Rectifier_Enable(&g_rect);
    }
    if(Cpu2ToCpu1Data.cmd_rect_pwm_disable && g_rect.enabled)
    {
        Rectifier_Disable(&g_rect);
    }
    if(Cpu2ToCpu1Data.cmd_start_inverter && !g_inv.enabled &&
       ((g_cpu1_fault_flags & CPU1_FAULT_INV_LOCAL_MASK) == 0UL) &&
       ((g_cpu1_fault_flags_ext & CPU1_FAULT2_WOUND_OT_INV) == 0UL))
    {
        Inverter_Enable(&g_inv);
    }
    if(Cpu2ToCpu1Data.cmd_stop_inverter && g_inv.enabled)
    {
        Inverter_Disable(&g_inv);
    }
    if(Cpu2ToCpu1Data.cmd_start_bb)
    {
        if(((g_cpu1_fault_flags & CPU1_FAULT_BB_LOCAL_MASK) == 0UL) &&
           ((g_cpu1_fault_flags_ext & CPU1_FAULT2_BB_LOCAL_MASK) == 0UL))
        {
            /* Direction (CHARGE vs DISCHARGE) is never forced here, in
             * either normal or rectifier/buck test mode -- matching ref's
             * check_buck_boost_transition(), which never forces a direction
             * for TEST_MODE either. BuckBoost_Step()'s automatic selector
             * picks it every tick from the DC-bus hysteresis, including the
             * very first tick after enable (its condition includes
             * BB_MODE_IDLE for exactly this). */
            if(!g_bb.enabled) { BuckBoost_Enable(&g_bb); }
        }
    }
    if(Cpu2ToCpu1Data.cmd_stop_bb && g_bb.enabled)
    {
        BuckBoost_Disable(&g_bb);
        BuckBoost_SetMode(&g_bb, BB_MODE_IDLE);
    }
    if(Cpu2ToCpu1Data.cmd_stop_dcbal && g_dcbal.enabled)
    {
        DcBalancer_Disable(&g_dcbal);
    }

    /* cmd_close_stsw/cmd_open_stsw's manual-bypass-while-inverter-disabled
     * path (direct SetBypassStsw() calls) moved out with GPIO17/48
     * ownership -- bypass_sequencer.c (CPU2) already reads both flags as
     * part of its own transfer_request/release_request. Nothing currently
     * sets either flag (unused on both sides before and after this port). */

    if(Cpu2ToCpu1Data.bypass_sync_request)
    {
        Inverter_RequestBypassSync(&g_inv);
    }
    else
    {
        g_inv.bypass_sync_req = 0U;
        g_inv.bypass_synced   = 0U;
    }
}

/*============================================================================
 * ISR_EPWM1  –  Variable-rate control ISR, fires at 2×Fsw (ETINTMIX).
 * PIE group 3, channel 1.
 * Trigger depends on PWM_IsSingleUpdateMode() (pwm_setup.c):
 *   Double-update (Fsw <= 10 kHz, Si band): CTR=0 AND CTR=PRD -- 2×Fsw.
 *   Single-update (Fsw >  10 kHz, SiC band): CTR=PRD only     -- 1×Fsw.
 *
 * Execution model:
 *   Every call: CLA result check, inverter control + ADALINE, DC balancer,
 *               protection checks.
 *   Rectifier + buck-boost run at Fsw: every call when single-update
 *     (the ISR already fires at 1×Fsw), every other call (s_rect_div)
 *     when double-update (the ISR fires at 2×Fsw).
 *
 * Budget: < 45 µs per call. Worst case across the whole 5-20 kHz Fsw range
 * is ~50 µs, at both band edges -- double-update at Fsw=10 kHz boundary
 * (1/(2×10kHz)) and single-update at Fsw=20 kHz ceiling (1/20kHz). This is
 * why the update mode switches at 10 kHz instead of staying double-update
 * throughout: double-update all the way to 20 kHz would shrink the period
 * to 25 µs, under this budget.
 *===========================================================================*/
static uint16_t s_rect_div = 0U;  /* Divider: run rectifier every 2nd call
                                    * (double-update mode only -- see below) */

/* ── CPU1 utilization measurement ──────────────────────────────────────────
 * CPUTIMER2 is configured as a free-running 200 MHz counter (no interrupt).
 * ISR execution time is captured at entry/exit each call.  Averages over
 * 16 000 calls (1 s at 16 kHz) are written to the IPC telemetry struct.   */
static uint32_t s_cpu1_util_acc = 0UL;
static uint16_t s_util_count    = 0U;

__interrupt void ISR_EPWM1(void)
{

    GPIO_writePin(84U, 1U);
    uint32_t s_isr_t_start = CPUTimer_getTimerCount(CPUTIMER1_BASE);

    /* Step 1: Clear EPWM1 interrupt flag */
    EPWM_clearEventTriggerInterruptFlag(EPWM1_BASE);
    /* Step 1a: Refresh the ADC shadow from the latest conversion results. */
    ADC_UpdateShadowFromResults();
    ADC_AutoOffsetService();

    /* Step 2: Fast DC OV check (plain C -- was CLA; see Prot_CheckDcOvFast()) */
    Prot_CheckDcOvFast();

    /* Step 3: Rectifier + DC bus outer loop – run at Fsw. In single-update
     * mode the ISR already fires at 1×Fsw, so run every call; in double-
     * update mode the ISR fires at 2×Fsw, so divide by 2 (s_rect_div). */
    uint16_t run_rect_this_call;
    if(PWM_IsSingleUpdateMode())
    {
        s_rect_div = 0U;
        run_rect_this_call = 1U;
    }
    else
    {
        s_rect_div++;
        run_rect_this_call = (s_rect_div >= 2U) ? 1U : 0U;
        if(run_rect_this_call) { s_rect_div = 0U; }
    }
#if CPU1_ISR_WORST_CASE_PROFILE_ENABLE
    run_rect_this_call = 1U;
#endif
    if(run_rect_this_call)
    {
#if CPU1_ISR_WORST_CASE_PROFILE_ENABLE
        uint16_t rect_harm_enable_saved = g_rect.harm_enable;
        uint16_t bb_enabled_saved       = g_bb.enabled;

        g_rect.harm_enable = HARM_ENABLE_MASK_DEFAULT;
        Rectifier_VdcStep(&g_rect);
        /* AdaptiveStep runs BEFORE Step: it only computes harm_corr_r/y/b
         * (no longer writes mod_r/y/b directly), which Step adds into the
         * modulation before the PWM write -- see Rectifier_AdaptiveStep()'s
         * comment for why the old Step-then-AdaptiveStep order never let the
         * harmonic correction reach PWM. */
        Rectifier_AdaptiveStep(&g_rect);
        Rectifier_Step(&g_rect);
#else
        /* Run every Fsw tick regardless of g_rect.enabled -- matching ref's
         * run_control_loops(), which also runs unconditionally (isr.h's
         * runISR1(): the REC_PWM_ON==0/fault check only forces the EPWM
         * trip zone, never skips the control loop itself). Previously this
         * whole block was skipped while disabled, which froze mod_r/y/b at
         * whatever they were the instant a fault tripped -- including
         * values as high as RECT_DUTY_CLAMP (0.96) if the loop was
         * saturating right as the trip occurred. That stale value then
         * went live again the moment RECT_BLOCK/the hardware trip zone
         * cleared on re-enable, up to one full switching period before the
         * next Step() call could overwrite it with a fresh one -- a
         * plausible mechanism for hardware damage on fault reset.
         * Rectifier_VdcStep() already forces id_ref_A=0 and returns early
         * when !enabled (rectifier_ctrl.c); Rectifier_Step() now does the
         * same for iq_ref_A. With both references held at 0 and PWM output
         * physically blocked (RECT_BLOCK low + TZ forced, untouched by this
         * change), the loop continuously settles mod_r/y/b toward a safe
         * near-zero value throughout the disabled/fault period instead of
         * freezing it -- so by the time output is re-enabled, there is
         * nothing stale left to glitch. */
        Rectifier_VdcStep(&g_rect);   /* DC bus outer PI → id_ref_A       */
        /* Called unconditionally (not gated on harm_enable) so
         * harm_corr_r/y/b are correctly zeroed the same tick harmonics
         * get disabled -- Rectifier_AdaptiveStep() itself resets them to
         * 0 before its own harm_enable check. */
        Rectifier_AdaptiveStep(&g_rect);
        Rectifier_Step(&g_rect);
#endif
        /* Grid sensing/detection -- always runs, regardless of g_rect.enabled.
         * input_ok (set here) is what lets RECT_SEQ_WAIT_GRID (CPU2) ever
         * call Rectifier_Enable() in the first place; gating this behind
         * enabled would create a deadlock (see Rectifier_SenseGrid()'s
         * header comment, rectifier_ctrl.c). */
        Rectifier_SenseGrid(&g_rect);
        /* Buck-boost runs at Fsw alongside rectifier (same switching period).
         * Enable/disable goes only through the normal cmd_start_bb/cmd_stop_bb
         * and CPU2_SEQ_BATT_MODE paths now -- rect_sequencer.c reaches
         * RECT_SEQ_RUNNING in test mode too (it just bypasses some of the
         * grid-qualification gating to get there), so the autonomous
         * cmd_start_bb policy in sequencer.c already enables BB normally
         * without any test-mode-specific coupling here. Matches ref: its
         * TEST_MODE touches buck-boost in exactly one place, suppressing
         * Batt_Low_Trip (check_buck_boost_transition(), sm_rec.c:366-367) --
         * nothing about enable/disable. BuckBoost_Step()'s automatic
         * selector picks CHARGE/DISCHARGE every tick from the DC-bus
         * hysteresis, including the very first tick after enable (its
         * condition includes BB_MODE_IDLE). */
#if CPU1_ISR_WORST_CASE_PROFILE_ENABLE
        g_bb.enabled = 1U;
#endif
        BuckBoost_Step(&g_bb);
#if CPU1_ISR_WORST_CASE_PROFILE_ENABLE
        g_bb.enabled       = bb_enabled_saved;
        g_rect.harm_enable = rect_harm_enable_saved;
#endif
    }

    /* Step 3b: Parallel-unit bus sync poll – runs before Inverter_Step so
     * its locked/angle state is fresh for this tick's islanded PLL check. */
    ParallelSync_Update();

    /* Step 4: Inverter – runs at 2×Fsw every call                          */
#if CPU1_ISR_WORST_CASE_PROFILE_ENABLE
    {
        uint16_t inv_harm_enable_saved = g_inv.harm_enable;
        g_inv.harm_enable = HARM_ENABLE_MASK_DEFAULT;
        Inverter_Step(&g_inv);
        g_inv.harm_enable = inv_harm_enable_saved;
    }
#else
    if(g_inv.enabled)
    {
        Inverter_Step(&g_inv);
    }
#endif

    /* Step 5: DC midpoint balancer – at 2×Fsw                              */
#if CPU1_ISR_WORST_CASE_PROFILE_ENABLE
    {
        uint16_t dcbal_enabled_saved = g_dcbal.enabled;
        g_dcbal.enabled = 1U;
        DcBalancer_Step(&g_dcbal);
        g_dcbal.enabled = dcbal_enabled_saved;
    }
#else
    if(g_dcbal.enabled)
    {
        DcBalancer_Step(&g_dcbal);
    }
#endif

    /* Step 6: Bypass synchronisation phase-lock */
#if CPU1_ISR_WORST_CASE_PROFILE_ENABLE
    Inverter_BypassSyncStep(&g_inv);
#else
    if(g_inv.bypass_sync_req)
    {
        Inverter_BypassSyncStep(&g_inv);
    }
#endif

    /* Step 7: Slow DC OV check, inverter-only DC UV check, software OC confirm */
    Prot_CheckDcOvSlow();
    Prot_CheckInverterDcUv();
    Prot_CheckOcSoft();

#if BENCH_DISABLE_ALL_FAULTS
    /* Monitor the real controller-generated PWM.  The earlier deterministic
     * 50% compare override is intentionally no longer called. */
    PWM_BenchCaptureStatus();
#endif

    /* Step 7a: Temperature MUX scan -- one channel per call, pipelined (see
     * fan_ctrl.c). Cheap (a few GPIO writes + one ADC trigger/read + a 14-
     * point NTC lookup + IIR filter), same order of cost as the reference
     * design's equivalent at this same ISR rate -- small next to the 45 µs
     * budget below. */
    TempMux_ScanStep(&g_fan);

    /* Modbus-selectable DACA/DACC control diagnostics at the fast ISR rate. */
    DAC_DiagUpdate();

    /* Step 7b: Publish metering telemetry to CPU2 once per CPU1 ISR. */
    PublishCpu1TelemetryEachIsr();

    /* Step 8: Acknowledge PIE */
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP3);

    /* Step 9: Accumulate ISR execution cycles; publish util% every 1 s */
    s_cpu1_util_acc += s_isr_t_start - CPUTimer_getTimerCount(CPUTIMER1_BASE);
    s_util_count++;
    if((s_util_count >= 16000U)
#if CPU1_ISR_WORST_CASE_PROFILE_ENABLE
       || 1U
#endif
      )
    {
        uint32_t period = (uint32_t)EPWM_getTimeBasePeriod(EPWM1_BASE);
        /* The ISR's own available period is `period` ticks in double-
         * update mode (fires every half-cycle) but `2*period` ticks in
         * single-update mode (fires once per full switching cycle) --
         * without this, utilization would read ~2x worse than reality
         * above 10 kHz, defeating the one bench check that can confirm
         * real CPU headroom at the new high end of the Fsw range. */
        if(PWM_IsSingleUpdateMode()) { period *= 2UL; }
        if(period > 0UL)
        {
            uint32_t avg_isr = s_cpu1_util_acc / 16000UL;
            Cpu1ToCpu2Data.cpu1_isr_util_pct10 = (uint16_t)((avg_isr * 1000UL) / period);
            /* cla_util_pct10 left unwritten -- CLA unused for now (see
             * Prot_CheckDcOvFast()), so it always reads 0%. Field kept on
             * Cpu1ToCpu2_t/Modbus/HMI rather than removing the register. */
        }
        s_cpu1_util_acc = 0UL;
        s_util_count    = 0U;
    }

    GPIO_writePin(84U, 0U);
}

/*============================================================================
 * ISR_CPUTIMER2  –  1 ms task (CPUTIMER2 / CPU INT14)
 * Handles slow control, battery management, IPC, protection polling.
 * Budget: < 500 µs (leave room for background in main loop).
 *===========================================================================*/
__interrupt void ISR_CPUTIMER2(void)
{
    CPUTimer_clearOverflowFlag(CPUTIMER2_BASE);

    /* Allow the higher-priority EPWM control ISR to preempt this 1 ms ISR. */
    EINT;

    /* Step 1: DSAT polling and slow protection inputs (GPIO digital inputs)  */
    Prot_CheckDsat();
    Prot_CheckSlowInputs();   /* EPO, winding OT, fan fail (debounced, 1 ms) */

    /* Step 1b: Output and bypass voltage protection (every 1 ms)             */
    Prot_CheckOutputVoltage();
    Prot_CheckBypassVoltage();
    Prot_CheckRectifier();

    /* Bypass transfer/retransfer orchestration moved to CPU2 -- see
     * UPS_33_P65x_CPU2/source/bypass_sequencer.c. Only the per-ISR-tick
     * voltage-tracking ramp stays here, gated by CPU2's track_enable level. */
    Inverter_BypassTrackStep(&g_inv, Cpu2ToCpu1Data.track_enable);

    /* VFF/Q/grid-export power ref soft-start ramps -- moved out of
     * Inverter_Step() (ISR_EPWM1) since they're slow open-loop ramps that
     * don't need to run at switching frequency. */
    Inverter_RampStep(&g_inv);

    /* Step 2: Rectifier sequencer (contactor state machine) moved to CPU2
     * -- see UPS_33_P65x_CPU2/source/rect_sequencer.c. */

    /* Step 3a: Temperature MUX scan moved to ISR_EPWM1 (~16 kHz, pipelined --
     * matches UPS_Inv_P65x's readTempratureSignals()); full 16-channel scan
     * now completes in ~1 ms instead of the previous 32 ms. */

    /* Step 3b: Fan speed update – every FAN_UPDATE_MS (100 ms).
     * Populate iout_max_A from the ADC shadow before calling UpdateDuty.        */
    g_fan.update_tick++;
    if(g_fan.update_tick >= (uint16_t)FAN_UPDATE_MS)
    {
        g_fan.update_tick = 0U;
        /* Max output phase current (A) – use largest of the three phases        */
        float iu = g_adc_shadow.iout_u_A;
        float iv = g_adc_shadow.iout_v_A;
        float iw = g_adc_shadow.iout_w_A;
        if(iu < 0.0f) { iu = -iu; }
        if(iv < 0.0f) { iv = -iv; }
        if(iw < 0.0f) { iw = -iw; }
        g_fan.iout_max_A = (iu > iv) ? ((iu > iw) ? iu : iw)
                                      : ((iv > iw) ? iv : iw);
        FanCtrl_UpdateDuty(&g_fan);
        /* 100 ms slow protection checks (OT, OL, earth fault) */
        Prot_CheckOvertemp();
        Prot_CheckOverload();
        Prot_CheckRectifierSlow();
        Prot_CheckDcEarth();    /* D6: DC earth fault monitor (framework stub) */
    }

    /* Step 4: CBC trip count monitoring, routed to the owning stage. */
    Prot_CheckCbcExcessive();

    if(s_cpu2_hb_miss_ms < 0xFFFFU)
    {
        s_cpu2_hb_miss_ms++;
    }

   
    /* Step 5: Receive commands from CPU2 */
    if(IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_COMMAND))
    {
        IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_COMMAND);
        ApplyCpu2CommandUpdate();
    }
    if(IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_SEQ_STATE))
    {
        IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_SEQ_STATE);
        ApplyCpu2StageState(Cpu2ToCpu1Data.seq_state);
        if(Cpu2ToCpu1Data.bypass_sync_request)
        {
            Inverter_RequestBypassSync(&g_inv);
        }
    }
    if(IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_HEARTBEAT))
    {
        IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_HEARTBEAT);
        s_cpu2_hb_miss_ms = 0U;
    }
    if(IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_ESTOP))
    {
        IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_ESTOP);
        Prot_TripAll(0UL, 0UL);
    }

    /* Advanced parameter update: PI gains, thresholds, DSAT disable, UV/OV levels */
    if(IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE))
    {
        IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);
        Prot_UpdateAdvParams(&Cpu2ToCpu1Data);
        Inverter_ApplyParams(&g_inv, &Cpu2ToCpu1Data);
        Rectifier_ApplyParams(&g_rect, &Cpu2ToCpu1Data);
        BuckBoost_ApplyParams(&g_bb, &Cpu2ToCpu1Data);
        if(!g_rect.enabled && !g_inv.enabled && !g_bb.enabled && !g_dcbal.enabled)
        {
            uint32_t rect_sw_freq_hz = 0U;

            /* Switching-frequency changes require a control-supply reset:
             * apply the stored value at most once per power-cycle. Any
             * later write to rect_sw_freq_hz over Modbus is still saved
             * (existing FRAM path) for the next boot, just not applied now. */
#if CPU1_ISR_WORST_CASE_PROFILE_ENABLE
            if(!s_rect_sw_freq_applied)
            {
                rect_sw_freq_hz = (uint32_t)SW_FREQ_DEFAULT_HZ;
                s_rect_sw_freq_applied = 1U;
            }
#else
            if(!s_rect_sw_freq_applied &&
               (Cpu2ToCpu1Data.rect_sw_freq_hz >= (float)SW_FREQ_MIN_HZ) &&
               (Cpu2ToCpu1Data.rect_sw_freq_hz <= (float)SW_FREQ_MAX_HZ))
            {
                rect_sw_freq_hz = (uint32_t)Cpu2ToCpu1Data.rect_sw_freq_hz;
                s_rect_sw_freq_applied = 1U;
            }
#endif
            /* Dead-band is intentionally NOT taken from
             * Cpu2ToCpu1Data.rect_dead_band_ns here -- ref has no runtime-
             * adjustable dead-time on either board (UPS_Rect_P65x's and
             * UPS_Inv_P65x's own HAL_updatePWMDeadBand() helpers exist but
             * are never called in ref's own source; dead-time is a fixed
             * compile-time constant, EPWM_ConfigPowerLeg()'s dt_rect/dt_inv
             * argument, same as DEADTIME_RECTIFIER_NS here). Pass 0 so
             * PWM_SetRectifierTiming() only ever re-applies the switching
             * frequency, never touches the dead-band registers -- matching
             * the inverter side, which has no such path at all. */
            if(rect_sw_freq_hz != 0U)
            {
                PWM_SetRectifierTiming(rect_sw_freq_hz, 0U);
                /* Each control loop's PI ki was set once at boot,
                 * correct only for the compiled default Fsw -- rescale
                 * now that the period registers reflect the real one.
                 * See each *_RescaleGains()'s own header comment. */
                Rectifier_RescaleGains(&g_rect);
                Inverter_RescaleGains(&g_inv);
                BuckBoost_RescaleGains(&g_bb);
                DcBalancer_RescaleGains(&g_dcbal);
            }
        }
    }

    /* Inverter TEST_MODE=1 is an explicit forced-start level request. The
     * CPU2 state transition and cmd_start_inverter are edge-triggered IPC
     * events; either can arrive while a preceding parameter update is still
     * clearing an old local fault. Retry here once per millisecond so
     * SEQ_INV_STARTING cannot remain stuck with g_inv.enabled == 0. Real
     * inverter-local faults still block the retry. */
    if((g_inv.test_mode == 1U) && !g_inv.enabled &&
       ((g_cpu1_fault_flags & CPU1_FAULT_INV_LOCAL_MASK) == 0UL) &&
       ((g_cpu1_fault_flags_ext & CPU1_FAULT2_WOUND_OT_INV) == 0UL))
    {
        Inverter_Enable(&g_inv);
    }

    /* Keep this level command synchronized independently of the parameter-
     * update edge. It is safety-significant for both Rectifier_Step() and
     * BuckBoost_Step() (the latter's bench battery-UV bypass), and CPU2 owns
     * the authoritative Modbus/FRAM value in the shared command image. */
    g_rect.test_mode = Cpu2ToCpu1Data.rect_test_mode;

    /* No BB enable/disable coupling to rect test_mode here -- see the
     * matching comment in ISR_EPWM1 above. Ref's TEST_MODE touches buck-
     * boost in exactly one place (Batt_Low_Trip suppression, already in
     * BuckBoost_Step()'s UV check); it has no enable/disable coupling of
     * its own either.
     *
     * bb_buck_test_mode is different by explicit request: in this mode
     * BB must be enabled directly, without waiting on cmd_start_bb or any
     * sequencer/rectifier state (unlike rect test_mode above, which only
     * ever relied on the existing normal enable path). All BB-local
     * hardware protection stays authoritative -- only the sequencing
     * dependency is bypassed, same principle as the earlier
     * g_rectseq.state isolation fix in sequencer.c. */
    if((Cpu2ToCpu1Data.bb_buck_test_mode == 1U) && !g_bb.enabled &&
       ((g_cpu1_fault_flags & CPU1_FAULT_BB_LOCAL_MASK) == 0UL) &&
       ((g_cpu1_fault_flags_ext & CPU1_FAULT2_BB_LOCAL_MASK) == 0UL))
    {
        BuckBoost_Enable(&g_bb);
    }

#if BENCH_DISABLE_ALL_FAULTS
    /* Full all-fault bench build: keep the rectifier test-mode override too.
     * Unlike inverter TEST_MODE=1 above, this path bypasses every protection
     * and must remain compile-time guarded. */
    if((g_rect.test_mode == 1U) && !g_rect.enabled)
    {
        Rectifier_Enable(&g_rect);
    }
#endif

    /* No single-CPU reference exists for this timeout (CPU1<->CPU2 comms
     * is new to this dual-CPU port). 200 ms was needlessly tight against a
     * 10 ms heartbeat cadence -- a brief scheduling/debug-halt blip could
     * trip it, and once tripped it's deliberately sticky (see below), so a
     * short transient became a hard stop. IPC_WATCHDOG_TIMEOUT_MS (3 s) was
     * already defined for exactly this purpose but never wired up. */
#if !BENCH_DISABLE_ALL_WATCHDOGS
    if(s_cpu2_hb_miss_ms > IPC_WATCHDOG_TIMEOUT_MS)
    {
        Prot_TripAll(CPU1_FAULT_CPU2_COMMS_LOSS, 0UL);
        s_cpu2_hb_miss_ms = IPC_WATCHDOG_TIMEOUT_MS;

        /* CPU2 is unreachable and can no longer drive the contactor/STSW
         * GPIOs it owns (85/86 rectifier SS+main, transferred in
         * gpio_setup_cpu2.c; 34/17/48 output/bypass STSW stay CPU1-owned
         * until Phase 2's bypass-transfer port). Reclaim and force them
         * open once, so this property holds regardless of which core
         * failed. Deliberately not undone on comms recovery -- once
         * tripped, a controlled restart/handshake is required, same as
         * any other latched fault. */
        if(!s_cpu2_dead_contactors_reclaimed)
        {
            s_cpu2_dead_contactors_reclaimed = 1U;

#if !DISABLE_CPU1_RECT_CONTACTOR_RECLAIM
            GPIO_setControllerCore(RECT_SS_CON_GPIO,   GPIO_CORE_CPU1);
            GPIO_setControllerCore(RECT_MAIN_CON_GPIO, GPIO_CORE_CPU1);
            GPIO_writePin(RECT_SS_CON_GPIO,   1U);   /* Open (active-low) */
            GPIO_writePin(RECT_MAIN_CON_GPIO, 1U);   /* Open (active-low) */
#endif
        }
    }
#endif
    s_cpu1_to_cpu2_hb_divider++;
    if(s_cpu1_to_cpu2_hb_divider >= 10U)
    {
        s_cpu1_to_cpu2_hb_divider = 0U;
        IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU1_HEARTBEAT);
    }

}

/*============================================================================
 * HELPER: Copy flash sections to RAM at startup
 *===========================================================================*/
static void CopyRamfuncs(void)
{
    memcpy((void *)&RamfuncsRunStart,
           (const void *)&RamfuncsLoadStart,
           (size_t)&RamfuncsLoadSize);
}

/*============================================================================
 * HELPER: Assign CPU2 Flash banks and DxRAM from CPU1
 *
 * Must be called from CPU1 before CPU2's flash can be accessed by the
 * debugger or by CPU2 itself. TI's F28P65x dual-core examples use
 * FLASH_BANK3/4 for CPU2, with DxRAM D2-D5 assigned to CPU2.
 *===========================================================================*/
static void SetupCpu2Resources(void)
{
    EALLOW;
    /* Flash Banks 3 and 4 (0x0E0000 / 0x100000) -> CPU2 */
    SysCtl_allocateFlashBank(SYSCTL_FLASH_BANK3, SYSCTL_CPUSEL_CPU2);
    SysCtl_allocateFlashBank(SYSCTL_FLASH_BANK4, SYSCTL_CPUSEL_CPU2);
    /* DxRAM D2–D5 → CPU2 (D0/D1 are CPU1-only) */
    SysCtl_allocateDxRAM(SYSCTL_D2RAM, SYSCTL_CPUSEL_CPU2);
    SysCtl_allocateDxRAM(SYSCTL_D3RAM, SYSCTL_CPUSEL_CPU2);
    SysCtl_allocateDxRAM(SYSCTL_D4RAM, SYSCTL_CPUSEL_CPU2);
    SysCtl_allocateDxRAM(SYSCTL_D5RAM, SYSCTL_CPUSEL_CPU2);
    EDIS;
}

/*============================================================================
 * HELPER: Release CPU2 from reset using the TI boot flow
 *
 * CPU2 is held in reset after any device reset. After CPU1 has initialized
 * clocks and assigned ownership of the CPU2 flash/RAM resources, CPU1 must
 * explicitly boot CPU2. Flash builds boot from CPU2 flash bank 3, while RAM
 * debug builds boot from M0 RAM as in the TI dual-core examples.
 *===========================================================================*/
static void BootCpu2(void)
{
#ifdef __TI_COMPILER_VERSION__
#ifdef _FLASH
    IPC_setBootMode(IPC_CPU1_L_CPU2_R, BOOT_KEY | BOOTMODE_BOOT_TO_FLASH_BANK3_SECTOR0);
#else
    IPC_setBootMode(IPC_CPU1_L_CPU2_R, BOOT_KEY | BOOTMODE_BOOT_TO_M0RAM);
#endif
    IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R, IPC_FLAG0);
    SysCtl_controlCPU2Reset(SYSCTL_CORE_DEACTIVE);
    while(SysCtl_isCPU2Reset() == 0x1U) {}
#endif
}

/*============================================================================
 * HELPER: IPC boot handshake with CPU2
 *
 * Waits up to ~25 ms (at 200 MHz) for CPU2 to signal ready.  The timeout
 * prevents CPU1 from blocking forever when CPU2 is not running (e.g. during
 * a debug session where only CPU1 is loaded).
 *===========================================================================*/
static uint16_t IPC_BootHandshake(void)
{
    uint32_t timeout = 5000000UL;
    uint16_t cpu2_ready;
    /* Signal CPU1 is initialised, wait for CPU2 ready */
    IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_BOOT_HANDSHAKE);
    while(!IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_BOOT_HANDSHAKE) &&
          (--timeout != 0UL)) {}
    cpu2_ready = IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_BOOT_HANDSHAKE) ? 1U : 0U;
    if(cpu2_ready)
    {
        IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_BOOT_HANDSHAKE);

        /* CPU2 boot also uses IPC flag 0.  Start application telemetry from
         * a known clear state so the first publish creates a fresh CIPC0
         * interrupt edge instead of rewriting a stale boot flag. */
        IPC_clearFlagLtoR(IPC_CPU1_L_CPU2_R_BASE,
                          IPC_FLAG_CPU1_TELEMETRY);
    }
    return cpu2_ready;
}

/*============================================================================
 * HELPER: Wait for CPU2's post-boot parameter publish and apply it
 *
 * CPU2 runs FRAM_LoadParams()/PublishCpu2ParamsFromModbus() and raises
 * IPC_FLAG_CPU2_PARAM_UPDATE before it ever acks the boot handshake (see
 * main_cpu2.c main()), so by the time IPC_BootHandshake() above returns
 * ready, CPU2's real FRAM-sourced values are already sitting in
 * Cpu2ToCpu1Data. Without this wait, CPU1 would run on *_Init()'s compiled
 * defaults for however long it takes the periodic EPWM ISR to service that
 * same flag after EINT -- small, but not the deterministic "FRAM values in
 * before init completes" guarantee needed here. Bounded the same way as
 * IPC_BootHandshake() so a CPU2-absent debug session still falls through to
 * the compiled defaults instead of hanging.
 *===========================================================================*/
static void IPC_ApplyCpu2BootParams(void)
{
    uint32_t timeout = 5000000UL;
    while(!IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE) &&
          (--timeout != 0UL)) {}
    if(IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE))
    {
        IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);
        Prot_UpdateAdvParams(&Cpu2ToCpu1Data);
        Inverter_ApplyParams(&g_inv, &Cpu2ToCpu1Data);
        Rectifier_ApplyParams(&g_rect, &Cpu2ToCpu1Data);
        BuckBoost_ApplyParams(&g_bb, &Cpu2ToCpu1Data);
    }
}

/*============================================================================
 * HELPER: Register all ISRs into PIE vector table
 *===========================================================================*/
static void ISR_Register(void)
{
    Interrupt_register(INT_ILLEGAL, &UPS_illegalISR);
    Interrupt_enable(INT_ILLEGAL);

    /* NMI: non-maskable, no Interrupt_enable() needed. */
    Interrupt_register(INT_NMI, &UPS_nmiISR);

    /* EPWM1 interrupt: PIE group 3, channel 1 (fires at 2×Fsw via ETINTMIX) */
    Interrupt_register(INT_EPWM1, &ISR_EPWM1);
    Interrupt_enable(INT_EPWM1);

    /* CPUTIMER2 / CPU INT14: lowest-priority 1 ms scheduler. */
    Interrupt_register(INT_TIMER2, &ISR_CPUTIMER2);
    Interrupt_enable(INT_TIMER2);

}

/*============================================================================
 * HELPER: CPUTIMER1/2 initialisation
 *===========================================================================*/
static void TimerSetup(void)
{
    /* CPUTIMER1 – free-running 200 MHz counter for ISR/CLA utilization       */
    CPUTimer_stopTimer(CPUTIMER1_BASE);
    CPUTimer_setPeriod(CPUTIMER1_BASE, 0xFFFFFFFFUL);
    CPUTimer_setPreScaler(CPUTIMER1_BASE, 0U);
    CPUTimer_reloadTimerCounter(CPUTIMER1_BASE);
    /* No interrupt — used as a read-only cycle counter                        */
    CPUTimer_startTimer(CPUTIMER1_BASE);

    /* CPUTIMER2 / CPU INT14 – low-priority 1 ms task. */
    CPUTimer_stopTimer(CPUTIMER2_BASE);
    CPUTimer_setPeriod(CPUTIMER2_BASE, CPUTIMER2_PERIOD_CNT);
    CPUTimer_setPreScaler(CPUTIMER2_BASE, 0U);
    CPUTimer_reloadTimerCounter(CPUTIMER2_BASE);
    CPUTimer_clearOverflowFlag(CPUTIMER2_BASE);
    CPUTimer_enableInterrupt(CPUTIMER2_BASE);
    CPUTimer_startTimer(CPUTIMER2_BASE);
}

/*============================================================================
 * main()
 *===========================================================================*/
int main(void)
{
    /* -----------------------------------------------------------------------
     * 0. Mask NMI and clear all NMI flags before anything else.
     *    Matches the pattern used in AHF_P65x/device.c.
     *
     *    On a CPU-only reset (CCS debugger reload) NMICFG.NMIE is NOT cleared
     *    by the reset, so a stale flag (e.g. CPU2WDRSN from CPU2 Boot ROM
     *    watchdog) left over from the previous run immediately re-fires NMI as
     *    soon as the new run begins.  Disabling NMIE here prevents any NMI
     *    source from reaching the CPU while peripherals are being initialised.
     *    Flags are cleared again after ISR_Register() installs our handler,
     *    then NMIE is restored.
     * -------------------------------------------------------------------- */
    EALLOW;
    HWREGH(NMI_BASE + NMI_O_CFG)    = 0U;       /* NMIE = 0: mask all NMIs */
    HWREGH(NMI_BASE + NMI_O_FLGCLR) = 0xFFFFU;  /* clear all NMI sources   */
    EDIS;

    /* -----------------------------------------------------------------------
     * 1. Device initialisation (PLL, watchdog disable, clock enables)
     * -------------------------------------------------------------------- */
    Device_init();
    Device_initGPIO();

    /* -----------------------------------------------------------------------
     * 1.5 Assign CPU2 resources (Flash Banks 2-3, DxRAM D2-D5)
     *     Must be done by CPU1 before CPU2's flash can be programmed or
     *     accessed.  Called immediately after Device_init() so the JTAG
     *     debugger sees the correct bank ownership when it loads CPU2.out.
     * -------------------------------------------------------------------- */
    SetupCpu2Resources();

    /* -----------------------------------------------------------------------
     * 2. Copy hot-path code from flash to RAM
     * -------------------------------------------------------------------- */
    CopyRamfuncs();

    /* -----------------------------------------------------------------------
     * 3. Initialise PIE and install default ISR for unregistered vectors
     * -------------------------------------------------------------------- */
    Interrupt_initModule();
    Interrupt_initVectorTable();
    UPS_InstallDefaultVectorCatch();

    /* -----------------------------------------------------------------------
     * 5. GPIO configuration (mux, direction, pull-ups)
     * -------------------------------------------------------------------- */
    GPIO_Setup();
    GPIO_Setup_CPU2();
    /* -----------------------------------------------------------------------
     * 6. ADC and CMPSS setup (all SOCs and trip thresholds)
     * -------------------------------------------------------------------- */
    ADC_Setup();
    DAC_DiagSetup();
    CMPSS_Setup();

    /* -----------------------------------------------------------------------
     * 7. PWM setup (all EPWM modules, dead-time, trip zones)
     *    PWMs are initialised but outputs held in safe state until sequencer
     *    commands enable.
     * -------------------------------------------------------------------- */
    PWM_Setup();

    /* -----------------------------------------------------------------------
     * 7b. Parallel-unit bus sync (GPIO35/41 low-freq, GPIO103 carrier-monitor)
     * -------------------------------------------------------------------- */
    ParallelSync_Setup();

    /* -----------------------------------------------------------------------
     * 8. Control object initialisation
     * -------------------------------------------------------------------- */
    memset(&g_rect,  0, sizeof(g_rect));
    memset(&g_inv,   0, sizeof(g_inv));
    memset(&g_bb,    0, sizeof(g_bb));
    memset(&g_dcbal, 0, sizeof(g_dcbal));
    /* g_fan is initialised by FanCtrl_Init (not memset) – it sets GPIO MUX   */

    Rectifier_Init(&g_rect, DC_BUS_DEFAULT_REF_V);
    Inverter_Init(&g_inv, GRID_VOLTAGE_PEAK_V, GRID_FREQ_NOM_HZ);
    BuckBoost_Init(&g_bb);
    DcBalancer_Init(&g_dcbal);
    FanCtrl_Init(&g_fan);   /* Sets MUX GPIOs to ch0, starts fan at 25% duty  */
    Prot_Init();
    /* RectSeq_Init() moved to CPU2 (rect_sequencer.c there) -- contactors
     * 85/86 are CPU2-owned now and that side initializes them open. */

    /* -----------------------------------------------------------------------
     * 9. CLA not used for now (fast DC-OV and watchdog moved to plain CPU1
     *    code -- see Prot_CheckDcOvFast(), protection_cpu1.c). CLA usage to
     *    be decided later; cla_tasks.cla/cla_shared.h are left in the
     *    project, unreferenced.
     * -------------------------------------------------------------------- */

    /* -----------------------------------------------------------------------
     * 10. IPC message RAM init
     * -------------------------------------------------------------------- */
    memset((void *)&Cpu1ToCpu2Data, 0, sizeof(Cpu1ToCpu2Data));
    /* CPU2TOCPU1RAM must also be zeroed by CPU1 on startup.
     * Until CPU2 runs, this RAM has indeterminate ECC bits; reading it
     * (e.g. in ADC_UpdateShadowFromResults) causes a RAMUNCERR NMI.
     * CPU1 writing zeros initialises the ECC.  When CPU2 starts it will
     * overwrite this with real data before CPU1 acts on the values. */
    memset((void *)&Cpu2ToCpu1Data, 0, sizeof(Cpu2ToCpu1Data));

    /* -----------------------------------------------------------------------
     * 11. Register ISRs and enable timers
     * -------------------------------------------------------------------- */
    /* Install all ISR vectors, then clear any NMI flags accumulated during
     * init (CPU2WDRSN, DCC, BGCRC, etc.) and re-enable the NMI module.
     * Our UPS_nmiISR is now in the vector table so runtime events are safe. */
    ISR_Register();

    EALLOW;
    HWREGH(NMI_BASE + NMI_O_FLGCLR) = 0xFFFFU;       /* clear accumulated flags */
    HWREGH(NMI_BASE + NMI_O_CFG)    = NMI_CFG_NMIE;  /* NMIE = 1: re-enable     */
    EDIS;

    TimerSetup();

    /* -----------------------------------------------------------------------
     * 12. Release CPU2 only after CPU1 local bring-up is complete, then wait
     *     for the IPC boot handshake.
     * -------------------------------------------------------------------- */
    BootCpu2();
    if(IPC_BootHandshake())
    {
        /* Block here until CPU2's real FRAM-sourced parameters are applied
         * to g_rect/g_inv/g_bb -- init is not complete until this has
         * happened, so no control tick ever runs on *_Init()'s compiled
         * defaults when real tuning exists in FRAM. If CPU2 is absent
         * (timeout), the compiled defaults from step 8 remain in effect. */
        IPC_ApplyCpu2BootParams();
    }

    /* -----------------------------------------------------------------------
     * 13. Enable global interrupts
     * -------------------------------------------------------------------- */
    EINT;
    ERTM;

    /* -----------------------------------------------------------------------
     * 14. Background loop
     *     All time-critical work is in ISRs. The background loop handles:
     *       - Watchdog service
     *       - Non-real-time diagnostics
     *       - Temperature MUX cycling (results used in ISR_CPUTIMER0)
     * -------------------------------------------------------------------- */
    for(;;)
    {
        /* TODO: cycle temperature MUX GPIO92/82/88/94 and read ADCB11      */
        /* TODO: background FRAM parameter save trigger                      */
        /* TODO: CCS live-watch variables update                             */
    }

#pragma diag_suppress 112
    return 0;   /* unreachable – required by C99 for non-void main */
#pragma diag_default 112
}



