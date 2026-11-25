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
 *  CPU ISR_CPUTIMER0  (1 ms)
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
extern uint16_t Cla1ProgLoadStart;
extern uint16_t Cla1ProgLoadSize;
extern uint16_t Cla1ProgRunStart;
extern uint16_t Cla1ConstLoadStart;
extern uint16_t Cla1ConstLoadSize;
extern uint16_t Cla1ConstRunStart;

/*============================================================================
 * CLA TASK ENTRY POINTS  (defined in cla_tasks.cla)
 *===========================================================================*/
extern void Cla1Task1(void);
extern void Cla1Task8(void);

/*============================================================================
 * ISR RAMFUNC PRAGMAS  (hot-path code runs from RAMD0)
 * Only ISR_EPWM1 needs RAM execution – it fires at 2×Fsw (16kHz) and every
 * microsecond of latency matters for the control loop.
 * ISR_CPUTIMER0 runs at 1ms; flash execution is adequate and avoids the ITRAP
 * caused by RAMD0 being zeroed at the second .TI.ramfunc occupant's address.
 *===========================================================================*/
#pragma CODE_SECTION(ISR_EPWM1,      ".TI.ramfunc")

/*============================================================================
 * MESSAGE-RAM STRUCTURES  (shared with CLA / CPU2)
 *===========================================================================*/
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

#pragma DATA_SECTION(g_stsw,   ".prot_data")
StaticSwitchCtrl_t g_stsw;

#pragma DATA_SECTION(g_fan,    ".fan_data")
FanCtrl_t g_fan;

#pragma DATA_SECTION(g_rectseq, ".rect_ctrl")
RectSeqCtrl_t g_rectseq;

/*============================================================================
 * SHARED FAULT / PROTECTION GLOBALS
 *===========================================================================*/
volatile uint32_t g_cpu1_fault_flags   = 0UL;
volatile uint32_t g_cpu1_fault_flags_ext = 0UL;
volatile uint16_t g_cbc_trip_count     = 0U;
volatile uint16_t g_dc_ov_slow_count   = 0U;

#pragma DATA_SECTION(g_cpu1_fault_pievect, ".prot_data")
#pragma DATA_SECTION(g_cpu1_fault_vectid,  ".prot_data")
volatile uint16_t g_cpu1_fault_pievect = 0U;
volatile uint16_t g_cpu1_fault_vectid  = 0U;

/* Set CPU1_MONITOR_TEST_BITS_ENABLE to 1 only for UPS Monitor display checks.
 * The fixed patterns are published to CPU2 Modbus without forcing a real trip. */
#define CPU1_MONITOR_TEST_BITS_ENABLE   0U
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

static uint16_t s_cpu1_to_cpu2_hb_divider = 0U;
static uint16_t s_cpu2_hb_miss_ms         = 0U;

static uint16_t BypassStswIsOn(void)
{
    return (GPIO_readPin(16U) != 0U) ? 1U : 0U;
}

static uint16_t OutputContactorIsOn(void)
{
    return (GPIO_readPin(33U) != 0U) ? 1U : 0U;
}

static void SetBypassStsw(uint16_t on)
{
    GPIO_writePin(17U, on ? 1U : 0U);
    GPIO_writePin(48U, on ? 1U : 0U);
    g_stsw.bypass_cmd = on ? 1U : 0U;
    g_stsw.gpio_cmd   = on ? 1U : 0U;
    g_stsw.state      = on ? STSW_STATE_CLOSED : STSW_STATE_OPEN;
}

static void SetOutputContactor(uint16_t on)
{
    GPIO_writePin(34U, on ? 1U : 0U);
    g_stsw.output_cmd = on ? 1U : 0U;
}

static float AbsF32(float x)
{
    return (x < 0.0f) ? -x : x;
}

static float Max3F32(float a, float b, float c)
{
    return (a > b) ? ((a > c) ? a : c) : ((b > c) ? b : c);
}

static void BypassTransferStep(void)
{
    /* test_mode==3: grid-tied power export -- there's no "load" to protect
     * via bypass fallback while exporting, so skip transfer/retransfer
     * logic entirely (ref UPS_Inv_P65x's `if(TEST_MODE != 3)
     * check_bypass_transfer_retransfer();`). */
    if(g_inv.test_mode == 3U) { return; }

    uint16_t bypass_healthy;
    uint16_t inverter_running;
    uint16_t transfer_request;
    uint16_t release_request;
    uint16_t output_ok;
    float du;
    float dv;
    float dw;
    float max_diff;
    float track_step_V = 0.5f;
    float track_limit_V = 0.10f * g_inv.vout_ref_amp_V;

    /* A5: use IIR-filtered per-phase voltage differences from Inverter_BypassSyncStep
     * (α=0.98, ~25 ms TC) rather than raw decaying-peak deltas.                */
    du = g_inv.sync_filt_diff_u_V;
    dv = g_inv.sync_filt_diff_v_V;
    dw = g_inv.sync_filt_diff_w_V;
    max_diff = Max3F32(du, dv, dw);

    g_stsw.sync_error_V   = max_diff;
    g_stsw.sync_error_rad = g_inv.sync_error_rad;

    bypass_healthy = ((Cpu1ToCpu2Data.status_flags & CPU1_STATUS_BYP_ON) != 0UL) &&
                     ((Cpu1ToCpu2Data.status_flags & CPU1_STATUS_BYP_UV) == 0UL) &&
                     ((Cpu1ToCpu2Data.status_flags & CPU1_STATUS_BYP_OV) == 0UL) &&
                     ((g_cpu1_fault_flags & CPU1_FAULT_STSW_OT) == 0UL) &&
                     ((g_cpu1_fault_flags & CPU1_FAULT_EPO) == 0UL);

    output_ok = ((Cpu1ToCpu2Data.status_flags & CPU1_STATUS_OUT_UV) == 0UL) &&
                ((Cpu1ToCpu2Data.status_flags & CPU1_STATUS_OUT_OV) == 0UL);

    inverter_running = g_inv.enabled && output_ok &&
                       ((g_cpu1_fault_flags & (CPU1_FAULT_INV_OC |
                                               CPU1_FAULT_INV_OL |
                                               CPU1_FAULT_INV_OT)) == 0UL);

    transfer_request = inverter_running && bypass_healthy &&
                       (((Cpu2SeqState_t)Cpu2ToCpu1Data.seq_state == CPU2_SEQ_XFER_TO_BYP) ||
                        ((Cpu2SeqState_t)Cpu2ToCpu1Data.seq_state == CPU2_SEQ_BYPASS) ||
                        (Cpu2ToCpu1Data.cmd_close_stsw != 0U) ||
                        ((Cpu1ToCpu2Data.status_flags & CPU1_STATUS_INV_OL_ALARM) != 0UL));

    release_request = (((Cpu2SeqState_t)Cpu2ToCpu1Data.seq_state == CPU2_SEQ_XFER_TO_INV) ||
                       ((Cpu2SeqState_t)Cpu2ToCpu1Data.seq_state == CPU2_SEQ_NORMAL) ||
                       (Cpu2ToCpu1Data.cmd_open_stsw != 0U));

    if((g_cpu1_fault_flags & (CPU1_FAULT_INV_OC | CPU1_FAULT_INV_OL | CPU1_FAULT_INV_OT)) != 0UL)
    {
        g_stsw.bypass_state = BYPASS_STATE_IDLE;
        g_stsw.hold_reason = BYPASS_HOLD_NONE;
        g_stsw.bypass_held = 0U;
        g_stsw.track_enable = 0U;
        g_stsw.transfer_count_ms = 0U;
        g_stsw.retransfer_count_ms = 0U;
        g_stsw.overlap_ms = 0U;
        g_stsw.wait_bus_count_ms = 0U;
        g_inv.bypass_vtrack_V = 0.0f;
        g_inv.bypass_sync_req = 0U;
        if(bypass_healthy)
        {
            SetBypassStsw(1U);
            SetOutputContactor(0U);
        }
        else
        {
            SetBypassStsw(0U);
        }
        return;
    }

    if(!bypass_healthy)
    {
        g_stsw.bypass_state = BYPASS_STATE_IDLE;
        g_stsw.hold_reason = BYPASS_HOLD_NONE;
        g_stsw.bypass_held = 0U;
        g_stsw.track_enable = 0U;
        g_stsw.transfer_count_ms = 0U;
        g_stsw.retransfer_count_ms = 0U;
        g_stsw.overlap_ms = 0U;
        g_stsw.wait_bus_count_ms = 0U;
        g_inv.bypass_vtrack_V = 0.0f;
        g_inv.bypass_sync_req = 0U;
        SetBypassStsw(0U);
        return;
    }

    if(g_stsw.track_enable)
    {
        float signed_diff = ((g_inv.vout_peak_u_V - g_inv.vbyp_peak_r_V) +
                             (g_inv.vout_peak_v_V - g_inv.vbyp_peak_y_V) +
                             (g_inv.vout_peak_w_V - g_inv.vbyp_peak_b_V)) / 3.0f;
        if(signed_diff < 0.0f)
        {
            g_inv.bypass_vtrack_V += track_step_V;
        }
        else
        {
            g_inv.bypass_vtrack_V -= track_step_V;
        }
        if(g_inv.bypass_vtrack_V > track_limit_V)  { g_inv.bypass_vtrack_V = track_limit_V; }
        if(g_inv.bypass_vtrack_V < -track_limit_V) { g_inv.bypass_vtrack_V = -track_limit_V; }
    }
    else
    {
        if(g_inv.bypass_vtrack_V > track_step_V)         { g_inv.bypass_vtrack_V -= track_step_V; }
        else if(g_inv.bypass_vtrack_V < -track_step_V)   { g_inv.bypass_vtrack_V += track_step_V; }
        else                                             { g_inv.bypass_vtrack_V = 0.0f; }
    }

    if(g_inv.bypass_synced && (max_diff <= g_inv.retransfer_v_diff_V))
    {
        if(g_stsw.transfer_count_ms < 0xFFFFU)   { g_stsw.transfer_count_ms++; }
        if(g_stsw.retransfer_count_ms < 0xFFFFU) { g_stsw.retransfer_count_ms++; }
    }
    else
    {
        g_stsw.transfer_count_ms = 0U;
        g_stsw.retransfer_count_ms = 0U;
    }

    switch(g_stsw.bypass_state)
    {
        case BYPASS_STATE_IDLE:
            g_stsw.track_enable = 0U;
            g_stsw.overlap_ms = 0U;
            if(transfer_request)
            {
                g_stsw.bypass_state = BYPASS_STATE_TRANSFER_TRACK;
                g_stsw.transfer_count_ms = 0U;
                Inverter_RequestBypassSync(&g_inv);
            }
            else if(BypassStswIsOn() && inverter_running && release_request &&
                    !g_inv.bypass_phase_reversed)
            {
                g_stsw.bypass_state = BYPASS_STATE_RETRANSFER_TRACK;
                g_stsw.retransfer_count_ms = 0U;
                Inverter_RequestBypassSync(&g_inv);
            }
            else if(!BypassStswIsOn() && inverter_running && !OutputContactorIsOn())
            {
                SetOutputContactor(1U);
            }
            break;

        case BYPASS_STATE_TRANSFER_TRACK:
            g_stsw.track_enable = 1U;
            g_inv.bypass_sync_req = 1U;
            if(!transfer_request)
            {
                g_stsw.track_enable = 0U;
                g_stsw.bypass_state = BYPASS_STATE_IDLE;
                break;
            }
            if(g_inv.bypass_synced && (max_diff <= g_inv.retransfer_v_diff_V) &&
               (g_stsw.transfer_count_ms >= g_inv.transfer_delay_ms))
            {
                /* A7: command bypass STSW then wait for wired-AND bus to confirm
                 * all parallel units are ready before opening output contactor. */
                SetBypassStsw(1U);
                g_stsw.track_enable = 0U;
                g_stsw.wait_bus_count_ms = 0U;
                g_stsw.bypass_state = BYPASS_STATE_TRANSFER_WAIT_BUS;
            }
            break;

        case BYPASS_STATE_TRANSFER_WAIT_BUS:
            /* A6/A7: bypass STSW drive is already asserted.  Wait for wired-AND
             * bus feedback (GPIO16 = BYP_STSW_BUS_STATUS) to go high, confirming
             * all parallel modules have closed their bypass switches.
             * Timeout after 200 ms to handle single-unit or bus-fail scenarios. */
            g_inv.bypass_sync_req = 1U;
            if(!transfer_request)
            {
                SetBypassStsw(0U);
                g_stsw.bypass_state = BYPASS_STATE_IDLE;
                break;
            }
            g_stsw.wait_bus_count_ms++;
            if(BypassStswIsOn() || (g_stsw.wait_bus_count_ms >= 200U))
            {
                SetOutputContactor(0U);
                g_stsw.overlap_ms   = 0U;
                g_stsw.transfer_ok  = 1U;
                g_stsw.hold_reason  = (Cpu2ToCpu1Data.cmd_close_stsw != 0U) ?
                                       BYPASS_HOLD_FORCE : BYPASS_HOLD_OVERLOAD;
                g_stsw.bypass_held  = (g_stsw.hold_reason == BYPASS_HOLD_FORCE) ? 1U : 0U;
                g_stsw.bypass_state = BYPASS_STATE_HELD;
            }
            break;

        case BYPASS_STATE_HELD:
            g_stsw.track_enable = 0U;
            SetBypassStsw(1U);
            SetOutputContactor(0U);
            if(g_stsw.hold_reason == BYPASS_HOLD_FORCE)
            {
                if(release_request && !g_inv.bypass_phase_reversed)
                {
                    g_stsw.bypass_held = 0U;
                    g_stsw.hold_reason = BYPASS_HOLD_NONE;
                    g_stsw.bypass_state = BYPASS_STATE_RETRANSFER_TRACK;
                    g_stsw.retransfer_count_ms = 0U;
                    Inverter_RequestBypassSync(&g_inv);
                }
            }
            else if((!transfer_request || release_request) &&
                    !g_inv.bypass_phase_reversed)
            {
                g_stsw.hold_reason = BYPASS_HOLD_NONE;
                g_stsw.bypass_state = BYPASS_STATE_RETRANSFER_TRACK;
                g_stsw.retransfer_count_ms = 0U;
                Inverter_RequestBypassSync(&g_inv);
            }
            break;

        case BYPASS_STATE_RETRANSFER_TRACK:
            if(transfer_request)
            {
                g_stsw.bypass_state = BYPASS_STATE_TRANSFER_TRACK;
                g_stsw.transfer_count_ms = 0U;
                Inverter_RequestBypassSync(&g_inv);
                break;
            }
            if(g_inv.bypass_phase_reversed)
            {
                /* Bypass phase sequence reversed mid-track -- abort the
                 * retransfer and go back to HELD rather than closing the
                 * output contactor onto a phase-reversed source.           */
                g_stsw.track_enable = 0U;
                SetOutputContactor(0U);
                g_stsw.bypass_state = BYPASS_STATE_HELD;
                break;
            }
            if(!inverter_running)
            {
                g_stsw.track_enable = 0U;
                break;
            }
            if(!BypassStswIsOn())
            {
                g_stsw.track_enable = 0U;
                g_stsw.bypass_state = BYPASS_STATE_IDLE;
                break;
            }
            g_stsw.track_enable = 1U;
            g_inv.bypass_sync_req = 1U;
            if(g_inv.bypass_synced && (max_diff <= g_inv.retransfer_v_diff_V) &&
               (g_stsw.retransfer_count_ms >= g_inv.transfer_delay_ms))
            {
                /* A7: command output contactor then wait for wired-AND bus to confirm
                 * all parallel modules are ready before opening bypass STSW.    */
                SetOutputContactor(1U);
                g_stsw.overlap_ms = 0U;
                g_stsw.wait_bus_count_ms = 0U;
                g_stsw.bypass_state = BYPASS_STATE_RETRANSFER_WAIT_BUS;
            }
            break;

        case BYPASS_STATE_RETRANSFER_WAIT_BUS:
            /* A6/A7: output contactor drive is already asserted.  Wait for
             * wired-AND bus feedback (GPIO33 = OP_STSW_BUS_STATUS) confirming
             * all parallel modules have closed their output contactors.
             * Timeout after 200 ms for single-unit or bus-fail scenarios.      */
            if(transfer_request)
            {
                g_stsw.bypass_state = BYPASS_STATE_TRANSFER_TRACK;
                g_stsw.transfer_count_ms = 0U;
                Inverter_RequestBypassSync(&g_inv);
                break;
            }
            SetOutputContactor(1U);
            g_stsw.wait_bus_count_ms++;
            if(OutputContactorIsOn() || (g_stsw.wait_bus_count_ms >= 200U))
            {
                g_stsw.bypass_state = BYPASS_STATE_RETRANSFER_OVERLAP;
            }
            break;

        case BYPASS_STATE_RETRANSFER_OVERLAP:
            if(transfer_request)
            {
                g_stsw.bypass_state = BYPASS_STATE_TRANSFER_TRACK;
                g_stsw.transfer_count_ms = 0U;
                Inverter_RequestBypassSync(&g_inv);
                break;
            }
            g_stsw.track_enable = 1U;
            g_inv.bypass_sync_req = 1U;
            SetOutputContactor(1U);
            if(++g_stsw.overlap_ms >= g_inv.retransfer_ovlp_ms)
            {
                SetBypassStsw(0U);
                g_stsw.overlap_ms = 0U;
                g_stsw.track_enable = 0U;
                g_stsw.bypass_state = BYPASS_STATE_IDLE;
                g_stsw.transfer_ok = 1U;
            }
            break;

        default:
            g_stsw.bypass_state = BYPASS_STATE_IDLE;
            g_stsw.hold_reason = BYPASS_HOLD_NONE;
            g_stsw.bypass_held = 0U;
            g_stsw.track_enable = 0U;
            g_stsw.transfer_count_ms = 0U;
            g_stsw.retransfer_count_ms = 0U;
            g_stsw.overlap_ms = 0U;
            g_stsw.wait_bus_count_ms = 0U;
            break;
    }
}

static uint32_t BuildCpu1StatusFlags(void)
{
    /* Preserve extended status bits (11–19) written by Prot_Check* functions,
     * and bit 23 (D6: DC earth fault) managed by Prot_CheckDcEarth().
     * Bits 0–10 and bit 22 (D3: grid phase reversal) are rebuilt from live state. */
    uint32_t status = Cpu1ToCpu2Data.status_flags & 0x008FF800UL;
    if(g_inv.enabled)         { status |= CPU1_STATUS_INV_RUNNING; }
    if(g_rect.enabled)        { status |= CPU1_STATUS_RECT_RUNNING; }
    if(g_bb.enabled)          { status |= CPU1_STATUS_BB_RUNNING; }
    if(g_dcbal.enabled)       { status |= CPU1_STATUS_DCBAL_RUNNING; }
    {
        uint16_t slow_input_stsw = GPIO_readPin(90U);
        uint16_t bypass_stsw = BypassStswIsOn();
        if(slow_input_stsw || bypass_stsw) { status |= CPU1_STATUS_STSW_CLOSED; }
    }
    if(g_inv.bypass_synced)   { status |= CPU1_STATUS_BYPASS_SYNC; }
    if(g_rect.grid_locked)    { status |= CPU1_STATUS_GRID_LOCKED; }
    if(g_rect.dc_bus_ok)      { status |= CPU1_STATUS_DC_BUS_OK; }
    if(g_cbc_trip_count != 0U){ status |= CPU1_STATUS_CBC_ACTIVE; }
    /* D3: Grid phase reversal — mirror from rectifier controller */
    if(g_rect.input_phase_reversed) { status |= CPU1_STATUS_GRID_PHASE_REV; }
    else                            { status &= ~CPU1_STATUS_GRID_PHASE_REV; }
    if((g_bb.mode == BB_MODE_CHARGE_CC || g_bb.mode == BB_MODE_CHARGE_CV) &&
       (g_adc_shadow.ibatt_A > 0.25f))
    {
        status |= CPU1_STATUS_BATT_CHARGING;
    }
    else if((g_bb.mode == BB_MODE_DISCHARGE || g_bb.mode == BB_MODE_TEST) &&
            (g_adc_shadow.ibatt_A < -0.25f))
    {
        status |= CPU1_STATUS_BATT_DISCHARGING;
    }
    return status;
}

static void PublishCpu1Telemetry(void)
{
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
    Cpu1ToCpu2Data.vdc_pos_V        = g_adc_shadow.vdc_pos_V;
    Cpu1ToCpu2Data.vdc_neg_V        = g_adc_shadow.vdc_neg_V;
    Cpu1ToCpu2Data.vdc_total_V      = g_adc_shadow.vdc_total_V;
    Cpu1ToCpu2Data.vbatt_V          = g_adc_shadow.vbatt_V;
    Cpu1ToCpu2Data.iout_u_A         = g_adc_shadow.iout_u_A;
    Cpu1ToCpu2Data.iout_v_A         = g_adc_shadow.iout_v_A;
    Cpu1ToCpu2Data.iout_w_A         = g_adc_shadow.iout_w_A;
    Cpu1ToCpu2Data.iin_r_A          = g_adc_shadow.iin_r_A;
    Cpu1ToCpu2Data.iin_y_A          = g_adc_shadow.iin_y_A;
    Cpu1ToCpu2Data.iin_b_A          = g_adc_shadow.iin_b_A;
    Cpu1ToCpu2Data.ibypass_r_A      = g_adc_shadow.ibypass_r_A;
    Cpu1ToCpu2Data.ibypass_y_A      = g_adc_shadow.ibypass_y_A;
    Cpu1ToCpu2Data.ibypass_b_A      = g_adc_shadow.ibypass_b_A;
    Cpu1ToCpu2Data.ibatt_A          = g_adc_shadow.ibatt_A;
    Cpu1ToCpu2Data.ibridge_inv_u_A  = g_adc_shadow.ibridge_inv_u_A;
    Cpu1ToCpu2Data.ibridge_inv_v_A  = g_adc_shadow.ibridge_inv_v_A;
    Cpu1ToCpu2Data.ibridge_inv_w_A  = g_adc_shadow.ibridge_inv_w_A;
    Cpu1ToCpu2Data.ibridge_rect_r_A = g_adc_shadow.ibridge_rect_r_A;
    Cpu1ToCpu2Data.ibridge_rect_y_A = g_adc_shadow.ibridge_rect_y_A;
    Cpu1ToCpu2Data.ibridge_rect_b_A = g_adc_shadow.ibridge_rect_b_A;
    Cpu1ToCpu2Data.vdc_ref_V        = g_rect.vdc_ref_V;
    Cpu1ToCpu2Data.inv_mod_u        = g_inv.mod_u;
    Cpu1ToCpu2Data.inv_mod_v        = g_inv.mod_v;
    Cpu1ToCpu2Data.inv_mod_w        = g_inv.mod_w;
    Cpu1ToCpu2Data.rect_mod_d       = g_rect.mod_dq.d;
    Cpu1ToCpu2Data.rect_mod_q       = g_rect.mod_dq.q;
    Cpu1ToCpu2Data.grid_freq_hz     = g_rect.spll_freq_hz;
    Cpu1ToCpu2Data.grid_angle_rad   = g_rect.spll_angle;
    Cpu1ToCpu2Data.grid_freq_nom_hz = g_rect.grid_freq_nom_hz;
    Cpu1ToCpu2Data.bb_duty          = g_bb.duty;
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

static void PublishCpu1TelemetryAtEpwmRate(void)
{
    static uint32_t s_telemetry_phase = 0UL;
    /* Decimate the live ISR_EPWM1 rate (PWM_GetIsrRateHz() -- 2×Fsw double-
     * update or 1×Fsw single-update) to an average 10 kHz telemetry
     * publish rate for CPU2 metering. */
    uint32_t source_rate_hz = PWM_GetIsrRateHz();
    if(source_rate_hz == 0UL) { return; }

    s_telemetry_phase += 10000UL;
    if(s_telemetry_phase >= source_rate_hz)
    {
        s_telemetry_phase -= source_rate_hz;
        PublishCpu1Telemetry();
        IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU1_TELEMETRY);
    }
}

static void ApplyCpu2StageState(uint16_t seq_state)
{
    switch((Cpu2SeqState_t)seq_state)
    {
        case CPU2_SEQ_RECT_STARTING:
        case CPU2_SEQ_DC_BUS_OK:
            g_rectseq.enable_req = 1U;   /* Sequencer manages contactor + PWM */
            break;

        case CPU2_SEQ_INV_STARTING:
        case CPU2_SEQ_NORMAL:
        case CPU2_SEQ_XFER_TO_INV:
        case CPU2_SEQ_XFER_TO_BYP:
        case CPU2_SEQ_BATT_LOW:
            g_rectseq.enable_req = 1U;
            if(!g_inv.enabled)   { Inverter_Enable(&g_inv); }
            if(!g_dcbal.enabled) { DcBalancer_Enable(&g_dcbal); }
            break;

        case CPU2_SEQ_BATT_MODE:
            g_rectseq.enable_req = 0U;   /* Sequencer will disable rect + open contactor */
            if(!g_inv.enabled)   { Inverter_Enable(&g_inv); }
            if(!g_bb.enabled)    { BuckBoost_Enable(&g_bb); }
            if(!g_dcbal.enabled) { DcBalancer_Enable(&g_dcbal); }
            BuckBoost_SetMode(&g_bb, BB_MODE_DISCHARGE);
            break;

        case CPU2_SEQ_BYPASS:
            g_stsw.bypass_state = BYPASS_STATE_TRANSFER_TRACK;
            Inverter_RequestBypassSync(&g_inv);
            break;

        case CPU2_SEQ_INIT:
        case CPU2_SEQ_IDLE:
        case CPU2_SEQ_SHUTDOWN:
        case CPU2_SEQ_FAULT:
        default:
            g_rectseq.enable_req = 0U;   /* Sequencer opens contactor + disables rect */
            if(g_dcbal.enabled) { DcBalancer_Disable(&g_dcbal); }
            if(g_bb.enabled)    { BuckBoost_Disable(&g_bb); }
            if(g_inv.enabled)   { Inverter_Disable(&g_inv); }
            SetBypassStsw(0U);
            SetOutputContactor(0U);
            g_stsw.bypass_state = BYPASS_STATE_IDLE;
            g_stsw.hold_reason  = BYPASS_HOLD_NONE;
            g_stsw.bypass_held  = 0U;
            g_stsw.track_enable = 0U;
            g_inv.bypass_sync_req = 0U;
            g_inv.bypass_synced   = 0U;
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
    }

    Rectifier_SetVdcRef(&g_rect, Cpu2ToCpu1Data.vdc_ref_V);
    CpuToClaData.vdc_ref_V = g_rect.vdc_ref_V;
    g_rect.vdc_variable_mode = (Cpu2ToCpu1Data.vdc_ref_mode != 0.0f) ? 1U : 0U;
    /* NOTE: Cpu2ToCpu1Data.rect_sw_freq_hz (populated from the Modbus
     * sw_freq_rect register) is the one real switching-frequency path --
     * see the param-update handler below. CPU2 never writes the generic
     * sw_freq_hz field this used to check, and switching-frequency changes
     * now require a control-supply reset to take effect (see
     * s_rect_sw_freq_applied below), so there is nothing to do here. */

    g_bb.ibatt_ref_A   = Cpu2ToCpu1Data.batt_chg_curr_ref_A;
    g_bb.vbatt_ref_V   = Cpu2ToCpu1Data.batt_chg_volt_ref_V;
    g_bb.dod_target_pct = Cpu2ToCpu1Data.batt_test_dod_pct;

    if(Cpu2ToCpu1Data.cmd_start_rectifier)
    {
        g_rectseq.enable_req = 1U;   /* Sequencer manages contactor + PWM enable */
    }
    if(Cpu2ToCpu1Data.cmd_stop_rectifier)
    {
        g_rectseq.enable_req = 0U;   /* Sequencer will disable + open contactor  */
    }
    if(Cpu2ToCpu1Data.cmd_start_inverter && !g_inv.enabled)
    {
        Inverter_Enable(&g_inv);
    }
    if(Cpu2ToCpu1Data.cmd_stop_inverter && g_inv.enabled)
    {
        Inverter_Disable(&g_inv);
    }
    if(Cpu2ToCpu1Data.cmd_start_bb)
    {
        if(!g_bb.enabled) { BuckBoost_Enable(&g_bb); }
        BuckBoost_SetMode(&g_bb, BB_MODE_CHARGE_CC);
    }
    if(Cpu2ToCpu1Data.cmd_stop_bb && g_bb.enabled)
    {
        BuckBoost_Disable(&g_bb);
        BuckBoost_SetMode(&g_bb, BB_MODE_IDLE);
    }

    if(Cpu2ToCpu1Data.cmd_close_stsw)
    {
        if(!g_inv.enabled)
        {
            SetBypassStsw(1U);
        }
    }
    if(Cpu2ToCpu1Data.cmd_open_stsw)
    {
        if(!g_inv.enabled)
        {
            SetBypassStsw(0U);
        }
    }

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

/* ── CPU1 / CLA utilization measurement ────────────────────────────────────
 * CPUTIMER2 is configured as a free-running 200 MHz counter (no interrupt).
 * ISR execution time is captured at entry/exit each call.  Averages over
 * 16 000 calls (1 s at 16 kHz) are written to the IPC telemetry struct.   */
static uint32_t s_cpu1_util_acc = 0UL;
static uint32_t s_cla_util_acc  = 0UL;
static uint16_t s_util_count    = 0U;

__interrupt void ISR_EPWM1(void)
{

    GPIO_writePin(84U, 1U);
    uint32_t s_isr_t_start = CPUTimer_getTimerCount(CPUTIMER2_BASE);

    /* Step 1: Clear EPWM1 interrupt flag */
    EPWM_clearEventTriggerInterruptFlag(EPWM1_BASE);
    /* Step 1a: Refresh the ADC shadow from the latest conversion results. */
    ADC_UpdateShadowFromResults();
    ADC_AutoOffsetService();

    /* Step 2: Check CLA results (fast DC OV, CLA watchdog) */
    if(ClaToCpuData.dc_ov_fast_flag)
    {
        Prot_TripAll(CPU1_FAULT_DC_OV_FAST, 0UL);
        ClaToCpuData.dc_ov_fast_flag = 0U;
    }
    if(ClaToCpuData.wdg_trip_flag)
    {
        Prot_TripAll(CPU1_FAULT_CLA_WDG, 0UL);
    }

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
    if(run_rect_this_call)
    {
        if(g_rect.enabled)
        {
            Rectifier_VdcStep(&g_rect);   /* DC bus outer PI → id_ref_A       */
            Rectifier_Step(&g_rect);
            if((g_rect.harm_enable & HARM_ENABLE_MASK_DEFAULT) != 0U)
            {
                Rectifier_AdaptiveStep(&g_rect);
            }
        }
        /* Buck-boost runs at Fsw alongside rectifier (same switching period) */
        BuckBoost_Step(&g_bb);
    }

    /* Step 3b: Parallel-unit bus sync poll – runs before Inverter_Step so
     * its locked/angle state is fresh for this tick's islanded PLL check. */
    ParallelSync_Update();

    /* Step 4: Inverter – runs at 2×Fsw every call                          */
    if(g_inv.enabled)
    {
        Inverter_Step(&g_inv);
    }

    /* Step 5: DC midpoint balancer – at 2×Fsw                              */
    if(g_dcbal.enabled)
    {
        DcBalancer_Step(&g_dcbal);
    }

    /* Step 6: Bypass synchronisation phase-lock */
    if(g_inv.bypass_sync_req)
    {
        Inverter_BypassSyncStep(&g_inv);
    }

    /* Step 7: Slow DC OV check and software OC confirm */
    Prot_CheckDcOvSlow();
    Prot_CheckOcSoft();

    /* Step 7b: Publish metering telemetry to CPU2 at 10 kHz. */
    PublishCpu1TelemetryAtEpwmRate();

    /* Step 8: Acknowledge PIE */
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP3);

    /* Step 9: Accumulate ISR and CLA execution cycles; publish util% every 1 s */
    s_cpu1_util_acc += s_isr_t_start - CPUTimer_getTimerCount(CPUTIMER2_BASE);
    s_cla_util_acc  += ClaToCpuData.cla_exec_cycles;
    s_util_count++;
    if(s_util_count >= 16000U)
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
            uint32_t avg_cla = s_cla_util_acc  / 16000UL;
            Cpu1ToCpu2Data.cpu1_isr_util_pct10 = (uint16_t)((avg_isr * 1000UL) / period);
            Cpu1ToCpu2Data.cla_util_pct10       = (uint16_t)((avg_cla * 1000UL) / period);
        }
        s_cpu1_util_acc = 0UL;
        s_cla_util_acc  = 0UL;
        s_util_count    = 0U;
    }

    GPIO_writePin(84U, 0U);
}

/*============================================================================
 * ISR_CPUTIMER0  –  1 ms task (CPUTIMER0)
 * PIE group 1, channel 6.
 * Handles slow control, battery management, IPC, protection polling.
 * Budget: < 500 µs (leave room for background in main loop).
 *===========================================================================*/
__interrupt void ISR_CPUTIMER0(void)
{

    /* Step 1: DSAT polling and slow protection inputs (GPIO digital inputs)  */
    Prot_CheckDsat();
    Prot_CheckSlowInputs();   /* EPO, winding OT, fan fail (debounced, 1 ms) */

    /* Step 1b: Output and bypass voltage protection (every 1 ms)             */
    Prot_CheckOutputVoltage();
    Prot_CheckBypassVoltage();
    Prot_CheckRectifier();
    BypassTransferStep();

    /* Step 2: Rectifier sequencer (contactor state machine)                 */
    RectSeq_Step(&g_rectseq, &g_rect);

    /* Step 3a: Temperature MUX scan – advances one channel per call (every 1 ms).
     * Full 16-channel scan completes in TMUX_SETTLE_MS × 16 = 32 ms.           */
    TempMux_ScanStep(&g_fan);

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

    /* Step 4: CBC trip count monitoring */
    if(g_cbc_trip_count > CBC_TRIP_COUNT_MAX)
    {
        Prot_TripAll(CPU1_FAULT_CBC_EXCESSIVE, 0UL);
        g_cbc_trip_count = 0U;
    }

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
        CpuToClaData.cpu2_heartbeat_count++;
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
        Rectifier_ApplyParams(&g_rect, &g_rectseq, &Cpu2ToCpu1Data);
        BuckBoost_ApplyParams(&g_bb, &Cpu2ToCpu1Data);
        if(!g_rect.enabled && !g_inv.enabled && !g_bb.enabled && !g_dcbal.enabled)
        {
            uint32_t rect_sw_freq_hz = 0U;
            uint16_t rect_dead_band_ns = 0U;

            /* Switching-frequency changes require a control-supply reset:
             * apply the stored value at most once per power-cycle. Any
             * later write to rect_sw_freq_hz over Modbus is still saved
             * (existing FRAM path) for the next boot, just not applied now. */
            if(!s_rect_sw_freq_applied &&
               (Cpu2ToCpu1Data.rect_sw_freq_hz >= (float)SW_FREQ_MIN_HZ) &&
               (Cpu2ToCpu1Data.rect_sw_freq_hz <= (float)SW_FREQ_MAX_HZ))
            {
                rect_sw_freq_hz = (uint32_t)Cpu2ToCpu1Data.rect_sw_freq_hz;
                s_rect_sw_freq_applied = 1U;
            }
            if(Cpu2ToCpu1Data.rect_dead_band_ns > 0.0f)
            {
                rect_dead_band_ns = (uint16_t)Cpu2ToCpu1Data.rect_dead_band_ns;
            }

            if((rect_sw_freq_hz != 0U) || (rect_dead_band_ns != 0U))
            {
                PWM_SetRectifierTiming(rect_sw_freq_hz, rect_dead_band_ns);
                if(rect_sw_freq_hz != 0U)
                {
                    CpuToClaData.sw_freq_hz = (float)rect_sw_freq_hz;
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
    }
    if(s_cpu2_hb_miss_ms > 200U)
    {
        Prot_TripAll(CPU1_FAULT_CPU2_COMMS_LOSS, 0UL);
        s_cpu2_hb_miss_ms = 200U;
    }
    s_cpu1_to_cpu2_hb_divider++;
    if(s_cpu1_to_cpu2_hb_divider >= 10U)
    {
        s_cpu1_to_cpu2_hb_divider = 0U;
        IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU1_HEARTBEAT);
    }

    /* Step 7: Increment CPU1 heartbeat (CLA monitors) */
    CpuToClaData.cpu1_heartbeat_count++;

    /* Step 8: Acknowledge PIE */
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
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

static void CopyClaProg(void)
{
    uint16_t *cla_prog_cpu_alias =
        (uint16_t *)((uintptr_t)&Cla1ProgRunStart + 0x1E000UL);
    uint16_t *cla_const_cpu_alias =
        (uint16_t *)((uintptr_t)&Cla1ConstRunStart + 0x1E000UL);

    /* Copy to the CPU alias of LS8/LS9 exactly like the proven AHF path.
     * The linker RUN address is the CLA-space view (0x004000), not directly
     * CPU-addressable data space. */
    memcpy((void *)cla_prog_cpu_alias,
           (const void *)&Cla1ProgLoadStart,
           (size_t)&Cla1ProgLoadSize);
    memcpy((void *)cla_const_cpu_alias,
           (const void *)&Cla1ConstLoadStart,
           (size_t)&Cla1ConstLoadSize);
}

/*============================================================================
 * HELPER: CLA initialisation
 *===========================================================================*/
static void CLA_Init(void)
{
    /* Configure LS0-LS2 as CPU+CLA1 shared RAM */
    MemCfg_setLSRAMControllerSel(MEMCFG_SECT_LS0, MEMCFG_LSRAMCONTROLLER_CPU_CLA1);
    MemCfg_setLSRAMControllerSel(MEMCFG_SECT_LS1, MEMCFG_LSRAMCONTROLLER_CPU_CLA1);
    MemCfg_setLSRAMControllerSel(MEMCFG_SECT_LS2, MEMCFG_LSRAMCONTROLLER_CPU_CLA1);

    /* Configure LS8-LS9 as CLA program RAM, matching the proven AHF path. */
    MemCfg_setLSRAMControllerSel(MEMCFG_SECT_LS8, MEMCFG_LSRAMCONTROLLER_CPU_CLA1);
    MemCfg_setLSRAMControllerSel(MEMCFG_SECT_LS9, MEMCFG_LSRAMCONTROLLER_CPU_CLA1);
    MemCfg_setCLAMemType(MEMCFG_SECT_LS0, MEMCFG_CLA_MEM_DATA);
    MemCfg_setCLAMemType(MEMCFG_SECT_LS1, MEMCFG_CLA_MEM_DATA);
    MemCfg_setCLAMemType(MEMCFG_SECT_LS2, MEMCFG_CLA_MEM_DATA);
    MemCfg_setCLAMemType(MEMCFG_SECT_LS8, MEMCFG_CLA_MEM_PROGRAM);
    MemCfg_setCLAMemType(MEMCFG_SECT_LS9, MEMCFG_CLA_MEM_PROGRAM);

    /* Map CLA tasks. Driverlib takes a 16-bit CLA program-space address. */
#pragma diag_suppress 70
    CLA_mapTaskVector(CLA1_BASE, CLA_MVECT_1, (uint16_t)((uintptr_t)&Cla1Task1));
    CLA_mapTaskVector(CLA1_BASE, CLA_MVECT_8, (uint16_t)((uintptr_t)&Cla1Task8));
#pragma diag_default 70
    CLA_enableIACK(CLA1_BASE);
    /* CLA Task1 trigger: ADCA INT1 (fires when SOC0 completes) */
    CLA_setTriggerSource(CLA_TASK_1, CLA_TRIGGER_ADCA1);
    CLA_enableTasks(CLA1_BASE, CLA_TASKFLAG_ALL);

    /* Run CLA init task (Task8) to initialise CLA state variables */
    CLA_forceTasks(CLA1_BASE, CLA_TASKFLAG_8);
    {
        uint32_t timeout = 2000000UL;
        while(CLA_getTaskRunStatus(CLA1_BASE, CLA_TASK_8) && (--timeout != 0UL))
        {
        }
    }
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
static void IPC_BootHandshake(void)
{
    uint32_t timeout = 5000000UL;
    /* Signal CPU1 is initialised, wait for CPU2 ready */
    IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_BOOT_HANDSHAKE);
    while(!IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_BOOT_HANDSHAKE) &&
          (--timeout != 0UL)) {}
    if(IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_BOOT_HANDSHAKE))
    {
        IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_BOOT_HANDSHAKE);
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

    /* CPUTIMER0 interrupt: PIE group 1, channel 6 (1 ms scheduler). */
    Interrupt_register(INT_TIMER0, &ISR_CPUTIMER0);
    Interrupt_enable(INT_TIMER0);

}

/*============================================================================
 * HELPER: CPUTIMER1/0 initialisation
 *===========================================================================*/
static void TimerSetup(void)
{
    /* CPUTIMER1 is not used for control — left stopped (EPWM1 runs at 2×Fsw) */

    /* CPUTIMER0 – 1 ms task (battery management, IPC, protection polling)  */
    CPUTimer_stopTimer(CPUTIMER0_BASE);
    CPUTimer_setPeriod(CPUTIMER0_BASE, CPUTIMER0_PERIOD_CNT);
    CPUTimer_setPreScaler(CPUTIMER0_BASE, 0U);
    CPUTimer_reloadTimerCounter(CPUTIMER0_BASE);
    CPUTimer_enableInterrupt(CPUTIMER0_BASE);
    CPUTimer_startTimer(CPUTIMER0_BASE);

    /* CPUTIMER2 – free-running 200 MHz counter for ISR/CLA utilization       */
    CPUTimer_stopTimer(CPUTIMER2_BASE);
    CPUTimer_setPeriod(CPUTIMER2_BASE, 0xFFFFFFFFUL);
    CPUTimer_setPreScaler(CPUTIMER2_BASE, 0U);
    CPUTimer_reloadTimerCounter(CPUTIMER2_BASE);
    /* No interrupt — used as a read-only cycle counter                        */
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
     * 2. Copy hot-path code from flash to RAM and CLA program to CLA RAM
     * -------------------------------------------------------------------- */
    CopyRamfuncs();
    CopyClaProg();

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
    memset(&g_stsw,  0, sizeof(g_stsw));
    /* g_fan is initialised by FanCtrl_Init (not memset) – it sets GPIO MUX   */

    Rectifier_Init(&g_rect, DC_BUS_DEFAULT_REF_V);
    Inverter_Init(&g_inv, GRID_VOLTAGE_PEAK_V, GRID_FREQ_NOM_HZ);
    BuckBoost_Init(&g_bb);
    DcBalancer_Init(&g_dcbal);
    FanCtrl_Init(&g_fan);   /* Sets MUX GPIOs to ch0, starts fan at 25% duty  */
    Prot_Init();
    RectSeq_Init(&g_rectseq);   /* Opens contactors, state = IDLE              */

    /* -----------------------------------------------------------------------
     * 9. CLA message RAM init and CLA start
     * -------------------------------------------------------------------- */
    memset((void *)&CpuToClaData, 0, sizeof(CpuToClaData));
    memset((void *)&ClaToCpuData, 0, sizeof(ClaToCpuData));
    CpuToClaData.vdc_ref_V           = DC_BUS_DEFAULT_REF_V;
    CpuToClaData.sw_freq_hz          = (float)SW_FREQ_DEFAULT_HZ;
    CpuToClaData.dc_ov_fast_thresh_V = OVERVOLT_DC_FAST_V;
    CpuToClaData.enable_dc_ov_check  = 1U;
    CpuToClaData.enable_cpu_watchdog = 1U;

    CLA_Init();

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
    IPC_BootHandshake();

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



