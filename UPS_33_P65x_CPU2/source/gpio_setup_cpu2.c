/*******************************************************************************
 * gpio_setup_cpu2.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * GPIO configuration for CPU2 communication peripherals.
 *
 * CPU2 owns the communication GPIOs after IPC handshake.
 * CPU1 configures all GPIOs at boot; CPU2 takes ownership via
 * CPU1 assigns GPIO ownership; this file configures CPU2-side peripherals
 * and their muxes.
 *
 * CPU2 communication peripherals:
 *   SCIB (GPIO14/11, GPIO51): HMI RS-485
 *   SCIA (GPIO12/13, GPIO53): Modbus RTU RS-485
 *   SPIA (GPIO54/56/59, GPIO57, GPIO50): FRAM + RTC
 *   USB  (GPIO42/43): USB HMI
 *   CANA (GPIO58/71): CAN Display
 *   MCANA(GPIO36/37): CAN FD Parallel
 ******************************************************************************/

#include "../include/F28P65x_Device.h"

#pragma DATA_SECTION(g_cpu2_scib_cpusel5_readback, ".cpu2_debug")
#pragma DATA_SECTION(g_cpu2_scib_access_readback, ".cpu2_debug")
#pragma DATA_SECTION(g_cpu2_scib_gpacsel2_readback, ".cpu2_debug")
volatile uint32_t g_cpu2_scib_cpusel5_readback = 0UL;
volatile uint16_t g_cpu2_scib_access_readback = 0U;
volatile uint32_t g_cpu2_scib_gpacsel2_readback = 0UL;

void GPIO_Setup_CPU2(void)
{
#ifdef __TI_COMPILER_VERSION__
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_SPIA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_SCIA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_SCIB);

    SysCtl_selectCPUForPeripheralInstance(SYSCTL_CPUSEL_SPIA,
                                          SYSCTL_CPUSEL_CPU2);
    SysCtl_selectCPUForPeripheralInstance(SYSCTL_CPUSEL_SCIA,
                                          SYSCTL_CPUSEL_CPU2);
    SysCtl_selectCPUForPeripheralInstance(SYSCTL_CPUSEL_SCIB,
                                          SYSCTL_CPUSEL_CPU2);

    SysCtl_setPeripheralAccessControl(SYSCTL_ACCESS_SPIA,
                                      SYSCTL_ACCESS_CPUX,
                                      SYSCTL_ACCESS_FULL);
    SysCtl_setPeripheralAccessControl(SYSCTL_ACCESS_SCIA,
                                      SYSCTL_ACCESS_CPUX,
                                      SYSCTL_ACCESS_FULL);
    SysCtl_setPeripheralAccessControl(SYSCTL_ACCESS_SCIB,
                                      SYSCTL_ACCESS_CPUX,
                                      SYSCTL_ACCESS_FULL);

    g_cpu2_scib_cpusel5_readback = HWREG(DEVCFG_BASE + SYSCTL_O_CPUSEL5);
    g_cpu2_scib_access_readback =
        SysCtl_getPeripheralAccessControl(SYSCTL_ACCESS_SCIB,
                                          SYSCTL_ACCESS_CPUX);
#endif

    /* GPIO ownership is assigned centrally by CPU1. */

    /* SCIB: GPIO14(TX pin6), GPIO11(RX pin2), GPIO51(485 DIR pin95) */

#ifdef __TI_COMPILER_VERSION__
    g_cpu2_scib_gpacsel2_readback = HWREG(GPIOCTRL_BASE + GPIO_O_GPACSEL2);
#endif

    /* SCIA: GPIO12(TX pin4), GPIO13(RX pin5), GPIO53(485 DIR pin97) */

    /* SPIA: GPIO54(MOSI pin98), GPIO59(MISO pin104), GPIO56(CLK pin101) */

    /* Chip selects: GPIO57(FRAM pin102), GPIO50(RTC pin94) */

    /* USB: GPIO42(DM pin130), GPIO43(DP pin131) */

    /* CAN Display: GPIO58(RX pin103), GPIO71(TX pin136) */

    /* CAN FD Parallel: GPIO36(RX pin83), GPIO37(TX pin84) */

    /* Rectifier input contactors: GPIO85 (soft-start, RECT_SS_CON_GPIO),
     * GPIO86 (main, RECT_MAIN_CON_GPIO). CPU1 has already set direction/
     * mux (gpio_setup.c); the ported rectifier precharge sequencer
     * (rect_sequencer.c) now owns and drives these directly, matching the
     * same ownership-transfer pattern as the communication GPIOs above. */
    /* GPIO85/86 ownership is assigned by CPU1 during system GPIO setup. */

    /* Output contactor (GPIO34, OUTPUT_CON_GPIO) and bypass STSW (GPIO17/48,
     * BYP_STSW_GPIO1/2). CPU1 has already set direction/mux (gpio_setup.c);
     * the ported bypass transfer/retransfer sequencer (bypass_sequencer.c)
     * now owns and drives these directly. The wired-AND bus-confirmation
     * feedback pins (GPIO16/33) are read-only inputs and deliberately NOT
     * transferred -- they stay CPU1-configured; bypass_sequencer.c reads
     * them directly (GPIO input reads are not core-gated on this device,
     * only writes/mux config are). */
    /* GPIO34/17/48 ownership is assigned by CPU1 during system GPIO setup. */

    /* =========================================================================
     * CPU2 peripheral mux configuration (mirrors CPU1 gpio_setup.c values)
     * Only needed if CPU2 runs gpio_setup independently (e.g. standalone debug)
     * ======================================================================= */

    /* SCIB */
    GPIO_setPinConfig(GPIO_14_SCIB_TX);
    GPIO_setPinConfig(GPIO_11_SCIB_RX);
    GPIO_setQualificationMode(14U, GPIO_QUAL_ASYNC);
    GPIO_setQualificationMode(11U, GPIO_QUAL_ASYNC);
    GPIO_setPinConfig(GPIO_51_GPIO51);
    GPIO_setDirectionMode(51U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(51U, 0U);   /* RX mode default */

    /* SCIA */
    GPIO_setPinConfig(GPIO_12_SCIA_TX);
    GPIO_setPinConfig(GPIO_13_SCIA_RX);
    GPIO_setQualificationMode(12U, GPIO_QUAL_ASYNC);
    GPIO_setQualificationMode(13U, GPIO_QUAL_ASYNC);
    GPIO_setPinConfig(GPIO_53_GPIO53);
    GPIO_setDirectionMode(53U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(53U, 0U);

    /* SPIA */
    GPIO_setPinConfig(GPIO_54_SPIA_PICO);
    GPIO_setPinConfig(GPIO_59_SPIA_POCI);
    GPIO_setPinConfig(GPIO_56_SPIA_CLK);
    GPIO_setQualificationMode(54U, GPIO_QUAL_ASYNC);
    GPIO_setQualificationMode(59U, GPIO_QUAL_ASYNC);
    GPIO_setQualificationMode(56U, GPIO_QUAL_ASYNC);
    GPIO_setPadConfig(59U, GPIO_PIN_TYPE_STD);

    /* CS outputs */
    GPIO_setPinConfig(GPIO_57_GPIO57);
    GPIO_writePin(57U, 1U);   /* FRAM CS deasserted */
    GPIO_setDirectionMode(57U, GPIO_DIR_MODE_OUT);

    GPIO_setPinConfig(GPIO_50_GPIO50);
    GPIO_writePin(50U, 1U);   /* RTC CS deasserted */
    GPIO_setDirectionMode(50U, GPIO_DIR_MODE_OUT);

    /* USB */
    GPIO_setPinConfig(GPIO_42_USB0DM);
    GPIO_setPinConfig(GPIO_43_USB0DP);

    /* CAN Display */
    GPIO_setPinConfig(GPIO_58_CANA_RX);
    GPIO_setPinConfig(GPIO_71_CANA_TX);

    /* CAN FD Parallel */
    GPIO_setPinConfig(GPIO_36_MCANA_RX);
    GPIO_setPinConfig(GPIO_37_MCANA_TX);
}
