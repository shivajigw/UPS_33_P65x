/*******************************************************************************
 * gpio_setup_cpu2.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * GPIO configuration for CPU2 communication peripherals.
 *
 * CPU2 owns the communication GPIOs after IPC handshake.
 * CPU1 configures all GPIOs at boot; CPU2 takes ownership via
 * GPIO_setMasterCore() calls here (called after IPC handshake).
 *
 * CPU2 communication peripherals:
 *   SCIB (GPIO14/11, GPIO51): Modbus RTU RS-485
 *   SCIA (GPIO12/13, GPIO53): HMI RS-485
 *   SPIA (GPIO54/56/59, GPIO57, GPIO50): FRAM + RTC
 *   USB  (GPIO42/43): USB HMI
 *   CANA (GPIO58/71): CAN Display
 *   MCANA(GPIO36/37): CAN FD Parallel
 ******************************************************************************/

#include "../include/F28P65x_Device.h"

void GPIO_Setup_CPU2(void)
{
    /* =========================================================================
     * Transfer ownership of communication GPIOs to CPU2
     * CPU1 has already set the mux/direction; CPU2 just takes master control.
     * ======================================================================= */

    /* SCIB: GPIO14(TX pin6), GPIO11(RX pin2), GPIO51(485 DIR pin95) */
    GPIO_setMasterCore(14U,  GPIO_CORE_CPU2);
    GPIO_setMasterCore(11U,  GPIO_CORE_CPU2);
    GPIO_setMasterCore(51U,  GPIO_CORE_CPU2);

    /* SCIA: GPIO12(TX pin4), GPIO13(RX pin5), GPIO53(485 DIR pin97) */
    GPIO_setMasterCore(12U,  GPIO_CORE_CPU2);
    GPIO_setMasterCore(13U,  GPIO_CORE_CPU2);
    GPIO_setMasterCore(53U,  GPIO_CORE_CPU2);

    /* SPIA: GPIO54(MOSI pin98), GPIO59(MISO pin104), GPIO56(CLK pin101) */
    GPIO_setMasterCore(54U,  GPIO_CORE_CPU2);
    GPIO_setMasterCore(59U,  GPIO_CORE_CPU2);
    GPIO_setMasterCore(56U,  GPIO_CORE_CPU2);

    /* Chip selects: GPIO57(FRAM pin102), GPIO50(RTC pin94) */
    GPIO_setMasterCore(57U,  GPIO_CORE_CPU2);
    GPIO_setMasterCore(50U,  GPIO_CORE_CPU2);

    /* USB: GPIO42(DM pin130), GPIO43(DP pin131) */
    GPIO_setMasterCore(42U,  GPIO_CORE_CPU2);
    GPIO_setMasterCore(43U,  GPIO_CORE_CPU2);

    /* CAN Display: GPIO58(RX pin103), GPIO71(TX pin136) */
    GPIO_setMasterCore(58U,  GPIO_CORE_CPU2);
    GPIO_setMasterCore(71U,  GPIO_CORE_CPU2);

    /* CAN FD Parallel: GPIO36(RX pin83), GPIO37(TX pin84) */
    GPIO_setMasterCore(36U,  GPIO_CORE_CPU2);
    GPIO_setMasterCore(37U,  GPIO_CORE_CPU2);

    /* =========================================================================
     * CPU2 peripheral mux configuration (mirrors CPU1 gpio_setup.c values)
     * Only needed if CPU2 runs gpio_setup independently (e.g. standalone debug)
     * ======================================================================= */

    /* SCIB */
    GPIO_setPinConfig(GPIO_14_SCIB_TX);
    GPIO_setPinConfig(GPIO_11_SCIB_RX);
    GPIO_setPinConfig(GPIO_51_GPIO51);
    GPIO_setDirectionMode(51U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(51U, 0U);   /* RX mode default */

    /* SCIA */
    GPIO_setPinConfig(GPIO_12_SCIA_TX);
    GPIO_setPinConfig(GPIO_13_SCIA_RX);
    GPIO_setPinConfig(GPIO_53_GPIO53);
    GPIO_setDirectionMode(53U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(53U, 0U);

    /* SPIA */
    GPIO_setPinConfig(GPIO_54_SPIA_PICO);
    GPIO_setPinConfig(GPIO_59_SPIA_POCI);
    GPIO_setPinConfig(GPIO_56_SPIA_CLK);

    /* CS outputs */
    GPIO_setPinConfig(GPIO_57_GPIO57);
    GPIO_setDirectionMode(57U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(57U, 1U);   /* FRAM CS deasserted */

    GPIO_setPinConfig(GPIO_50_GPIO50);
    GPIO_setDirectionMode(50U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(50U, 1U);   /* RTC CS deasserted  */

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
