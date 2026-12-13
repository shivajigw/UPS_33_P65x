/*******************************************************************************
 * gpio_setup.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * GPIO multiplexer and direction configuration for all CPU1 signals.
 *
 * Pin numbers refer to TMS320F28P650DK8 208-pin PGF package.
 * MUX values: 0=GPIO, 1=Primary peripheral, 2=Alt1, 3=Alt2 (device-specific).
 *
 * CPU1 owns all GPIOs at boot; CPU2 takes ownership of its communication
 * GPIOs via GPIO_setMasterCore() calls in gpio_setup_cpu2.c after IPC handshake.
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"

volatile uint16_t g_cpu1_cpu2_gpio_setup_seen = 0U;
volatile uint32_t g_cpu1_scib_cpusel5_readback = 0UL;
volatile uint32_t g_cpu1_scib_gpacsel2_readback = 0UL;
volatile uint16_t g_cpu1_scib_access_readback = 0U;

void GPIO_Setup(void)
{
    /* =========================================================================
     * PWM OUTPUT PINS  (MUX = 1: EPWM peripheral function)
     * ======================================================================= */
    /* EPWM1_A/B: GPIO00(pin160) GPIO01(pin161) – Rectifier R T1/T3 */
    GPIO_setPinConfig(GPIO_0_EPWM1_A);
    GPIO_setPinConfig(GPIO_1_EPWM1_B);

    /* EPWM2_A/B: GPIO02(pin162) GPIO03(pin163) – Rectifier R T2/T4 */
    GPIO_setPinConfig(GPIO_2_EPWM2_A);
    GPIO_setPinConfig(GPIO_3_EPWM2_B);

    /* EPWM3_A/B: GPIO04(pin164) GPIO05(pin165) – Rectifier Y T1/T3 */
    GPIO_setPinConfig(GPIO_4_EPWM3_A);
    GPIO_setPinConfig(GPIO_5_EPWM3_B);

    /* EPWM4_A/B: GPIO06(pin166) GPIO07(pin167) – Rectifier Y T2/T4 */
    GPIO_setPinConfig(GPIO_6_EPWM4_A);
    GPIO_setPinConfig(GPIO_7_EPWM4_B);

    /* EPWM5_A/B: GPIO08(pin18) GPIO09(pin19) – Rectifier B T1/T3 */
    GPIO_setPinConfig(GPIO_8_EPWM5_A);
    GPIO_setPinConfig(GPIO_9_EPWM5_B);

    /* EPWM14_A/B: GPIO26(pin82) GPIO27(pin125) – Rectifier B T2/T4 */
    GPIO_setPinConfig(GPIO_26_EPWM14_A);
    GPIO_setPinConfig(GPIO_27_EPWM14_B);

    /* EPWM8_A/B: GPIO74(pin141) GPIO75(pin142) – Inverter U T1/T3 */
    GPIO_setPinConfig(GPIO_74_EPWM8_A);
    GPIO_setPinConfig(GPIO_75_EPWM8_B);

    /* EPWM9_A/B: GPIO63(pin109) GPIO64(pin110) – Inverter U T2/T4 */
    GPIO_setPinConfig(GPIO_63_EPWM9_A);
    GPIO_setPinConfig(GPIO_64_EPWM9_B);

    /* EPWM10_A/B: GPIO18(pin10) GPIO19(pin12) – Inverter V T1/T3 */
    GPIO_setPinConfig(GPIO_18_EPWM10_A);
    GPIO_setPinConfig(GPIO_19_EPWM10_B);

    /* EPWM11_A/B: GPIO69(pin134) GPIO70(pin135) – Inverter V T2/T4 */
    GPIO_setPinConfig(GPIO_69_EPWM11_A);
    GPIO_setPinConfig(GPIO_70_EPWM11_B);

    /* EPWM12_A/B: GPIO22(pin11) GPIO23(pin21) – Inverter W T1/T3 */
    GPIO_setPinConfig(GPIO_22_EPWM12_A);
    GPIO_setPinConfig(GPIO_23_EPWM12_B);

    /* EPWM13_A/B: GPIO24(pin159) GPIO25(pin153) – Inverter W T2/T4 */
    GPIO_setPinConfig(GPIO_24_EPWM13_A);
    GPIO_setPinConfig(GPIO_25_EPWM13_B);

    /* EPWM15_A/B: GPIO28(pin74) GPIO29(pin73) – Buck/Boost T1/T2 */
    GPIO_setPinConfig(GPIO_28_EPWM15_A);
    GPIO_setPinConfig(GPIO_29_EPWM15_B);

    /* EPWM16_A/B: GPIO52(pin96) GPIO55(pin100) – Buck/Boost T4/T3 */
    GPIO_setPinConfig(GPIO_52_EPWM16_A);
    GPIO_setPinConfig(GPIO_55_EPWM16_B);

    /* EPWM17_A/B: GPIO67(pin132) GPIO68(pin133) – DC Balancer T1/T2 */
    GPIO_setPinConfig(GPIO_67_EPWM17_A);
    GPIO_setPinConfig(GPIO_68_EPWM17_B);

    /* EPWM18_A/B: GPIO104(pin147) GPIO105(pin106) – Fan Speed PWM */
    GPIO_setPinConfig(GPIO_104_EPWM18_A);
    GPIO_setPinConfig(GPIO_105_EPWM18_B);

    /* =========================================================================
     * SPI PINS  – SPIA (FRAM + RTC): GPIO54/56/59 MUX=1, CS GPIOs = output
     * ======================================================================= */
    GPIO_setPinConfig(GPIO_54_SPIA_PICO);   /* pin 98  – SPI MOSI             */
    GPIO_setPinConfig(GPIO_59_SPIA_POCI);   /* pin 104 – SPI MISO             */
    GPIO_setPinConfig(GPIO_56_SPIA_CLK);    /* pin 101 – SPI CLK              */
    GPIO_setQualificationMode(54U, GPIO_QUAL_ASYNC);
    GPIO_setQualificationMode(59U, GPIO_QUAL_ASYNC);
    GPIO_setQualificationMode(56U, GPIO_QUAL_ASYNC);
    GPIO_setPadConfig(59U, GPIO_PIN_TYPE_STD);

    /* GPIO57 (pin102): Chip Select FRAM – output, default high (deselected)  */
    GPIO_setPinConfig(GPIO_57_GPIO57);
    GPIO_writePin(57U, 1U);
    GPIO_setDirectionMode(57U, GPIO_DIR_MODE_OUT);

    /* GPIO50 (pin94): Chip Select RTC – output, default high                 */
    GPIO_setPinConfig(GPIO_50_GPIO50);
    GPIO_writePin(50U, 1U);
    GPIO_setDirectionMode(50U, GPIO_DIR_MODE_OUT);

    /* =========================================================================
     * CAN PINS
     * ======================================================================= */
    /* GPIO58(pin103)/GPIO71(pin136) – CANA RX/TX (Display CAN BUS-1)        */
    GPIO_setPinConfig(GPIO_58_CANA_RX);
    GPIO_setPinConfig(GPIO_71_CANA_TX);

    /* GPIO36(pin83)/GPIO37(pin84) – CAN FD BUS-2 (parallel module)          */
    GPIO_setPinConfig(GPIO_36_MCANA_RX);
    GPIO_setPinConfig(GPIO_37_MCANA_TX);

    /* =========================================================================
     * SCI PINS  – SCIB (HMI RS-232/RS-485): GPIO14/11
     * ======================================================================= */
    GPIO_setPinConfig(GPIO_14_SCIB_TX);     /* pin 6  – RS232/RS485 TX        */
    GPIO_setPinConfig(GPIO_11_SCIB_RX);     /* pin 2  – RS232/RS485 RX        */
    GPIO_setQualificationMode(14U, GPIO_QUAL_ASYNC);
    GPIO_setQualificationMode(11U, GPIO_QUAL_ASYNC);

    /* GPIO51 (pin95): 485 Direction control – output */
    GPIO_setPinConfig(GPIO_51_GPIO51);
    GPIO_setDirectionMode(51U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(51U, 0U);   /* Default: receive mode                        */

    /* SCIA: Modbus RS485 – GPIO12(TX pin4) / GPIOP13(RX pin5)              */
    GPIO_setPinConfig(GPIO_12_SCIA_TX);
    /* GPIOP13 = GPIO13 on F28P65x – verify mux value in device header        */
    GPIO_setPinConfig(GPIO_13_SCIA_RX);    /* pin 5 */
    GPIO_setQualificationMode(12U, GPIO_QUAL_ASYNC);
    GPIO_setQualificationMode(13U, GPIO_QUAL_ASYNC);

    /* GPIO53 (pin97): SCIA Modbus 485 Direction – output */
    GPIO_setPinConfig(GPIO_53_GPIO53);
    GPIO_setDirectionMode(53U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(53U, 0U);

    /* GPIO84: CPU1 fast ISR timing debug output */
    GPIO_setPinConfig(GPIO_84_GPIO84);
    GPIO_setDirectionMode(84U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(84U, 0U);

    /* =========================================================================
     * USB PINS  –  GPIO42/43 (USB0DM/DP)
     * ======================================================================= */
    GPIO_setPinConfig(GPIO_42_USB0DM);     /* pin 130 */
    GPIO_setPinConfig(GPIO_43_USB0DP);     /* pin 131 */

    /* =========================================================================
     * DSAT DIGITAL INPUTS  (active-low from IGBT driver DESAT circuits)
     * Pull-up enabled; input qualification = 3 samples (noise filter)
     * ======================================================================= */
    /* Rectifier DSAT */
    GPIO_setPinConfig(GPIO_45_GPIO45);  GPIO_setDirectionMode(DSAT_RECT_R_PHASE, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(DSAT_RECT_R_PHASE, GPIO_PULL_UP_EN);  /* pin 115 - DI - DSAT Rectifier Phase R */
    GPIO_setQualificationMode(DSAT_RECT_R_PHASE, GPIO_QUAL_3SAMPLE);

    GPIO_setPinConfig(GPIO_133_GPIO133); GPIO_setDirectionMode(DSAT_RECT_Y_PHASE, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(DSAT_RECT_Y_PHASE, GPIO_PULL_UP_EN); /* pin 118 - DI - DSAT Rectifier Phase Y */
    GPIO_setQualificationMode(DSAT_RECT_Y_PHASE, GPIO_QUAL_3SAMPLE);

    GPIO_setPinConfig(GPIO_49_GPIO49); GPIO_setDirectionMode(DSAT_RECT_B_PHASE, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(DSAT_RECT_B_PHASE, GPIO_PULL_UP_EN);  /* pin 93  - DI - DSAT Rectifier Phase B */
    GPIO_setQualificationMode(DSAT_RECT_B_PHASE, GPIO_QUAL_3SAMPLE);

    /* Inverter DSAT */
    GPIO_setPinConfig(GPIO_39_GPIO39); GPIO_setDirectionMode(DI_DSAT_INV_U_PHASE, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(DI_DSAT_INV_U_PHASE, GPIO_PULL_UP_EN);   /* pin 86  - DI - DSAT Inverter Phase U */
    GPIO_setQualificationMode(DI_DSAT_INV_U_PHASE, GPIO_QUAL_3SAMPLE);

    GPIO_setPinConfig(GPIO_73_GPIO73); GPIO_setDirectionMode(DI_DSAT_INV_V_PHASE, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(DI_DSAT_INV_V_PHASE, GPIO_PULL_UP_EN);   /* pin 140 - DI - DSAT Inverter Phase V */
    GPIO_setQualificationMode(DI_DSAT_INV_V_PHASE, GPIO_QUAL_3SAMPLE);

    GPIO_setPinConfig(GPIO_78_GPIO78); GPIO_setDirectionMode(DI_DSAT_INV_W_PHASE, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(DI_DSAT_INV_W_PHASE, GPIO_PULL_UP_EN);   /* pin 145 - DI - DSAT Inverter Phase W */
    GPIO_setQualificationMode(DI_DSAT_INV_W_PHASE, GPIO_QUAL_3SAMPLE);

    /* Buck/Boost DSAT */
    GPIO_setPinConfig(GPIO_80_GPIO80); GPIO_setDirectionMode(80U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(80U, GPIO_PULL_UP_EN);   /* pin 148 – DSAT BB               */
    GPIO_setQualificationMode(80U, GPIO_QUAL_3SAMPLE);

    /* DC Balance DSAT */
    GPIO_setPinConfig(GPIO_65_GPIO65); GPIO_setDirectionMode(65U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(65U, GPIO_PULL_UP_EN);   /* pin 111 – DSAT DC_Balance       */
    GPIO_setQualificationMode(65U, GPIO_QUAL_3SAMPLE);

    /* =========================================================================
     * CONTACTOR / SWITCH CONTROL OUTPUTS  (active-high unless noted)
     * ======================================================================= */
    GPIO_setPinConfig(GPIO_86_GPIO86); GPIO_setDirectionMode(86U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(86U, 1U);  /* pin 156 - input contactor OFF (active-low)    */

    GPIO_setPinConfig(GPIO_62_GPIO62); GPIO_setDirectionMode(62U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(62U, 0U);  /* pin 108 – DO Output Contactor Control         */

    GPIO_setPinConfig(GPIO_85_GPIO85); GPIO_setDirectionMode(85U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(85U, 1U);  /* pin 155 - soft-start contactor OFF (active-low) */

    GPIO_setPinConfig(GPIO_48_GPIO48); GPIO_setDirectionMode(48U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(48U, 0U);  /* pin 90  – DO Output STSW Control              */

    GPIO_setPinConfig(GPIO_61_GPIO61); GPIO_setDirectionMode(61U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(61U, 0U);  /* pin 107 – DO Back-feed Contactor Control      */

    /* =========================================================================
     * CONTACTOR / SWITCH STATUS INPUTS
     * ======================================================================= */
    GPIO_setPinConfig(GPIO_89_GPIO89); GPIO_setDirectionMode(89U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(89U, GPIO_PULL_UP_EN);   /* pin 171 – DI Input Contactor Status   */

    GPIO_setPinConfig(GPIO_44_GPIO44); GPIO_setDirectionMode(44U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(44U, GPIO_PULL_UP_EN);   /* pin 113 – DI Output Contactor Status  */

    GPIO_setPinConfig(GPIO_90_GPIO90); GPIO_setDirectionMode(90U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(90U, GPIO_PULL_UP_EN);   /* pin 172 – DI SS Contactor Status      */

    GPIO_setPinConfig(GPIO_87_GPIO87); GPIO_setDirectionMode(87U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(87U, GPIO_PULL_UP_EN);   /* pin 157 – DI Input Switch Status      */

    GPIO_setPinConfig(GPIO_32_GPIO32); GPIO_setDirectionMode(32U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(32U, GPIO_PULL_UP_EN);   /* pin 116 – DI Output Switch Status     */

    GPIO_setPinConfig(GPIO_81_GPIO81); GPIO_setDirectionMode(81U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(81U, GPIO_PULL_UP_EN);   /* pin 149 – DI Bypass Switch Status     */

    GPIO_setPinConfig(GPIO_79_GPIO79); GPIO_setDirectionMode(79U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(79U, GPIO_PULL_UP_EN);   /* pin 146 – DI Manual Bypass Switch     */

    GPIO_setPinConfig(GPIO_60_GPIO60); GPIO_setDirectionMode(60U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(60U, GPIO_PULL_UP_EN);   /* pin 105 – DI Battery Switch Status    */

    GPIO_setPinConfig(GPIO_91_GPIO91); GPIO_setDirectionMode(91U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(91U, GPIO_PULL_UP_EN);   /* pin 173 – DI External Battery Switch  */

    GPIO_setPinConfig(GPIO_221_GPIO221); GPIO_setDirectionMode(221U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(221U, GPIO_PULL_UP_EN);  /* pin 121 – DI Back-Feed Contactor St   */

    /* =========================================================================
     * WOUND COMPONENT OVER-TEMPERATURE INPUTS
     * ======================================================================= */
    GPIO_setPinConfig(GPIO_76_GPIO76); GPIO_setDirectionMode(76U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(76U, GPIO_PULL_UP_EN);   /* pin 143 – DI Rect Wound OT            */

    GPIO_setPinConfig(GPIO_77_GPIO77); GPIO_setDirectionMode(77U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(77U, GPIO_PULL_UP_EN);   /* pin 144 – DI Inv Wound OT             */

    GPIO_setPinConfig(GPIO_99_GPIO99); GPIO_setDirectionMode(99U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(99U, GPIO_PULL_UP_EN);   /* pin 17  – DI BB Wound OT              */

    /* =========================================================================
     * BLOCK OUTPUTS  (drive gate driver enable/disable pins)
     * ======================================================================= */
    GPIO_setPinConfig(GPIO_66_GPIO66); GPIO_setDirectionMode(RECT_BLOCK, GPIO_DIR_MODE_OUT);
    GPIO_writePin(RECT_BLOCK, 0U);  /* pin 112 - rectifier PWM gate disabled */

    GPIO_setPinConfig(GPIO_10_GPIO10); GPIO_setDirectionMode(INV_BLOCK, GPIO_DIR_MODE_OUT);
    GPIO_writePin(INV_BLOCK, 0U);   /* pin 1 - inverter PWM gate disabled */

    GPIO_setPinConfig(GPIO_38_GPIO38); GPIO_setDirectionMode(BB_BLOCK, GPIO_DIR_MODE_OUT);
    /* Same polarity as RECT_BLOCK/INV_BLOCK above: high enables the
     * external PWM gate, low blocks it -- was previously the opposite
     * convention here (low=enable), which meant the gate driver's own
     * hardware interpretation of "enable" never matched what firmware
     * thought it was asserting. */
    GPIO_writePin(BB_BLOCK, 0U);    /* pin 85 - buck-boost PWM gate disabled */

    GPIO_setPinConfig(GPIO_30_GPIO30); GPIO_setDirectionMode(DCBAL_BLOCK, GPIO_DIR_MODE_OUT);
    GPIO_writePin(DCBAL_BLOCK, 1U); /* pin 79  - DO DCBal Block */

    /* =========================================================================
     * TEMPERATURE MUX CONTROL OUTPUTS  (GPIO92/82/88/94 = S0/S1/S2/S3)
     * ======================================================================= */
    GPIO_setPinConfig(GPIO_92_GPIO92); GPIO_setDirectionMode(92U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(92U, 0U);  /* pin 174 – Temp MUX S0                         */

    GPIO_setPinConfig(GPIO_82_GPIO82); GPIO_setDirectionMode(82U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(82U, 0U);  /* pin 150 – Temp MUX S1                         */

    GPIO_setPinConfig(GPIO_88_GPIO88); GPIO_setDirectionMode(88U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(88U, 0U);  /* pin 170 – Temp MUX S2                         */

    GPIO_setPinConfig(GPIO_94_GPIO94); GPIO_setDirectionMode(94U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(94U, 0U);  /* pin 176 – Temp MUX S3                         */

    /* =========================================================================
     * MISCELLANEOUS
     * ======================================================================= */
    /* GPIO93 (pin175): DO Delta_I Relay Control */
    GPIO_setPinConfig(GPIO_93_GPIO93); GPIO_setDirectionMode(93U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(93U, 0U);

    /* GPIO40 (pin87):  DI Fan Fail_1 */
    GPIO_setPinConfig(GPIO_40_GPIO40); GPIO_setDirectionMode(40U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(40U, GPIO_PULL_UP_EN);

    /* GPIO224 (pin92): DI Fan Fail_2 */
    GPIO_setPinConfig(GPIO_224_GPIO224); GPIO_setDirectionMode(224U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(224U, GPIO_PULL_UP_EN);

    /* GPIO106 (pin20): DI Supply Failure [LD_save] */
    GPIO_setPinConfig(GPIO_106_GPIO106); GPIO_setDirectionMode(106U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(106U, GPIO_PULL_UP_EN);

    /* Sync Bus */
    GPIO_setPinConfig(GPIO_35_GPIO35); GPIO_setDirectionMode(35U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(35U, GPIO_PULL_UP_EN);  /* pin 71  – DI Sq Wave from Master  */

    GPIO_setPinConfig(GPIO_41_GPIO41); GPIO_setDirectionMode(41U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(41U, 0U);             /* pin 89  – DO Sq Wave Output         */

    GPIO_setPinConfig(GPIO_103_GPIO103); GPIO_setDirectionMode(103U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(103U, GPIO_PULL_UP_EN); /* pin 126 – DI Spare Bus high freq  */

    GPIO_setPinConfig(GPIO_15_GPIO15); GPIO_setDirectionMode(15U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(15U, 0U);             /* pin 7   – ADC mux select: 0=Vout, 1=Bypass */

    /* Bypass fail bus */
    GPIO_setPinConfig(GPIO_20_GPIO20); GPIO_setDirectionMode(20U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(20U, GPIO_PULL_UP_EN);  /* pin 13 – DI Bypass fail bus       */

    GPIO_setPinConfig(GPIO_21_GPIO21); GPIO_setDirectionMode(21U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(21U, 0U);             /* pin 14 – DO Bypass fail status      */

    /* Bypass STSW bus */
    GPIO_setPinConfig(GPIO_16_GPIO16); GPIO_setDirectionMode(16U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(16U, GPIO_PULL_UP_EN);  /* pin 8  – DI Bypass STSW ON Bus   */

    GPIO_setPinConfig(GPIO_17_GPIO17); GPIO_setDirectionMode(17U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(17U, 0U);             /* pin 9  – DO Bypass STSW On/Off     */

    /* Inverter STSW/Contactor bus */
    GPIO_setPinConfig(GPIO_33_GPIO33); GPIO_setDirectionMode(33U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(33U, GPIO_PULL_UP_EN);  /* pin 69 – DI Inv STSW ON Bus      */

    GPIO_setPinConfig(GPIO_34_GPIO34); GPIO_setDirectionMode(34U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(34U, 0U);             /* pin 70 – DO Inv STSW On signal     */

    /* GPIO31 (pin158): DI Steck_Ok (parallel cable connected) */
    GPIO_setPinConfig(GPIO_31_GPIO31); GPIO_setDirectionMode(31U, GPIO_DIR_MODE_IN);
    GPIO_setPullUp(31U, GPIO_PULL_UP_EN);
}

void GPIO_Setup_CPU2(void)
{
    g_cpu1_cpu2_gpio_setup_seen = 0U;

#ifdef __TI_COMPILER_VERSION__
    SysCtl_selectCPUForPeripheralInstance(SYSCTL_CPUSEL_SPIA,
                                          SYSCTL_CPUSEL_CPU2);
    SysCtl_selectCPUForPeripheralInstance(SYSCTL_CPUSEL_SCIA,
                                          SYSCTL_CPUSEL_CPU2);
    SysCtl_selectCPUForPeripheralInstance(SYSCTL_CPUSEL_SCIB,
                                          SYSCTL_CPUSEL_CPU2);
    SysCtl_selectCPUForPeripheralInstance(SYSCTL_CPUSEL_CANA,
                                          SYSCTL_CPUSEL_CPU2);
    SysCtl_selectCPUForPeripheralInstance(SYSCTL_CPUSEL_MCANA,
                                          SYSCTL_CPUSEL_CPU2);
    SysCtl_selectCPUForPeripheralInstance(SYSCTL_CPUSEL_USBA,
                                          SYSCTL_CPUSEL_CPU2);
    HWREG(DEVCFG_BASE + SYSCTL_O_CPUSEL5) |= SYSCTL_CPUSEL5_SCI_B;
    SysCtl_setPeripheralAccessControl(SYSCTL_ACCESS_SPIA,
                                      SYSCTL_ACCESS_CPUX,
                                      SYSCTL_ACCESS_FULL);
    SysCtl_setPeripheralAccessControl(SYSCTL_ACCESS_SCIA,
                                      SYSCTL_ACCESS_CPUX,
                                      SYSCTL_ACCESS_FULL);
    SysCtl_setPeripheralAccessControl(SYSCTL_ACCESS_SCIB,
                                      SYSCTL_ACCESS_CPUX,
                                      SYSCTL_ACCESS_FULL);
    SysCtl_setPeripheralAccessControl(SYSCTL_ACCESS_CANA,
                                      SYSCTL_ACCESS_CPUX,
                                      SYSCTL_ACCESS_FULL);
    SysCtl_setPeripheralAccessControl(SYSCTL_ACCESS_MCANA,
                                      SYSCTL_ACCESS_CPUX,
                                      SYSCTL_ACCESS_FULL);
    SysCtl_setPeripheralAccessControl(SYSCTL_ACCESS_USBA,
                                      SYSCTL_ACCESS_CPUX,
                                      SYSCTL_ACCESS_FULL);

    g_cpu1_scib_cpusel5_readback =
        HWREG(DEVCFG_BASE + SYSCTL_O_CPUSEL5);
    g_cpu1_scib_access_readback =
        SysCtl_getPeripheralAccessControl(SYSCTL_ACCESS_SCIB,
                                          SYSCTL_ACCESS_CPUX);
#endif

    /* =========================================================================
     * Transfer ownership of communication GPIOs to CPU2
     * CPU1 has already set the mux/direction; CPU2 just takes master control.
     * ======================================================================= */

    /* SCIB HMI: GPIO14(TX pin6), GPIO11(RX pin2), GPIO51(485 DIR pin95) */
    GPIO_setControllerCore(14U,  GPIO_CORE_CPU2);
    GPIO_setControllerCore(11U,  GPIO_CORE_CPU2);
    GPIO_setControllerCore(51U,  GPIO_CORE_CPU2);

#ifdef __TI_COMPILER_VERSION__
    g_cpu1_scib_gpacsel2_readback =
        HWREG(GPIOCTRL_BASE + GPIO_O_GPACSEL2);
#endif
    g_cpu1_cpu2_gpio_setup_seen = 1U;

    /* SCIA Modbus: GPIO12(TX pin4), GPIO13(RX pin5), GPIO53(485 DIR pin97) */
    GPIO_setControllerCore(12U,  GPIO_CORE_CPU2);
    GPIO_setControllerCore(13U,  GPIO_CORE_CPU2);
    GPIO_setControllerCore(53U,  GPIO_CORE_CPU2);

    /* SPIA: GPIO54(MOSI pin98), GPIO59(MISO pin104), GPIO56(CLK pin101) */
    GPIO_setControllerCore(54U,  GPIO_CORE_CPU2);
    GPIO_setControllerCore(59U,  GPIO_CORE_CPU2);
    GPIO_setControllerCore(56U,  GPIO_CORE_CPU2);

    /* Chip selects: GPIO57(FRAM pin102), GPIO50(RTC pin94) */
    GPIO_setControllerCore(57U,  GPIO_CORE_CPU2);
    GPIO_setControllerCore(50U,  GPIO_CORE_CPU2);

    /* USB: GPIO42(DM pin130), GPIO43(DP pin131) */
    GPIO_setControllerCore(42U,  GPIO_CORE_CPU2);
    GPIO_setControllerCore(43U,  GPIO_CORE_CPU2);

    /* CAN Display: GPIO58(RX pin103), GPIO71(TX pin136) */
    GPIO_setControllerCore(58U,  GPIO_CORE_CPU2);
    GPIO_setControllerCore(71U,  GPIO_CORE_CPU2);

    /* CAN FD Parallel: GPIO36(RX pin83), GPIO37(TX pin84) */
    GPIO_setControllerCore(36U,  GPIO_CORE_CPU2);
    GPIO_setControllerCore(37U,  GPIO_CORE_CPU2);

    /* CPU2-owned power-stage control outputs. */
    GPIO_setControllerCore(85U,  GPIO_CORE_CPU2);  /* rectifier SS */
    GPIO_setControllerCore(86U,  GPIO_CORE_CPU2);  /* rectifier main */
    GPIO_setControllerCore(34U,  GPIO_CORE_CPU2);  /* output contactor */
    GPIO_setControllerCore(17U,  GPIO_CORE_CPU2);  /* bypass STSW 1 */
    GPIO_setControllerCore(48U,  GPIO_CORE_CPU2);  /* bypass STSW 2 */

    /* GPIO72: CPU2 1 ms main ISR (ISR_CPU2_TIMER0) timing output */
    GPIO_setPinConfig(GPIO_72_GPIO72);
    GPIO_setPadConfig(72U, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(72U, GPIO_DIR_MODE_OUT);
    GPIO_writePin(72U, 0U);

    /* Benchmark GPIO for ISR activity */
    GPIO_setControllerCore(72U, GPIO_CORE_CPU2);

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
    GPIO_writePin(50U, 1U);   /* RTC CS deasserted  */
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

    /* GPIO72 is configured above before ownership is transferred to CPU2. */
}
