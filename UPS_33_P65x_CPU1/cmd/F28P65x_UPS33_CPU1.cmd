/*******************************************************************************
 * F28P65x_UPS33_CPU1.cmd
 * Flash Linker Command File – TMS320F28P650DK8  UPS_33_P65x  CPU1
 * (Rectifier / Inverter / Buck-Boost / DC-Balancer control)
 *
 * Memory map:
 *   .TI.ramfunc  LOAD flash → RUN RAMD0  (0x00C000, 16 KB, PAGE 0)
 *   Cla1Prog     LOAD flash → RUN RAMLS8_9_CLA (0x004000, PAGE 0)
 *   .text scatter-loads across FLASH_BANK0 | FLASH_BANK1
 *   Data sections in PAGE 1 RAMLS / RAMGS regions
 *   IPC message RAMs: CPU1TOCPU2RAM / CPU2TOCPU1RAM
 *
 * CPU1 owns FLASH_BANK0 (0x080000) and FLASH_BANK1 (0x0A0000).
 * CPU2 owns FLASH_BANK2 (0x0C0000) and FLASH_BANK3 (0x0E0000).
 ******************************************************************************/

MEMORY
{
PAGE 0:  /* Program space */

    BEGIN           : origin = 0x080000, length = 0x000002  /* Boot entry point */

    /* Hot-path RAM (ISRs, ADC read, PWM update) – LOAD=flash, RUN=here        */
    RAMD0           : origin = 0x00C000, length = 0x004000  /* 16 KB RAMD0      */

    /* CLA program RAM (CLA-space view of LS8/LS9, CPU copies at startup)      */
    RAMLS8_9_CLA    : origin = 0x004000, length = 0x004000  /* 16 KB LS8+LS9   */

    FLASH_BANK0     : origin = 0x080002, length = 0x01FFFE  /* 128 KB CPU1      */
    FLASH_BANK1     : origin = 0x0A0000, length = 0x020000  /* 128 KB CPU1      */

    RESET           : origin = 0x3FFFC0, length = 0x000002

PAGE 1:  /* Data space */

    RAMM1           : origin = 0x000400, length = 0x000400  /* 1 KB  M1 SARAM  */

    /* LS0-LS2: configured CPU+CLA1 by CLA_Init() for CLA message RAM          */
    RAMLS0LS1LS2    : origin = 0x008000, length = 0x001800  /* 6 KB             */

    /* LS3-LS7: CPU-only local shared RAM                                       */
    RAMLS3LS4       : origin = 0x009800, length = 0x001000  /* 4 KB – stack     */
    RAMLS5          : origin = 0x00A800, length = 0x000800  /* 2 KB             */
    RAMLS6          : origin = 0x00B000, length = 0x000800  /* 2 KB             */
    RAMLS7          : origin = 0x00B800, length = 0x000800  /* 2 KB             */

    /* D-RAM banks D2-D5 are released to CPU2 by CPU1 at startup. RAMD0 stays
     * CPU1-owned for ramfunc execution.                                        */
    RAMD2           : origin = 0x01A000, length = 0x002000  /* 8 KB             */
    RAMD3           : origin = 0x01C000, length = 0x002000  /* 8 KB             */
    RAMD4           : origin = 0x01E000, length = 0x002000  /* 8 KB             */
    RAMD5           : origin = 0x020000, length = 0x002000  /* 8 KB             */

    /* Global shared RAM – data for rectifier/inverter/buckboost state          */
    RAMGS0          : origin = 0x010000, length = 0x002000  /* 8 KB             */
    RAMGS1          : origin = 0x012000, length = 0x002000  /* 8 KB             */
    RAMGS2          : origin = 0x014000, length = 0x002000  /* 8 KB             */
    RAMGS3          : origin = 0x016000, length = 0x002000  /* 8 KB             */
    RAMGS4          : origin = 0x018000, length = 0x002000  /* 8 KB             */

    /* IPC inter-processor message RAM                                          */
    CPU1TOCPU2RAM   : origin = 0x03A000, length = 0x000400  /* CPU1→CPU2 IPC    */
    CPU2TOCPU1RAM   : origin = 0x03B000, length = 0x000400  /* CPU2→CPU1 IPC    */
}

SECTIONS
{
   /* -------------------------------------------------------------------------
    * CPU code and constants – reside in flash
    * ---------------------------------------------------------------------- */
   codestart           : > BEGIN,         PAGE = 0, ALIGN(8)
   .text               : >> FLASH_BANK0 | FLASH_BANK1,
                                          PAGE = 0, ALIGN(8)
   .cinit              : > FLASH_BANK0,   PAGE = 0, ALIGN(8)
   .init_array         : > FLASH_BANK0,   PAGE = 0, ALIGN(8)
   .pinit              : > FLASH_BANK0,   PAGE = 0, ALIGN(8)
   .switch             : > FLASH_BANK0,   PAGE = 0, ALIGN(8)
   .reset              : > RESET,         PAGE = 0, TYPE = DSECT
   .const              : > FLASH_BANK0,   PAGE = 0, ALIGN(8)
   .econst             : > FLASH_BANK0,   PAGE = 0, ALIGN(8)
   /* FastRTS log/exp lookup tables must be stored in flash for standalone
    * boot.  If left unassigned, the linker auto-places this initialized
    * section in RAMLS8/9 and hex2000 emits a non-flash range that C2Prog
    * rejects as a sector violation. */
   FPUmathTables       : > FLASH_BANK0,   PAGE = 0, ALIGN(8)

   /* -------------------------------------------------------------------------
    * Hot-path code: LOAD from flash, RUN in RAMD0
    * CopyRamfuncs() in main_cpu1.c performs the flash→RAM copy at startup.
    * Includes: ISR_EPWM1, ISR_CPUTIMER0, ISR_CPUTIMER1, ADC read, PWM update
    * ---------------------------------------------------------------------- */
   .TI.ramfunc         : LOAD = FLASH_BANK0,
                         RUN  = RAMD0,
                         PAGE = 0,
                         LOAD_START(RamfuncsLoadStart),
                         LOAD_SIZE(RamfuncsLoadSize),
                         RUN_START(RamfuncsRunStart),
                         ALIGN(8)

   /* -------------------------------------------------------------------------
    * CLA program and constants: LOAD from flash, RUN from RAMLS8_9_CLA
    * CopyClaProg() copies Cla1Prog to the LS8 CPU alias (0x022000) at startup.
    * CLA Task 1: fast DC OV check + CPU1/CPU2 watchdog (triggers at 2×Fsw)
    * ---------------------------------------------------------------------- */
   Cla1Prog            : LOAD = FLASH_BANK0,
                         RUN  = RAMLS8_9_CLA,
                         PAGE = 0,
                         LOAD_START(Cla1ProgLoadStart),
                         LOAD_SIZE(Cla1ProgLoadSize),
                         RUN_START(Cla1ProgRunStart),
                         ALIGN(4)

   .const_cla          : LOAD = FLASH_BANK0,
                         RUN  = RAMLS8_9_CLA,
                         PAGE = 0,
                         RUN_START(Cla1ConstRunStart),
                         LOAD_START(Cla1ConstLoadStart),
                         LOAD_SIZE(Cla1ConstLoadSize),
                         ALIGN(4)

   /* -------------------------------------------------------------------------
    * CLA data and CPU-CLA message passing (in shared LS0-LS2)
    * LS0-LS2 configured CPU+CLA1 by CLA_Init() at startup.
    * ---------------------------------------------------------------------- */
   CpuToClaMsg         : > RAMLS0LS1LS2,  PAGE = 1
   ClaToCpuMsg         : > RAMLS0LS1LS2,  PAGE = 1
   Cla1Data            : > RAMLS0LS1LS2,  PAGE = 1
   .scratchpad         : > RAMLS0LS1LS2,  PAGE = 1
   .bss_cla            : > RAMLS0LS1LS2,  PAGE = 1

   /* -------------------------------------------------------------------------
    * IPC inter-processor message RAM
    * CPU1ToCpu2_t placed in CPU1TOCPU2RAM; CPU2ToCpu1_t in CPU2TOCPU1RAM
    * ---------------------------------------------------------------------- */
   MSGRAM_CPU1_TO_CPU2 : > CPU1TOCPU2RAM, PAGE = 1, type = NOINIT
   MSGRAM_CPU2_TO_CPU1 : > CPU2TOCPU1RAM, PAGE = 1, type = NOINIT

   /* -------------------------------------------------------------------------
    * CPU1 data sections
    * ---------------------------------------------------------------------- */
   .stack              : > RAMLS3LS4,     PAGE = 1
   .rect_ctrl          : > RAMGS0,        PAGE = 1  /* RectifierCtrl_t state    */
   .inv_ctrl           : > RAMGS1,        PAGE = 1  /* InverterCtrl_t state     */
   .bb_ctrl            : > RAMGS2,        PAGE = 1  /* BuckBoostCtrl_t state    */
   .dcbal_ctrl         : > RAMGS2,        PAGE = 1  /* DcBalancerCtrl_t state   */
   .prot_data          : > RAMGS3,        PAGE = 1  /* Protection state         */
   .fan_data           : > RAMGS3,        PAGE = 1  /* FanCtrl_t state + temps  */
   .pwm_data           : > RAMGS4,        PAGE = 1  /* PWM duty/period buffers  */
   .adc_data           : > RAMLS5,        PAGE = 1  /* ADC raw + scaled buffers */
   .cio                : > RAMM1,         PAGE = 1
   .sysmem             : > RAMLS6,        PAGE = 1
   .esysmem            : > RAMLS7,        PAGE = 1
   .bss                : >> RAMGS4 | RAMLS5 | RAMLS6 | RAMLS7,
                          PAGE = 1
   .data               : >> RAMGS4 | RAMLS5 | RAMLS6 | RAMLS7,
                          PAGE = 1
}
