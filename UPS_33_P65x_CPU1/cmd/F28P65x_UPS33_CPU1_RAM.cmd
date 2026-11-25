/*******************************************************************************
 * F28P65x_UPS33_CPU1_RAM.cmd
 * RAM Linker Command File – TMS320F28P650DK8  UPS_33_P65x  CPU1  (Debug/RAM build)
 *
 * All code and data placed in RAM – no flash copy required.
 * Used for rapid debug iterations; switch to F28P65x_UPS33_CPU1.cmd for flash.
 *
 * Note: CLA program still copied to RAMLS8_9_CLA by CLA_Init().
 ******************************************************************************/

MEMORY
{
PAGE 0:  /* Program space */

    BEGIN           : origin = 0x080000, length = 0x000002

    /* All CPU1 code runs from RAMD0 + RAMD1 in RAM build                     */
    RAMD0           : origin = 0x00C000, length = 0x004000  /* 16 KB  code     */
    RAMD1           : origin = 0x010000, length = 0x004000  /* 16 KB  code ovf */

    /* CLA program RAM                                                         */
    RAMLS8_9_CLA    : origin = 0x004000, length = 0x004000  /* 16 KB           */

    FLASH_BANK0     : origin = 0x080002, length = 0x01FFFE  /* unused in RAM build */

    RESET           : origin = 0x3FFFC0, length = 0x000002

PAGE 1:  /* Data space */

    RAMM1           : origin = 0x000400, length = 0x000400  /* 1 KB  M1 SARAM  */

    RAMLS0LS1LS2    : origin = 0x008000, length = 0x001800  /* 6 KB CLA shared */

    RAMLS3          : origin = 0x009800, length = 0x000800  /* 2 KB – stack    */
    RAMLS4          : origin = 0x00A000, length = 0x000800  /* 2 KB            */
    RAMLS5          : origin = 0x00A800, length = 0x000800  /* 2 KB            */
    RAMLS6          : origin = 0x00B000, length = 0x000800  /* 2 KB            */
    RAMLS7          : origin = 0x00B800, length = 0x000800  /* 2 KB            */

    /* D2-D5 are released to CPU2 in the dual-core RAM debug flow. Do not
     * place CPU1 data there.                                                */
    RAMD2           : origin = 0x01A000, length = 0x002000  /* 8 KB            */
    RAMD3           : origin = 0x01C000, length = 0x002000  /* 8 KB            */
    RAMD4           : origin = 0x01E000, length = 0x002000  /* 8 KB            */
    RAMD5           : origin = 0x020000, length = 0x002000  /* 8 KB            */

    RAMGS0          : origin = 0x014000, length = 0x002000  /* 8 KB            */
    RAMGS1          : origin = 0x016000, length = 0x002000  /* 8 KB            */
    RAMGS2          : origin = 0x018000, length = 0x002000  /* 8 KB            */
    RAMGS3          : origin = 0x01A000, length = 0x002000  /* 8 KB (alias)    */

    CPU1TOCPU2RAM   : origin = 0x03A000, length = 0x000400
    CPU2TOCPU1RAM   : origin = 0x03B000, length = 0x000400
}

SECTIONS
{
   codestart           : > BEGIN,          PAGE = 0, ALIGN(8)
   .text               : > RAMD0,          PAGE = 0, ALIGN(8)
   .cinit              : > RAMD0,          PAGE = 0, ALIGN(8)
   .init_array         : > RAMD0,          PAGE = 0, ALIGN(8)
   .pinit              : > RAMD0,          PAGE = 0, ALIGN(8)
   .switch             : > RAMD0,          PAGE = 0, ALIGN(8)
   .reset              : > RESET,          PAGE = 0, TYPE = DSECT
   .const              : > RAMD0,          PAGE = 0, ALIGN(8)
   .econst             : > RAMD0,          PAGE = 0, ALIGN(8)

   /* In RAM build ramfuncs simply run from RAMD0 with no copy needed         */
   .TI.ramfunc         : > RAMD0,          PAGE = 0, ALIGN(8)

   /* CLA program – still needs to be placed in CLA-accessible RAM            */
   Cla1Prog            : LOAD = RAMD1,
                         RUN  = RAMLS8_9_CLA,
                         PAGE = 0,
                         LOAD_START(Cla1ProgLoadStart),
                         LOAD_SIZE(Cla1ProgLoadSize),
                         RUN_START(Cla1ProgRunStart),
                         ALIGN(4)

   .const_cla          : LOAD = RAMD1,
                         RUN  = RAMLS8_9_CLA,
                         PAGE = 0,
                         RUN_START(Cla1ConstRunStart),
                         LOAD_START(Cla1ConstLoadStart),
                         LOAD_SIZE(Cla1ConstLoadSize),
                         ALIGN(4)

   CpuToClaMsg         : > RAMLS0LS1LS2,   PAGE = 1
   ClaToCpuMsg         : > RAMLS0LS1LS2,   PAGE = 1
   Cla1Data            : > RAMLS0LS1LS2,   PAGE = 1
   .scratchpad         : > RAMLS0LS1LS2,   PAGE = 1
   .bss_cla            : > RAMLS0LS1LS2,   PAGE = 1

   MSGRAM_CPU1_TO_CPU2 : > CPU1TOCPU2RAM,  PAGE = 1, type = NOINIT
   MSGRAM_CPU2_TO_CPU1 : > CPU2TOCPU1RAM,  PAGE = 1, type = NOINIT

    .stack              : > RAMLS3,         PAGE = 1
    .rect_ctrl          : > RAMGS0,         PAGE = 1
    .inv_ctrl           : > RAMGS1,         PAGE = 1
    .bb_ctrl            : > RAMGS2,         PAGE = 1
    .dcbal_ctrl         : > RAMGS2,         PAGE = 1
    .prot_data          : > RAMLS4,         PAGE = 1
    .fan_data           : > RAMLS5,         PAGE = 1
    .pwm_data           : > RAMLS6,         PAGE = 1
    .adc_data           : > RAMLS7,         PAGE = 1
    .cio                : > RAMM1,          PAGE = 1
    .sysmem             : >> RAMLS4 | RAMLS5 | RAMLS6 | RAMLS7,
                           PAGE = 1
    .esysmem            : >> RAMLS4 | RAMLS5 | RAMLS6 | RAMLS7,
                           PAGE = 1
    .bss                : >> RAMGS0 | RAMGS1 | RAMGS2 | RAMLS4 | RAMLS5 | RAMLS6 | RAMLS7,
                           PAGE = 1
    .data               : >> RAMGS0 | RAMGS1 | RAMGS2 | RAMLS4 | RAMLS5 | RAMLS6 | RAMLS7,
                           PAGE = 1
}
