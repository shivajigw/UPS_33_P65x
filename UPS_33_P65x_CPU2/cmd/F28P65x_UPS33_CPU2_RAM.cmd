/*******************************************************************************
 * F28P65x_UPS33_CPU2_RAM.cmd
 * RAM Linker Command File – TMS320F28P650DK8  UPS_33_P65x  CPU2  (Debug/RAM build)
 *
 * All CPU2 code and data placed in RAM. No flash copy required.
 * Used for rapid debug iterations on CPU2.
 ******************************************************************************/

MEMORY
{
PAGE 0:

    /* Do not place CPU2 RAM-debug code in RAMD0/RAMD1: CPU1 uses RAMD0 for
     * flash-build ramfuncs including ISR_EPWM1. Overlap here corrupts CPU1
     * interrupt code and shows up as an illegal-instruction trap when EPWM1
     * starts running. */
    BEGIN_CPU2      : origin = 0x008000, length = 0x000002  /* CPU2 RAMD2 entry */
    RAMD2_CPU2_P    : origin = 0x008002, length = 0x001FFE  /* 8 KB code        */
    RAMD3_CPU2_P    : origin = 0x00A000, length = 0x002000  /* 8 KB overflow    */
    RESET_CPU2      : origin = 0x3FFFC0, length = 0x000002

PAGE 1:

    RAMD4_CPU2      : origin = 0x00C000, length = 0x002000
    RAMD5_CPU2      : origin = 0x00E000, length = 0x002000

    CPU1TOCPU2RAM   : origin = 0x03A000, length = 0x000400
    CPU2TOCPU1RAM   : origin = 0x03B000, length = 0x000400
}

SECTIONS
{
   codestart           : > BEGIN_CPU2,    PAGE = 0, ALIGN(8)
   .text               : >> RAMD2_CPU2_P | RAMD3_CPU2_P, PAGE = 0, ALIGN(8)
   .cinit              : >> RAMD2_CPU2_P | RAMD3_CPU2_P, PAGE = 0, ALIGN(8)
   .init_array         : >> RAMD2_CPU2_P | RAMD3_CPU2_P, PAGE = 0, ALIGN(8)
   .pinit              : >> RAMD2_CPU2_P | RAMD3_CPU2_P, PAGE = 0, ALIGN(8)
   .switch             : >> RAMD2_CPU2_P | RAMD3_CPU2_P, PAGE = 0, ALIGN(8)
   .reset              : > RESET_CPU2,    PAGE = 0, TYPE = DSECT
   .const              : >> RAMD2_CPU2_P | RAMD3_CPU2_P, PAGE = 0, ALIGN(8)
   .econst             : >> RAMD2_CPU2_P | RAMD3_CPU2_P, PAGE = 0, ALIGN(8)
   .TI.ramfunc         : LOAD = RAMD2_CPU2_P,
                         RUN  = RAMD2_CPU2_P,
                         PAGE = 0, ALIGN(8),
                         LOAD_START(RamfuncsLoadStart),
                         LOAD_SIZE(RamfuncsLoadSize),
                         RUN_START(RamfuncsRunStart)

   MSGRAM_CPU1_TO_CPU2 : > CPU1TOCPU2RAM, PAGE = 1, type = NOINIT
   MSGRAM_CPU2_TO_CPU1 : > CPU2TOCPU1RAM, PAGE = 1, type = NOINIT

   .stack              : > RAMD4_CPU2,    PAGE = 1
   .cpu2_debug         : > RAMD4_CPU2,    PAGE = 1
   .bss                : >> RAMD4_CPU2 | RAMD5_CPU2, PAGE = 1
   .data               : >> RAMD4_CPU2 | RAMD5_CPU2, PAGE = 1
   .sysmem             : > RAMD4_CPU2,    PAGE = 1
   .esysmem            : > RAMD5_CPU2,    PAGE = 1
   .meter_data         : > RAMD4_CPU2,    PAGE = 1
   .seq_data           : > RAMD5_CPU2,    PAGE = 1
   .modbus_buf         : > RAMD4_CPU2,    PAGE = 1
   .fault_log          : > RAMD4_CPU2,    PAGE = 1
   .wave_capture       : > RAMD5_CPU2,    PAGE = 1
   .param_log          : > RAMD4_CPU2,    PAGE = 1
   .hmi_buf            : > RAMD4_CPU2,    PAGE = 1
   .cio                : > RAMD5_CPU2,    PAGE = 1
}
