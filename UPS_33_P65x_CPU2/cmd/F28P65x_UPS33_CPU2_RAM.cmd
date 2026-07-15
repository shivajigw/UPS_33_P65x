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

    BEGIN_CPU2      : origin = 0x0C0000, length = 0x000002
    RAMD0_CPU2      : origin = 0x00C000, length = 0x004000  /* 16 KB code     */
    RAMD1_CPU2      : origin = 0x010000, length = 0x004000  /* 16 KB overflow */
    FLASH_BANK2     : origin = 0x0C0002, length = 0x01FFFE  /* unused in RAM  */
    RESET_CPU2      : origin = 0x3FFFC0, length = 0x000002

PAGE 1:

    RAMLS0_CPU2     : origin = 0x008000, length = 0x000800
    RAMLS1_CPU2     : origin = 0x008800, length = 0x000800
    RAMLS2_CPU2     : origin = 0x009000, length = 0x000800
    RAMLS3_CPU2     : origin = 0x009800, length = 0x000800  /* stack          */
    RAMLS4_CPU2     : origin = 0x00A000, length = 0x000800
    RAMLS5_CPU2     : origin = 0x00A800, length = 0x000800
    RAMLS6_CPU2     : origin = 0x00B000, length = 0x000800
    RAMLS7_CPU2     : origin = 0x00B800, length = 0x000800

    RAMD2_CPU2      : origin = 0x01A000, length = 0x002000
    RAMD3_CPU2      : origin = 0x01C000, length = 0x002000
    RAMD4_CPU2      : origin = 0x01E000, length = 0x002000
    RAMD5_CPU2      : origin = 0x020000, length = 0x002000

    RAMGS6          : origin = 0x01C000, length = 0x002000
    RAMGS7          : origin = 0x01E000, length = 0x002000
    RAMGS8          : origin = 0x020000, length = 0x002000

    CPU1TOCPU2RAM   : origin = 0x03A000, length = 0x000400
    CPU2TOCPU1RAM   : origin = 0x03B000, length = 0x000400
}

SECTIONS
{
   codestart           : > BEGIN_CPU2,    PAGE = 0, ALIGN(8)
   .text               : > RAMD0_CPU2,    PAGE = 0, ALIGN(8)
   .cinit              : > RAMD0_CPU2,    PAGE = 0, ALIGN(8)
   .init_array         : > RAMD0_CPU2,    PAGE = 0, ALIGN(8)
   .pinit              : > RAMD0_CPU2,    PAGE = 0, ALIGN(8)
   .switch             : > RAMD0_CPU2,    PAGE = 0, ALIGN(8)
   .reset              : > RESET_CPU2,    PAGE = 0, TYPE = DSECT
   .const              : > RAMD0_CPU2,    PAGE = 0, ALIGN(8)
   .econst             : > RAMD0_CPU2,    PAGE = 0, ALIGN(8)
   .TI.ramfunc         : > RAMD0_CPU2,    PAGE = 0, ALIGN(8)

   MSGRAM_CPU1_TO_CPU2 : > CPU1TOCPU2RAM, PAGE = 1, type = NOINIT
   MSGRAM_CPU2_TO_CPU1 : > CPU2TOCPU1RAM, PAGE = 1, type = NOINIT

   .stack              : > RAMLS3_CPU2,   PAGE = 1
   .bss                : > RAMD2_CPU2,    PAGE = 1
   .data               : > RAMD2_CPU2,    PAGE = 1
   .sysmem             : > RAMD2_CPU2,    PAGE = 1
   .esysmem            : > RAMD2_CPU2,    PAGE = 1
   .meter_data         : > RAMD2_CPU2,    PAGE = 1
   .seq_data           : > RAMD3_CPU2,    PAGE = 1
   .modbus_buf         : > RAMD3_CPU2,    PAGE = 1
   .fault_log          : > RAMD4_CPU2,    PAGE = 1
   .wave_capture       : > RAMD5_CPU2,    PAGE = 1
   .param_log          : > RAMGS6,        PAGE = 1
   .hmi_buf            : > RAMGS7,        PAGE = 1
   .cio                : > RAMGS8,        PAGE = 1
}
