/*******************************************************************************
 * F28P65x_UPS33_CPU2.cmd
 * Flash Linker Command File – TMS320F28P650DK8  UPS_33_P65x  CPU2
 * (Metering / Sequencer / HMI / Fault Diagnosis / Modbus)
 *
 * CPU2 owns FLASH_BANK2 (0x0C0000) and FLASH_BANK3 (0x0E0000).
 * CPU2 has its own local RAM regions.
 *
 * On TMS320F28P650x, CPU2 has access to:
 *   Its own RAMLS banks (LS0-LS7 in CPU2 address space)
 *   Shared RAMGS banks (via ownership/arbitration)
 *   IPC message RAM (CPU1TOCPU2RAM read-only from CPU2 perspective)
 *
 * CPU2 boot: CPU1 kicks off CPU2 via IPC handshake after its own init.
 ******************************************************************************/

MEMORY
{
PAGE 0:  /* Program space (CPU2) */

    /* CPU2 starts from its boot ROM then jumps to application in flash      */
    BEGIN_CPU2      : origin = 0x0C0000, length = 0x000002  /* FLASH_BANK2 start */

    /* Hot-path RAM: .TI.ramfunc runs from CPU2's RAMD  */
    RAMD0_CPU2      : origin = 0x00C000, length = 0x004000  /* 16 KB (CPU2 alias) */

    FLASH_BANK2     : origin = 0x0C0002, length = 0x01FFFE  /* 128 KB CPU2 flash  */
    FLASH_BANK3     : origin = 0x0E0000, length = 0x020000  /* 128 KB CPU2 flash  */

    RESET_CPU2      : origin = 0x3FFFC0, length = 0x000002

PAGE 1:  /* Data space (CPU2) */

    /* CPU2 local shared RAM (LS banks in CPU2 address space) */
    RAMLS0_CPU2     : origin = 0x008000, length = 0x000800  /* 2 KB             */
    RAMLS1_CPU2     : origin = 0x008800, length = 0x000800  /* 2 KB             */
    RAMLS2_CPU2     : origin = 0x009000, length = 0x000800  /* 2 KB             */
    RAMLS3_CPU2     : origin = 0x009800, length = 0x000800  /* 2 KB – stack     */
    RAMLS4_CPU2     : origin = 0x00A000, length = 0x000800  /* 2 KB             */
    RAMLS5_CPU2     : origin = 0x00A800, length = 0x000800  /* 2 KB             */
    RAMLS6_CPU2     : origin = 0x00B000, length = 0x000800  /* 2 KB             */
    RAMLS7_CPU2     : origin = 0x00B800, length = 0x000800  /* 2 KB             */

    /* CPU2 data RAM (D-RAM banks) */
    RAMD2_CPU2      : origin = 0x01A000, length = 0x002000  /* 8 KB             */
    RAMD3_CPU2      : origin = 0x01C000, length = 0x002000  /* 8 KB             */
    RAMD4_CPU2      : origin = 0x01E000, length = 0x002000  /* 8 KB             */
    RAMD5_GS9_CPU2  : origin = 0x020000, length = 0x004000  /* 16 KB contiguous */

    /* Global shared RAM (CPU2 access – metering/logging buffers) */

    /* IPC message RAM: CPU1→CPU2 (read-only from CPU2) CPU2→CPU1 (write)   */
    CPU1TOCPU2RAM   : origin = 0x03A000, length = 0x000400
    CPU2TOCPU1RAM   : origin = 0x03B000, length = 0x000400
}

SECTIONS
{
   /* -------------------------------------------------------------------------
    * CPU2 code in flash
    * ---------------------------------------------------------------------- */
   codestart           : > BEGIN_CPU2,    PAGE = 0, ALIGN(8)
   .text               : >> FLASH_BANK2 | FLASH_BANK3,
                                          PAGE = 0, ALIGN(8)
   .cinit              : > FLASH_BANK2,   PAGE = 0, ALIGN(8)
   .init_array         : > FLASH_BANK2,   PAGE = 0, ALIGN(8)
   .pinit              : > FLASH_BANK2,   PAGE = 0, ALIGN(8)
   .switch             : > FLASH_BANK2,   PAGE = 0, ALIGN(8)
   .reset              : > RESET_CPU2,    PAGE = 0, TYPE = DSECT
   .const              : > FLASH_BANK2,   PAGE = 0, ALIGN(8)
   .econst             : > FLASH_BANK2,   PAGE = 0, ALIGN(8)

   /* Hot-path code (1ms ISR, IPC handler) runs from RAM */
   .TI.ramfunc         : LOAD = FLASH_BANK2,
                         RUN  = RAMD0_CPU2,
                         PAGE = 0,
                         LOAD_START(RamfuncsLoadStart),
                         LOAD_SIZE(RamfuncsLoadSize),
                         RUN_START(RamfuncsRunStart),
                         ALIGN(8)

   /* -------------------------------------------------------------------------
    * IPC message RAM
    * ---------------------------------------------------------------------- */
   MSGRAM_CPU1_TO_CPU2 : > CPU1TOCPU2RAM, PAGE = 1, type = NOINIT
   MSGRAM_CPU2_TO_CPU1 : > CPU2TOCPU1RAM, PAGE = 1, type = NOINIT

   /* -------------------------------------------------------------------------
    * CPU2 data sections
    * ---------------------------------------------------------------------- */
   .stack              : > RAMLS3_CPU2,   PAGE = 1
   .bss                : > RAMD2_CPU2,    PAGE = 1
   .data               : > RAMD2_CPU2,    PAGE = 1
   .sysmem             : > RAMD2_CPU2,    PAGE = 1
   .esysmem            : > RAMD2_CPU2,    PAGE = 1
   .meter_data         : > RAMD2_CPU2,    PAGE = 1  /* MeteringData_t         */
   .seq_data           : > RAMD3_CPU2,    PAGE = 1  /* Sequencer state        */
   .modbus_buf         : > RAMD3_CPU2,    PAGE = 1  /* Modbus RX/TX buffers   */
   .fault_log          : > RAMD4_CPU2,    PAGE = 1  /* FaultLog_t ring buffer */
   .wave_capture       : > RAMD5_GS9_CPU2, PAGE = 1 /* Pre/post fault waveform*/
   .param_log          : > RAMLS4_CPU2,    PAGE = 1 /* 100ms parameter log    */
   .hmi_buf            : > RAMLS5_CPU2,    PAGE = 1 /* HMI TX/RX buffers      */
   .cio                : > RAMLS6_CPU2,    PAGE = 1
}
