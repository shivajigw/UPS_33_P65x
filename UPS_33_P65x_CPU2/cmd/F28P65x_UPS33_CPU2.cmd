/*******************************************************************************
 * F28P65x_UPS33_CPU2.cmd
 * Flash Linker Command File – TMS320F28P650DK8  UPS_33_P65x  CPU2
 * (Metering / Sequencer / HMI / Fault Diagnosis / Modbus)
 *
 * CPU2 owns FLASH_BANK3 (0x0E0000) and FLASH_BANK4 (0x100000),
 * matching TI's F28P65x dual-core example projects.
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
    BEGIN_CPU2      : origin = 0x0E0000, length = 0x000002  /* FLASH_BANK3 start */

    /* CPU2 hot-path RAM must stay out of CPU1 RAMD0.
     * CPU1 flash build runs its own .TI.ramfunc and ISR code from 0x00C000,
     * so CPU2 uses CPU2-owned D-RAM instead, matching the TI dual-core
     * ownership model where each core executes from its assigned local/shared
     * RAM only. */
    RAMD2_CPU2_P    : origin = 0x008000, length = 0x002000  /* 8 KB code / ramfunc */

    FLASH_BANK3     : origin = 0x0E0002, length = 0x01FFFE  /* 128 KB CPU2 flash  */
    FLASH_BANK4     : origin = 0x100000, length = 0x020000  /* 128 KB CPU2 flash  */

    RESET_CPU2      : origin = 0x3FFFC0, length = 0x000002

PAGE 1:  /* Data space (CPU2) */

    /* CPU2 data RAM (D-RAM banks) */
    RAMD3_CPU2      : origin = 0x00A000, length = 0x002000  /* 8 KB             */
    RAMD4_CPU2      : origin = 0x00C000, length = 0x002000  /* 8 KB             */
    RAMD5_CPU2      : origin = 0x00E000, length = 0x002000  /* 8 KB             */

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
   .text               : >> FLASH_BANK3 | FLASH_BANK4,
                                          PAGE = 0, ALIGN(8)
   .cinit              : > FLASH_BANK3,   PAGE = 0, ALIGN(8)
   .init_array         : > FLASH_BANK3,   PAGE = 0, ALIGN(8)
   .pinit              : > FLASH_BANK3,   PAGE = 0, ALIGN(8)
   .switch             : > FLASH_BANK3,   PAGE = 0, ALIGN(8)
   .reset              : > RESET_CPU2,    PAGE = 0, TYPE = DSECT
   .const              : > FLASH_BANK3,   PAGE = 0, ALIGN(8)
   .econst             : > FLASH_BANK3,   PAGE = 0, ALIGN(8)

   /* Hot-path code (1ms ISR, IPC handler) runs from RAM */
   .TI.ramfunc         : LOAD = FLASH_BANK3,
                         RUN  = RAMD2_CPU2_P,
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
   .stack              : > RAMD3_CPU2,    PAGE = 1
   .cpu2_debug         : > RAMD3_CPU2,    PAGE = 1
   .bss                : >> RAMD3_CPU2 | RAMD4_CPU2 | RAMD5_CPU2,
                           PAGE = 1
   .data               : >> RAMD3_CPU2 | RAMD4_CPU2 | RAMD5_CPU2,
                           PAGE = 1
   .sysmem             : > RAMD3_CPU2,     PAGE = 1
   .esysmem            : > RAMD4_CPU2,     PAGE = 1
   .meter_data         : > RAMD3_CPU2,     PAGE = 1  /* MeteringData_t         */
   .seq_data           : > RAMD4_CPU2,     PAGE = 1  /* Sequencer state        */
   .modbus_buf         : > RAMD4_CPU2,     PAGE = 1  /* Modbus RX/TX buffers   */
   .fault_log          : > RAMD4_CPU2,     PAGE = 1  /* FaultLog_t ring buffer */
   .wave_capture       : > RAMD5_CPU2,     PAGE = 1  /* Pre/post fault waveform*/
   .param_log          : > RAMD4_CPU2,     PAGE = 1  /* 100ms parameter log    */
   .hmi_buf            : > RAMD4_CPU2,     PAGE = 1  /* HMI TX/RX buffers      */
   .cio                : > RAMD4_CPU2,     PAGE = 1
}
