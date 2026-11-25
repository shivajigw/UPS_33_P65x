# CPU1 / CPU2 Flash Load Notes

## Symptom

During a dual-core flash load in CCS, CPU2 may fail with errors like:

- `Flash Programmer: Error erasing Bank 0 Flash registers are locked`
- `Failed to run target while trying to execute pwrite_dis.alg`
- `Perform a debugger reset and execute the Boot-ROM code before erasing/loading the Flash`

## Root Cause

This project relies on CPU1 to assign CPU2-owned flash and RAM resources very early in startup before CPU2 can be programmed or run.

- CPU1 performs the resource handoff in [main_cpu1.c](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU1/source/main_cpu1.c).
- CPU2 is linked to flash at `0x0C0000` and `0x0E0000`, which correspond to `FLASH_BANK2` and `FLASH_BANK3`.
- CPU2 also waits for the CPU1 boot handshake before normal startup.

If CPU1 has not run far enough after reset, or if the wrong flash banks are assigned, the CPU2 flash loader will see locked flash control registers and the erase/load will fail.

## Required CPU1 Ownership Setup

CPU1 must assign these resources to CPU2:

- `FLASH_BANK2` at `0x0C0000`
- `FLASH_BANK3` at `0x0E0000`
- `RAMD2` to `RAMD5`

## Recommended CCS Flash Sequence

1. Connect to `CPU1`.
2. Reset `CPU1`.
3. Run `CPU1` past `Device_init()` and `SetupCpu2Resources()`.
4. Connect to `CPU2`.
5. Erase / load `CPU2`.
6. Load `CPU1` if needed, then run both cores.

For a multicore launch, make sure CPU1 is allowed to run first before CCS attempts the CPU2 flash operation.

## If CPU2 Still Fails

Check these in order:

1. Confirm CPU2 is linked into `FLASH_BANK2` and `FLASH_BANK3`, not CPU1 banks.
2. After reset, execute Boot ROM once if CCS requests it.
3. Inspect `RESC`, `NMISHDFLG`, and Boot-ROM status registers.
4. Verify CPU2 still responds to JTAG after CPU1 has performed the bank assignment.

## Related Files

- [source/main_cpu1.c](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU1/source/main_cpu1.c)
- [cmd/F28P65x_UPS33_CPU1.cmd](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU1/cmd/F28P65x_UPS33_CPU1.cmd)
- [cmd/F28P65x_UPS33_CPU2.cmd](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU2/cmd/F28P65x_UPS33_CPU2.cmd)
- [source/main_cpu2.c](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU2/source/main_cpu2.c)
