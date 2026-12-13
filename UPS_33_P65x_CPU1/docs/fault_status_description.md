# CPU1 Fault and Status Description

This document lists the CPU1 IPC status and fault bitfields published from `Cpu1ToCpu2Data.status_flags` and `Cpu1ToCpu2Data.fault_flags`.

Source of truth:

- `include/ipc_shared.h`: bit definitions
- `source/main_cpu1.c`: live operational status generation and CLA/heartbeat faults
- `source/protection_cpu1.c`: protection checks and trip sources
- `source/rect_sequencer.c`: rectifier precharge fault behavior

## Status Flags

These flags are reported in `Cpu1ToCpu2Data.status_flags`. Bits 0 to 10 are rebuilt every 1 ms from live CPU1 state. Extended status bits are set or cleared by protection checks.

| Bit | Mask | Flag | Description |
| --- | --- | --- | --- |
| 0 | `0x00000001` | `CPU1_STATUS_INV_RUNNING` | Inverter control is enabled and inverter PWM is considered running. |
| 1 | `0x00000002` | `CPU1_STATUS_RECT_RUNNING` | Rectifier control is enabled and rectifier PWM is considered running. |
| 2 | `0x00000004` | `CPU1_STATUS_BB_RUNNING` | Buck-boost control is enabled. |
| 3 | `0x00000008` | `CPU1_STATUS_DCBAL_RUNNING` | DC balancer control is enabled. |
| 4 | `0x00000010` | `CPU1_STATUS_STSW_CLOSED` | Static switch is closed. CPU1 reports this when either the slow-input static switch status or bypass static switch status indicates closed. |
| 5 | `0x00000020` | `CPU1_STATUS_BYPASS_SYNC` | Inverter is synchronized to bypass. |
| 6 | `0x00000040` | `CPU1_STATUS_GRID_LOCKED` | Rectifier/grid SPLL is locked. |
| 7 | `0x00000080` | `CPU1_STATUS_BATT_CHARGING` | Battery current is positive and above the charge indication threshold. |
| 8 | `0x00000100` | `CPU1_STATUS_BATT_DISCHARGING` | Battery current is negative and below the discharge indication threshold. |
| 9 | `0x00000200` | `CPU1_STATUS_DC_BUS_OK` | Live status set when total DC bus is at or above the configured DC OK threshold; evaluated every 1 ms with no programmed qualification delay. |
| 10 | `0x00000400` | `CPU1_STATUS_CBC_ACTIVE` | At least one cycle-by-cycle current-limit trip has been counted. |
| 11 | `0x00000800` | `CPU1_STATUS_BYP_ON` | Bypass source is healthy: all three bypass phase peaks are within the configured voltage window and bypass frequency is within range for the configured OK delay. |
| 12 | `0x00001000` | `CPU1_STATUS_INV_OL_ALARM` | Inverter overload pre-trip alarm. Set when overload timing reaches the alarm point, or immediately before an inverter overload trip. Cleared when load drops below 100 percent. |
| 13 | `0x00002000` | `CPU1_STATUS_INV_OT_ALARM` | Inverter IGBT over-temperature alarm. Set when inverter IGBT temperature reaches the alarm threshold. Also set before inverter OT trip. |
| 14 | `0x00004000` | `CPU1_STATUS_STSW_OT_ALARM` | Static switch over-temperature alarm. Set when static switch temperature reaches the alarm threshold. Also set before static switch OT trip. |
| 15 | `0x00008000` | `CPU1_STATUS_BYP_UV` | Bypass undervoltage. Set when any bypass phase peak remains below the configured UV threshold for the configured delay. |
| 16 | `0x00010000` | `CPU1_STATUS_BYP_OV` | Bypass overvoltage. Set when any bypass phase peak remains above the configured OV threshold for the configured delay. |
| 17 | `0x00020000` | `CPU1_STATUS_OUT_UV` | Output undervoltage trip status. Set when any output phase peak remains below the configured UV threshold after startup inhibit and confirmation delay. Cleared only after all output phases recover above the OK level for the OK delay. |
| 18 | `0x00040000` | `CPU1_STATUS_OUT_OV` | Output overvoltage trip status. Set when any output phase peak remains above the configured OV threshold for the configured delay. Cleared only after all output phases recover above the OK level for the OK delay. |
| 19 | `0x00080000` | `CPU1_STATUS_REV_PWR` | Reverse active power detected on rectifier. Set while rectifier active power is below the negative reverse-power threshold; trips if sustained for the configured delay. |
| 20 | `0x00100000` | `CPU1_STATUS_BYP_FREQ` | Bypass frequency is outside the configured minimum/maximum frequency range for the configured delay. |
| 21 | `0x00200000` | `CPU1_STATUS_BYP_FAIL` | Bypass source unavailable. Set when all bypass phase peaks are near zero for the configured fail delay. |
| 22 | `0x00400000` | `CPU1_STATUS_GRID_PHASE_REV` | Live grid phase-sequence reversal indication. |
| 23 | `0x00800000` | `CPU1_STATUS_DC_EARTH_FAULT` | DC earth-fault status framework; no hardware input is currently assigned. |
| 24 | `0x01000000` | `CPU1_STATUS_INV_DC_UV_TRIP` | Inverter-only live, self-recovering DC-bus undervoltage indication. Despite the legacy symbol name, it is not latched. |

## Fault Flags

These flags are reported in `Cpu1ToCpu2Data.fault_flags` and latched in `g_cpu1_fault_flags`. Most are set through `Prot_TripAll()`, which forces PWM one-shot trip, asserts block signals, updates IPC fault telemetry, and moves protection into tripped state.

| Bit | Mask | Flag | Description |
| --- | --- | --- | --- |
| 0 | `0x00000001` | `CPU1_FAULT_DC_OV_FAST` | Fast DC bus overvoltage detected by CLA Task 1 using the fast DC OV threshold. |
| 1 | `0x00000002` | `CPU1_FAULT_DC_OV_SLOW` | Slow DC bus overvoltage. Set when either positive or negative DC rail exceeds the configured per-capacitor OV threshold for the configured confirmation count. |
| 2 | `0x00000004` | `CPU1_FAULT_DC_UV` | Retired. Inverter DC undervoltage uses live, self-recovering status bit 24. |
| 3 | `0x00000008` | `CPU1_FAULT_INV_OC` | Inverter overcurrent. Set when inverter CMPSS overcurrent remains active long enough to satisfy the software confirmation delay. |
| 4 | `0x00000010` | `CPU1_FAULT_RECT_OC` | Rectifier overcurrent. Set when rectifier CMPSS overcurrent remains active long enough to satisfy the software confirmation delay. |
| 5 | `0x00000020` | `CPU1_FAULT_BB_OC` | Buck-boost overcurrent fault bit. Defined in IPC, but no CPU1 trip call was found in the current source tree. |
| 6 | `0x00000040` | `CPU1_FAULT_DCBAL_OC` | DC balancer overcurrent fault bit. Defined in IPC, but no CPU1 trip call was found in the current source tree. |
| 7 | `0x00000080` | `CPU1_FAULT_DSAT_INV_U` | Inverter U phase desaturation. Active-low DSAT input is confirmed for the configured inverter DSAT delay. |
| 8 | `0x00000100` | `CPU1_FAULT_DSAT_INV_V` | Inverter V phase desaturation. Active-low DSAT input is confirmed for the configured inverter DSAT delay. |
| 9 | `0x00000200` | `CPU1_FAULT_DSAT_INV_W` | Inverter W phase desaturation. Active-low DSAT input is confirmed for the configured inverter DSAT delay. |
| 10 | `0x00000400` | `CPU1_FAULT_DSAT_RECT_R` | Rectifier R phase desaturation. Active-low DSAT input asserted while rectifier DSAT detection is enabled. |
| 11 | `0x00000800` | `CPU1_FAULT_DSAT_RECT_Y` | Rectifier Y phase desaturation. Active-low DSAT input asserted while rectifier DSAT detection is enabled. |
| 12 | `0x00001000` | `CPU1_FAULT_DSAT_RECT_B` | Rectifier B phase desaturation. Active-low DSAT input asserted while rectifier DSAT detection is enabled. |
| 13 | `0x00002000` | `CPU1_FAULT_DSAT_BB` | Buck-boost desaturation. Active-low DSAT input asserted. |
| 14 | `0x00004000` | `CPU1_FAULT_DSAT_DCBAL` | DC balancer desaturation. Active-low DSAT input asserted. |
| 15 | `0x00008000` | `CPU1_FAULT_CBC_EXCESSIVE` | Excessive cycle-by-cycle trips. Set when the CBC trip counter exceeds `CBC_TRIP_COUNT_MAX`. |
| 16 | `0x00010000` | (retired) | Was `CPU1_FAULT_CLA_WDG`. CLA unused for now; bit not reused. |
| 17 | `0x00020000` | `CPU1_FAULT_CPU2_COMMS_LOSS` | CPU2 communication loss. Set when CPU2 heartbeat is missed for more than 200 ms. |
| 18 | `0x00040000` | `CPU1_FAULT_PRECHARGE_FAIL` | Defined but unused. CPU2 reports this through latched `HMI_TRIP_REASON_RECT_PRECHARGE`. |
| 19 | `0x00080000` | `CPU1_FAULT_EPO` | Emergency power-off input asserted. |
| 20 | `0x00100000` | `CPU1_FAULT_WOUND_OT_RECT` | Rectifier winding over-temperature; stops only rectifier PWM. |
| 21 | `0x00200000` | `CPU1_FAULT_FAN_FAIL_1` | Fan 1 failure input asserted. |
| 22 | `0x00400000` | `CPU1_FAULT_FAN_FAIL_BB` | Buck-boost fan failure input asserted. |
| 23 | `0x00800000` | `CPU1_FAULT_OUT_UV` | Sustained output undervoltage trip. Set when any output phase peak is below the configured UV threshold after the 10 s startup inhibit and configured confirmation delay. |
| 24 | `0x01000000` | `CPU1_FAULT_OUT_OV` | Output overvoltage trip. Set when any output phase peak exceeds the configured OV threshold for the configured confirmation delay. |
| 25 | `0x02000000` | `CPU1_FAULT_INV_OL` | Inverter overload trip. Set by IDMT overload timing: 110 percent, 125 percent, or 150 percent load held for the configured trip time. |
| 26 | `0x04000000` | `CPU1_FAULT_INV_OT` | Inverter IGBT over-temperature trip. Set when maximum inverter IGBT temperature stays above the trip threshold for the configured OT trip delay. |
| 27 | `0x08000000` | `CPU1_FAULT_STSW_OT` | Static switch over-temperature trip. Set when static switch temperature stays above the trip threshold for the configured OT trip delay. |
| 28 | `0x10000000` | `CPU1_FAULT_RECT_REV_PWR` | Rectifier reverse-power trip. Set when rectifier active power remains below the negative reverse-power threshold for the configured delay. |
| 29 | `0x20000000` | `CPU1_FAULT_RECT_OL` | Rectifier overload trip. Set when rectifier load reaches 125 percent or 150 percent for the configured trip time. |
| 30 | `0x40000000` | `CPU1_FAULT_RECT_OT` | Rectifier over-temperature trip. Set when maximum rectifier temperature stays above the configured rectifier OT trip threshold for the configured delay. |
| 31 | `0x80000000` | `CPU1_FAULT_RECT_CUR_IMBAL` | Rectifier current imbalance. Set when rectifier load is above 30 percent and phase current spread exceeds 50 percent of maximum phase current for 500 ms. |

## Fault Reset Behavior

- Fault flags are latched in `g_cpu1_fault_flags`.
- `Prot_Reset()` clears latched CPU1 fault flags, EPWM one-shot trips, CMPSS latches, CBC count, and protection counters.
- `Prot_Reset()` does not automatically re-enable PWM outputs.
- The rectifier sequencer enters `RECT_SEQ_TRIP` when any CPU1 fault is latched while the sequencer is active. Recovery is manual through CPU2 fault reset, or automatic if `auto_retry` is enabled.

Extended CPU1 fault register 80 uses bit 0 for buck-boost winding OT and bit 1
for inverter winding OT. These faults stop only their corresponding PWM stage.

## Output Voltage Timing

- Output OK/recovery delay is settable through Inv User `out_ok_delay`
  (holding register 33). Its factory default is 1000 ms.
- CPU1 output-UV checking is inhibited for 10000 ms after inverter enable,
  matching the reference `UV_Delay_UP` behavior. This enable delay is currently
  hardcoded and is separate from `out_uv_delay`.
- Output UV confirmation is settable through Inv User `out_uv_delay` (holding
  register 30), with a factory default of 100 ms.
- CPU2's independent output-UV check currently has no equivalent 10-second
  startup inhibit; it checks after inverter PWM enable once output average RMS
  exceeds 10 V.
