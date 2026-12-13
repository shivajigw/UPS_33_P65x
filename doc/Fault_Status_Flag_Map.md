# UPS_33_P65x Fault and Status Flag Map

Source definitions:

- CPU1 status and fault flags: `UPS_33_P65x_CPU1/include/ipc_shared.h`
- CPU2 mirror of shared flags: `UPS_33_P65x_CPU2/include/ipc_shared.h`
- CPU2 internal protection fault flags: `UPS_33_P65x_CPU2/include/ups_metering.h`

CPU1 publishes these fields in `Cpu1ToCpu2Data`:

- `status_flags` - operating state, alarm, and self-recovering protection bits.
- `fault_flags` - latched CPU1 trip/fault bits.
- `fault_flags_ext` - additional latched CPU1 trip/fault bits.
- `status_flags_ext` - reserved; currently always zero.

CPU2 publishes/uses its own internal protection fault word as `g_cpu2_fault_flags`.

## Flag Behavior

- A set bit is decoded with `(word & mask) != 0`; multiple bits may be set at
  the same time.
- CPU1 `fault_flags` and `fault_flags_ext` remain latched after the initiating
  condition disappears. `Prot_Reset()` clears them during an accepted fault
  reset and also resets the associated protection/trip latches and counters.
- CPU2 faults are accumulated in the internal `s_latched_faults` word.
  `ProtLogic_Reset()` clears that word during fault reset.
- Status bits are not cleared by decoding them. CPU1 rebuilds the basic run
  state periodically, while individual protection checks set and clear alarm
  or self-recovering status bits according to their recovery conditions.
- Reserved and retired bits must be ignored by receivers and must not be
  reassigned without updating both CPU images and the HMI/Modbus definition.

## CPU1 Status Flags

| Bit | Mask | Symbol | Meaning |
|---:|---:|---|---|
| 0 | `0x00000001` | `CPU1_STATUS_INV_RUNNING` | Inverter PWM/controller running |
| 1 | `0x00000002` | `CPU1_STATUS_RECT_RUNNING` | Rectifier PWM/controller running |
| 2 | `0x00000004` | `CPU1_STATUS_BB_RUNNING` | Buck-boost PWM/controller running |
| 3 | `0x00000008` | `CPU1_STATUS_DCBAL_RUNNING` | DC balancer PWM/controller running |
| 4 | `0x00000010` | `CPU1_STATUS_STSW_CLOSED` | Static switch/bypass path closed |
| 5 | `0x00000020` | `CPU1_STATUS_BYPASS_SYNC` | Inverter synchronized to bypass |
| 6 | `0x00000040` | `CPU1_STATUS_GRID_LOCKED` | Rectifier/grid PLL locked |
| 7 | `0x00000080` | `CPU1_STATUS_BATT_CHARGING` | Battery charging mode active |
| 8 | `0x00000100` | `CPU1_STATUS_BATT_DISCHARGING` | Battery discharging/support mode active |
| 9 | `0x00000200` | `CPU1_STATUS_DC_BUS_OK` | Total DC bus is at or above the configured DC OK level; live with no programmed qualification delay |
| 10 | `0x00000400` | `CPU1_STATUS_CBC_ACTIVE` | Cycle-by-cycle current limit active |
| 11 | `0x00000800` | `CPU1_STATUS_BYP_ON` | Bypass voltage healthy |
| 12 | `0x00001000` | `CPU1_STATUS_INV_OL_ALARM` | Inverter overload pre-trip alarm |
| 13 | `0x00002000` | `CPU1_STATUS_INV_OT_ALARM` | Inverter IGBT over-temperature alarm |
| 14 | `0x00004000` | `CPU1_STATUS_STSW_OT_ALARM` | Static switch over-temperature alarm |
| 15 | `0x00008000` | `CPU1_STATUS_BYP_UV` | Bypass undervoltage |
| 16 | `0x00010000` | `CPU1_STATUS_BYP_OV` | Bypass overvoltage |
| 17 | `0x00020000` | `CPU1_STATUS_OUT_UV` | Output undervoltage latched/status |
| 18 | `0x00040000` | `CPU1_STATUS_OUT_OV` | Output overvoltage latched/status |
| 19 | `0x00080000` | `CPU1_STATUS_REV_PWR` | Reverse active power detected |
| 20 | `0x00100000` | `CPU1_STATUS_BYP_FREQ` | Bypass frequency out of range |
| 21 | `0x00200000` | `CPU1_STATUS_BYP_FAIL` | Bypass source unavailable |
| 22 | `0x00400000` | `CPU1_STATUS_GRID_PHASE_REV` | D3: grid phase sequence reversed |
| 23 | `0x00800000` | `CPU1_STATUS_DC_EARTH_FAULT` | D6: DC earth fault (framework, no hardware input yet) |
| 24 | `0x01000000` | `CPU1_STATUS_INV_DC_UV_TRIP` | Inverter-only live, self-recovering DC-bus undervoltage indication; despite the legacy symbol name, it is not latched |
| 25-31 | `0xFE000000` | Reserved | Reserved for future status bits |

## CPU1 Fault Flags

| Bit | Mask | Symbol | Meaning |
|---:|---:|---|---|
| 0 | `0x00000001` | `CPU1_FAULT_DC_OV_FAST` | Fast DC bus overvoltage |
| 1 | `0x00000002` | `CPU1_FAULT_DC_OV_SLOW` | Slow DC bus overvoltage |
| 2 | `0x00000004` | `CPU1_FAULT_DC_UV` | Retired/not emitted; DC UV is inverter-only status bit 24 |
| 3 | `0x00000008` | `CPU1_FAULT_INV_OC` | Inverter software overcurrent |
| 4 | `0x00000010` | `CPU1_FAULT_RECT_OC` | Rectifier software overcurrent |
| 5 | `0x00000020` | `CPU1_FAULT_BB_OC` | Buck-boost overcurrent |
| 6 | `0x00000040` | `CPU1_FAULT_DCBAL_OC` | DC balancer overcurrent |
| 7 | `0x00000080` | `CPU1_FAULT_DSAT_INV_U` | Inverter U-phase DSAT |
| 8 | `0x00000100` | `CPU1_FAULT_DSAT_INV_V` | Inverter V-phase DSAT |
| 9 | `0x00000200` | `CPU1_FAULT_DSAT_INV_W` | Inverter W-phase DSAT |
| 10 | `0x00000400` | `CPU1_FAULT_DSAT_RECT_R` | Rectifier R-phase DSAT |
| 11 | `0x00000800` | `CPU1_FAULT_DSAT_RECT_Y` | Rectifier Y-phase DSAT |
| 12 | `0x00001000` | `CPU1_FAULT_DSAT_RECT_B` | Rectifier B-phase DSAT |
| 13 | `0x00002000` | `CPU1_FAULT_DSAT_BB` | Buck-boost DSAT |
| 14 | `0x00004000` | `CPU1_FAULT_DSAT_DCBAL` | DC balancer DSAT |
| 15 | `0x00008000` | `CPU1_FAULT_CBC_EXCESSIVE` | Retired aggregate bit; excessive CBC now latches the owning stage's OC bit |
| 16 | `0x00010000` | Reserved | Retired CLA watchdog bit |
| 17 | `0x00020000` | `CPU1_FAULT_CPU2_COMMS_LOSS` | CPU2 communication loss |
| 18 | `0x00040000` | `CPU1_FAULT_PRECHARGE_FAIL` | Defined but unused; precharge timeout is reported through `HMI_TRIP_REASON_RECT_PRECHARGE` |
| 19 | `0x00080000` | `CPU1_FAULT_EPO` | Emergency power off |
| 20 | `0x00100000` | `CPU1_FAULT_WOUND_OT_RECT` | Rectifier winding over-temperature |
| 21 | `0x00200000` | `CPU1_FAULT_FAN_FAIL_1` | Fan 1 failure |
| 22 | `0x00400000` | `CPU1_FAULT_FAN_FAIL_BB` | Buck-boost fan failure |
| 23 | `0x00800000` | `CPU1_FAULT_OUT_UV` | Output undervoltage trip |
| 24 | `0x01000000` | `CPU1_FAULT_OUT_OV` | Output overvoltage trip |
| 25 | `0x02000000` | `CPU1_FAULT_INV_OL` | Inverter overload trip |
| 26 | `0x04000000` | `CPU1_FAULT_INV_OT` | Inverter IGBT over-temperature trip |
| 27 | `0x08000000` | `CPU1_FAULT_STSW_OT` | Static switch over-temperature trip |
| 28 | `0x10000000` | `CPU1_FAULT_RECT_REV_PWR` | Rectifier reverse power trip |
| 29 | `0x20000000` | `CPU1_FAULT_RECT_OL` | Rectifier overload trip |
| 30 | `0x40000000` | `CPU1_FAULT_RECT_OT` | Rectifier over-temperature trip |
| 31 | `0x80000000` | `CPU1_FAULT_RECT_CUR_IMBAL` | Rectifier current imbalance trip |

## CPU1 Extended Fault Flags (`fault_flags_ext`)

`fault_flags` above is a full 32-bit word. New CPU1 fault bits go here
instead, starting at bit 0. Published to the HMI/Modbus path as
`cpu1_fault_lo2`/`cpu1_fault_hi2` (registers 80/81, see below).

| Bit | Mask | Symbol | Meaning |
|---:|---:|---|---|
| 0 | `0x00000001` | `CPU1_FAULT2_WOUND_OT_BB` | Buck-boost winding over-temperature |
| 1 | `0x00000002` | `CPU1_FAULT2_WOUND_OT_INV` | Inverter winding over-temperature |
| 2 | `0x00000004` | `CPU1_FAULT2_WOUND_OT_DCBAL` | DC-balancer winding over-temperature |
| 3-31 | `0xFFFFFFF8` | Reserved | Reserved for future fault bits |

## CPU1 Extended Status Flags (`status_flags_ext`)

Reserved for the next status-side need. No extended status bits are allocated;
the base `status_flags` word currently uses bit 24 and has bits 25-31 free.

## CPU2 Internal Fault Flags

These are generated by CPU2 protection logic and stored in `g_cpu2_fault_flags`.

| Bit | Mask | Symbol | Meaning |
|---:|---:|---|---|
| 0 | `0x00000001` | `CPU2_FAULT_INPUT_OV` | Rectifier input overvoltage |
| 1 | `0x00000002` | `CPU2_FAULT_INPUT_UV` | Rectifier input undervoltage |
| 2 | `0x00000004` | `CPU2_FAULT_OUTPUT_OV` | Inverter output overvoltage |
| 3 | `0x00000008` | `CPU2_FAULT_OUTPUT_UV` | Inverter output undervoltage; currently checked while inverter PWM is enabled, after output average exceeds 10 V, with the configurable UV confirmation delay |
| 4 | `0x00000010` | `CPU2_FAULT_OVERLOAD` | Inverter overload |
| 5 | `0x00000020` | `CPU2_FAULT_OVER_TEMP` | System over-temperature |
| 6 | `0x00000040` | `CPU2_FAULT_BATT_OV` | Buck-boost battery overvoltage |
| 7 | `0x00000080` | `CPU2_FAULT_BATT_UV` | Buck-boost battery undervoltage |
| 8 | `0x00000100` | `CPU2_FAULT_CPU1_COMMS` | System CPU1 communication fault |
| 9 | `0x00000200` | `CPU2_FAULT_DC_OV` | Defined but unused; CPU1 owns per-capacitor DC OV |
| 10 | `0x00000400` | `CPU2_FAULT_DC_UV` | Defined but unused; CPU1 reports inverter DC UV as live status bit 24 |
| 11 | `0x00000800` | `CPU2_FAULT_RECT_OT` | Rectifier over-temperature |
| 12 | `0x00001000` | `CPU2_FAULT_INV_OT` | Inverter over-temperature |
| 13 | `0x00002000` | `CPU2_FAULT_BB_OT` | Buck-boost over-temperature |
| 14 | `0x00004000` | `CPU2_FAULT_DCBAL_OT` | DC-balancer over-temperature |
| 15-31 | `0xFFFF8000` | Reserved | Reserved for future CPU2 fault bits |

## HMI/Modbus Readback

The HMI and Modbus metering paths split 32-bit flag words into low/high 16-bit words:

| Word | Bits |
|---|---|
| `*_lo` | bits 0-15 |
| `*_hi` | bits 16-31 |

For example:

- `cpu1_fault_lo = fault_flags & 0xFFFF`
- `cpu1_fault_hi = fault_flags >> 16`
- `cpu1_status_lo = status_flags & 0xFFFF`
- `cpu1_status_hi = status_flags >> 16`
- `cpu2_fault_lo = g_cpu2_fault_flags & 0xFFFF`
- `cpu2_fault_hi = g_cpu2_fault_flags >> 16` (Modbus register 133)
- `cpu1_fault_lo2 = fault_flags_ext & 0xFFFF` (Modbus register 80)
- `cpu1_fault_hi2 = fault_flags_ext >> 16` (Modbus register 81)

Input register 64 (`winding_ot_faults`) also mirrors the winding-temperature
faults for legacy HMI clients whose read window ends at register 64:

- bit 0: buck-boost winding over-temperature
- bit 1: inverter winding over-temperature
- bit 2: DC-balancer winding over-temperature

`status_flags_ext` has no allocated bits yet. Registers 134-135 are reserved
for its low/high words. Registers 138-139 contain the reset-latched
`HMI_TRIP_REASON_*` bitmap for trip paths not represented by normal fault bits.
Inverter DC undervoltage is intentionally excluded because it is a
self-recovering live indication in CPU1 status bit 24 (register 25 bit 8).

## DC and Output Qualification Timing

| Function | Default | Settable | Behavior |
|---|---:|---|---|
| DC bus OK | No programmed delay | Level is settable as `dc_ok_level` | CPU1 evaluates the total DC bus every 1 ms and sets/clears status bit 9 directly at the configured level (factory default 650 V total bus). |
| Output OK/recovery | 1000 ms | Yes: Inv User `out_ok_delay`, holding register 33 (FC03/FC06/FC10) | After an output UV/OV status is active, all three phases must remain at or above `out_ok_voltage` for this delay before the UV/OV status clears. Factory default level is 230 V RMS. |
| CPU1 output-UV enable delay | 10000 ms | No; currently hardcoded | Starts when inverter control is enabled. This matches the reference `UV_Delay_UP` startup inhibit. |
| Output-UV confirmation | 100 ms | Yes: Inv User `out_uv_delay`, holding register 30 (FC03/FC06/FC10) | Applied after UV checking is enabled and the voltage is below the configured UV level. |

CPU2 also performs an independent output-UV check. In the current firmware it
does not apply CPU1's 10-second startup inhibit; it starts checking when
inverter PWM is enabled and output average RMS exceeds 10 V. Consequently,
CPU2 may assert `CPU2_FAULT_OUTPUT_UV` before CPU1's UV check is armed. This is
an implementation difference, not an additional settable delay.
