# UPS Monitor RTC Setting on SCIA

## 1. Purpose

This document defines the Modbus RTU sequence used by UPS Monitor to set and
read the DS1390 RTC time through the UPS HMI communication port on SCIA.

It is based on the current CPU2 source:

- `UPS_33_P65x_CPU2/source/hmi_comm.c`
- `UPS_33_P65x_CPU2/source/modbus_rtu.c`
- `UPS_33_P65x_CPU2/source/RTC_ds1390_driver.c`
- `UPS_33_P65x_CPU2/include/rtc_ds1390.h`
- `UPS_33_P65x_CPU2/include/modbus_regs.h`

## 2. Current Firmware Status

SCIA is configured as a Modbus RTU slave in `hmi_comm.c`. The SCIA handler now
routes the RTC window `3000..3007` to the same RTC helper functions used by the
SCIB Modbus handler in `modbus_rtu.c`.

Therefore, as the code stands today:

| Port | Source file | RTC register `3000..3007` support |
| --- | --- | --- |
| SCIA HMI / UPS Monitor | `hmi_comm.c` | Implemented |
| SCIB Modbus | `modbus_rtu.c` | Implemented |

The SCIA path mirrors the RTC range handling already present in `modbus_rtu.c`:

- Include `rtc_ds1390.h`.
- Treat `3000..3007` as a valid holding-register range.
- On FC03, call `MB_RTC_ReadRegister()`.
- On FC06 and FC10, call `MB_RTC_WriteRegisters()`.

## 3. SCIA Port Settings

| Item | Value |
| --- | --- |
| CPU | CPU2 |
| SCI peripheral | SCIA |
| Physical layer | RS-485 half duplex |
| TX | GPIO12, board pin 4 |
| RX | GPIO13, board pin 5 |
| RS-485 direction | GPIO53, board pin 97 |
| Baud rate | 38400 |
| Format | 8 data bits, no parity, 1 stop bit |
| Default slave ID | 1 |

The SCIA slave also accepts slave ID `1` as the default address. The configured
Modbus ID comes from inverter nominal register `MB_REG_INV_MODBUS_ID`.

## 4. RTC Holding Register Map

All RTC fields are unsigned 16-bit binary values. They are not BCD on the
Modbus link. Multi-byte Modbus register values are transmitted high byte first.

| Register | Hex | Name | Valid range | Notes |
| --- | ---: | --- | --- | --- |
| 3000 | `0x0BB8` | Seconds | `0..59` | Binary seconds |
| 3001 | `0x0BB9` | Minutes | `0..59` | Binary minutes |
| 3002 | `0x0BBA` | Hours | `0..23` | 24-hour format |
| 3003 | `0x0BBB` | Weekday | `1..7` | Monitor convention must match display |
| 3004 | `0x0BBC` | Date | `1..31` | Validated against month/year on set |
| 3005 | `0x0BBD` | Month | `1..12` | Binary month |
| 3006 | `0x0BBE` | Year | `0..99` | `26` means year 2026 |
| 3007 | `0x0BBF` | Command/status | Write `1` to set RTC; read returns status |

## 5. Command and Status Values

Write command register `3007` with:

| Value | Meaning |
| ---: | --- |
| `0` | No command |
| `1` | Set RTC using the staged values in registers `3000..3006` |

Read command/status register `3007` to get:

| Value | Meaning |
| ---: | --- |
| `0` | Idle |
| `1` | Setting |
| `2` | Success |
| `3` | Invalid date/time |
| `4` | SPI write error |
| `5` | Verify error |
| `6` | RTC read error |

## 6. Recommended UPS Monitor Write Sequence

Use one FC10 write to send all eight registers in one frame:

1. Write registers `3000..3007`.
2. Put the target time in registers `3000..3006`.
3. Put command value `1` in register `3007`.
4. Wait for the normal FC10 response.
5. Read register `3007` with FC03.
6. Show success only when status is `2`.
7. Read back registers `3000..3006` with FC03 and display the RTC time.

This single-frame method is preferred because the firmware stages all values
first, then executes the command after receiving register `3007`.

## 7. Example FC10 Set Frame

Example target time:

| Field | Value |
| --- | ---: |
| Time | 14:30:00 |
| Weekday | 5 |
| Date | 21 |
| Month | 8 |
| Year | 2026, sent as `26` |

Request, slave ID `1`, write `3000..3007`:

```text
01 10 0B B8 00 08 10
00 00  00 1E  00 0E  00 05
00 15  00 08  00 1A  00 01
7E 74
```

Frame breakdown:

| Bytes | Meaning |
| --- | --- |
| `01` | Slave ID |
| `10` | FC10 write multiple holding registers |
| `0B B8` | Start register 3000 |
| `00 08` | Register count 8 |
| `10` | Byte count 16 |
| `00 00` | Seconds = 0 |
| `00 1E` | Minutes = 30 |
| `00 0E` | Hours = 14 |
| `00 05` | Weekday = 5 |
| `00 15` | Date = 21 |
| `00 08` | Month = 8 |
| `00 1A` | Year = 26 |
| `00 01` | Command = set |
| `7E 74` | Modbus CRC low byte, high byte |

Expected normal response:

```text
01 10 0B B8 00 08 CRC_LO CRC_HI
```

## 8. Example Status Read

Read all RTC registers:

```text
01 03 0B B8 00 08 C6 0D
```

The response byte count is `16`. Registers `3000..3006` contain live RTC time.
Register `3007` contains the RTC status code.

## 9. Validation Rules

The firmware rejects invalid values:

- Seconds and minutes must be `0..59`.
- Hours must be `0..23`.
- Weekday must be `1..7`.
- Month must be `1..12`.
- Year must be `0..99`.
- Date must be valid for the month and year, including leap years.

For example, 29-Feb-2024 is valid and 29-Feb-2025 is invalid.

## 10. Modbus Exceptions

If the SCIA handler is updated to support the RTC window, expected exception
behavior should match SCIB:

| Exception | Meaning |
| ---: | --- |
| `0x02` | Illegal address or invalid register range |
| `0x03` | Illegal value or malformed FC10 byte count |
| `0x04` | RTC write/read failure |

In the current SCIA code, accessing register `3000` returns illegal address
because `hmi_comm.c` has not yet routed the RTC window.

## 11. SCIA Implementation Notes

The SCIA implementation uses this structure:

1. `#include "../include/rtc_ds1390.h"` is included in `hmi_comm.c`.
2. `HMI_IsRtcRange(start_reg, count)` uses the same limits as SCIB.
3. `HMI_IsHoldingRange()` treats `3000..3007` as valid.
4. In FC03, if an address is in the RTC range, return
   `MB_RTC_ReadRegister(addr, &val)`.
5. In FC06, if the target register is in the RTC range, call
   `MB_RTC_WriteRegisters(reg_addr, 1, &val)` and echo the write on success.
6. In FC10, if the full write range is in the RTC range, build the value array,
   call `MB_RTC_WriteRegisters()`, and return the standard FC10 response.
7. Test with UPS Monitor at `38400 8N1`, slave ID `1`, on SCIA RS-485.
