# HMI State-Machine Input Registers

The live state-machine diagnostic extension uses Modbus FC04 input registers
106 through 139. Existing registers 0 through 105 are unchanged. Read this
extension separately with start address `106` and quantity `34`.

## Operating mode

| Register | Name | Values |
|---:|---|---|
| 106 | Live system operating mode | 0 initializing, 1 standby, 2 starting, 3 online, 4 battery, 5 bypass, 6 transfer-to-inverter, 7 transfer-to-bypass, 8 battery-low, 9 shutdown, 10 fault |
| 107 | Configured control mode | 0 invalid/unselected, 1 open-loop, 2 stand-alone, 3 grid-tied, 4 DG, 5 DI, 6 smart-DI, 7 DC-balancer |
| 108 | Configured-mode mask | b0 open-loop, b1 stand-alone, b2 grid-tied, b3 DG, b4 DI, b5 smart-DI, b6 DC-balancer |

Register 107 is zero if none or more than one of the one-hot selections is
active. Register 108 then shows the exact configuration.

## Main and rectifier sequencers

| Register | Name | Encoding |
|---:|---|---|
| 109 | Previous main state | `SequencerState_t` |
| 110-111 | Time in current main state | unsigned 32-bit milliseconds, low word first |
| 112 | Rectifier sequencer state | 0 idle, 1 wait-grid, 2 precharge, 3 close-main, 4 PWM-delay, 5 running, 6 trip |
| 113-114 | Rectifier state timer | unsigned 32-bit milliseconds, low word first |
| 115-116 | Grid qualification timer | unsigned 32-bit milliseconds, low word first |
| 117 | Rectifier flags | b0 enable request, b1 soft-start contactor open command, b2 main contactor open command, b3 precharge OK, b4 auto-retry, b5 precharge failure latched |

The current main sequencer state remains available at register 0.

## Static switch and bypass

| Register | Name | Encoding |
|---:|---|---|
| 118 | Static-switch state | 0 open, 1 closing, 2 closed, 3 opening, 4 fault |
| 119 | Bypass substate | 0 idle, 1 transfer-track, 2 transfer-wait-bus, 3 held, 4 retransfer-track, 5 retransfer-wait-bus, 6 retransfer-overlap |
| 120 | Bypass hold reason | 0 none, 1 overload, 2 forced |
| 121 | Static-switch flags | b0 transfer OK, b1 GPIO48 command, b2 output-contactor command, b3 bypass command, b4 bypass held, b5 tracking enabled |
| 122 | Synchronization error | signed volts x 10 |
| 123 | Transfer counter | milliseconds |
| 124 | Retransfer counter | milliseconds |
| 125 | Overlap counter | milliseconds |
| 126 | Parallel-bus wait counter | milliseconds |

## CPU1 state machines and status

| Register | Name | Encoding |
|---:|---|---|
| 127 | Buck/boost mode | 0 idle, 1 charge-CC, 2 charge-CV, 3 discharge, 4 test, 5 fault |
| 128 | Buck/boost hardware state | 0 dead, 1 buck, 2 boost |
| 129 | Battery charge phase | 0 CC, 1 boost, 2 float |
| 130 | Protection state | 0 idle, 1 armed, 2 tripped, 3 lockout |
| 131 | Parallel synchronization phase | 0 frequency-acquire, 1 phase-lock |
| 132 | Parallel synchronization flags | b0 locked, b1 cable connected, b2 carrier signal valid |
| 133 | CPU2 fault flags high word | bits 31:16 |
| 134-135 | CPU1 extended status | low word, high word |
| 136 | Rectifier qualification flags | b0 input window OK, b1 PLL synchronization OK |
| 137 | Last main-state transition reason | 0 none, 1 initialization complete, 2 operator start, 3 rectifier ready, 4 DC bus settled, 5 inverter ready, 6 grid lost, 7 grid restored, 8 bypass/transfer request, 9 transfer complete, 10 transfer timeout, 11 battery low, 12 battery critical, 13 battery recovered, 14 operator stop, 15 shutdown complete, 16 fault, 17 fault reset, 18 unknown |
| 138-139 | Latched trip-reason bitmap | unsigned 32-bit bitmap, low word first; see below |

## Latched trip-reason bitmap

Registers 138-139 retain shutdown causes that are not represented reliably by
the normal CPU1/CPU2 fault words. They clear only when the operator issues a
fault reset.

| Bit | Symbol | HMI text |
|---:|---|---|
| 0 | Reserved | Inverter DC UV remains live/self-recovering CPU1 status bit 24 (FC04 register 25, bit 8) |
| 1 | `HMI_TRIP_REASON_RECT_PRECHARGE` | Rectifier precharge timeout |
| 2 | `HMI_TRIP_REASON_BB_BATT_OV` | Buck-boost battery overvoltage |
| 3 | `HMI_TRIP_REASON_BB_BATT_UV` | Buck-boost battery undervoltage |
| 4 | `HMI_TRIP_REASON_XFER_TO_INV_TIMEOUT` | Transfer to inverter timeout |
| 5 | `HMI_TRIP_REASON_SEQ_INVALID_STATE` | Invalid main-sequencer state |
| 6-31 | Reserved | Reserved for future trip reasons |
