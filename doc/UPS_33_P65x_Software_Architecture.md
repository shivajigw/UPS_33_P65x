# UPS_33_P65x Software Architecture

## 1. Purpose

This document describes the software architecture of the `UPS_33_P65x` firmware for the TMS320F28P650 device family.

The project is split across two CPUs:

- `UPS_33_P65x_CPU1`
- `UPS_33_P65x_CPU2`

CPU1 owns real-time power conversion control and hardware protection.
CPU2 owns system supervision, metering, sequencing, Modbus, FRAM persistence, HMI, RTC, and fault logging.


## 2. System Overview

The firmware controls a 3-phase UPS power stage with these functional blocks:

- 3-level NPC rectifier
- 3-level NPC inverter
- battery buck-boost converter
- DC midpoint balancer
- static switch / bypass path
- temperature and fan management
- Modbus configuration and metering interface
- FRAM-backed parameter persistence

At a high level:

1. CPU1 samples ADC channels synchronized to PWM.
2. CPU1 runs fast control loops and hardware/software protection.
3. CPU1 publishes telemetry to CPU2 through IPC message RAM.
4. CPU2 converts telemetry into metering, sequence decisions, logs, and external communication.
5. CPU2 publishes commands and parameter updates back to CPU1 through IPC.


## 3. Repository Layout

### 3.1 CPU1

- `source/main_cpu1.c`
  Main real-time execution, ISR scheduling, IPC handling.
- `source/adc_setup.c`
  ADC and CMPSS setup, ADC shadow update, offset application, auto offset capture.
- `source/pwm_setup.c`
  ePWM setup, stage enable/disable, timing updates.
- `source/rectifier_ctrl.c`
  Rectifier control loops and parameter application.
- `source/rect_sequencer.c`
  Rectifier contactor and soft-start sequencing.
- `source/inverter_ctrl.c`
  Inverter voltage/current control and bypass synchronization.
- `source/buckboost_ctrl.c`
  Battery charger / booster control.
- `source/dcbalancer_ctrl.c`
  DC midpoint balancing control.
- `source/protection_cpu1.c`
  CPU1 fault detection and stage trip handling.
- `source/fan_ctrl.c`
  temperature scan support and fan control.
- `source/cla_tasks.cla`
  CLA fast monitoring task.

Key headers:

- `include/ups_control.h`
- `include/cla_shared.h`
- `include/ipc_shared.h`
- `include/system_params.h`
- `include/modbus_regs.h`

### 3.2 CPU2

- `source/main_cpu2.c`
  Main supervisory execution, IPC, FRAM load, parameter publishing.
- `source/metering.c`
  RMS, power, frequency, efficiency, and thermal metering.
- `source/sequencer.c`
  System state machine.
- `source/modbus_rtu.c`
  Modbus RTU slave and register exposure.
- `source/fram.c`
  persistent storage of Modbus parameter image.
- `source/protection_logic.c`
  CPU2-side supervisory protection logic.
- `source/fault_diagnosis.c`
  waveform capture and parameter logging around faults.
- `source/hmi_comm.c`
  HMI communication support.
- `source/rtc_ds1390.c`
  RTC interface.

Key headers:

- `include/ipc_shared.h`
- `include/ups_metering.h`
- `include/modbus_regs.h`


## 4. Processing Partition

### 4.1 CPU1 Responsibilities

CPU1 is the hard real-time controller. It owns:

- PWM generation
- ADC acquisition path
- CLA fast monitoring
- rectifier current and voltage control
- inverter control
- battery buck-boost control
- DC balancer control
- direct trip response
- contactor drive for rectifier sequencing
- DSAT, CBC, OC, UV/OV, OT, overload handling

CPU1 is designed so power-stage safety and closed-loop control do not depend on CPU2 being alive at every instant.

### 4.2 CPU2 Responsibilities

CPU2 is the supervisory processor. It owns:

- system state sequencing
- Modbus RTU communication
- FRAM-backed parameter store
- metering calculations
- waveform and parameter logging
- RTC and time stamping
- HMI support
- parameter-to-control translation for CPU1

CPU2 may request actions, but CPU1 remains the authority for direct stage enable/disable and protection trip execution.


## 5. Execution Model

### 5.1 CPU1 Timing

From the current implementation in `main_cpu1.c`:

- `CLA Task1`
  Triggered by `ADCA INT1`
  Effective rate: `2 x Fsw`
  Role:
  - fast DC bus overvoltage check
  - CPU heartbeat monitoring

- `ISR_EPWM1`
  Triggered at `CTR=0` and `CTR=PRD`
  Effective rate: `2 x Fsw`
  Default range: about `10 kHz to 20 kHz` depending on switching frequency
  Role:
  - update ADC shadow from conversion results
  - apply ADC offsets
  - run auto offset capture service
  - rectifier control at `Fsw` cadence
  - inverter control at `2 x Fsw`
  - DC balancer control
  - software OC / slow DC OV checks
  - publish telemetry to CPU2 at about `10 kHz`

- `ISR_CPUTIMER0`
  Fixed `1 ms`
  Role:
  - DSAT poll
  - slower protection checks
  - rectifier sequencer
  - fan update scheduling
  - CPU2 IPC command processing
  - advanced parameter update handling
  - CPU heartbeat updates

### 5.2 CPU2 Timing

From the current implementation in `main_cpu2.c`:

- `ISR_IPC_CPU1`
  Event-driven on CPU1 IPC flags
  Role:
  - copy telemetry snapshot
  - feed metering at each telemetry update
  - collect waveform capture samples
  - handle CPU1 fault event notification

- `ISR_CPU2_TIMER0`
  Fixed `1 ms`
  Role:
  - sequencer step
  - supervisory protection logic
  - Modbus receive timing
  - heartbeat watchdog
  - periodic CPU2 heartbeat back to CPU1
  - dispatch pending commands
  - 10 ms background scheduling

- Background loop
  Role:
  - process complete Modbus frames
  - auto offset commit/clear handling
  - lower-priority communication work


## 6. Data Flow

### 6.1 ADC and Control Flow

The measurement flow is:

1. ePWM triggers ADC SOC conversions.
2. CPU1 reads ADC result registers.
3. `ADC_UpdateShadowFromResults()` converts raw counts to engineering units.
4. Active Modbus offset registers from CPU2 are applied during this conversion.
5. Control modules consume `g_adc_shadow`.

This means:

- manual offset settings affect runtime measurements immediately after parameter update
- auto offset calibration writes back into the same offset register blocks

### 6.2 CPU1 to CPU2 Telemetry

CPU1 publishes `Cpu1ToCpu2Data` in shared message RAM. The structure contains:

- instantaneous voltages and currents
- selected control references and modulation values
- status flags
- fault flags
- PWM enable state
- auto offset status/result handshake data

CPU1 raises IPC flags for:

- telemetry ready
- fault event
- PWM/status notifications
- heartbeat

### 6.3 CPU2 to CPU1 Commands and Parameters

CPU2 publishes `Cpu2ToCpu1Data`, which contains:

- stage start/stop commands
- sequence state hints
- DC bus and battery setpoints
- inverter advanced settings
- rectifier advanced settings
- protection thresholds
- mirrored offset register blocks
- auto offset requests

CPU2 raises IPC flags for:

- command update
- sequence state update
- heartbeat
- emergency stop
- parameter update


## 7. Shared Memory and IPC

Shared definitions live in:

- [ipc_shared.h](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU1/include/ipc_shared.h)
- [ipc_shared.h](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU2/include/ipc_shared.h)

Important rule:

- both CPU projects must keep this file logically identical

The message RAM arrangement is:

- `CPU1TOCPU2RAM`
  CPU1 writes, CPU2 reads
- `CPU2TOCPU1RAM`
  CPU2 writes, CPU1 reads

IPC is used as a notify-and-copy mechanism, not as a heavy RPC layer.


## 8. Control Architecture

### 8.1 Rectifier

The rectifier controller in `rectifier_ctrl.c` is a cascaded structure:

- SPLL for grid synchronization
- DC bus outer loop
- dq current inner loop
- modulation generation
- optional harmonic compensation

Parameter inputs come from:

- `MbRectUser_t`
- `MbRectAlarm_t`
- `MbRectExpert_t`
- `MbRectPid_t`
- `MbRectHarm_t`

These are translated by CPU2 and applied on CPU1 through `Rectifier_ApplyParams()`.

### 8.2 Inverter

The inverter controller in `inverter_ctrl.c` is a per-phase cascaded structure:

- voltage loop
- current loop
- harmonic compensation
- bypass synchronization support

Parameter inputs come from inverter user, alarm, expert, harmonic, and PID Modbus groups and are applied through `Inverter_ApplyParams()`.

### 8.3 Buck-Boost

The battery interface in `buckboost_ctrl.c` supports:

- charge CC
- charge CV
- discharge support
- battery test mode

It consumes:

- battery charge current limits
- float / boost / extended boost references
- battery low trip threshold
- boost support thresholds
- battery PI parameters

### 8.4 DC Balancer

The DC balancer operates as a dedicated loop to reduce midpoint error between positive and negative DC rails.


## 9. Protection Architecture

### 9.1 CPU1 Protection

CPU1 protection is implemented in `protection_cpu1.c` and includes:

- fast DC bus OV
- software OC confirmation
- DSAT handling
- output UV/OV
- bypass UV/OV status
- rectifier reverse power
- overload timers
- IGBT / static switch overtemperature
- fan and slow input fault handling
- CPU2 communications loss handling

When required, CPU1 trips power stages directly through `Prot_TripAll()`.

### 9.2 CPU2 Protection

CPU2 supervisory protection in `protection_logic.c` is slower and state-oriented. It influences system sequencing and external status, but does not replace CPU1 direct trip authority.


## 10. Sequencing Architecture

There are two levels of sequencing:

- CPU1 rectifier stage sequencing
- CPU2 system-level UPS sequencing

### 10.1 CPU1 Rectifier Sequencer

`rect_sequencer.c` manages:

- wait for grid qualification
- precharge path
- contactor timing
- PWM enable release
- fault fallback

### 10.2 CPU2 UPS Sequencer

`sequencer.c` manages high-level operating states such as:

- init
- idle
- rectifier starting
- DC bus ok
- inverter starting
- normal
- battery mode
- bypass
- transfer to inverter
- transfer to bypass
- battery low
- shutdown
- fault

CPU2 uses metering and CPU1 status/fault words to drive transitions.


## 11. Metering Architecture

Current implementation status:

- CPU2 metering runs from high-rate CPU1 telemetry updates, not from the old 1 ms-only path
- effective metering sample rate is approximately `10 kHz`

`metering.c` computes:

- output RMS voltages and currents
- input RMS voltages and currents
- bypass RMS voltages
- DC bus and battery values
- active/reactive/apparent power
- power factor
- load percentage
- input power and efficiency
- output and bypass frequency
- simple battery SOC estimate
- temperature maxima

Important note:

- some header comments in older files still describe the previous `1 ms` or `20-sample` metering model
- the live implementation has moved to the higher-rate telemetry-fed path


## 12. Modbus and Parameter Architecture

The main Modbus register definition is shared in:

- [modbus_regs.h](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU1/include/modbus_regs.h)
- [modbus_regs.h](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU2/include/modbus_regs.h)

CPU2 owns the canonical Modbus parameter image:

- `MbParams_t g_mb_params`

Architecture choice:

- CPU2 stores and persists the full register image
- CPU2 translates required fields into `Cpu2ToCpu1Data`
- CPU1 does not parse the full Modbus map directly during runtime

This keeps CPU1 lighter and isolates external configuration handling to CPU2.


## 13. FRAM Persistence

FRAM persistence is implemented on CPU2 in `fram.c`.

Stored content includes:

- the full `MbParams_t` holding-register image
- fault log ring buffer

Behavior:

- load on startup
- apply defaults if erased
- periodic backup
- explicit backup after auto offset calibration completion


## 14. Auto Offset Calibration Architecture

This feature mirrors the legacy reference behavior while respecting the CPU1/CPU2 split.

### 14.1 Ownership

- CPU2 owns the Modbus trigger bits and FRAM-backed offset register image
- CPU1 owns the live ADC path and raw conversion results

### 14.2 Flow

1. Modbus writes `auto_offset_cal` in inverter or rectifier alarm group.
2. CPU2 detects the request and sets `inv_auto_offset_req` or `rect_auto_offset_req`.
3. CPU1 verifies a safe capture condition:
   - all power stages disabled
   - DC bus low
   - battery voltage/current near zero
4. CPU1 averages ADC samples and converts them to offset register units.
5. CPU1 returns the result in `Cpu1ToCpu2Data`.
6. CPU2 copies the result into:
   - `g_mb_params.f.inv_off_cal`, or
   - `g_mb_params.f.rect_adc_cal`
7. CPU2 clears the Modbus trigger bit and saves to FRAM.
8. CPU2 republishes parameters back to CPU1.

### 14.3 Runtime Effect

The captured offsets are not passive data only. They are applied in the live ADC conversion path on CPU1.


## 15. Fault Logging and Diagnostics

CPU2 owns diagnostic capture in `fault_diagnosis.c`:

- waveform capture around fault events
- parameter log before and after faults
- FRAM ring-buffer persistence

This gives a useful separation:

- CPU1 reacts immediately
- CPU2 explains what happened afterward


## 16. Boot and Initialization Sequence

High-level startup order:

### CPU1

1. device and clock init
2. RAM/CLA code copy
3. interrupt init
4. benchmark timer setup
5. GPIO setup
6. ADC and CMPSS setup
7. PWM setup
8. controller object init
9. CLA init
10. message RAM init
11. ISR registration and timer start
12. boot handshake with CPU2
13. enable interrupts

### CPU2

1. RAM function copy
2. interrupt init
3. GPIO setup
4. RTC init
5. FRAM init
6. FRAM parameter load
7. Modbus and HMI init
8. metering / sequencer / diagnostic init
9. publish parameters to CPU1 shared struct
10. register ISRs
11. boot handshake completion
12. send initial parameter update to CPU1
13. start timer and enable interrupts


## 17. Design Principles

The current software structure follows these principles:

- hard real-time logic stays on CPU1
- supervisory, communication, and persistence logic stays on CPU2
- Modbus register ownership is centralized on CPU2
- IPC passes only the data CPU1 actually needs
- protection trip authority remains local to CPU1
- persistent settings are applied as runtime parameters, not read ad hoc from FRAM


## 18. Current Known Notes

- Some file comments still describe older timing behavior and should be refreshed.
- The architecture is stable enough for integration work, but the documentation should be updated again after the next compile-verified cleanup pass.
- `ipc_shared.h` must be kept synchronized across CPU1 and CPU2 whenever fields are added.


## 19. Reference Files

Primary implementation references:

- [main_cpu1.c](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU1/source/main_cpu1.c)
- [adc_setup.c](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU1/source/adc_setup.c)
- [ups_control.h](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU1/include/ups_control.h)
- [main_cpu2.c](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU2/source/main_cpu2.c)
- [ups_metering.h](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU2/include/ups_metering.h)
- [modbus_rtu.c](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU2/source/modbus_rtu.c)
- [fram.c](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU2/source/fram.c)
- [ipc_shared.h](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU1/include/ipc_shared.h)
- [modbus_regs.h](c:/Workspace/UPS_33_P65x/UPS_33_P65x_CPU1/include/modbus_regs.h)
