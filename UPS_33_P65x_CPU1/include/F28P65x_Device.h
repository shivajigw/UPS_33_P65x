/*******************************************************************************
 * F28P65x_Device.h
 * Stub / compatibility header for TMS320F28P650DK8.
 *
 * PURPOSE:  Allows source files to be parsed by static-analysis tools
 *           (e.g. VS Code IntelliSense, cppcheck) WITHOUT the TI C2000Ware
 *           SDK present in the workspace.
 *
 * TI BUILD: Includes the real driverlib aggregate header so all peripheral
 *           types, base addresses, and functions come from the SDK.
 *           Compatibility aliases for APIs renamed in C2000Ware 6.x are
 *           added here.
 *
 * NON-TI:   Minimal inline stubs for IntelliSense / static analysis.
 ******************************************************************************/
#ifndef F28P65X_DEVICE_H
#define F28P65X_DEVICE_H

#include <stdbool.h>
#include "system_params.h"

/* ============================================================================
 * TI BUILD — use real driverlib headers.
 * All peripheral enumerations, base addresses, and inline functions come
 * from the SDK.  Only UPS-specific additions and compatibility aliases are
 * declared here.
 * ========================================================================== */
#ifdef __TI_COMPILER_VERSION__

#  include "driverlib.h"   /* adc.h, epwm.h, cla.h, ipc.h, memcfg.h, ... */
#  include "device.h"      /* Device_init, DEVICE_DELAY_US, SYSCLK freq   */

#  define UPS_RAMFUNC  __attribute__((ramfunc))

/* --------------------------------------------------------------------------
 * Compatibility aliases — UPS source was written against C2000Ware 5.x APIs
 * that were renamed or removed in C2000Ware 6.x.
 * --------------------------------------------------------------------------*/

/* EPWM sync-out (renamed: setSyncOutPulseMode → enable/disableSyncOutPulseSource) */
#  define EPWM_SYNC_OUT_PULSE_DISABLED  0U
static inline void EPWM_setSyncOutPulseMode(uint32_t base, uint16_t mode)
{
    if(mode != 0U)
        EPWM_enableSyncOutPulseSource(base, mode);
    else
        EPWM_disableSyncOutPulseSource(base, EPWM_SYNC_OUT_PULSE_ON_ALL);
}

/* EPWM SOC trigger (ZERO_OR_PERIOD renamed to ETSOCAMIX in C2000Ware 6.x) */
#  define EPWM_SOC_TBCTR_ZERO_OR_PERIOD  EPWM_SOC_TBCTR_ETSOCAMIX

/* EPWM trip-zone signals (one-shot TZ1 renamed to OSHT1 in C2000Ware 6.x) */
#  define EPWM_TZ_SIGNAL_TZ1  EPWM_TZ_SIGNAL_OSHT1

/* EPWM trip-zone action events (TZ1 action covered by TZA in C2000Ware 6.x) */
#  define EPWM_TZ_ACTION_EVENT_TZ1  EPWM_TZ_ACTION_EVENT_TZA

/* EPWM AQ shadow load mode (LOAD_ON_ZERO renamed to LOAD_ON_CNTR_ZERO) */
#  define EPWM_AQ_LOAD_ON_ZERO  EPWM_AQ_LOAD_ON_CNTR_ZERO

/* EPWM dead-band input mode (split into separate rising/falling functions) */
static inline void EPWM_setDeadBandInputMode(uint32_t base,
                                              uint16_t redInput,
                                              uint16_t fedInput)
{
    EPWM_setRisingEdgeDeadBandDelayInput(base, redInput);
    EPWM_setFallingEdgeDeadBandDelayInput(base, fedInput);
}

/* CMPSS trip output routing (EPWM_DCxx paths replaced by signal-type selects) */
#  define CMPSS_TRIP_EPWM_DCAH  (CMPSS_TRIPOUT_FILTER | CMPSS_TRIP_FILTER)
#  define CMPSS_TRIP_EPWM_DCAL  (CMPSS_TRIPOUT_FILTER | CMPSS_TRIP_FILTER)

/* CMPSS blanking enable — old API had bool arg (true=high, false=low).
 * Macro defined AFTER driverlib.h so it overrides the 1-arg function name. */
#  define CMPSS_enableBlanking(base, high) \
       ((high) ? CMPSS_enableBlankingHigh(base) : CMPSS_enableBlankingLow(base))

/* IPC type — old code used xxx_BASE token; C2000Ware 6.x uses IPC_Type_t enum */
#  define IPC_CPU1_L_CPU2_R_BASE  IPC_CPU1_L_CPU2_R

/* CPUTIMER register offsets are used from CLA code and are not pulled in by
 * all driverlib aggregate include paths. */
#  ifndef CPUTIMER_O_TIM
#    define CPUTIMER_O_TIM    0x0U
#  endif
#  ifndef CPUTIMER_O_PRD
#    define CPUTIMER_O_PRD    0x2U
#  endif
#  ifndef CPUTIMER_O_TCR
#    define CPUTIMER_O_TCR    0x4U
#  endif
#  ifndef CPUTIMER_O_TPR
#    define CPUTIMER_O_TPR    0x6U
#  endif
#  ifndef CPUTIMER_O_TPRH
#    define CPUTIMER_O_TPRH   0x7U
#  endif

/* MemCfg LSRAM controller — CLA1-only option mapped to CPU+CLA1 shared */
#  define MEMCFG_LSRAMCONTROLLER_CLA1  MEMCFG_LSRAMCONTROLLER_CPU_CLA1

/* CLA convenience alias used by the AHF_P65x bring-up path. */
#  ifndef CLA_TASKFLAG_ALL
#    define CLA_TASKFLAG_ALL  (0xFFU)
#  endif

/* GPIO USB pin mux codes for GPIO42/43 — not in driverlib pin_map.h for
 * F28P65x (USB0 is only available on GPIO28/29).  Fall back to GPIO mode. */
#  define GPIO_42_USB0DM  GPIO_42_GPIO42
#  define GPIO_43_USB0DP  GPIO_43_GPIO43

/* GPIO pull-up — old API: GPIO_setPullUp(pin, GPIO_PULL_UP_EN).
 * C2000Ware 6.x equivalent: GPIO_setPadConfig(pin, GPIO_PIN_TYPE_PULLUP). */
#  define GPIO_PULL_UP_EN  GPIO_PIN_TYPE_PULLUP
static inline void GPIO_setPullUp(uint32_t pin, uint32_t type)
{
    GPIO_setPadConfig(pin, type);
}

/* ============================================================================
 * NON-TI BUILD (IntelliSense / cppcheck / static analysis)
 * Provide minimal stubs so source files parse without the TI SDK present.
 * ========================================================================== */
#else  /* !__TI_COMPILER_VERSION__ */

#  define __interrupt
#  define EINT           do {} while(0)
#  define DINT           do {} while(0)
#  define ERTM           do {} while(0)
#  define DRTM           do {} while(0)
#  ifndef __asm
#    define __asm(x)
#  endif
#  define UPS_RAMFUNC

#  ifndef HWREGH
#    define HWREGH(x)  (*((volatile uint16_t *)(x)))
#  endif

/* Peripheral base addresses (from F28P65x Technical Reference Manual) */
#define ADCA_BASE           0x00007400UL
#define ADCB_BASE           0x00007480UL
#define ADCC_BASE           0x00007500UL
#define ADCARESULT_BASE     0x00000A00UL
#define ADCBRESULT_BASE     0x00000A40UL
#define ADCCRESULT_BASE     0x00000A80UL
#define SCIA_BASE           0x00007200UL
#define EPWM1_BASE          0x00004000UL
#define EPWM2_BASE          0x00004100UL
#define EPWM3_BASE          0x00004200UL
#define EPWM4_BASE          0x00004300UL
#define EPWM5_BASE          0x00004400UL
#define EPWM6_BASE          0x00004500UL
#define EPWM7_BASE          0x00004600UL
#define EPWM8_BASE          0x00004700UL
#define EPWM9_BASE          0x00004800UL
#define EPWM10_BASE         0x00004900UL
#define EPWM11_BASE         0x00004A00UL
#define CMPSS2_BASE         0x00005C40UL
#define CMPSS4_BASE         0x00005CC0UL
#define CMPSS5_BASE         0x00005D00UL
#define CMPSS7_BASE         0x00005D80UL
#define CMPSS8_BASE         0x00005DC0UL
#define CMPSS9_BASE         0x00005E00UL
#define CMPSS10_BASE        0x00005E40UL
#define CMPSS11_BASE        0x00005E80UL
#define DACA_BASE           0x00005C00UL
#define DACC_BASE           0x00005C20UL
#define CLA1_BASE           0x00001400UL
#define CPUTIMER0_BASE      0x00000C00UL
#define CPUTIMER1_BASE      0x00000C08UL
#define CPUTIMER2_BASE      0x00000C10UL
#define GPIO_15_GPIO15      0x00060E00U
#define GPIO_42_GPIO42      0x00461400U
#define GPIO_43_GPIO43      0x00461600U
#define GPIO_42_USB0DM      GPIO_42_GPIO42
#define GPIO_43_USB0DP      GPIO_43_GPIO43

#define DEVICE_DELAY_US(x)  do { (void)(x); } while(0)
#define ADC_PULSE_END_OF_CONV  1U

/* ADC enumerations */
typedef enum { ADC_INT_NUMBER1=0, ADC_INT_NUMBER2,
               ADC_INT_NUMBER3,   ADC_INT_NUMBER4 } ADC_IntNumber;
typedef enum { ADC_SOC_NUMBER0=0,  ADC_SOC_NUMBER1,  ADC_SOC_NUMBER2,
               ADC_SOC_NUMBER3,  ADC_SOC_NUMBER4,  ADC_SOC_NUMBER5,
               ADC_SOC_NUMBER6,  ADC_SOC_NUMBER7,  ADC_SOC_NUMBER8,
               ADC_SOC_NUMBER9,  ADC_SOC_NUMBER10, ADC_SOC_NUMBER11,
               ADC_SOC_NUMBER12, ADC_SOC_NUMBER13, ADC_SOC_NUMBER14,
               ADC_SOC_NUMBER15 } ADC_SOCNumber;
typedef enum { ADC_TRIGGER_SW_ONLY=0,
               ADC_TRIGGER_EPWM1_SOCA=0x05 } ADC_Trigger;
typedef enum { ADC_CH_ADCIN0=0,  ADC_CH_ADCIN1,  ADC_CH_ADCIN2,
               ADC_CH_ADCIN3,  ADC_CH_ADCIN4,  ADC_CH_ADCIN5,
               ADC_CH_ADCIN6,  ADC_CH_ADCIN7,  ADC_CH_ADCIN8,
               ADC_CH_ADCIN9,  ADC_CH_ADCIN10, ADC_CH_ADCIN11,
               ADC_CH_ADCIN14=14, ADC_CH_ADCIN15=15 } ADC_Channel;
typedef enum { ADC_RESOLUTION_12BIT=0, ADC_RESOLUTION_16BIT } ADC_Resolution;
typedef enum { ADC_MODE_SINGLE_ENDED=0, ADC_MODE_DIFFERENTIAL } ADC_SignalMode;
typedef enum { ADC_CLK_DIV_4_0=3 } ADC_ClkPrescale;
typedef enum { ADC_REFERENCE_INTERNAL=0, ADC_REFERENCE_EXTERNAL=1 } ADC_ReferenceMode;
typedef enum { ADC_REFERENCE_3_3V=0 } ADC_ReferenceVoltage;

/* EPWM enumerations */
typedef enum { EPWM_COUNTER_MODE_UP=0, EPWM_COUNTER_MODE_DOWN,
               EPWM_COUNTER_MODE_UP_DOWN } EPWM_TimeBaseCountMode;
typedef enum { EPWM_CLOCK_DIVIDER_1=0 } EPWM_ClockDivider;
typedef enum { EPWM_HSCLOCK_DIVIDER_1=0 } EPWM_HSClockDivider;
typedef enum { EPWM_AQ_OUTPUT_A=0,
               EPWM_AQ_OUTPUT_B=1 } EPWM_ActionQualifierOutputModule;
typedef enum { EPWM_AQ_OUTPUT_NO_CHANGE=0, EPWM_AQ_OUTPUT_LOW,
               EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_TOGGLE } EPWM_ActionQualifierOutput;
typedef enum { EPWM_AQ_OUTPUT_ON_TIMEBASE_ZERO=0,
               EPWM_AQ_OUTPUT_ON_TIMEBASE_PERIOD,
               EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA,
               EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA,
               EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPB,
               EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPB } EPWM_ActionQualifierOutputEvent;
typedef enum { EPWM_COUNTER_COMPARE_A=0,
               EPWM_COUNTER_COMPARE_B } EPWM_CounterCompareModule;
typedef enum { EPWM_COMP_LOAD_ON_CNTR_ZERO=0,
               EPWM_COMP_LOAD_ON_CNTR_PERIOD=1,
               EPWM_COMP_LOAD_ON_CNTR_ZERO_PERIOD=2 } EPWM_ComparatorLoadMode;
typedef enum { EPWM_SOC_A=0, EPWM_SOC_B } EPWM_ADCStartOfConversionType;
typedef enum { EPWM_SOC_TBCTR_ZERO=1,     EPWM_SOC_TBCTR_PERIOD=2,
               EPWM_SOC_TBCTR_ETSOCAMIX=3 } EPWM_ADCStartOfConversionSource;
#define EPWM_SOC_TBCTR_ZERO_OR_PERIOD  EPWM_SOC_TBCTR_ETSOCAMIX
typedef enum { EPWM_DB_RED=0, EPWM_DB_FED } EPWM_DeadBandDelayMode;
typedef enum { EPWM_DB_POLARITY_ACTIVE_HIGH=0,
               EPWM_DB_POLARITY_ACTIVE_LOW=1 } EPWM_DeadBandPolarity;
#define EPWM_DB_INPUT_EPWMA  0U
#define EPWM_DB_INPUT_EPWMB  1U
typedef enum { EPWM_DB_COUNTER_CLOCK_FULL_CYCLE=0 } EPWM_DeadBandClockMode;
typedef enum { EPWM_TZ_ACTION_EVENT_TZA=0,  EPWM_TZ_ACTION_EVENT_TZB=2,
               EPWM_TZ_ACTION_EVENT_DCAEVT1=4, EPWM_TZ_ACTION_EVENT_DCAEVT2=6,
               EPWM_TZ_ACTION_EVENT_DCBEVT1=8,
               EPWM_TZ_ACTION_EVENT_DCBEVT2=10 } EPWM_TripZoneEvent;
#define EPWM_TZ_ACTION_EVENT_TZ1  EPWM_TZ_ACTION_EVENT_TZA
typedef enum { EPWM_TZ_ACTION_HIGH_Z=0, EPWM_TZ_ACTION_HIGH,
               EPWM_TZ_ACTION_LOW, EPWM_TZ_ACTION_DISABLE } EPWM_TripZoneAction;
#define EPWM_TZ_SIGNAL_DCAEVT1   0x0020U
#define EPWM_TZ_SIGNAL_OSHT1     0x0100U
#define EPWM_TZ_SIGNAL_TZ1       EPWM_TZ_SIGNAL_OSHT1
typedef enum { EPWM_AQ_LOAD_ON_CNTR_ZERO=0,
               EPWM_AQ_LOAD_ON_CNTR_PERIOD=1,
               EPWM_AQ_LOAD_ON_CNTR_ZERO_PERIOD=2 } EPWM_ActionQualifierLoadMode;
#define EPWM_AQ_LOAD_ON_ZERO  EPWM_AQ_LOAD_ON_CNTR_ZERO
#define EPWM_SYNC_OUT_PULSE_ON_CNTR_ZERO  0x0001U
#define EPWM_SYNC_OUT_PULSE_ON_ALL        0x00FFU
#define EPWM_SYNC_OUT_PULSE_DISABLED      0U
typedef enum { EPWM_INT_TBCTR_ZERO=1, EPWM_INT_TBCTR_PERIOD=2,
               EPWM_INT_TBCTR_ETINTMIX=15 } EPWM_IntTrigger;
/* ETINTMIX enable register offset and bits (mirrors ETSOCAMIX for interrupts) */
#define EPWM_O_ETINTMIXEN     0x52U    /* ETINTMIXEN register offset           */
#define EPWM_ETINTMIXEN_ZRO   0x0001U  /* Enable interrupt on CTR=0            */
#define EPWM_ETINTMIXEN_PRD   0x0002U  /* Enable interrupt on CTR=PRD          */

/* CMPSS */
#define CMPSS_INSRC_DAC       0x0000U
#define CMPSS_INV_INVERTED    0x0002U
#define CMPSS_TRIPOUT_FILTER  0x0020U
#define CMPSS_TRIP_FILTER     0x0008U
#define CMPSS_TRIP_EPWM_DCAH  (CMPSS_TRIPOUT_FILTER | CMPSS_TRIP_FILTER)
#define CMPSS_TRIP_EPWM_DCAL  (CMPSS_TRIPOUT_FILTER | CMPSS_TRIP_FILTER)
#define DAC_REF_ADC_VREFHI    0x0000U
#define DAC_LOAD_SYSCLK       0x0000U

/* IPC */
typedef enum { IPC_CPU1_L_CPU2_R=0 } IPC_Type_t;
#define IPC_CPU1_L_CPU2_R_BASE  IPC_CPU1_L_CPU2_R
#define IPC_FLAG_CPU1_TELEMETRY  0x00000001UL
#define IPC_FLAG_CPU2_COMMAND    0x00000002UL
#define IPC_FLAG_BOOT_HANDSHAKE  0x00000004UL
#define IPC_FLAG_CPU1_FAULT      0x00000008UL

/* MemCfg */
typedef enum { MEMCFG_SECT_LS0=0, MEMCFG_SECT_LS1, MEMCFG_SECT_LS2,
               MEMCFG_SECT_LS3, MEMCFG_SECT_LS4, MEMCFG_SECT_LS5,
               MEMCFG_SECT_LS6, MEMCFG_SECT_LS7, MEMCFG_SECT_LS8,
               MEMCFG_SECT_LS9 } MemCfg_LSRAMSection;
typedef enum { MEMCFG_SECT_GS0=0, MEMCFG_SECT_GS1, MEMCFG_SECT_GS2,
               MEMCFG_SECT_GS3, MEMCFG_SECT_GS4 } MemCfg_GSRAMSection;
typedef enum { MEMCFG_LSRAMCONTROLLER_CPU_CLA1=0,
               MEMCFG_LSRAMCONTROLLER_CPU_ONLY } MemCfg_LSRAMControllerSel;
typedef enum { MEMCFG_GSRAMCONTROLLER_CPU1=0,
               MEMCFG_GSRAMCONTROLLER_CPU2 } MemCfg_GSRAMControllerSel;
#define MEMCFG_LSRAMCONTROLLER_CLA1  MEMCFG_LSRAMCONTROLLER_CPU_CLA1
typedef enum { MEMCFG_CLA_MEM_DATA=0, MEMCFG_CLA_MEM_PROGRAM } MemCfg_CLAMemoryType;

/* GPIO */
typedef enum { GPIO_DIR_MODE_IN=0, GPIO_DIR_MODE_OUT } GPIO_Direction;
#define GPIO_PIN_TYPE_STD     0x0000U
#define GPIO_PIN_TYPE_PULLUP  0x0001U
#define GPIO_PULL_UP_EN       GPIO_PIN_TYPE_PULLUP
typedef enum { GPIO_QUAL_SYNC=0, GPIO_QUAL_3SAMPLE=2,
               GPIO_QUAL_6SAMPLE=4, GPIO_QUAL_ASYNC=3 } GPIO_QualificationMode;
typedef enum { GPIO_ANALOG_DISABLED=0,
               GPIO_ANALOG_ENABLED=1 } GPIO_AnalogMode;
typedef enum { GPIO_CORE_CPU1=0 } GPIO_CoreSelect;

/* CLA */
typedef enum { CLA_TASK_1=0, CLA_TASK_2, CLA_TASK_3, CLA_TASK_4,
               CLA_TASK_5,  CLA_TASK_6,  CLA_TASK_7, CLA_TASK_8 } CLA_TaskNumber;
typedef enum { CLA_MVECT_1=0, CLA_MVECT_2, CLA_MVECT_3, CLA_MVECT_4,
               CLA_MVECT_5,   CLA_MVECT_6, CLA_MVECT_7, CLA_MVECT_8 } CLA_MVECTNumber;
typedef enum { CLA_TRIGGER_ADCA1=1 } CLA_Trigger;
#define CLA_TASKFLAG_1    (1U << 0)
#define CLA_TASKFLAG_8    (1U << 7)
#define CLA_TASKFLAG_ALL  (0xFFU)

/* PIE / Interrupt */
#define INTERRUPT_ACK_GROUP1   0x0001U
#define INTERRUPT_ACK_GROUP3   0x0004U
#define INTERRUPT_ACK_GROUP9   0x0100U
#define INT_ADCA1              0x0011U
#define INT_SCIA_RX            0x009AU
#define INT_TIMER0             0x0012U
#define INT_TIMER1             0x000D0000U
#define INT_TIMER2             0x000E0000U
#define INT_EPWM1              0x0031U

/* SysCtl */
typedef enum { SYSCTL_PERIPH_CLK_TBCLKSYNC=0,
               SYSCTL_PERIPH_CLK_EPWM1,
               SYSCTL_PERIPH_CLK_ADCA,
               SYSCTL_PERIPH_CLK_ADCB,
               SYSCTL_PERIPH_CLK_ADCC,
               SYSCTL_PERIPH_CLK_SCIA,
               SYSCTL_PERIPH_CLK_CLA1 } SysCtl_PeripheralPCLOCKCR;
typedef enum { SYSCTL_EPWMCLK_DIV_1=0,
               SYSCTL_EPWMCLK_DIV_2=1 } SysCtl_EPWMCLKDivider;
typedef enum { SYSCTL_CPUSEL_CPU1=0, SYSCTL_CPUSEL_CPU2 } SysCtl_CPUSel;
typedef enum { SYSCTL_FLASH_BANK0=0, SYSCTL_FLASH_BANK1,
               SYSCTL_FLASH_BANK2, SYSCTL_FLASH_BANK3 } SysCtl_FlashBank;
typedef enum { SYSCTL_D0RAM=0, SYSCTL_D1RAM, SYSCTL_D2RAM,
               SYSCTL_D3RAM, SYSCTL_D4RAM, SYSCTL_D5RAM } SysCtl_DxRAM;

#define BOOTMODE_BOOT_TO_FLASH_BANK2_SECTOR0  0x63U
#define BOOTMODE_BOOT_TO_FLASH_BANK3_SECTOR0  0x83U
#define BOOTMODE_BOOT_TO_M0RAM                0x05U

/* Function stubs */
static inline void Device_init(void){}
static inline void Device_initGPIO(void){}
static inline void Device_bootCPU2(uint32_t bootmode){(void)bootmode;}
static inline void Interrupt_initModule(void){}
static inline void Interrupt_initVectorTable(void){}
static inline void Interrupt_register(uint32_t n, void(*f)(void)){(void)n;(void)f;}
static inline void Interrupt_enable(uint32_t n){(void)n;}
static inline void Interrupt_clearACKGroup(uint16_t g){(void)g;}
static inline void SysCtl_enablePeripheral(SysCtl_PeripheralPCLOCKCR p){(void)p;}
static inline void SysCtl_disablePeripheral(SysCtl_PeripheralPCLOCKCR p){(void)p;}
static inline void SysCtl_setEPWMClockDivider(SysCtl_EPWMCLKDivider d){(void)d;}
static inline void SysCtl_resetDevice(void){}
static inline void ADC_setPrescaler(uint32_t b, ADC_ClkPrescale p){(void)b;(void)p;}
static inline void ADC_setMode(uint32_t b, ADC_Resolution r, ADC_SignalMode m){(void)b;(void)r;(void)m;}
static inline void ADC_setVREF(uint32_t b, ADC_ReferenceMode m, ADC_ReferenceVoltage v){(void)b;(void)m;(void)v;}
static inline void ADC_setInterruptPulseMode(uint32_t b, uint16_t m){(void)b;(void)m;}
static inline void ADC_enableConverter(uint32_t b){(void)b;}
static inline void ADC_setupSOC(uint32_t b, ADC_SOCNumber s, ADC_Trigger t,
                                ADC_Channel c, uint32_t w){(void)b;(void)s;(void)t;(void)c;(void)w;}
static inline void ADC_setInterruptSource(uint32_t b, ADC_IntNumber i, ADC_SOCNumber s){(void)b;(void)i;(void)s;}
static inline void ADC_enableInterrupt(uint32_t b, ADC_IntNumber i){(void)b;(void)i;}
static inline void ADC_enableContinuousMode(uint32_t b, ADC_IntNumber i){(void)b;(void)i;}
static inline void ADC_clearInterruptStatus(uint32_t b, ADC_IntNumber i){(void)b;(void)i;}
static inline uint16_t ADC_readResult(uint32_t b, ADC_SOCNumber s){(void)b;(void)s;return 2048U;}
static inline void EPWM_setTimeBasePeriod(uint32_t b, uint16_t p){(void)b;(void)p;}
static inline void EPWM_setTimeBaseCounterMode(uint32_t b, EPWM_TimeBaseCountMode m){(void)b;(void)m;}
static inline void EPWM_setClockPrescaler(uint32_t b, EPWM_ClockDivider d, EPWM_HSClockDivider h){(void)b;(void)d;(void)h;}
static inline void EPWM_setPhaseShift(uint32_t b, uint16_t p){(void)b;(void)p;}
static inline void EPWM_disablePhaseShiftLoad(uint32_t b){(void)b;}
static inline void EPWM_setSyncOutPulseMode(uint32_t b, uint16_t m){(void)b;(void)m;}
static inline void EPWM_setActionQualifierAction(uint32_t b,
               EPWM_ActionQualifierOutputModule o, EPWM_ActionQualifierOutput a,
               EPWM_ActionQualifierOutputEvent e){(void)b;(void)o;(void)a;(void)e;}
static inline void EPWM_setCounterCompareValue(uint32_t b,
               EPWM_CounterCompareModule m, uint16_t v){(void)b;(void)m;(void)v;}
static inline void EPWM_setCounterCompareShadowLoadMode(uint32_t b,
               EPWM_CounterCompareModule m, EPWM_ComparatorLoadMode l){(void)b;(void)m;(void)l;}
static inline void EPWM_setDeadBandDelayPolarity(uint32_t b,
               EPWM_DeadBandDelayMode m, EPWM_DeadBandPolarity p){(void)b;(void)m;(void)p;}
static inline void EPWM_setDeadBandDelayMode(uint32_t b,
               EPWM_DeadBandDelayMode m, bool en){(void)b;(void)m;(void)en;}
static inline void EPWM_setDeadBandInputMode(uint32_t b,
               uint16_t r, uint16_t f){(void)b;(void)r;(void)f;}
static inline void EPWM_setRisingEdgeDelayCount(uint32_t b, uint16_t c){(void)b;(void)c;}
static inline void EPWM_setFallingEdgeDelayCount(uint32_t b, uint16_t c){(void)b;(void)c;}
static inline void EPWM_setDeadBandCounterClock(uint32_t b,
               EPWM_DeadBandClockMode m){(void)b;(void)m;}
static inline void EPWM_enableADCTrigger(uint32_t b,
               EPWM_ADCStartOfConversionType t){(void)b;(void)t;}
static inline void EPWM_setADCTriggerSource(uint32_t b,
               EPWM_ADCStartOfConversionType t,
               EPWM_ADCStartOfConversionSource s){(void)b;(void)t;(void)s;}
static inline void EPWM_setADCTriggerEventPrescale(uint32_t b,
               EPWM_ADCStartOfConversionType t, uint16_t p){(void)b;(void)t;(void)p;}
static inline void EPWM_setInterruptSource(uint32_t b,
               EPWM_IntTrigger t){(void)b;(void)t;}
static inline void EPWM_enableInterrupt(uint32_t b){(void)b;}
static inline void EPWM_setInterruptEventCount(uint32_t b, uint16_t c){(void)b;(void)c;}
static inline void EPWM_enableTripZoneSignals(uint32_t b, uint32_t s){(void)b;(void)s;}
static inline void EPWM_setTripZoneAction(uint32_t b, EPWM_TripZoneEvent e,
               EPWM_TripZoneAction a){(void)b;(void)e;(void)a;}
static inline void EPWM_setActionQualifierShadowLoadMode(uint32_t b,
               EPWM_ActionQualifierOutputModule o,
               EPWM_ActionQualifierLoadMode m){(void)b;(void)o;(void)m;}
static inline uint16_t EPWM_getTimeBasePeriod(uint32_t b)
               {(void)b;return (uint16_t)(CPU_FREQ_HZ/(2U*SW_FREQ_DEFAULT_HZ));}
static inline void CMPSS_enableModule(uint32_t b){(void)b;}
static inline void CMPSS_configHighComparator(uint32_t b, uint16_t c){(void)b;(void)c;}
static inline void CMPSS_configLowComparator(uint32_t b, uint16_t c){(void)b;(void)c;}
static inline void CMPSS_setDACValueHigh(uint32_t b, uint16_t v){(void)b;(void)v;}
static inline void CMPSS_setDACValueLow(uint32_t b, uint16_t v){(void)b;(void)v;}
static inline void CMPSS_configOutputsHigh(uint32_t b, uint16_t c){(void)b;(void)c;}
static inline void CMPSS_configOutputsLow(uint32_t b, uint16_t c){(void)b;(void)c;}
static inline void CMPSS_configLatchOnPWMSYNC(uint32_t b,
               bool h, bool l){(void)b;(void)h;(void)l;}
static inline void CMPSS_enableBlanking(uint32_t b, bool h){(void)b;(void)h;}
static inline void CMPSS_enableBlankingHigh(uint32_t b){(void)b;}
static inline void CMPSS_enableBlankingLow(uint32_t b){(void)b;}
static inline void DAC_setReferenceVoltage(uint32_t b, uint16_t r){(void)b;(void)r;}
static inline void DAC_setLoadMode(uint32_t b, uint16_t m){(void)b;(void)m;}
static inline void DAC_setShadowValue(uint32_t b, uint16_t v){(void)b;(void)v;}
static inline void DAC_enableOutput(uint32_t b){(void)b;}
static inline void IPC_setFlagLtoR(IPC_Type_t t, uint32_t f){(void)t;(void)f;}
static inline bool IPC_isFlagBusyRtoL(IPC_Type_t t, uint32_t f){(void)t;(void)f;return false;}
static inline void IPC_ackFlagRtoL(IPC_Type_t t, uint32_t f){(void)t;(void)f;}
static inline void MemCfg_setLSRAMControllerSel(MemCfg_LSRAMSection s,
               MemCfg_LSRAMControllerSel c){(void)s;(void)c;}
static inline void MemCfg_setGSRAMControllerSel(MemCfg_GSRAMSection s,
               MemCfg_GSRAMControllerSel c){(void)s;(void)c;}
static inline void MemCfg_setCLAMemType(uint32_t s, MemCfg_CLAMemoryType t){(void)s;(void)t;}
static inline void SysCtl_allocateFlashBank(SysCtl_FlashBank b, SysCtl_CPUSel c){(void)b;(void)c;}
static inline void SysCtl_allocateDxRAM(SysCtl_DxRAM b, SysCtl_CPUSel c){(void)b;(void)c;}
static inline void GPIO_setPinConfig(uint32_t c){(void)c;}
static inline void GPIO_setDirectionMode(uint32_t p, GPIO_Direction d){(void)p;(void)d;}
static inline void GPIO_setPadConfig(uint32_t p, uint32_t t){(void)p;(void)t;}
static inline void GPIO_setPullUp(uint32_t p, uint32_t t){(void)p;(void)t;}
static inline void GPIO_setQualificationMode(uint32_t p,
               GPIO_QualificationMode q){(void)p;(void)q;}
static inline void GPIO_setMasterCore(uint32_t p, GPIO_CoreSelect c){(void)p;(void)c;}
static inline void GPIO_writePin(uint32_t p, uint32_t v){(void)p;(void)v;}
static inline uint32_t GPIO_readPin(uint32_t p){(void)p;return 1UL;}
static inline void GPIO_togglePin(uint32_t p){(void)p;}
static inline void GPIO_setAnalogMode(uint32_t p, GPIO_AnalogMode m){(void)p;(void)m;}
static inline void SCI_setConfig(uint32_t b, uint32_t clk, uint32_t baud,
               uint32_t cfg){(void)b;(void)clk;(void)baud;(void)cfg;}
static inline void SCI_enableFIFO(uint32_t b){(void)b;}
static inline void SCI_enableModule(uint32_t b){(void)b;}
static inline void SCI_setFIFOInterruptLevel(uint32_t b, uint16_t t,
               uint16_t r){(void)b;(void)t;(void)r;}
static inline void SCI_enableInterrupt(uint32_t b, uint32_t f){(void)b;(void)f;}
static inline void SCI_clearInterruptStatus(uint32_t b, uint32_t f){(void)b;(void)f;}
static inline void SCI_writeCharNonBlocking(uint32_t b, uint16_t d){(void)b;(void)d;}
static inline uint16_t SCI_readCharNonBlocking(uint32_t b){(void)b;return 0U;}
static inline bool SCI_isDataAvailableNonFIFO(uint32_t b){(void)b;return false;}
static inline bool SCI_isTransmitterBusy(uint32_t b){(void)b;return false;}
static inline uint16_t SCI_getRxStatus(uint32_t b){(void)b;return 0U;}
static inline uint16_t SCI_getRxFIFOStatus(uint32_t b){(void)b;return 0U;}
static inline void CLA_mapTaskVector(uint32_t b, CLA_MVECTNumber v,
               uint16_t a){(void)b;(void)v;(void)a;}
static inline void CLA_setTriggerSource(CLA_TaskNumber t,
               CLA_Trigger s){(void)t;(void)s;}
static inline void CLA_enableIACK(uint32_t b){(void)b;}
static inline void CLA_enableTasks(uint32_t b, uint32_t m){(void)b;(void)m;}
static inline void CLA_forceTasks(uint32_t b, uint32_t m){(void)b;(void)m;}
static inline bool CLA_getTaskRunStatus(uint32_t b,
               CLA_TaskNumber t){(void)b;(void)t;return false;}
static inline uint16_t CLA_getAllPendingTaskFlags(uint32_t b){(void)b;return 0U;}
static inline uint16_t CLA_getAllTaskOverflowFlags(uint32_t b){(void)b;return 0U;}
static inline void CPUTimer_setPeriod(uint32_t b, uint32_t p){(void)b;(void)p;}
static inline void CPUTimer_setPreScaler(uint32_t b, uint16_t ps){(void)b;(void)ps;}
static inline void CPUTimer_reloadTimerCounter(uint32_t b){(void)b;}
static inline void CPUTimer_startTimer(uint32_t b){(void)b;}
static inline void CPUTimer_stopTimer(uint32_t b){(void)b;}
static inline uint32_t CPUTimer_getTimerCount(uint32_t b){(void)b;return 0UL;}
static inline void CPUTimer_enableInterrupt(uint32_t b){(void)b;}

#endif  /* __TI_COMPILER_VERSION__ */

#endif  /* F28P65X_DEVICE_H */
