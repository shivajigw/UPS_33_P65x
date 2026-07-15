/*******************************************************************************
 * protection_cpu1.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * Fast hardware and software protection logic on CPU1.
 *
 * Protection layers:
 *   1. Hardware CMPSS (fastest, < 1 µs): OC and DC OV → CBC/OST trip zone
 *   2. CLA Task1 (2×Fsw ≈ 62–125 µs): Fast DC OV check, CPU watchdog
 *   3. ISR_CPUTIMER1 at 10 kHz (100 µs): Slow DC OV, OC soft-confirm
 *   4. ISR_CPUTIMER0 at 1 ms: DSAT polling, CBC count monitoring
 *
 * DSAT (Desaturation detection):
 *   GPIO45  (pin115): DSAT Rectifier R     – active low (0 = fault)
 *   GPIO133 (pin118): DSAT Rectifier Y
 *   GPIO49  (pin93):  DSAT Rectifier B
 *   GPIO39  (pin86):  DSAT Inverter U
 *   GPIO73  (pin140): DSAT Inverter V
 *   GPIO78  (pin145): DSAT Inverter W
 *   GPIO80  (pin148): DSAT Buck/Boost
 *   GPIO65  (pin111): DSAT DC Balancer
 *
 * Protection state machine:
 *   PROT_IDLE → PROT_ARMED → PROT_TRIPPED → PROT_LOCKOUT → PROT_RESET
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/cla_shared.h"
#include "../include/ipc_shared.h"
#include "../include/ups_control.h"
#include <string.h>

/* External fault flag (shared across CPU1 modules) */
extern volatile uint32_t g_cpu1_fault_flags;
extern volatile uint16_t g_cbc_trip_count;
extern volatile uint16_t g_dc_ov_slow_count;

/* External IPC structures */
extern volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;

/* External ADC shadow */
extern CpuAdcShadow_t g_adc_shadow;

/*============================================================================
 * PROTECTION STATE
 *===========================================================================*/
typedef enum
{
    PROT_IDLE    = 0,
    PROT_ARMED   = 1,
    PROT_TRIPPED = 2,
    PROT_LOCKOUT = 3
} ProtState_t;

static ProtState_t s_prot_state = PROT_IDLE;

/* DC OV slow: count consecutive ISR_CPUTIMER1 ticks above threshold         */
static uint16_t s_dc_ov_slow_count = 0U;
static uint16_t s_dc_ov_slow_limit = (uint16_t)OVERVOLT_DC_SLOW_CYCLES;

/*============================================================================
 * Prot_Init()
 *===========================================================================*/
void Prot_Init(void)
{
    s_prot_state    = PROT_ARMED;   /* ARM immediately after init             */
    g_cpu1_fault_flags = 0UL;
    s_dc_ov_slow_count = 0U;
    s_dc_ov_slow_limit = (uint16_t)OVERVOLT_DC_SLOW_CYCLES;
}

/*============================================================================
 * Prot_TripAll()
 * Immediately force all PWM outputs to safe state and latch fault.
 * Called from any ISR or CLA result check.
 *===========================================================================*/
void Prot_TripAll(uint32_t fault)
{
    /* 1. Force all PWM one-shot trip (atomic, runs from RAMD0 ramfunc)      */
    PWM_ForceOST();

    /* 2. Assert all block signals (gate driver disable) */
    GPIO_writePin(66U, 1U);   /* Rect Block   (pin112) */
    GPIO_writePin(10U, 1U);   /* Inv Block    (pin1)   */
    GPIO_writePin(38U, 1U);   /* BB Block     (pin85)  */
    GPIO_writePin(30U, 1U);   /* DCBal Block  (pin79)  */

    /* 3. Latch fault flags */
    g_cpu1_fault_flags |= fault;

    /* 4. Update IPC telemetry fault flags for CPU2 */
    Cpu1ToCpu2Data.fault_flags = g_cpu1_fault_flags;
    IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R_BASE, IPC_FLAG_CPU1_FAULT);

    /* 5. Transition to tripped state */
    s_prot_state = PROT_TRIPPED;
}

/*============================================================================
 * Prot_Reset()
 * Clear latched faults and re-arm protection (called by sequencer after safe
 * conditions verified by CPU2). Does NOT re-enable PWM outputs.
 *===========================================================================*/
void Prot_Reset(void)
{
    if(s_prot_state != PROT_TRIPPED && s_prot_state != PROT_LOCKOUT)
    {
        return;   /* Only reset from tripped/lockout state                    */
    }

    /* Clear EPWM one-shot trip flags (does NOT re-enable outputs) */
    PWM_ClearOST();

    /* Clear CMPSS latch flags */
    CMPSS_clearFilterLatchHigh(CMPSS2_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS4_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS5_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS7_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS8_BASE);
    CMPSS_clearFilterLatchLow(CMPSS8_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS9_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS10_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS11_BASE);

    g_cpu1_fault_flags   = 0UL;
    s_dc_ov_slow_count   = 0U;
    g_cbc_trip_count     = 0U;
    s_prot_state = PROT_ARMED;
}

/*============================================================================
 * Prot_CheckDsat()
 * Poll DSAT GPIO inputs in ISR_CPUTIMER0 (1 ms).
 * DSAT signals are active-low (0 = desaturation fault detected).
 * Qualification filter (GPIO_QUAL_3SAMPLE) already applied in gpio_setup.c.
 *===========================================================================*/
void Prot_CheckDsat(void)
{
    if(s_prot_state != PROT_ARMED) { return; }

    /* Rectifier DSAT (active low) */
    if(!GPIO_readPin(45U))  { Prot_TripAll(CPU1_FAULT_DSAT_RECT_R); return; }
    if(!GPIO_readPin(133U)) { Prot_TripAll(CPU1_FAULT_DSAT_RECT_Y); return; }
    if(!GPIO_readPin(49U))  { Prot_TripAll(CPU1_FAULT_DSAT_RECT_B); return; }

    /* Inverter DSAT */
    if(!GPIO_readPin(39U))  { Prot_TripAll(CPU1_FAULT_DSAT_INV_U); return; }
    if(!GPIO_readPin(73U))  { Prot_TripAll(CPU1_FAULT_DSAT_INV_V); return; }
    if(!GPIO_readPin(78U))  { Prot_TripAll(CPU1_FAULT_DSAT_INV_W); return; }

    /* Buck/Boost DSAT */
    if(!GPIO_readPin(80U))  { Prot_TripAll(CPU1_FAULT_DSAT_BB); return; }

    /* DC Balancer DSAT */
    if(!GPIO_readPin(65U))  { Prot_TripAll(CPU1_FAULT_DSAT_DCBAL); return; }
}

/*============================================================================
 * Prot_CheckDcOvSlow()
 * Called in ISR_CPUTIMER1 at 10 kHz.
 * Slow DC OV (default 850 V, OVERVOLT_DC_SLOW_CYCLES = 10 × 100 µs = 1 ms).
 * Modbus-settable threshold and delay via CPU2 command.
 *===========================================================================*/
void Prot_CheckDcOvSlow(void)
{
    if(s_prot_state != PROT_ARMED) { return; }

    if(g_adc_shadow.vdc_total_V > (float)OVERVOLT_DC_SLOW_V)
    {
        s_dc_ov_slow_count++;
        if(s_dc_ov_slow_count >= s_dc_ov_slow_limit)
        {
            s_dc_ov_slow_count = 0U;
            Prot_TripAll(CPU1_FAULT_DC_OV_SLOW);
        }
    }
    else
    {
        s_dc_ov_slow_count = 0U;
    }

    /* DC undervoltage (check when rectifier is supposed to be running) */
    if(g_adc_shadow.vdc_total_V < (float)UNDERVOLT_DC_V &&
       g_adc_shadow.vdc_total_V > 50.0f)   /* Ignore at startup (< 50V)     */
    {
        Prot_TripAll(CPU1_FAULT_DC_UV);
    }
}

/*============================================================================
 * Prot_CheckOcSoft()
 * Called in ISR_CPUTIMER1 at 10 kHz.
 * After a CMPSS hardware CBC trip, confirm in software before escalating to
 * a hard latched fault (e.g., if CBC trips excessively → escalate to OST).
 *===========================================================================*/
void Prot_CheckOcSoft(void)
{
    /* Check if any CMPSS is currently tripped (DACH latched) */
    uint16_t cmpss_trip = 0U;

    if(CMPSS_getStatus(CMPSS9_BASE)  & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS7_BASE)  & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS11_BASE) & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS8_BASE)  & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS2_BASE)  & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS10_BASE) & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS5_BASE)  & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; }
    if(CMPSS_getStatus(CMPSS4_BASE)  & CMPSS_STS_HI_FILTOUT) { cmpss_trip = 1U; }

    if(cmpss_trip)
    {
        g_cbc_trip_count++;
        /* CBC trip count checked in ISR_CPUTIMER0 (1 ms)                    */
    }
}
