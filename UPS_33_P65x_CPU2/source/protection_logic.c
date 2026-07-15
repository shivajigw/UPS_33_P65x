/*******************************************************************************
 * protection_logic.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * Software protection logic on CPU2 (slow, parameter-based).
 *
 * CPU2 monitors:
 *   - Input over/under voltage (RMS, per phase)
 *   - Output over/under voltage (RMS, per phase)
 *   - Output overload (% of rated kVA)
 *   - Over-temperature (all 16 MUX channels via g_meter.temp_c[])
 *   - Battery low voltage / over-voltage
 *   - CPU1 IPC communications loss (watchdog)
 *
 * On detection, CPU2 sets a fault flag bit and commands sequencer to FAULT
 * state via the cmd structure. CPU1 executes the hardware trip.
 *
 * CPU2 fault flag bits (separate from CPU1 hardware faults):
 *===========================================================================*/

#include "../include/F28P65x_Device.h"
#include "../include/ups_metering.h"
#include "../include/ipc_shared.h"
#include <string.h>

/* CPU2 fault flags (bit definitions) */
#define CPU2_FAULT_INPUT_OV         (1UL << 0)
#define CPU2_FAULT_INPUT_UV         (1UL << 1)
#define CPU2_FAULT_OUTPUT_OV        (1UL << 2)
#define CPU2_FAULT_OUTPUT_UV        (1UL << 3)
#define CPU2_FAULT_OVERLOAD         (1UL << 4)
#define CPU2_FAULT_OVER_TEMP        (1UL << 5)
#define CPU2_FAULT_BATT_OV          (1UL << 6)
#define CPU2_FAULT_BATT_UV          (1UL << 7)
#define CPU2_FAULT_CPU1_COMMS       (1UL << 8)

/* Protection thresholds (RMS values, CPU2 checks slower than CPU1 hardware) */
#define PROT_INPUT_OV_RMS_V         270.0f   /* Input phase RMS OV (V)       */
#define PROT_INPUT_UV_RMS_V         165.0f   /* Input phase RMS UV (V)       */
#define PROT_OUTPUT_OV_RMS_V        255.0f   /* Output phase RMS OV (V)      */
#define PROT_OUTPUT_UV_RMS_V        185.0f   /* Output phase RMS UV (V)      */
#define PROT_OVERLOAD_PCT           120.0f   /* 120% overload trip           */
#define PROT_OT_IGBT_C              85.0f    /* IGBT over-temperature (°C)   */
#define PROT_OT_AMBIENT_C           55.0f    /* Ambient OT (°C)              */
#define PROT_BATT_OV_V              560.0f
#define PROT_BATT_UV_V              390.0f

/* Confirmation counters (multiple consecutive 1ms ticks required to trip)   */
#define PROT_OV_CONFIRM_MS          100U     /* 100 ms for voltage OV/UV      */
#define PROT_OL_CONFIRM_MS          60000U   /* 60 s overload before trip     */
#define PROT_OT_CONFIRM_MS          5000U    /* 5 s OT confirmation           */

static uint16_t s_input_ov_count   = 0U;
static uint16_t s_input_uv_count   = 0U;
static uint16_t s_output_ov_count  = 0U;
static uint16_t s_output_uv_count  = 0U;
static uint32_t s_overload_count   = 0UL;
static uint32_t s_ot_count         = 0UL;

/* ============================================================================
 * ProtLogic_Init()
 * ========================================================================== */
void ProtLogic_Init(void)
{
    s_input_ov_count  = 0U;
    s_input_uv_count  = 0U;
    s_output_ov_count = 0U;
    s_output_uv_count = 0U;
    s_overload_count  = 0UL;
    s_ot_count        = 0UL;
}

/* ============================================================================
 * ProtLogic_Step()  –  Called from ISR_CPU2_TIMER0 every 1 ms
 * ========================================================================== */
void ProtLogic_Step(const MeteringData_t *m,
                    const Cpu1ToCpu2_t   *cpu1,
                    uint32_t             *fault_flags_out)
{
    uint32_t faults = 0UL;

    /* -------------------------------------------------------------------
     * Input voltage monitoring (only check when rectifier running)
     * ------------------------------------------------------------------ */
    if(cpu1->pwm_rect_enabled)
    {
        /* Over-voltage (any phase) */
        if(m->vin_r_rms_V > PROT_INPUT_OV_RMS_V ||
           m->vin_y_rms_V > PROT_INPUT_OV_RMS_V ||
           m->vin_b_rms_V > PROT_INPUT_OV_RMS_V)
        {
            if(++s_input_ov_count >= PROT_OV_CONFIRM_MS)
            {
                faults |= CPU2_FAULT_INPUT_OV;
                s_input_ov_count = 0U;
            }
        }
        else { s_input_ov_count = 0U; }

        /* Under-voltage (all three phases) – handled by sequencer for mains loss */
    }

    /* -------------------------------------------------------------------
     * Output voltage monitoring (check when inverter on output)
     * ------------------------------------------------------------------ */
    if(cpu1->pwm_inv_enabled)
    {
        /* Over-voltage (any phase) */
        if(m->vout_u_rms_V > PROT_OUTPUT_OV_RMS_V ||
           m->vout_v_rms_V > PROT_OUTPUT_OV_RMS_V ||
           m->vout_w_rms_V > PROT_OUTPUT_OV_RMS_V)
        {
            if(++s_output_ov_count >= PROT_OV_CONFIRM_MS)
            {
                faults |= CPU2_FAULT_OUTPUT_OV;
                s_output_ov_count = 0U;
            }
        }
        else { s_output_ov_count = 0U; }

        /* Under-voltage (all phases) */
        if(m->vout_u_rms_V < PROT_OUTPUT_UV_RMS_V &&
           m->vout_v_rms_V < PROT_OUTPUT_UV_RMS_V &&
           m->vout_w_rms_V < PROT_OUTPUT_UV_RMS_V &&
           m->vout_avg_rms_V > 10.0f)   /* Ignore at startup */
        {
            if(++s_output_uv_count >= PROT_OV_CONFIRM_MS)
            {
                faults |= CPU2_FAULT_OUTPUT_UV;
                s_output_uv_count = 0U;
            }
        }
        else { s_output_uv_count = 0U; }
    }

    /* -------------------------------------------------------------------
     * Overload detection
     * ------------------------------------------------------------------ */
    if(m->pout_load_pct > PROT_OVERLOAD_PCT)
    {
        s_overload_count++;
        if(s_overload_count >= (uint32_t)PROT_OL_CONFIRM_MS)
        {
            faults |= CPU2_FAULT_OVERLOAD;
            s_overload_count = 0UL;
        }
    }
    else { s_overload_count = 0UL; }

    /* -------------------------------------------------------------------
     * Over-temperature (all 16 MUX channels)
     * ------------------------------------------------------------------ */
    {
        float tmax = 0.0f;
        uint16_t ch;
        for(ch = 0U; ch < 16U; ch++)
        {
            if(m->temp_c[ch] > tmax) { tmax = m->temp_c[ch]; }
        }
        float trip = (tmax > PROT_OT_AMBIENT_C) ? PROT_OT_IGBT_C : PROT_OT_IGBT_C;
        if(tmax > PROT_OT_IGBT_C)
        {
            s_ot_count++;
            if(s_ot_count >= (uint32_t)PROT_OT_CONFIRM_MS)
            {
                faults |= CPU2_FAULT_OVER_TEMP;
                s_ot_count = 0UL;
            }
        }
        else { s_ot_count = 0UL; }
        (void)trip;
    }

    /* -------------------------------------------------------------------
     * Battery over/under voltage
     * ------------------------------------------------------------------ */
    if(m->vbatt_V > PROT_BATT_OV_V) { faults |= CPU2_FAULT_BATT_OV; }
    if(m->vbatt_V < PROT_BATT_UV_V && m->vbatt_V > 10.0f)
    {
        faults |= CPU2_FAULT_BATT_UV;
    }

    /* -------------------------------------------------------------------
     * CPU1 comms loss (set by main_cpu2.c watchdog)
     * ------------------------------------------------------------------ */
    extern volatile uint16_t g_cpu1_comms_ok;
    if(!g_cpu1_comms_ok) { faults |= CPU2_FAULT_CPU1_COMMS; }

    *fault_flags_out = faults;
}
