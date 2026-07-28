/*******************************************************************************
 * metering.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * Parameter metering: RMS, power, frequency, power factor, battery SOC.
 *
 * Called from the CPU1 telemetry IPC ISR at an average 10 kHz.
 * RMS computed over one 50 Hz grid cycle = 20 ms = 200 samples at 10 kHz.
 * Instantaneous samples come from CPU1 PWM-synchronous telemetry snapshots.
 *
 * Power calculation:
 *   P = (1/N) Σ v[k] × i[k]         (active power, W)
 *   Q = √(S² − P²)                   (reactive power, VAR)
 *   S = Vrms × Irms                  (apparent power, VA)
 *   PF = P / S
 *
 * Frequency measurement: zero-crossing detection on vout_u or grid input.
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/ups_metering.h"
#include "../include/ipc_shared.h"
#include <math.h>
#include <string.h>

/* Samples per grid cycle at 10 kHz sample rate and 50 Hz */
#define METER_SAMPLES_PER_CYCLE     200U
#define METER_RATED_KVA             33.0f
#define METER_MIN_FREQ_HZ           40.0f
#define METER_MAX_FREQ_HZ           70.0f
#define METER_SAMPLE_RATE_HZ        10000.0f

static float Meter_Clamp(float val, float min_v, float max_v)
{
    if(val < min_v) { return min_v; }
    if(val > max_v) { return max_v; }
    return val;
}

static float Meter_UpdateFreq(float sample, float *prev_sample,
                              uint16_t *since_cross_samples, float last_freq_hz)
{
    float freq_hz = last_freq_hz;

    (*since_cross_samples)++;
    if((*prev_sample <= 0.0f) && (sample > 0.0f) && (*since_cross_samples > 0U))
    {
        float period_s = (float)(*since_cross_samples) / METER_SAMPLE_RATE_HZ;
        if(period_s > 0.0f)
        {
            freq_hz = 1.0f / period_s;
        }
        freq_hz = Meter_Clamp(freq_hz, METER_MIN_FREQ_HZ, METER_MAX_FREQ_HZ);
        *since_cross_samples = 0U;
    }
    else if(*since_cross_samples > (uint16_t)METER_SAMPLE_RATE_HZ)
    {
        *since_cross_samples = (uint16_t)METER_SAMPLE_RATE_HZ;
    }

    *prev_sample = sample;
    return freq_hz;
}

/* ============================================================================
 * Meter_Init()
 * ========================================================================== */
void Meter_Init(MeteringData_t *m)
{
    memset(m, 0, sizeof(MeteringData_t));
    m->acc_cycle_samples = METER_SAMPLES_PER_CYCLE;
    m->grid_freq_hz      = 50.0f;
    m->output_freq_hz    = 50.0f;
}

/* ============================================================================
 * Meter_Sample()  –  Called on each CPU1 telemetry update (~10 kHz)
 * cpu1: pointer to latest CPU1 telemetry snapshot
 * ========================================================================== */
void Meter_Sample(MeteringData_t *m, const Cpu1ToCpu2_t *cpu1)
{
    /* -------------------------------------------------------------------
     * Step 1: Accumulate sum-of-squares for RMS (20 samples per cycle)
     * ------------------------------------------------------------------ */
    m->acc_vout_u += cpu1->vout_u_V * cpu1->vout_u_V;
    m->acc_vout_v += cpu1->vout_v_V * cpu1->vout_v_V;
    m->acc_vout_w += cpu1->vout_w_V * cpu1->vout_w_V;
    m->acc_iout_u += cpu1->iout_u_A * cpu1->iout_u_A;
    m->acc_iout_v += cpu1->iout_v_A * cpu1->iout_v_A;
    m->acc_iout_w += cpu1->iout_w_A * cpu1->iout_w_A;
    m->acc_vin_r  += cpu1->vin_r_V  * cpu1->vin_r_V;
    m->acc_vin_y  += cpu1->vin_y_V  * cpu1->vin_y_V;
    m->acc_vin_b  += cpu1->vin_b_V  * cpu1->vin_b_V;
    m->acc_vbypass_r += cpu1->vbypass_r_V * cpu1->vbypass_r_V;
    m->acc_vbypass_y += cpu1->vbypass_y_V * cpu1->vbypass_y_V;
    m->acc_vbypass_b += cpu1->vbypass_b_V * cpu1->vbypass_b_V;
    m->acc_iin_r  += cpu1->iin_r_A  * cpu1->iin_r_A;
    m->acc_iin_y  += cpu1->iin_y_A  * cpu1->iin_y_A;
    m->acc_iin_b  += cpu1->iin_b_A  * cpu1->iin_b_A;

    /* Active power accumulators: P = Σ v×i */
    m->acc_pout_u += cpu1->vout_u_V * cpu1->iout_u_A;
    m->acc_pout_v += cpu1->vout_v_V * cpu1->iout_v_A;
    m->acc_pout_w += cpu1->vout_w_V * cpu1->iout_w_A;
    m->acc_pin_r  += cpu1->vin_r_V  * cpu1->iin_r_A;
    m->acc_pin_y  += cpu1->vin_y_V  * cpu1->iin_y_A;
    m->acc_pin_b  += cpu1->vin_b_V  * cpu1->iin_b_A;

    m->acc_count++;

    /* -------------------------------------------------------------------
     * Step 2: End of cycle – compute RMS and power values
     * ------------------------------------------------------------------ */
    if(m->acc_count >= m->acc_cycle_samples)
    {
        float n = (float)m->acc_count;

        /* RMS voltages */
        m->vout_u_rms_V = sqrtf(m->acc_vout_u / n);
        m->vout_v_rms_V = sqrtf(m->acc_vout_v / n);
        m->vout_w_rms_V = sqrtf(m->acc_vout_w / n);
        m->vout_avg_rms_V = (m->vout_u_rms_V + m->vout_v_rms_V + m->vout_w_rms_V) / 3.0f;

        /* Output voltage unbalance: (Vmax - Vmin) / Vavg × 100 % */
        float vmax = m->vout_u_rms_V;
        float vmin = m->vout_u_rms_V;
        if(m->vout_v_rms_V > vmax) vmax = m->vout_v_rms_V;
        if(m->vout_w_rms_V > vmax) vmax = m->vout_w_rms_V;
        if(m->vout_v_rms_V < vmin) vmin = m->vout_v_rms_V;
        if(m->vout_w_rms_V < vmin) vmin = m->vout_w_rms_V;
        m->vout_unbal_pct = (m->vout_avg_rms_V > 1.0f)
            ? ((vmax - vmin) / m->vout_avg_rms_V * 100.0f) : 0.0f;

        /* Input voltages */
        m->vin_r_rms_V = sqrtf(m->acc_vin_r / n);
        m->vin_y_rms_V = sqrtf(m->acc_vin_y / n);
        m->vin_b_rms_V = sqrtf(m->acc_vin_b / n);
        m->vin_avg_rms_V = (m->vin_r_rms_V + m->vin_y_rms_V + m->vin_b_rms_V) / 3.0f;
        m->vbypass_r_rms_V = sqrtf(m->acc_vbypass_r / n);
        m->vbypass_y_rms_V = sqrtf(m->acc_vbypass_y / n);
        m->vbypass_b_rms_V = sqrtf(m->acc_vbypass_b / n);

        /* RMS currents */
        m->iout_u_rms_A = sqrtf(m->acc_iout_u / n);
        m->iout_v_rms_A = sqrtf(m->acc_iout_v / n);
        m->iout_w_rms_A = sqrtf(m->acc_iout_w / n);
        m->iout_avg_rms_A = (m->iout_u_rms_A + m->iout_v_rms_A + m->iout_w_rms_A) / 3.0f;

        m->iin_r_rms_A = sqrtf(m->acc_iin_r / n);
        m->iin_y_rms_A = sqrtf(m->acc_iin_y / n);
        m->iin_b_rms_A = sqrtf(m->acc_iin_b / n);

        /* Active power per phase (kW) */
        m->pout_u_kW = (m->acc_pout_u / n) * 0.001f;
        m->pout_v_kW = (m->acc_pout_v / n) * 0.001f;
        m->pout_w_kW = (m->acc_pout_w / n) * 0.001f;
        m->pout_total_kW = m->pout_u_kW + m->pout_v_kW + m->pout_w_kW;
        m->pin_total_kW = ((m->acc_pin_r + m->acc_pin_y + m->acc_pin_b) / n) * 0.001f;
        if(m->pin_total_kW < 0.0f) { m->pin_total_kW = 0.0f; }

        /* Apparent power */
        float s_u = m->vout_u_rms_V * m->iout_u_rms_A * 0.001f;
        float s_v = m->vout_v_rms_V * m->iout_v_rms_A * 0.001f;
        float s_w = m->vout_w_rms_V * m->iout_w_rms_A * 0.001f;
        m->sout_total_kVA = s_u + s_v + s_w;

        /* Reactive power: Q = √(S² - P²) */
        float s2 = m->sout_total_kVA * m->sout_total_kVA;
        float p2 = m->pout_total_kW  * m->pout_total_kW;
        m->qout_total_kVAR = (s2 > p2) ? sqrtf(s2 - p2) : 0.0f;

        /* Power factor */
        m->pout_pf = (m->sout_total_kVA > 0.01f)
            ? (m->pout_total_kW / m->sout_total_kVA) : 1.0f;
        m->pout_pf = Meter_Clamp(m->pout_pf, -1.0f, 1.0f);

        /* Load percentage */
        m->pout_load_pct = (m->sout_total_kVA / METER_RATED_KVA) * 100.0f;
        if(m->pout_load_pct > 150.0f) m->pout_load_pct = 150.0f;

        /* Efficiency from measured input/output active power */
        m->efficiency_pct = (m->pin_total_kW > 0.10f)
            ? (m->pout_total_kW / m->pin_total_kW * 100.0f) : 0.0f;
        m->efficiency_pct = Meter_Clamp(m->efficiency_pct, 0.0f, 100.0f);

        /* Reset accumulators */
        m->acc_vout_u = 0.0f; m->acc_vout_v = 0.0f; m->acc_vout_w = 0.0f;
        m->acc_iout_u = 0.0f; m->acc_iout_v = 0.0f; m->acc_iout_w = 0.0f;
        m->acc_vin_r  = 0.0f; m->acc_vin_y  = 0.0f; m->acc_vin_b  = 0.0f;
        m->acc_vbypass_r = 0.0f; m->acc_vbypass_y = 0.0f; m->acc_vbypass_b = 0.0f;
        m->acc_iin_r  = 0.0f; m->acc_iin_y  = 0.0f; m->acc_iin_b  = 0.0f;
        m->acc_pout_u = 0.0f; m->acc_pout_v = 0.0f; m->acc_pout_w = 0.0f;
        m->acc_pin_r  = 0.0f; m->acc_pin_y  = 0.0f; m->acc_pin_b  = 0.0f;
        m->acc_count  = 0U;
    }

    /* -------------------------------------------------------------------
     * Step 3: Update instantaneous DC / battery values from CPU1 snapshot
     * ------------------------------------------------------------------ */
    m->vdc_total_V = cpu1->vdc_total_V;
    m->vdc_pos_V   = cpu1->vdc_pos_V;
    m->vdc_neg_V   = cpu1->vdc_neg_V;
    m->vbatt_V     = cpu1->vbatt_V;
    m->ibatt_A     = cpu1->ibatt_A;
    m->batt_power_kW = (cpu1->vbatt_V * cpu1->ibatt_A) * 0.001f;
    {
        float soc = 0.0f;
        float denom = 552.0f - 420.0f;
        if(denom > 1.0f)
        {
            soc = ((m->vbatt_V - 420.0f) / denom) * 100.0f;
        }
        m->batt_soc_pct = Meter_Clamp(soc, 0.0f, 100.0f);
    }

    /* -------------------------------------------------------------------
     * Step 4: Frequency tracking
     * ------------------------------------------------------------------ */
    m->grid_freq_hz = cpu1->grid_freq_hz;
    if((cpu1->status_flags & CPU1_STATUS_STSW_CLOSED) != 0UL)
    {
        m->output_freq_hz = m->grid_freq_hz;
    }
    else
    {
        static float s_vout_prev = 0.0f;
        static uint16_t s_vout_since_cross_samples = 0U;
        m->output_freq_hz = Meter_UpdateFreq(cpu1->vout_u_V, &s_vout_prev,
                                             &s_vout_since_cross_samples,
                                             m->output_freq_hz);
    }
    {
        static float s_vbyp_prev = 0.0f;
        static uint16_t s_vbyp_since_cross_samples = 0U;
        m->bypass_freq_hz = Meter_UpdateFreq(cpu1->vbypass_r_V, &s_vbyp_prev,
                                             &s_vbyp_since_cross_samples,
                                             m->bypass_freq_hz);
    }
}
