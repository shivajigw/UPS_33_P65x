/*******************************************************************************
 * metering.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * Parameter metering: RMS, power, frequency, power factor, battery SOC.
 *
 * Called from ISR_CPU2_TIMER0 at 1 ms (1000 Hz).
 * RMS computed over one grid cycle = 20 ms = 20 samples at 1 kHz.
 * For higher accuracy metering, instantaneous samples come from CPU1 IPC
 * telemetry (snapshot at CPU1 1ms task rate).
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

/* Samples per grid cycle at 1 kHz sample rate and 50 Hz */
#define METER_SAMPLES_PER_CYCLE     20U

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
 * Meter_1ms()  –  Called every 1 ms from ISR_CPU2_TIMER0
 * cpu1: pointer to latest CPU1 telemetry snapshot
 * ========================================================================== */
void Meter_1ms(MeteringData_t *m, const Cpu1ToCpu2_t *cpu1)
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
    m->acc_iin_r  += cpu1->iin_r_A  * cpu1->iin_r_A;
    m->acc_iin_y  += cpu1->iin_y_A  * cpu1->iin_y_A;
    m->acc_iin_b  += cpu1->iin_b_A  * cpu1->iin_b_A;

    /* Active power accumulators: P = Σ v×i */
    m->acc_pout_u += cpu1->vout_u_V * cpu1->iout_u_A;
    m->acc_pout_v += cpu1->vout_v_V * cpu1->iout_v_A;
    m->acc_pout_w += cpu1->vout_w_V * cpu1->iout_w_A;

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
        if(m->pout_pf > 1.0f) m->pout_pf = 1.0f;

        /* Load percentage */
        m->pout_load_pct = (m->sout_total_kVA / 33.0f) * 100.0f;  /* 33 kVA rated */
        if(m->pout_load_pct > 150.0f) m->pout_load_pct = 150.0f;

        /* Reset accumulators */
        m->acc_vout_u = 0.0f; m->acc_vout_v = 0.0f; m->acc_vout_w = 0.0f;
        m->acc_iout_u = 0.0f; m->acc_iout_v = 0.0f; m->acc_iout_w = 0.0f;
        m->acc_vin_r  = 0.0f; m->acc_vin_y  = 0.0f; m->acc_vin_b  = 0.0f;
        m->acc_iin_r  = 0.0f; m->acc_iin_y  = 0.0f; m->acc_iin_b  = 0.0f;
        m->acc_pout_u = 0.0f; m->acc_pout_v = 0.0f; m->acc_pout_w = 0.0f;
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

    /* -------------------------------------------------------------------
     * Step 4: Frequency from CPU1 SPLL measurement (already filtered)
     * ------------------------------------------------------------------ */
    m->grid_freq_hz   = cpu1->grid_freq_hz;
    m->output_freq_hz = cpu1->grid_freq_hz;   /* TODO: separate output freq  */

    /* -------------------------------------------------------------------
     * Step 5: Efficiency (output power / input power)
     * TODO: compute input power from vin_rms × iin_rms × PF_in
     * ------------------------------------------------------------------ */
    m->pin_total_kW = m->pout_total_kW + 0.5f;  /* Rough estimate + losses  */
    m->efficiency_pct = (m->pin_total_kW > 0.1f)
        ? (m->pout_total_kW / m->pin_total_kW * 100.0f) : 0.0f;
}
