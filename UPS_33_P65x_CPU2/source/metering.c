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
#define METER_MAX_OUTPUT_RMS_V      330.0f
#define METER_MIN_VALID_INPUT_RMS_V 60.0f
#define METER_MAX_BYPASS_RMS_V      800.0f
#define METER_MIN_VALID_BYPASS_RMS_V 20.0f
#define METER_MIN_VALID_FREQ_V_RMS  20.0f
#define METER_MIN_VALID_PF_KVA      0.05f
#define METER_MIN_VALID_DC_V        0.0f
#define METER_MIN_VALID_BATT_V      30.0f
#define METER_MIN_VALID_BATT_A      0.5f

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
 *
 * sqrtf calls are staggered: one group of 3 per call over 6 consecutive
 * calls (rms_step 1–6) so no single invocation bears the full sqrt burst.
 * Power totals need no sqrt and are published immediately at cycle end.
 * ========================================================================== */
void Meter_Sample(MeteringData_t *m, const Cpu1ToCpu2_t *cpu1)
{
    /* -------------------------------------------------------------------
     * Step A: Service one deferred sqrtf group from the previous cycle.
     *         Exactly one case executes per call; rms_step advances by 1.
     * ------------------------------------------------------------------ */
    switch(m->rms_step)
    {
    case 1U:    /* Output voltages RMS + unbalance */
        {
            m->vout_u_rms_V   = sqrtf(m->ms_vout_u);
            m->vout_v_rms_V   = sqrtf(m->ms_vout_v);
            m->vout_w_rms_V   = sqrtf(m->ms_vout_w);
            m->vout_avg_rms_V = (m->vout_u_rms_V + m->vout_v_rms_V + m->vout_w_rms_V) / 3.0f;

            {
                float vmax = m->vout_u_rms_V;
                float vmin = m->vout_u_rms_V;
                if(m->vout_v_rms_V > vmax) { vmax = m->vout_v_rms_V; }
                if(m->vout_w_rms_V > vmax) { vmax = m->vout_w_rms_V; }
                if(m->vout_v_rms_V < vmin) { vmin = m->vout_v_rms_V; }
                if(m->vout_w_rms_V < vmin) { vmin = m->vout_w_rms_V; }
                m->vout_unbal_pct = (m->vout_avg_rms_V > 1.0f)
                    ? ((vmax - vmin) / m->vout_avg_rms_V * 100.0f) : 0.0f;

                if(vmax > METER_MAX_OUTPUT_RMS_V)
                {
                    m->vout_u_rms_V = 0.0f;
                    m->vout_v_rms_V = 0.0f;
                    m->vout_w_rms_V = 0.0f;
                    m->vout_avg_rms_V = 0.0f;
                    m->vout_unbal_pct = 0.0f;
                    m->ms_vout_u = 0.0f;
                    m->ms_vout_v = 0.0f;
                    m->ms_vout_w = 0.0f;
                }
            }
        }
        m->rms_step = 2U;
        break;

    case 2U:    /* Output currents RMS */
        m->iout_u_rms_A   = sqrtf(m->ms_iout_u);
        m->iout_v_rms_A   = sqrtf(m->ms_iout_v);
        m->iout_w_rms_A   = sqrtf(m->ms_iout_w);
        m->iout_avg_rms_A = (m->iout_u_rms_A + m->iout_v_rms_A + m->iout_w_rms_A) / 3.0f;
        m->rms_step = 3U;
        break;

    case 3U:    /* Apparent / reactive / PF / load / efficiency (needs steps 1+2) */
        {
            float s_u = m->vout_u_rms_V * m->iout_u_rms_A * 0.001f;
            float s_v = m->vout_v_rms_V * m->iout_v_rms_A * 0.001f;
            float s_w = m->vout_w_rms_V * m->iout_w_rms_A * 0.001f;
            m->sout_total_kVA = s_u + s_v + s_w;
            float s2 = m->sout_total_kVA * m->sout_total_kVA;
            float p2 = m->pout_total_kW  * m->pout_total_kW;
            m->qout_total_kVAR = (s2 > p2) ? sqrtf(s2 - p2) : 0.0f;
            m->pout_pf = (m->sout_total_kVA > METER_MIN_VALID_PF_KVA)
                ? (m->pout_total_kW / m->sout_total_kVA) : 1.0f;
            if(m->sout_total_kVA <= METER_MIN_VALID_PF_KVA)
            {
                m->pout_pf = 0.0f;
            }
            m->pout_pf = Meter_Clamp(m->pout_pf, -1.0f, 1.0f);
            m->pout_load_pct = (m->sout_total_kVA / METER_RATED_KVA) * 100.0f;
            if(m->pout_load_pct > 150.0f) { m->pout_load_pct = 150.0f; }
            m->efficiency_pct = (fabsf(m->pin_total_kW) > 0.10f)
                ? (fabsf(m->pout_total_kW) / fabsf(m->pin_total_kW) * 100.0f) : 0.0f;
            m->efficiency_pct = Meter_Clamp(m->efficiency_pct, 0.0f, 100.0f);
        }
        m->rms_step = 4U;
        break;

    case 4U:    /* Input voltages RMS */
        m->vin_r_rms_V   = sqrtf(m->ms_vin_r);
        m->vin_y_rms_V   = sqrtf(m->ms_vin_y);
        m->vin_b_rms_V   = sqrtf(m->ms_vin_b);
        if(m->vin_r_rms_V < METER_MIN_VALID_INPUT_RMS_V)
        {
            m->vin_r_rms_V = 0.0f;
        }
        if(m->vin_y_rms_V < METER_MIN_VALID_INPUT_RMS_V)
        {
            m->vin_y_rms_V = 0.0f;
        }
        if(m->vin_b_rms_V < METER_MIN_VALID_INPUT_RMS_V)
        {
            m->vin_b_rms_V = 0.0f;
        }
        m->vin_avg_rms_V = (m->vin_r_rms_V + m->vin_y_rms_V + m->vin_b_rms_V) / 3.0f;
        m->rms_step = 5U;
        break;

    case 5U:    /* Bypass voltages RMS */
        m->vbypass_r_rms_V = sqrtf(m->ms_vbypass_r);
        m->vbypass_y_rms_V = sqrtf(m->ms_vbypass_y);
        m->vbypass_b_rms_V = sqrtf(m->ms_vbypass_b);
        if((m->vbypass_r_rms_V < METER_MIN_VALID_BYPASS_RMS_V) ||
           (m->vbypass_r_rms_V > METER_MAX_BYPASS_RMS_V))
        {
            m->vbypass_r_rms_V = 0.0f;
        }
        if((m->vbypass_y_rms_V < METER_MIN_VALID_BYPASS_RMS_V) ||
           (m->vbypass_y_rms_V > METER_MAX_BYPASS_RMS_V))
        {
            m->vbypass_y_rms_V = 0.0f;
        }
        if((m->vbypass_b_rms_V < METER_MIN_VALID_BYPASS_RMS_V) ||
           (m->vbypass_b_rms_V > METER_MAX_BYPASS_RMS_V))
        {
            m->vbypass_b_rms_V = 0.0f;
        }
        m->rms_step = 6U;
        break;

    case 6U:    /* Input currents RMS */
        m->iin_r_rms_A = sqrtf(m->ms_iin_r);
        m->iin_y_rms_A = sqrtf(m->ms_iin_y);
        m->iin_b_rms_A = sqrtf(m->ms_iin_b);
        m->rms_step = 7U;
        break;

    case 7U:    /* Bypass currents RMS */
        m->ibypass_r_rms_A = sqrtf(m->ms_ibypass_r);
        m->ibypass_y_rms_A = sqrtf(m->ms_ibypass_y);
        m->ibypass_b_rms_A = sqrtf(m->ms_ibypass_b);
        m->rms_step = 8U;
        break;

    case 8U:    /* Inverter voltages RMS */
        m->vinv_u_rms_V = sqrtf(m->ms_vinv_u);
        m->vinv_v_rms_V = sqrtf(m->ms_vinv_v);
        m->vinv_w_rms_V = sqrtf(m->ms_vinv_w);
        m->rms_step = 9U;
        break;

    case 9U:    /* Bridge currents RMS */
        m->ibridge_inv_u_rms_A  = sqrtf(m->ms_ibridge_inv_u);
        m->ibridge_inv_v_rms_A  = sqrtf(m->ms_ibridge_inv_v);
        m->ibridge_inv_w_rms_A  = sqrtf(m->ms_ibridge_inv_w);
        m->ibridge_rect_r_rms_A = sqrtf(m->ms_ibridge_rect_r);
        m->ibridge_rect_y_rms_A = sqrtf(m->ms_ibridge_rect_y);
        m->ibridge_rect_b_rms_A = sqrtf(m->ms_ibridge_rect_b);
        m->rms_step = 0U;
        break;

    default:    /* 0 = idle, nothing to do */
        break;
    }

    /* -------------------------------------------------------------------
     * Step B: Accumulate sum-of-squares for RMS
     * ------------------------------------------------------------------ */
    m->acc_vout_u   += cpu1->vout_u_V * cpu1->vout_u_V;
    m->acc_vout_v   += cpu1->vout_v_V * cpu1->vout_v_V;
    m->acc_vout_w   += cpu1->vout_w_V * cpu1->vout_w_V;
    m->acc_iout_u    += cpu1->iout_u_A   * cpu1->iout_u_A;
    m->acc_iout_v    += cpu1->iout_v_A   * cpu1->iout_v_A;
    m->acc_iout_w    += cpu1->iout_w_A   * cpu1->iout_w_A;
    m->acc_vin_r     += cpu1->vin_r_V    * cpu1->vin_r_V;
    m->acc_vin_y     += cpu1->vin_y_V    * cpu1->vin_y_V;
    m->acc_vin_b     += cpu1->vin_b_V    * cpu1->vin_b_V;
    m->acc_vbypass_r += cpu1->vbypass_r_V * cpu1->vbypass_r_V;
    m->acc_vbypass_y += cpu1->vbypass_y_V * cpu1->vbypass_y_V;
    m->acc_vbypass_b += cpu1->vbypass_b_V * cpu1->vbypass_b_V;
    m->acc_vinv_u    += cpu1->vinv_u_V * cpu1->vinv_u_V;
    m->acc_vinv_v    += cpu1->vinv_v_V * cpu1->vinv_v_V;
    m->acc_vinv_w    += cpu1->vinv_w_V * cpu1->vinv_w_V;
    m->acc_iin_r     += cpu1->iin_r_A    * cpu1->iin_r_A;
    m->acc_iin_y     += cpu1->iin_y_A    * cpu1->iin_y_A;
    m->acc_iin_b     += cpu1->iin_b_A    * cpu1->iin_b_A;
    m->acc_ibypass_r += cpu1->ibypass_r_A * cpu1->ibypass_r_A;
    m->acc_ibypass_y += cpu1->ibypass_y_A * cpu1->ibypass_y_A;
    m->acc_ibypass_b += cpu1->ibypass_b_A * cpu1->ibypass_b_A;
    m->acc_ibridge_inv_u  += cpu1->ibridge_inv_u_A * cpu1->ibridge_inv_u_A;
    m->acc_ibridge_inv_v  += cpu1->ibridge_inv_v_A * cpu1->ibridge_inv_v_A;
    m->acc_ibridge_inv_w  += cpu1->ibridge_inv_w_A * cpu1->ibridge_inv_w_A;
    m->acc_ibridge_rect_r += cpu1->ibridge_rect_r_A * cpu1->ibridge_rect_r_A;
    m->acc_ibridge_rect_y += cpu1->ibridge_rect_y_A * cpu1->ibridge_rect_y_A;
    m->acc_ibridge_rect_b += cpu1->ibridge_rect_b_A * cpu1->ibridge_rect_b_A;

    /* Active power accumulators: P = Σ v×i */
    m->acc_pout_u += cpu1->vout_u_V * cpu1->iout_u_A;
    m->acc_pout_v += cpu1->vout_v_V * cpu1->iout_v_A;
    m->acc_pout_w += cpu1->vout_w_V * cpu1->iout_w_A;
    m->acc_pin_r  += cpu1->vin_r_V  * cpu1->iin_r_A;
    m->acc_pin_y  += cpu1->vin_y_V  * cpu1->iin_y_A;
    m->acc_pin_b  += cpu1->vin_b_V  * cpu1->iin_b_A;

    m->acc_count++;

    /* -------------------------------------------------------------------
     * Step C: End of cycle – snapshot mean-squares, publish power totals
     *         (no sqrt), reset accumulators, schedule deferred sqrtf.
     * ------------------------------------------------------------------ */
    if(m->acc_count >= m->acc_cycle_samples)
    {
        float inv_n = 1.0f / (float)m->acc_count;

        /* Save mean-squares; sqrtf applied in steps 1–6 above */
        m->ms_vout_u    = m->acc_vout_u    * inv_n;
        m->ms_vout_v    = m->acc_vout_v    * inv_n;
        m->ms_vout_w    = m->acc_vout_w    * inv_n;
        m->ms_iout_u    = m->acc_iout_u    * inv_n;
        m->ms_iout_v    = m->acc_iout_v    * inv_n;
        m->ms_iout_w    = m->acc_iout_w    * inv_n;
        m->ms_vin_r     = m->acc_vin_r     * inv_n;
        m->ms_vin_y     = m->acc_vin_y     * inv_n;
        m->ms_vin_b     = m->acc_vin_b     * inv_n;
        m->ms_vbypass_r = m->acc_vbypass_r * inv_n;
        m->ms_vbypass_y = m->acc_vbypass_y * inv_n;
        m->ms_vbypass_b = m->acc_vbypass_b * inv_n;
        m->ms_vinv_u    = m->acc_vinv_u    * inv_n;
        m->ms_vinv_v    = m->acc_vinv_v    * inv_n;
        m->ms_vinv_w    = m->acc_vinv_w    * inv_n;
        m->ms_iin_r     = m->acc_iin_r     * inv_n;
        m->ms_iin_y     = m->acc_iin_y     * inv_n;
        m->ms_iin_b     = m->acc_iin_b     * inv_n;
        m->ms_ibypass_r = m->acc_ibypass_r * inv_n;
        m->ms_ibypass_y = m->acc_ibypass_y * inv_n;
        m->ms_ibypass_b = m->acc_ibypass_b * inv_n;
        m->ms_ibridge_inv_u  = m->acc_ibridge_inv_u  * inv_n;
        m->ms_ibridge_inv_v  = m->acc_ibridge_inv_v  * inv_n;
        m->ms_ibridge_inv_w  = m->acc_ibridge_inv_w  * inv_n;
        m->ms_ibridge_rect_r = m->acc_ibridge_rect_r * inv_n;
        m->ms_ibridge_rect_y = m->acc_ibridge_rect_y * inv_n;
        m->ms_ibridge_rect_b = m->acc_ibridge_rect_b * inv_n;

        /* Active power needs no sqrt; publish immediately */
        m->pout_u_kW     = m->acc_pout_u * inv_n * 0.001f;
        m->pout_v_kW     = m->acc_pout_v * inv_n * 0.001f;
        m->pout_w_kW     = m->acc_pout_w * inv_n * 0.001f;
        m->pout_total_kW = m->pout_u_kW + m->pout_v_kW + m->pout_w_kW;
        m->pin_total_kW  = (m->acc_pin_r + m->acc_pin_y + m->acc_pin_b) * inv_n * 0.001f;

        /* Reset accumulators so next cycle starts immediately */
        m->acc_vout_u = 0.0f; m->acc_vout_v = 0.0f; m->acc_vout_w = 0.0f;
        m->acc_iout_u = 0.0f; m->acc_iout_v = 0.0f; m->acc_iout_w = 0.0f;
        m->acc_vin_r  = 0.0f; m->acc_vin_y  = 0.0f; m->acc_vin_b  = 0.0f;
        m->acc_vbypass_r = 0.0f; m->acc_vbypass_y = 0.0f; m->acc_vbypass_b = 0.0f;
        m->acc_vinv_u = 0.0f; m->acc_vinv_v = 0.0f; m->acc_vinv_w = 0.0f;
        m->acc_iin_r  = 0.0f; m->acc_iin_y  = 0.0f; m->acc_iin_b  = 0.0f;
        m->acc_ibypass_r = 0.0f; m->acc_ibypass_y = 0.0f; m->acc_ibypass_b = 0.0f;
        m->acc_ibridge_inv_u = 0.0f; m->acc_ibridge_inv_v = 0.0f; m->acc_ibridge_inv_w = 0.0f;
        m->acc_ibridge_rect_r = 0.0f; m->acc_ibridge_rect_y = 0.0f; m->acc_ibridge_rect_b = 0.0f;
        m->acc_pout_u = 0.0f; m->acc_pout_v = 0.0f; m->acc_pout_w = 0.0f;
        m->acc_pin_r  = 0.0f; m->acc_pin_y  = 0.0f; m->acc_pin_b  = 0.0f;
        m->acc_count  = 0U;

        /* Trigger deferred sqrtf starting next call */
        m->rms_step = 1U;
    }

    /* -------------------------------------------------------------------
     * Step 3: Update instantaneous DC / battery values from CPU1 snapshot
     * ------------------------------------------------------------------ */
    m->vdc_total_V = cpu1->vdc_total_V;
    m->vdc_pos_V   = cpu1->vdc_pos_V;
    m->vdc_neg_V   = cpu1->vdc_neg_V;
    m->vbatt_V     = cpu1->vbatt_V;
    m->ibatt_A     = cpu1->ibatt_A;

    if(m->vdc_pos_V < METER_MIN_VALID_DC_V) { m->vdc_pos_V = 0.0f; }
    if(m->vdc_neg_V < METER_MIN_VALID_DC_V) { m->vdc_neg_V = 0.0f; }
    m->vdc_total_V = m->vdc_pos_V + m->vdc_neg_V;
    if(m->vdc_total_V < METER_MIN_VALID_DC_V) { m->vdc_total_V = 0.0f; }
    if(m->vbatt_V < METER_MIN_VALID_BATT_V) { m->vbatt_V = 0.0f; }
    if((m->ibatt_A > -METER_MIN_VALID_BATT_A) &&
       (m->ibatt_A <  METER_MIN_VALID_BATT_A))
    {
        m->ibatt_A = 0.0f;
    }

    m->batt_power_kW = (m->vbatt_V * m->ibatt_A) * 0.001f;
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
    {
        uint16_t grid_valid = (m->vin_avg_rms_V > METER_MIN_VALID_FREQ_V_RMS) ? 1U : 0U;
        uint16_t out_valid  = (m->vout_avg_rms_V > METER_MIN_VALID_FREQ_V_RMS) ? 1U : 0U;
        uint16_t byp_valid  = ((m->vbypass_r_rms_V > METER_MIN_VALID_FREQ_V_RMS) ||
                               (m->vbypass_y_rms_V > METER_MIN_VALID_FREQ_V_RMS) ||
                               (m->vbypass_b_rms_V > METER_MIN_VALID_FREQ_V_RMS)) ? 1U : 0U;
        static float s_vout_prev = 0.0f;
        static uint16_t s_vout_since_cross_samples = 0U;
        static float s_vbyp_prev = 0.0f;
        static uint16_t s_vbyp_since_cross_samples = 0U;

        m->grid_freq_hz = grid_valid ? cpu1->grid_freq_hz : 0.0f;

        if((cpu1->status_flags & CPU1_STATUS_STSW_CLOSED) != 0UL)
        {
            m->output_freq_hz = (grid_valid != 0U) ? m->grid_freq_hz : 0.0f;
        }
        else if(out_valid != 0U)
        {
            m->output_freq_hz = Meter_UpdateFreq(cpu1->vout_u_V, &s_vout_prev,
                                                 &s_vout_since_cross_samples,
                                                 m->output_freq_hz);
        }
        else
        {
            m->output_freq_hz = 0.0f;
            s_vout_prev = 0.0f;
            s_vout_since_cross_samples = 0U;
        }

        if(byp_valid != 0U)
        {
            m->bypass_freq_hz = Meter_UpdateFreq(cpu1->vbypass_r_V, &s_vbyp_prev,
                                                 &s_vbyp_since_cross_samples,
                                                 m->bypass_freq_hz);
        }
        else
        {
            m->bypass_freq_hz = 0.0f;
            s_vbyp_prev = 0.0f;
            s_vbyp_since_cross_samples = 0U;
        }
    }
}
