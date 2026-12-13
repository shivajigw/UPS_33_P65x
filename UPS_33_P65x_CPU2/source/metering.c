/*******************************************************************************
 * metering.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * Parameter metering: RMS, power, frequency, power factor, battery SOC.
 *
 * The sine analyzers are staggered by phase across the 10 kHz telemetry
 * calls.  Each individual phase analyzer therefore runs at 10 kHz / 3,
 * while derived RMS/PF/load/battery publication runs separately at 1 kHz.
 * This limits each IPC ISR call to five analyzer updates instead of fifteen.
 * Per-phase RMS/power/frequency/line-to-line-voltage now come from TI's
 * POWER_MEAS_SINE_ANALYZER (power_meas_sine_analyzer.h) -- ref's own
 * modified copy (UPS_Rect_P65x/UPS_Inv_P65x's libraries/power_measurement/),
 * not the generic SDK version -- ported here rather than reimplemented,
 * matching this project's standing discipline of using ref's actual
 * libraries, not approximations.
 *
 * Why this replaces the old fixed-200-sample-window accumulator: that
 * approach assumed exactly 50 Hz at a fixed sample window, so it drifted
 * out of cycle alignment (and accuracy) at any other real frequency.
 * POWER_MEAS_SINE_ANALYZER is zero-crossing-synchronized -- it measures
 * the actual number of samples in each real cycle, so it stays accurate
 * across its whole configured 40-70 Hz range, not just at exactly 50 Hz.
 * It also computes a genuine line-to-line voltage (not a √3 approximation)
 * for the mains and output buses, and per-phase power/power-factor,
 * matching ref's ACTUAL_VALS.Input_PF_*ph/Output_PF_*ph outputs that our
 * port previously only exposed as an aggregate.
 *
 * Power calculation (per the module, same formulas ref uses):
 *   P = (1/N) Σ v[k] × i[k]         (active power, W, one cycle)
 *   S = Vrms × Irms                  (apparent power, VA)
 *   PF = P / S                       (both P and S slewed over 100 cycles,
 *                                      matching the module's own cadence)
 *   Q = √(S² − P²)                   (reactive power, VAR, aggregate)
 *
 * grid_freq_hz (HMI/Modbus "Input Freq") sources from the mains sine
 * analyzer's .acFreqAvg, matching ref's gridFreq_sensed_Hz = sine_mains_A.
 * acFreqAvg exactly -- see the "Step E: Frequency tracking" comment below
 * for why CPU1's raw per-tick SPLL frequency (the previous source) isn't
 * what ref displays. output_freq_hz/bypass_freq_hz are unchanged (CPU1's
 * SPLL when synced to the bus, or Meter_UpdateFreq()'s own zero-crossing
 * detector otherwise) -- no equivalent ref mechanism was found for those
 * two during this pass, so left alone pending separate review.
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/ups_metering.h"
#include "../include/ipc_shared.h"
#include <math.h>
#include <string.h>

#define METER_RATED_KVA             33.0f
#define METER_MIN_FREQ_HZ           40.0f
#define METER_MAX_FREQ_HZ           70.0f
/* Meter_Sample10k() is driven once per CPU1 EPWM ISR (main_cpu2.c), whose
 * actual rate is 2*Fsw in double-update mode -- 10500 Hz at the compiled
 * default SW_FREQ_DEFAULT_HZ=5250, not 10000. The mismatch made every
 * sine-analyzer frequency output (HMI/Modbus "Input/Output/Bypass Freq")
 * read ~4.8% low (confirmed on the bench: 50.3 Hz actual read as 47.88 Hz,
 * matching 50.3*(10000/10500)=47.9 almost exactly).
 *
 * This is now only the BOOT-TIME FALLBACK (Meter_Init(), before any real
 * IPC telemetry has arrived) -- Meter_Sample10k() reconfigures every sine
 * analyzer to cpu1->isr_rate_hz (PWM_GetIsrRateHz(), relayed live from
 * CPU1) whenever it changes, so a runtime sw_freq_rect Modbus write
 * changing Fsw stays correct instead of silently drifting back to this
 * fixed value's assumption. */
#define METER_TELEMETRY_RATE_HZ     10500.0f
#define METER_ANALYZER_RATE_HZ      (METER_TELEMETRY_RATE_HZ / 3.0f)
#define METER_PUBLISH_RATE_HZ       1000.0f
/* Zero-crossing deadband (V) -- same purpose as ref's 0.05 pu threshold,
 * re-expressed in volts since our signals are physical volts, not pu. */
#define METER_SA_THRESHOLD_V        2.0f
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
        float period_s = (float)(*since_cross_samples) / METER_PUBLISH_RATE_HZ;
        if(period_s > 0.0f)
        {
            freq_hz = 1.0f / period_s;
        }
        freq_hz = Meter_Clamp(freq_hz, METER_MIN_FREQ_HZ, METER_MAX_FREQ_HZ);
        *since_cross_samples = 0U;
    }
    else if(*since_cross_samples > (uint16_t)METER_PUBLISH_RATE_HZ)
    {
        *since_cross_samples = (uint16_t)METER_PUBLISH_RATE_HZ;
    }

    *prev_sample = sample;
    return freq_hz;
}

/* ============================================================================
 * Meter_Init()
 * ========================================================================== */
void Meter_Init(MeteringData_t *m)
{
    uint16_t i;

    memset(m, 0, sizeof(MeteringData_t));
    m->grid_freq_hz      = 50.0f;
    m->output_freq_hz    = 50.0f;

    for(i = 0U; i < 3U; i++)
    {
        POWER_MEAS_SINE_ANALYZER_reset(&m->sa_vin[i]);
        POWER_MEAS_SINE_ANALYZER_config(&m->sa_vin[i], METER_ANALYZER_RATE_HZ,
            METER_SA_THRESHOLD_V, METER_MAX_FREQ_HZ, METER_MIN_FREQ_HZ);
        POWER_MEAS_SINE_ANALYZER_reset(&m->sa_vout[i]);
        POWER_MEAS_SINE_ANALYZER_config(&m->sa_vout[i], METER_ANALYZER_RATE_HZ,
            METER_SA_THRESHOLD_V, METER_MAX_FREQ_HZ, METER_MIN_FREQ_HZ);
        POWER_MEAS_SINE_ANALYZER_reset(&m->sa_vbypass[i]);
        POWER_MEAS_SINE_ANALYZER_config(&m->sa_vbypass[i], METER_ANALYZER_RATE_HZ,
            METER_SA_THRESHOLD_V, METER_MAX_FREQ_HZ, METER_MIN_FREQ_HZ);
        POWER_MEAS_SINE_ANALYZER_reset(&m->sa_vinv[i]);
        POWER_MEAS_SINE_ANALYZER_config(&m->sa_vinv[i], METER_ANALYZER_RATE_HZ,
            METER_SA_THRESHOLD_V, METER_MAX_FREQ_HZ, METER_MIN_FREQ_HZ);
        POWER_MEAS_SINE_ANALYZER_reset(&m->sa_rect[i]);
        POWER_MEAS_SINE_ANALYZER_config(&m->sa_rect[i], METER_ANALYZER_RATE_HZ,
            METER_SA_THRESHOLD_V, METER_MAX_FREQ_HZ, METER_MIN_FREQ_HZ);
    }
}

/* ============================================================================
 * Meter_Sample10k()  –  High-rate analyzer accumulation only
 * cpu1: pointer to the coherent CPU1 telemetry snapshot copied by the IPC ISR
 * ========================================================================== */
void Meter_Sample10k(MeteringData_t *m, const Cpu1ToCpu2_t *cpu1)
{
    static uint16_t s_phase = 0U;
    uint16_t i = s_phase;

    /* Re-configure every sine analyzer's sample rate whenever CPU1's actual
     * ISR rate (hence this function's real call rate, since it's driven
     * once per that same ISR) changes -- e.g. a runtime sw_freq_rect
     * Modbus write changing Fsw. METER_TELEMETRY_RATE_HZ is only the
     * boot-time fallback (Meter_Init(), before any real IPC telemetry has
     * arrived) -- isr_rate_hz==0 that early is what the >100 guard
     * excludes. POWER_MEAS_SINE_ANALYZER_config() also recomputes
     * nSamplesMin/Max/emaFilterMultiplier from the rate, so a bare
     * sampleFreq write wouldn't be enough -- the full reconfigure call is
     * needed, not just updating one field. */
    {
        static float s_last_isr_rate_hz = 0.0f;
        float isr_rate_hz = (cpu1->isr_rate_hz > 100.0f) ?
                            cpu1->isr_rate_hz : METER_TELEMETRY_RATE_HZ;
        if(fabsf(isr_rate_hz - s_last_isr_rate_hz) > 1.0f)
        {
            float analyzer_rate_hz = isr_rate_hz / 3.0f;
            uint16_t j;
            for(j = 0U; j < 3U; j++)
            {
                POWER_MEAS_SINE_ANALYZER_config(&m->sa_vin[j], analyzer_rate_hz,
                    METER_SA_THRESHOLD_V, METER_MAX_FREQ_HZ, METER_MIN_FREQ_HZ);
                POWER_MEAS_SINE_ANALYZER_config(&m->sa_vout[j], analyzer_rate_hz,
                    METER_SA_THRESHOLD_V, METER_MAX_FREQ_HZ, METER_MIN_FREQ_HZ);
                POWER_MEAS_SINE_ANALYZER_config(&m->sa_vbypass[j], analyzer_rate_hz,
                    METER_SA_THRESHOLD_V, METER_MAX_FREQ_HZ, METER_MIN_FREQ_HZ);
                POWER_MEAS_SINE_ANALYZER_config(&m->sa_vinv[j], analyzer_rate_hz,
                    METER_SA_THRESHOLD_V, METER_MAX_FREQ_HZ, METER_MIN_FREQ_HZ);
                POWER_MEAS_SINE_ANALYZER_config(&m->sa_rect[j], analyzer_rate_hz,
                    METER_SA_THRESHOLD_V, METER_MAX_FREQ_HZ, METER_MIN_FREQ_HZ);
            }
            s_last_isr_rate_hz = isr_rate_hz;
        }
    }

    /* -------------------------------------------------------------------
     * Step A: Feed this tick's instantaneous samples into each analyzer,
     * then run them. .vll (line-to-line) is only meaningful for the
     * mains/output groups, matching ref's sine_mains/sine_output instances.
     * ------------------------------------------------------------------ */
    m->sa_vin[0].v = cpu1->vin_r_V;  m->sa_vin[0].i = cpu1->iin_r_A;
    m->sa_vin[1].v = cpu1->vin_y_V;  m->sa_vin[1].i = cpu1->iin_y_A;
    m->sa_vin[2].v = cpu1->vin_b_V;  m->sa_vin[2].i = cpu1->iin_b_A;
    m->sa_vin[0].vll = cpu1->vin_r_V - cpu1->vin_y_V;   /* R-Y */
    m->sa_vin[1].vll = cpu1->vin_y_V - cpu1->vin_b_V;   /* Y-B */
    m->sa_vin[2].vll = cpu1->vin_b_V - cpu1->vin_r_V;   /* B-R */

    m->sa_vout[0].v = cpu1->vout_u_V;  m->sa_vout[0].i = cpu1->iout_u_A;
    m->sa_vout[1].v = cpu1->vout_v_V;  m->sa_vout[1].i = cpu1->iout_v_A;
    m->sa_vout[2].v = cpu1->vout_w_V;  m->sa_vout[2].i = cpu1->iout_w_A;
    m->sa_vout[0].vll = cpu1->vout_u_V - cpu1->vout_v_V; /* U-V */
    m->sa_vout[1].vll = cpu1->vout_v_V - cpu1->vout_w_V; /* V-W */
    m->sa_vout[2].vll = cpu1->vout_w_V - cpu1->vout_u_V; /* W-U */

    m->sa_vbypass[0].v = cpu1->vbypass_r_V; m->sa_vbypass[0].i = cpu1->ibypass_r_A;
    m->sa_vbypass[1].v = cpu1->vbypass_y_V; m->sa_vbypass[1].i = cpu1->ibypass_y_A;
    m->sa_vbypass[2].v = cpu1->vbypass_b_V; m->sa_vbypass[2].i = cpu1->ibypass_b_A;

    m->sa_vinv[0].v = cpu1->vinv_u_V; m->sa_vinv[0].i = cpu1->ibridge_inv_u_A;
    m->sa_vinv[1].v = cpu1->vinv_v_V; m->sa_vinv[1].i = cpu1->ibridge_inv_v_A;
    m->sa_vinv[2].v = cpu1->vinv_w_V; m->sa_vinv[2].i = cpu1->ibridge_inv_w_A;

    /* Rectifier bridge current, paired with mains voltage -- matches ref's
     * sine_rec_* (isr.c), which reuses the mains v for this group too. */
    m->sa_rect[0].v = cpu1->vin_r_V; m->sa_rect[0].i = cpu1->ibridge_rect_r_A;
    m->sa_rect[1].v = cpu1->vin_y_V; m->sa_rect[1].i = cpu1->ibridge_rect_y_A;
    m->sa_rect[2].v = cpu1->vin_b_V; m->sa_rect[2].i = cpu1->ibridge_rect_b_A;

    /* Stagger the three phases over consecutive 10 kHz telemetry calls.
     * Every analyzer sees a uniform 3.333 kHz sample stream, matching the
     * METER_ANALYZER_RATE_HZ value used by its frequency/RMS calculations. */
    POWER_MEAS_SINE_ANALYZER_run(&m->sa_vin[i]);
    POWER_MEAS_SINE_ANALYZER_run(&m->sa_vout[i]);
    POWER_MEAS_SINE_ANALYZER_run(&m->sa_vbypass[i]);
    POWER_MEAS_SINE_ANALYZER_run(&m->sa_vinv[i]);
    POWER_MEAS_SINE_ANALYZER_run(&m->sa_rect[i]);

    s_phase++;
    if(s_phase >= 3U)
    {
        s_phase = 0U;
    }
}

/* ============================================================================
 * Meter_Publish1ms()  –  Low-rate publication and derived calculations
 * cpu1: latest coherent CPU1 telemetry snapshot
 * ========================================================================== */
void Meter_Publish1ms(MeteringData_t *m, const Cpu1ToCpu2_t *cpu1)
{

    /* -------------------------------------------------------------------
     * Step B: Publish per-phase RMS, same field names/validity checks as
     * before -- only the source (analyzer vs. fixed-window accumulator)
     * changed.
     * ------------------------------------------------------------------ */
    m->vout_u_rms_V   = m->sa_vout[0].vRms;
    m->vout_v_rms_V   = m->sa_vout[1].vRms;
    m->vout_w_rms_V   = m->sa_vout[2].vRms;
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
            m->vout_u_rms_V   = 0.0f;
            m->vout_v_rms_V   = 0.0f;
            m->vout_w_rms_V   = 0.0f;
            m->vout_avg_rms_V = 0.0f;
            m->vout_unbal_pct = 0.0f;
        }
    }

    m->iout_u_rms_A   = m->sa_vout[0].iRms;
    m->iout_v_rms_A   = m->sa_vout[1].iRms;
    m->iout_w_rms_A   = m->sa_vout[2].iRms;
    m->iout_avg_rms_A = (m->iout_u_rms_A + m->iout_v_rms_A + m->iout_w_rms_A) / 3.0f;

    m->vin_r_rms_V = m->sa_vin[0].vRms;
    m->vin_y_rms_V = m->sa_vin[1].vRms;
    m->vin_b_rms_V = m->sa_vin[2].vRms;
    if(m->vin_r_rms_V < METER_MIN_VALID_INPUT_RMS_V) { m->vin_r_rms_V = 0.0f; }
    if(m->vin_y_rms_V < METER_MIN_VALID_INPUT_RMS_V) { m->vin_y_rms_V = 0.0f; }
    if(m->vin_b_rms_V < METER_MIN_VALID_INPUT_RMS_V) { m->vin_b_rms_V = 0.0f; }
    m->vin_avg_rms_V = (m->vin_r_rms_V + m->vin_y_rms_V + m->vin_b_rms_V) / 3.0f;

    m->vbypass_r_rms_V = m->sa_vbypass[0].vRms;
    m->vbypass_y_rms_V = m->sa_vbypass[1].vRms;
    m->vbypass_b_rms_V = m->sa_vbypass[2].vRms;
    if((m->vbypass_r_rms_V < METER_MIN_VALID_BYPASS_RMS_V) ||
       (m->vbypass_r_rms_V > METER_MAX_BYPASS_RMS_V)) { m->vbypass_r_rms_V = 0.0f; }
    if((m->vbypass_y_rms_V < METER_MIN_VALID_BYPASS_RMS_V) ||
       (m->vbypass_y_rms_V > METER_MAX_BYPASS_RMS_V)) { m->vbypass_y_rms_V = 0.0f; }
    if((m->vbypass_b_rms_V < METER_MIN_VALID_BYPASS_RMS_V) ||
       (m->vbypass_b_rms_V > METER_MAX_BYPASS_RMS_V)) { m->vbypass_b_rms_V = 0.0f; }

    m->iin_r_rms_A = m->sa_vin[0].iRms;
    m->iin_y_rms_A = m->sa_vin[1].iRms;
    m->iin_b_rms_A = m->sa_vin[2].iRms;

    m->ibypass_r_rms_A = m->sa_vbypass[0].iRms;
    m->ibypass_y_rms_A = m->sa_vbypass[1].iRms;
    m->ibypass_b_rms_A = m->sa_vbypass[2].iRms;

    m->vinv_u_rms_V = m->sa_vinv[0].vRms;
    m->vinv_v_rms_V = m->sa_vinv[1].vRms;
    m->vinv_w_rms_V = m->sa_vinv[2].vRms;

    m->ibridge_inv_u_rms_A  = m->sa_vinv[0].iRms;
    m->ibridge_inv_v_rms_A  = m->sa_vinv[1].iRms;
    m->ibridge_inv_w_rms_A  = m->sa_vinv[2].iRms;
    m->ibridge_rect_r_rms_A = m->sa_rect[0].iRms;
    m->ibridge_rect_y_rms_A = m->sa_rect[1].iRms;
    m->ibridge_rect_b_rms_A = m->sa_rect[2].iRms;

    /* --- Line-to-line voltage -- NEW, only mains/output (matches ref) --- */
    m->vin_ry_vll_rms_V  = m->sa_vin[0].vllRms;
    m->vin_yb_vll_rms_V  = m->sa_vin[1].vllRms;
    m->vin_br_vll_rms_V  = m->sa_vin[2].vllRms;
    m->vout_uv_vll_rms_V = m->sa_vout[0].vllRms;
    m->vout_vw_vll_rms_V = m->sa_vout[1].vllRms;
    m->vout_wu_vll_rms_V = m->sa_vout[2].vllRms;

    /* -------------------------------------------------------------------
     * Step C: Power / power factor -- per-phase values come straight from
     * the analyzers' own .pRms/.vaRms/.powerFactor (slewed over 100 cycles,
     * same cadence ref uses); totals/PF/load/efficiency derived the same
     * way as before.
     * ------------------------------------------------------------------ */
    m->pout_u_kW = m->sa_vout[0].pRms * 0.001f;
    m->pout_v_kW = m->sa_vout[1].pRms * 0.001f;
    m->pout_w_kW = m->sa_vout[2].pRms * 0.001f;
    m->pout_total_kW = m->pout_u_kW + m->pout_v_kW + m->pout_w_kW;
    m->pout_u_pf = m->sa_vout[0].powerFactor;
    m->pout_v_pf = m->sa_vout[1].powerFactor;
    m->pout_w_pf = m->sa_vout[2].powerFactor;

    m->pin_r_kW = m->sa_vin[0].pRms * 0.001f;
    m->pin_y_kW = m->sa_vin[1].pRms * 0.001f;
    m->pin_b_kW = m->sa_vin[2].pRms * 0.001f;
    m->pin_total_kW = m->pin_r_kW + m->pin_y_kW + m->pin_b_kW;
    m->pin_r_pf = m->sa_vin[0].powerFactor;
    m->pin_y_pf = m->sa_vin[1].powerFactor;
    m->pin_b_pf = m->sa_vin[2].powerFactor;

    {
        float s_u = m->sa_vout[0].vaRms * 0.001f;
        float s_v = m->sa_vout[1].vaRms * 0.001f;
        float s_w = m->sa_vout[2].vaRms * 0.001f;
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

    /* -------------------------------------------------------------------
     * Step D: Update instantaneous DC / battery values from CPU1 snapshot
     * ------------------------------------------------------------------ */
    m->vdc_total_V = cpu1->vdc_total_V;
    m->vdc_pos_V   = cpu1->vdc_pos_V;
    m->vdc_neg_V   = cpu1->vdc_neg_V;
    m->vbatt_V     = cpu1->vbatt_V;
    m->ibatt_A     = cpu1->ibatt_A;
    m->ibridge_bb_A = cpu1->ibridge_bb_A;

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
     * Step E: Frequency tracking.
     *
     * grid_freq_hz (HMI/Modbus "Input Freq") now sources from the mains
     * sine analyzer's .acFreqAvg (m->sa_vin[0], R-phase), matching ref's
     * actual mechanism exactly: UPS_Rect_P65x's isr.h sets
     * gridFreq_sensed_Hz = sine_mains_A.acFreqAvg (sine_mains_A is that
     * project's own POWER_MEAS_SINE_ANALYZER instance on A-phase mains),
     * and sm_rec.c's ACTUAL_VALS.Input_Freq -- the SAME value shown on its
     * HMI and used by its own check_frequency() abnormal-frequency trip --
     * reads directly from gridFreq_sensed_Hz. Ref does not have a separate
     * "fast" frequency path at all; the one slow (~100-cycle, ~1-2 s),
     * zero-crossing-averaged value serves both display and that trip
     * check.
     *
     * Previously relayed CPU1's g_rect.spll_freq_hz (the SPLL's raw, per-
     * tick VCO frequency estimate) directly -- the stated reason ("other
     * code may depend on that responsiveness") doesn't hold up: grep shows
     * g_meter.grid_freq_hz/output_freq_hz/bypass_freq_hz have no consumer
     * anywhere on CPU2 except the Modbus/HMI telemetry registers
     * themselves (modbus_rtu.c, hmi_comm.c) -- nothing else reads them.
     * CPU1's OWN internal grid_locked/input_ok frequency-window gating
     * (rectifier_ctrl.c) reads g_rect.spll_freq_hz directly on CPU1 and is
     * entirely unaffected by this -- that is a separate, legitimately-fast
     * local gate, not what gets displayed here. The raw per-tick SPLL
     * value is what was making the HMI's Input Freq reading visibly jump
     * around tick to tick instead of holding a stable number the way
     * ref's HMI does.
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

        /* Do not expose an invalid/out-of-range reading (including the
         * analyzer's own self-zeroed acFreqAvg when AC is absent -- see
         * power_meas_sine_analyzer.h) as a valid input frequency.
         * Comparisons also reject NaN without relying on a target-library
         * isfinite() implementation. */
        if((grid_valid != 0U) &&
           (m->sa_vin[0].acFreqAvg >= METER_MIN_FREQ_HZ) &&
           (m->sa_vin[0].acFreqAvg <= METER_MAX_FREQ_HZ))
        {
            m->grid_freq_hz = m->sa_vin[0].acFreqAvg;
        }
        else
        {
            m->grid_freq_hz = 0.0f;
        }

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

    /* Temperature MUX channels -- relayed from CPU1's g_fan.temp_C[]
     * (fan_ctrl.c) via Cpu1ToCpu2Data.temp_c[]/temp_max_all_C/
     * temp_max_all_ch (main_cpu1.c:PublishCpu1Telemetry()). Was never
     * populated before -- Modbus temp_ch[16]/temp_max/temp_max_ch
     * (modbus_rtu.c/hmi_comm.c) and protection_logic.c's own overtemp
     * check (ProtLogic_Step()) read m->temp_c[]/temp_max_c unconditionally,
     * so both silently always saw 0°C until now. */
    {
        uint16_t tch;
        for(tch = 0U; tch < 16U; tch++)
        {
            m->temp_c[tch] = cpu1->temp_c[tch];
        }
    }
    m->temp_max_c  = cpu1->temp_max_all_C;
    m->temp_max_ch = cpu1->temp_max_all_ch;
}
