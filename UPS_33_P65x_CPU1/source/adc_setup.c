/*******************************************************************************
 * adc_setup.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU1
 * ADC and CMPSS configuration for all UPS measurement channels.
 *
 * ADC architecture on F28P65x:
 *   ADCA, ADCB, ADCC: 12-bit, up to 16 SOCs each, simultaneous sampling.
 *   ADCD: not used (reserved).
 *   Reference: internal 3.3 V (VREFHI).
 *   Conversion clock: ADCCLK = SYSCLK/4 = 50 MHz → 20 ns/clock.
 *   Acquisition window: set to ≥ 75 ns (acqps = 3 = 4 clocks) for resistive sources;
 *     increase to 14 (15 clocks = 300 ns) for sources > 1 kΩ driving impedance.
 *
 * Trigger sources:
 *   EPWM1 SOCA (CTR=0 + CTR=PRD via ETSOCAMIX) → all SOCs (double-update)
 *   ADCA INT1 (SOC0 complete) → triggers CLA Task1
 *
 * CMPSS hardware OC trip (both polarities except DC balance; inverter U
 * uses CMPSS9 high and CMPSS4 low):
 *   CMPSS-2:  ADCB8  Rectifier Bridge Y
 *   CMPSS-4:  high ADCA14 DC Balance; low ADCA7 Inverter U
 *   CMPSS-5:  ADCB4  Buck/Boost Bridge
 *   CMPSS-7:  ADCB7  Inverter Bridge V
 *   CMPSS-8:  ADCA8  Rectifier Bridge R (COMPA+COMPB both on ADCA8 -- NOT
 *             ADCA10/DC bus OV, see CMPSS_Setup() header for detail)
 *   CMPSS-9:  high ADCA7 Inverter Bridge U (low unused)
 *   CMPSS-10: ADCC8  Rectifier Bridge B
 *   CMPSS-11: ADCC7  Inverter Bridge W
 *
 * Pin numbers in comments refer to TMS320F28P650DK8 208-pin PGF package.
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/system_params.h"
#include "../include/cla_shared.h"
#include "../include/ipc_shared.h"
#include "../include/ups_control.h"
#include <string.h>

extern volatile Cpu2ToCpu1_t Cpu2ToCpu1Data;
extern volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;
extern InverterCtrl_t   g_inv;
extern RectifierCtrl_t  g_rect;
extern BuckBoostCtrl_t  g_bb;
extern DcBalancerCtrl_t g_dcbal;

#define AUTO_OFFSET_SETTLE_SAMPLES   32U
#define AUTO_OFFSET_AVG_SAMPLES      512U
#define DAC_DIAG_MIDSCALE_RAW        2048U
#define ADC_VBYP_VOUT_MUX_GPIO       15U
#define ADC_VBYP_VOUT_MUX_OUTPUT     0U
#define ADC_VBYP_VOUT_MUX_BYPASS     1U

typedef enum
{
    AUTO_OFFSET_MODE_NONE = 0U,
    AUTO_OFFSET_MODE_INV  = 1U,
    AUTO_OFFSET_MODE_RECT = 2U,
    AUTO_OFFSET_MODE_ALL  = 3U
} AutoOffsetMode_t;

typedef struct
{
    uint32_t settle_count;
    uint32_t sample_count;
    uint32_t sum_delta_u;
    uint32_t sum_delta_v;
    uint32_t sum_delta_w;
    uint32_t sum_vout_u;
    uint32_t sum_vout_v;
    uint32_t sum_vout_w;
    uint32_t sum_iout_u;
    uint32_t sum_iout_v;
    uint32_t sum_iout_w;
    uint32_t sum_iin_r;
    uint32_t sum_iin_y;
    uint32_t sum_iin_b;
    uint32_t sum_ibatt;
    uint32_t sum_vinv_u;
    uint32_t sum_vinv_v;
    uint32_t sum_vinv_w;
    uint32_t sum_vbypass_r;
    uint32_t sum_vbypass_y;
    uint32_t sum_vbypass_b;
    uint32_t sum_ibypass_r;
    uint32_t sum_ibypass_y;
    uint32_t sum_ibypass_b;
    uint32_t sum_ibridge_inv_u;
    uint32_t sum_ibridge_inv_v;
    uint32_t sum_ibridge_inv_w;
    uint32_t sum_ibridge_rect_r;
    uint32_t sum_ibridge_rect_y;
    uint32_t sum_ibridge_rect_b;
    uint32_t sum_vin_r;
    uint32_t sum_vin_y;
    uint32_t sum_vin_b;
    uint32_t sum_vdc_pos;
    uint32_t sum_vdc_neg;
    uint32_t sum_vbatt;
    uint32_t sum_ibridge_dcbal;
    uint32_t sum_ibridge_bb;
} AutoOffsetAccum_t;

static AutoOffsetMode_t s_auto_offset_mode = AUTO_OFFSET_MODE_NONE;
static AutoOffsetAccum_t s_auto_offset_accum;
static uint16_t s_adc_mux_sample_select = ADC_VBYP_VOUT_MUX_OUTPUT;
static uint16_t s_adc_mux_last_sample_select = ADC_VBYP_VOUT_MUX_OUTPUT;

static float OffsetRegToPhysical(int16_t raw)
{
    return (float)raw * 0.1f;
}

static int16_t PhysicalToOffsetReg(float physical)
{
    if(physical >= 0.0f)
    {
        physical += 0.05f;
    }
    else
    {
        physical -= 0.05f;
    }
    return (int16_t)(physical * 10.0f);
}

static float BipolarFromRaw(uint16_t raw, float scale, int16_t offset_reg)
{
    return ((float)raw - (float)ADC_MIDSCALE_CNT) * scale
         - OffsetRegToPhysical(offset_reg);
}

static float UnipolarFromRaw(uint16_t raw, float scale, int16_t offset_reg)
{
    return (float)raw * scale - OffsetRegToPhysical(offset_reg);
}

static int16_t AutoOffsetFromBipolarRaw(uint32_t sum, float scale)
{
    float avg_raw = (float)sum / (float)AUTO_OFFSET_AVG_SAMPLES;
    float physical = (avg_raw - (float)ADC_MIDSCALE_CNT) * scale;
    return PhysicalToOffsetReg(physical);
}

static int16_t AutoOffsetFromUnipolarRaw(uint32_t sum, float scale)
{
    float avg_raw = (float)sum / (float)AUTO_OFFSET_AVG_SAMPLES;
    float physical = avg_raw * scale;
    return PhysicalToOffsetReg(physical);
}

static uint16_t ADC_RawA(ADC_SOCNumber soc)
{
    return ADC_readResult(ADCARESULT_BASE, soc);
}

static uint16_t ADC_RawB(ADC_SOCNumber soc)
{
    return ADC_readResult(ADCBRESULT_BASE, soc);
}

static uint16_t ADC_RawC(ADC_SOCNumber soc)
{
    return ADC_readResult(ADCCRESULT_BASE, soc);
}

static void ADC_SetVbypVoutMux(uint16_t select)
{
    GPIO_writePin(ADC_VBYP_VOUT_MUX_GPIO,
                  (select == ADC_VBYP_VOUT_MUX_BYPASS) ? 1U : 0U);
}

static void ADC_AdvanceVbypVoutMux(void)
{
    s_adc_mux_sample_select =
        (s_adc_mux_sample_select == ADC_VBYP_VOUT_MUX_OUTPUT) ?
        ADC_VBYP_VOUT_MUX_BYPASS : ADC_VBYP_VOUT_MUX_OUTPUT;
    ADC_SetVbypVoutMux(s_adc_mux_sample_select);
}

static uint16_t DAC_DiagBipolarRaw(float value, float full_scale)
{
    float raw = 2048.0f + value * (2047.0f / full_scale);
    if(raw < 0.0f)    { raw = 0.0f; }
    if(raw > 4095.0f) { raw = 4095.0f; }
    return (uint16_t)raw;
}

static uint16_t DAC_DiagUnipolarRaw(float value, float full_scale)
{
    float raw = value * (4095.0f / full_scale);
    if(raw < 0.0f)    { raw = 0.0f; }
    if(raw > 4095.0f) { raw = 4095.0f; }
    return (uint16_t)raw;
}

static uint16_t DAC_DiagSelectRaw(uint16_t select)
{
    switch((DacDiagSelect_t)select)
    {
        case DAC_DIAG_VOUT_U_V:
            return DAC_DiagBipolarRaw(g_adc_shadow.vout_u_V, 500.0f);
        case DAC_DIAG_VOUT_REF_U_V:
            return DAC_DiagBipolarRaw(g_inv.vout_ref_V.a, 500.0f);
        case DAC_DIAG_VOUT_ERR_U_V:
            return DAC_DiagBipolarRaw(g_inv.vout_ref_V.a - g_adc_shadow.vout_u_V, 100.0f);
        case DAC_DIAG_IOUT_U_A:
            return DAC_DiagBipolarRaw(g_adc_shadow.iout_u_A, 200.0f);
        case DAC_DIAG_IOUT_REF_U_A:
            return DAC_DiagBipolarRaw(g_inv.iu_ref_A, 200.0f);
        case DAC_DIAG_INV_MOD_U:
            return DAC_DiagBipolarRaw(g_inv.mod_u, 1.0f);
        case DAC_DIAG_VIN_R_V:
            return DAC_DiagBipolarRaw(g_adc_shadow.vin_r_V, 500.0f);
        case DAC_DIAG_IIN_R_A:
            return DAC_DiagBipolarRaw(g_adc_shadow.iin_r_A, 200.0f);
        case DAC_DIAG_RECT_ID_REF_A:
            return DAC_DiagBipolarRaw(g_rect.id_ref_A, 200.0f);
        case DAC_DIAG_RECT_ID_A:
            /* The actual current-loop feedback is bridge current, not
             * input current -- see rectifier_ctrl.c's ibridge_dq_A. */
            return DAC_DiagBipolarRaw(g_rect.ibridge_dq_A.d, 200.0f);
        case DAC_DIAG_RECT_IQ_A:
            return DAC_DiagBipolarRaw(g_rect.ibridge_dq_A.q, 200.0f);
        case DAC_DIAG_RECT_ID_PI_OUT:
            return DAC_DiagBipolarRaw(g_rect.id_pi.output, 1.0f);
        case DAC_DIAG_RECT_IQ_PI_OUT:
            return DAC_DiagBipolarRaw(g_rect.iq_pi.output, 1.0f);
        case DAC_DIAG_RECT_VDC_PI_OUT:
            return DAC_DiagBipolarRaw(g_rect.vdc_pi.output, 1.0f);
        case DAC_DIAG_INV_GI_ID_PI_OUT:
            return DAC_DiagBipolarRaw(g_inv.gi_id_pi.output, 1.0f);
        case DAC_DIAG_INV_GI_IQ_PI_OUT:
            return DAC_DiagBipolarRaw(g_inv.gi_iq_pi.output, 1.0f);
        case DAC_DIAG_INV_GV_POS_ID_PI_OUT:
            return DAC_DiagBipolarRaw(g_inv.gv_pos_id_pi.output, 1.0f);
        case DAC_DIAG_INV_GV_POS_IQ_PI_OUT:
            return DAC_DiagBipolarRaw(g_inv.gv_pos_iq_pi.output, 1.0f);
        case DAC_DIAG_INV_GV_NEG_ID_PI_OUT:
            return DAC_DiagBipolarRaw(g_inv.gv_neg_id_pi.output, 1.0f);
        case DAC_DIAG_INV_GV_NEG_IQ_PI_OUT:
            return DAC_DiagBipolarRaw(g_inv.gv_neg_iq_pi.output, 1.0f);
        case DAC_DIAG_RECT_MOD_R:
            return DAC_DiagBipolarRaw(g_rect.mod_r, 1.0f);
        case DAC_DIAG_VDC_TOTAL_V:
            return DAC_DiagUnipolarRaw(g_adc_shadow.vdc_total_V, 1000.0f);
        case DAC_DIAG_VDC_REF_V:
            return DAC_DiagUnipolarRaw(g_rect.vdc_ref_V, 1000.0f);
        case DAC_DIAG_VDC_ERR_V:
            return DAC_DiagBipolarRaw(g_rect.vdc_ref_V - g_adc_shadow.vdc_total_V, 200.0f);
        case DAC_DIAG_VBATT_V:
            return DAC_DiagUnipolarRaw(g_adc_shadow.vbatt_V, 800.0f);
        case DAC_DIAG_IBATT_A:
            return DAC_DiagBipolarRaw(g_adc_shadow.ibatt_A, 200.0f);
        case DAC_DIAG_IBATT_REF_A:
            return DAC_DiagBipolarRaw(g_bb.ibatt_ref_A, 200.0f);
        case DAC_DIAG_BB_DUTY:
            return DAC_DiagUnipolarRaw(g_bb.duty, 1.0f);
        case DAC_DIAG_VDC_IMBALANCE_V:
            return DAC_DiagBipolarRaw(g_dcbal.vdc_imbalance_V, 100.0f);
        case DAC_DIAG_DCBAL_DUTY:
            return DAC_DiagUnipolarRaw(g_dcbal.duty, 1.0f);
        case DAC_DIAG_VBYPASS_R_V:
            return DAC_DiagBipolarRaw(g_adc_shadow.vbypass_r_V, 500.0f);
        case DAC_DIAG_SYNC_ERROR_RAD:
            return DAC_DiagBipolarRaw(g_inv.sync_error_rad, 3.14159265f);
        case DAC_DIAG_INV_BRIDGE_I_U_A:
            return DAC_DiagBipolarRaw(g_adc_shadow.ibridge_inv_u_A, 200.0f);
        case DAC_DIAG_RECT_BRIDGE_I_R_A:
            return DAC_DiagBipolarRaw(g_adc_shadow.ibridge_rect_r_A, 200.0f);
        case DAC_DIAG_OFF_MIDSCALE:
        default:
            return DAC_DIAG_MIDSCALE_RAW;
    }
}

static uint16_t AutoOffsetCaptureSafe(void)
{
    if(g_inv.enabled || g_rect.enabled || g_bb.enabled || g_dcbal.enabled)
    {
        return 0U;
    }
    return 1U;
}

static void AutoOffset_Start(AutoOffsetMode_t mode)
{
    memset(&s_auto_offset_accum, 0, sizeof(s_auto_offset_accum));
    s_auto_offset_mode = mode;
    Cpu1ToCpu2Data.auto_offset_busy = 1U;
    Cpu1ToCpu2Data.auto_offset_error = 0U;
    Cpu1ToCpu2Data.inv_auto_offset_done = 0U;
    Cpu1ToCpu2Data.rect_auto_offset_done = 0U;
}

static void AutoOffset_Abort(void)
{
    s_auto_offset_mode = AUTO_OFFSET_MODE_NONE;
    memset(&s_auto_offset_accum, 0, sizeof(s_auto_offset_accum));
    Cpu1ToCpu2Data.auto_offset_busy = 0U;
    Cpu1ToCpu2Data.auto_offset_error = 1U;
}

static void AutoOffset_AccumulateSample(void)
{
    AutoOffsetAccum_t *a = &s_auto_offset_accum;

    if(a->settle_count < AUTO_OFFSET_SETTLE_SAMPLES)
    {
        a->settle_count++;
        return;
    }

    if(a->sample_count >= AUTO_OFFSET_AVG_SAMPLES)
    {
        return;
    }

    if(s_adc_mux_last_sample_select == ADC_VBYP_VOUT_MUX_OUTPUT)
    {
        a->sum_delta_u       += ADC_RawA(ADC_SOC_NUMBER6);
        a->sum_delta_v       += ADC_RawB(ADC_SOC_NUMBER6);
        a->sum_delta_w       += ADC_RawC(ADC_SOC_NUMBER6);
        a->sum_vout_u        += ADC_RawC(ADC_SOC_NUMBER4);
        a->sum_vout_v        += ADC_RawB(ADC_SOC_NUMBER0);
        a->sum_vout_w        += ADC_RawC(ADC_SOC_NUMBER0);
        a->sum_iout_u        += ADC_RawA(ADC_SOC_NUMBER2);
        a->sum_iout_v        += ADC_RawB(ADC_SOC_NUMBER2);
        a->sum_iout_w        += ADC_RawC(ADC_SOC_NUMBER2);
        a->sum_iin_r         += ADC_RawA(ADC_SOC_NUMBER3);
        a->sum_iin_y         += ADC_RawB(ADC_SOC_NUMBER3);
        a->sum_iin_b         += ADC_RawC(ADC_SOC_NUMBER3);
        a->sum_ibatt         += ADC_RawA(ADC_SOC_NUMBER4);
        a->sum_vinv_u        += ADC_RawA(ADC_SOC_NUMBER5);
        a->sum_vinv_v        += ADC_RawB(ADC_SOC_NUMBER5);
        a->sum_vinv_w        += ADC_RawC(ADC_SOC_NUMBER5);
        a->sum_ibridge_inv_u += ADC_RawA(ADC_SOC_NUMBER7);
        a->sum_ibridge_inv_v += ADC_RawB(ADC_SOC_NUMBER7);
        a->sum_ibridge_inv_w += ADC_RawC(ADC_SOC_NUMBER7);
        a->sum_ibridge_rect_r += ADC_RawA(ADC_SOC_NUMBER8);
        a->sum_ibridge_rect_y += ADC_RawB(ADC_SOC_NUMBER8);
        a->sum_ibridge_rect_b += ADC_RawC(ADC_SOC_NUMBER8);
        a->sum_vin_r         += ADC_RawA(ADC_SOC_NUMBER9);
        a->sum_vin_y         += ADC_RawB(ADC_SOC_NUMBER9);
        a->sum_vin_b         += ADC_RawC(ADC_SOC_NUMBER9);
        a->sum_vdc_pos       += ADC_RawA(ADC_SOC_NUMBER10);
        a->sum_vdc_neg       += ADC_RawB(ADC_SOC_NUMBER10);
        a->sum_vbatt         += ADC_RawA(ADC_SOC_NUMBER11);
        a->sum_ibridge_dcbal += ADC_RawA(ADC_SOC_NUMBER14);
        a->sum_ibridge_bb    += ADC_RawB(ADC_SOC_NUMBER4);
    }
    else
    {
        a->sum_vbypass_r += ADC_RawC(ADC_SOC_NUMBER4);
        a->sum_vbypass_y += ADC_RawB(ADC_SOC_NUMBER0);
        a->sum_vbypass_b += ADC_RawC(ADC_SOC_NUMBER0);
        a->sum_ibypass_r += ADC_RawA(ADC_SOC_NUMBER1);
        a->sum_ibypass_y += ADC_RawA(ADC_SOC_NUMBER15);
        a->sum_ibypass_b += ADC_RawC(ADC_SOC_NUMBER1);
        a->sample_count++;
    }
}

static void AutoOffset_FinishInv(void)
{
    MbInvOffCal_t *dst = (MbInvOffCal_t *)&Cpu1ToCpu2Data.inv_auto_offset_result;

    /* Must use the same live scale as the main conversion in
     * ADC_UpdateShadowFromResults(), not the old fixed constants, or the
     * calibrated offset and the live reading it's subtracted from would be
     * in different physical scales. */
    {
        float out_v_scale    = g_inv.output_v_fullscale_V / (float)ADC_MIDSCALE_CNT;
        float inv_v_scale    = g_inv.inv_v_fullscale_V    / (float)ADC_MIDSCALE_CNT;
        float bypass_v_scale = g_inv.bypass_v_fullscale_V / (float)ADC_MIDSCALE_CNT;
        float dc_v_scale     = g_rect.dc_v_fullscale_V     / (float)ADC_FULLSCALE_CNT;
        float inv_bridge_scale = g_inv.bridge_curr_fullscale_A / (float)ADC_MIDSCALE_CNT;
        dst->out_v_u_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vout_u, out_v_scale);
        dst->out_v_v_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vout_v, out_v_scale);
        dst->out_v_w_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vout_w, out_v_scale);
        dst->out_i_u_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_iout_u, ADC_SCALE_OUTPUT_I_A);
        dst->out_i_v_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_iout_v, ADC_SCALE_OUTPUT_I_A);
        dst->out_i_w_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_iout_w, ADC_SCALE_OUTPUT_I_A);
        dst->inv_v_u_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vinv_u, inv_v_scale);
        dst->inv_v_v_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vinv_v, inv_v_scale);
        dst->inv_v_w_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vinv_w, inv_v_scale);
        dst->inv_i_u_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_inv_u, inv_bridge_scale);
        dst->inv_i_v_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_inv_v, inv_bridge_scale);
        dst->inv_i_w_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_inv_w, inv_bridge_scale);
        dst->bypass_v_r_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vbypass_r, bypass_v_scale);
        dst->bypass_v_y_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vbypass_y, bypass_v_scale);
        dst->bypass_v_b_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vbypass_b, bypass_v_scale);
        dst->dc_v_pos_off   = AutoOffsetFromUnipolarRaw(s_auto_offset_accum.sum_vdc_pos, dc_v_scale);
        dst->dc_v_neg_off   = AutoOffsetFromUnipolarRaw(s_auto_offset_accum.sum_vdc_neg, dc_v_scale);
    }
    dst->bypass_i_r_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibypass_r, ADC_SCALE_OUTPUT_I_A);
    dst->bypass_i_y_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibypass_y, ADC_SCALE_OUTPUT_I_A);
    dst->bypass_i_b_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibypass_b, ADC_SCALE_OUTPUT_I_A);
    dst->delta_i_u_off  = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_delta_u, ADC_SCALE_DELTA_I_A);
    dst->delta_i_v_off  = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_delta_v, ADC_SCALE_DELTA_I_A);
    dst->delta_i_w_off  = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_delta_w, ADC_SCALE_DELTA_I_A);
    dst->res1 = 0;
    dst->res2 = 0;
    dst->res3 = 0;

    Cpu1ToCpu2Data.inv_auto_offset_done = 1U;
}

static void AutoOffset_FinishRect(void)
{
    MbRectAdcCal_t *dst = (MbRectAdcCal_t *)&Cpu1ToCpu2Data.rect_auto_offset_result;
    int16_t batt_i_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibatt, ADC_SCALE_BATT_I_A);

    dst->input_i_r_off       = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_iin_r, ADC_SCALE_INPUT_I_A);
    dst->input_i_y_off       = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_iin_y, ADC_SCALE_INPUT_I_A);
    dst->input_i_b_off       = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_iin_b, ADC_SCALE_INPUT_I_A);
    dst->batt_i_pos_off      = batt_i_off;
    dst->batt_i_neg_off      = batt_i_off;
    dst->batt_v_neg_off      = 0;
    /* Same reasoning as the inverter block above -- live scale, not the old
     * fixed constants. */
    {
        float input_v_scale     = g_rect.input_v_fullscale_V      / (float)ADC_MIDSCALE_CNT;
        float batt_v_scale      = g_bb.batt_v_fullscale_V         / (float)ADC_FULLSCALE_CNT;
        float dc_v_scale        = g_rect.dc_v_fullscale_V         / (float)ADC_FULLSCALE_CNT;
        float rect_bridge_scale = g_rect.bridge_curr_fullscale_A / (float)ADC_MIDSCALE_CNT;
        float bb_bridge_scale   = g_bb.bridge_curr_fullscale_A   / (float)ADC_MIDSCALE_CNT;
        dst->input_v_r_off       = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vin_r, input_v_scale);
        dst->input_v_y_off       = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vin_y, input_v_scale);
        dst->input_v_b_off       = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vin_b, input_v_scale);
        dst->batt_v_pos_off      = AutoOffsetFromUnipolarRaw(s_auto_offset_accum.sum_vbatt, batt_v_scale);
        dst->dc_v_pos_off        = AutoOffsetFromUnipolarRaw(s_auto_offset_accum.sum_vdc_pos, dc_v_scale);
        dst->dc_v_neg_off        = AutoOffsetFromUnipolarRaw(s_auto_offset_accum.sum_vdc_neg, dc_v_scale);
        dst->rect_bridge_i_r_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_rect_r, rect_bridge_scale);
        dst->rect_bridge_i_y_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_rect_y, rect_bridge_scale);
        dst->rect_bridge_i_b_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_rect_b, rect_bridge_scale);
        dst->boost1_bridge_i_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_bb, bb_bridge_scale);
        dst->boost2_bridge_i_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_bb, bb_bridge_scale);
    }
    dst->res1 = 0;
    dst->res2 = 0;
    dst->res3 = 0;
    dst->res4 = 0;
    dst->res5 = 0;
    dst->res6 = 0;

    Cpu1ToCpu2Data.rect_auto_offset_done = 1U;
}

static void ADC_EnableAnalogSensePins(void)
{
    /* Match the proven AHF_P65x bring-up: explicitly switch the AGPIO-backed
     * analog sense pads into analog mode so GPIO defaults cannot leave any
     * active ADC channel in digital mode after a warm reset. */
    GPIO_setPinConfig(GPIO_198_GPIO198); GPIO_setAnalogMode(198U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_199_GPIO199); GPIO_setAnalogMode(199U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_200_GPIO200); GPIO_setAnalogMode(200U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_201_GPIO201); GPIO_setAnalogMode(201U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_202_GPIO202); GPIO_setAnalogMode(202U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_203_GPIO203); GPIO_setAnalogMode(203U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_204_GPIO204); GPIO_setAnalogMode(204U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_205_GPIO205); GPIO_setAnalogMode(205U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_206_GPIO206); GPIO_setAnalogMode(206U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_208_GPIO208); GPIO_setAnalogMode(208U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_209_GPIO209); GPIO_setAnalogMode(209U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_210_GPIO210); GPIO_setAnalogMode(210U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_211_GPIO211); GPIO_setAnalogMode(211U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_212_GPIO212); GPIO_setAnalogMode(212U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_213_GPIO213); GPIO_setAnalogMode(213U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_214_GPIO214); GPIO_setAnalogMode(214U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_215_GPIO215); GPIO_setAnalogMode(215U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_216_GPIO216); GPIO_setAnalogMode(216U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_217_GPIO217); GPIO_setAnalogMode(217U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_218_GPIO218); GPIO_setAnalogMode(218U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_219_GPIO219); GPIO_setAnalogMode(219U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_225_GPIO225); GPIO_setAnalogMode(225U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_227_GPIO227); GPIO_setAnalogMode(227U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_231_GPIO231); GPIO_setAnalogMode(231U, GPIO_ANALOG_ENABLED);
    GPIO_setPinConfig(GPIO_233_GPIO233); GPIO_setAnalogMode(233U, GPIO_ANALOG_ENABLED);
}

/*============================================================================
 * INTERNAL HELPER: compute CMPSS DAC threshold count
 * For bipolar current sensors: 0 A = midscale (2048).
 * threshold_A > 0 → positive overcurrent threshold.
 * fullscale_A = sensor full-scale (peak, corresponding to 4095 counts).
 *===========================================================================*/
static uint16_t CMPSS_OcThreshCnt(float threshold_A, float fullscale_A)
{
    float ratio = (threshold_A / fullscale_A);
    float cnt   = (float)ADC_MIDSCALE_CNT + ratio * (float)ADC_MIDSCALE_CNT;
    if(cnt > (float)ADC_FULLSCALE_CNT) { cnt = (float)ADC_FULLSCALE_CNT; }
    if(cnt < 0.0f)                      { cnt = 0.0f; }
    return (uint16_t)cnt;
}

/*============================================================================
 * CMPSS_SetOcThreshold()
 * Live rewrite of one CMPSS instance's high/low DAC trip points, matching
 * ref's HAL_setupCMPSS(base, trip_limit, max_sense) threshold formula --
 * a runtime-settable current limit, not the fixed compile-time ratio used
 * at CMPSS_Setup()'s boot-time default. Only the DAC value registers are
 * touched; filter/output/trip-zone config is untouched since it doesn't
 * depend on the threshold.
 *===========================================================================*/
void CMPSS_SetOcThreshold(uint32_t base, float trip_limit_A, float fullscale_A)
{
    uint16_t thresh = CMPSS_OcThreshCnt(trip_limit_A, fullscale_A);
    CMPSS_setDACValueHigh(base, thresh);
    thresh = CMPSS_OcThreshCnt(-trip_limit_A, fullscale_A);
    CMPSS_setDACValueLow(base, thresh);
}

/*============================================================================
 * CMPSS_SetLowOcThreshold()
 * Rewrite only the LOW comparator's DAC trip point. CMPSS4 does double duty:
 * its high comparator is the DC-balancer's own OC threshold (fixed at boot,
 * CMPSS_Setup()); its low comparator is reused for inverter-U's negative-
 * direction OC, since that channel's positive/negative detection is split
 * across CMPSS9-high/CMPSS4-low (see Prot_CheckOcSoft()'s comment). Calling
 * the full CMPSS_SetOcThreshold() here would also rewrite CMPSS4's high DAC
 * every time the inverter's peak-current-limit is updated, clobbering the
 * DC-balancer's unrelated threshold.
 *===========================================================================*/
void CMPSS_SetLowOcThreshold(uint32_t base, float trip_limit_A, float fullscale_A)
{
    uint16_t thresh = CMPSS_OcThreshCnt(-trip_limit_A, fullscale_A);
    CMPSS_setDACValueLow(base, thresh);
}

/*============================================================================
 * ADC_Setup()
 * Configure ADCA, ADCB, ADCC: power up, set resolution, assign SOCs, enable
 * interrupts.  All SOCs are software-triggered initially; EPWM1 SOCA trigger
 * is connected in pwm_setup.c after PWM is configured.
 *===========================================================================*/
void ADC_Setup(void)
{
    ADC_EnableAnalogSensePins();
    s_adc_mux_sample_select = ADC_VBYP_VOUT_MUX_OUTPUT;
    s_adc_mux_last_sample_select = ADC_VBYP_VOUT_MUX_OUTPUT;
    ADC_SetVbypVoutMux(ADC_VBYP_VOUT_MUX_OUTPUT);

    /* -----------------------------------------------------------------------
     * ADCA – 12-bit, internal reference
     * ----------------------------------------------------------------------- */
    ADC_setPrescaler(ADCA_BASE, ADC_CLK_DIV_4_0);      /* ADCCLK = 50 MHz     */
    ADC_setMode(ADCA_BASE, ADC_RESOLUTION_12BIT, ADC_MODE_SINGLE_ENDED);
    ADC_setInterruptPulseMode(ADCA_BASE, ADC_PULSE_END_OF_CONV);
    ADC_enableConverter(ADCA_BASE);
    DEVICE_DELAY_US(1000.0);  /* Allow ADC power-up (1 ms)                    */

    /* ADCA SOC0:  ADCA0  pin 43 – Delta Current U Phase
     * Trigger: EPWM1 SOCA (set by pwm_setup); acqps = 14 (300 ns window)   */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER0,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN0, 14U);
    /* ADCA SOC1:  ADCA1  pin 42 – GPIO15 muxed Vout U / Bypass Voltage R    */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER1,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN1, 14U);
    /* ADCA SOC2:  ADCA2  pin 41 – GPIO15 muxed Output / Bypass Current U/R  */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER2,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN2, 14U);
    /* ADCA SOC3:  ADCA3  pin 40 – Input Current R Phase                    */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER3,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN3, 14U);
    /* ADCA SOC4:  ADCA4  pin 39 – Battery Current-1                        */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER4,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN4, 14U);
    /* ADCA SOC5:  ADCA5  pin 38 – Inverter Voltage U Phase                 */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER5,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN5, 14U);
    /* ADCA SOC6:  ADCA6  pin 57 – legacy bypass voltage R input            */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER6,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN6, 14U);
    /* ADCA SOC7:  ADCA7  pin 58 – Inverter Bridge Current U Phase (CMPSS-9)*/
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER7,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN7, 14U);
    /* ADCA SOC8:  ADCA8  pin 59 – Rectifier Bridge Current R Phase (CMPSS-8)*/
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER8,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN8, 14U);
    /* ADCA SOC9:  ADCA9  pin 60 – Input Voltage R Phase                    */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER9,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN9, 14U);
    /* ADCA SOC10: ADCA10 pin 62 – DC Bus Positive Voltage (CMPSS-8)        */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER10, ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN10, 14U);
    /* ADCA SOC11: ADCA11 pin 63 – Battery Voltage Positive                 */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER11, ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN11, 14U);
    /* ADCA SOC14: ADCA14 pin 44 – DC Balance Bridge Current (CMPSS-4)      */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER14, ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN14, 14U);
    /* ADCA SOC15: ADCA15 pin 45 – Spare Analog Input                       */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER15, ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN15, 14U);
    /* ADCA INT1: SOC0 complete triggers CLA Task1. */
    ADC_setInterruptSource(ADCA_BASE, ADC_INT_NUMBER1, ADC_SOC_NUMBER0);
    ADC_enableInterrupt(ADCA_BASE, ADC_INT_NUMBER1);
    /* Continuous mode avoids every-other-trigger loss if a new EOC arrives
     * before software has cleared ADCINT1, matching the hardened AHF setup. */
    ADC_enableContinuousMode(ADCA_BASE, ADC_INT_NUMBER1);
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);

    /* -----------------------------------------------------------------------
     * ADCB – 12-bit, internal reference
     * ----------------------------------------------------------------------- */
    ADC_setPrescaler(ADCB_BASE, ADC_CLK_DIV_4_0);
    ADC_setMode(ADCB_BASE, ADC_RESOLUTION_12BIT, ADC_MODE_SINGLE_ENDED);
    ADC_setInterruptPulseMode(ADCB_BASE, ADC_PULSE_END_OF_CONV);
    ADC_enableConverter(ADCB_BASE);
    DEVICE_DELAY_US(1000.0);

    /* ADCB SOC0:  ADCB0  pin 46 – Delta Current V Phase                    */
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER0,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN0, 14U);
    /* ADCB SOC1:  ADCB1  pin 47 – GPIO15 muxed Vout V / Bypass Voltage Y   */
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER1,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN1, 14U);
    /* ADCB SOC2:  ADCB2  pin 48 – GPIO15 muxed Output / Bypass Current V/Y */
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER2,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN2, 14U);
    /* ADCB SOC3:  ADCB3  pin 49 – Input Current Y Phase                   */
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER3,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN3, 14U);
    /* ADCB SOC4:  ADCB4  pin 64 – Buck/Boost_1 Current (CMPSS-5)          */
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER4,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN4, 14U);
    /* ADCB SOC5:  ADCB5  pin 65 – Inverter Voltage V Phase                */
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER5,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN5, 14U);
    /* ADCB SOC6:  ADCB6  pin 55 – legacy bypass voltage Y input           */
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER6,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN6, 14U);
    /* ADCB SOC7:  ADCB7  pin 56 – Inverter Bridge Current V Phase (CMPSS-7)*/
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER7,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN7, 14U);
    /* ADCB SOC8:  ADCB8  pin 66 – Rectifier Bridge Current Y Phase (CMPSS-2)*/
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER8,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN8, 14U);
    /* ADCB SOC9:  ADCB9  pin 67 – Input Voltage Y Phase                   */
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER9,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN9, 14U);
    /* ADCB SOC10: ADCB10 pin 61 – DC Bus Negative Voltage                 */
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER10, ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN10, 14U);
    /* ADCB SOC11: ADCB11 pin 51 – Temperature MUX input (16-ch analog MUX)
     * Trigger: SW only (ADC_forceSOC() called by TempMux_ScanStep after MUX
     * settling).  Acquisition window 14 cycles (300 ns) suits the MUX output
     * impedance after RC settling.                                            */
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER11, ADC_TRIGGER_SW_ONLY,
                 ADC_CH_ADCIN11, 14U);

    /* ADCB INT2 is not needed in the current polling flow; keep it disabled
     * so SOC11 completion cannot raise an unused ADC module interrupt. */
    ADC_setInterruptSource(ADCB_BASE, ADC_INT_NUMBER2, ADC_SOC_NUMBER11);
    ADC_disableInterrupt(ADCB_BASE, ADC_INT_NUMBER2);
    ADC_clearInterruptStatus(ADCB_BASE, ADC_INT_NUMBER2);

    /* -----------------------------------------------------------------------
     * ADCC – 12-bit, internal reference
     * ----------------------------------------------------------------------- */
    ADC_setPrescaler(ADCC_BASE, ADC_CLK_DIV_4_0);
    ADC_setMode(ADCC_BASE, ADC_RESOLUTION_12BIT, ADC_MODE_SINGLE_ENDED);
    ADC_setInterruptPulseMode(ADCC_BASE, ADC_PULSE_END_OF_CONV);
    ADC_enableConverter(ADCC_BASE);
    DEVICE_DELAY_US(1000.0);

    /* ADCC SOC0:  ADCC0  pin 22 – Delta Current W Phase                    */
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER0,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN0, 14U);
    /* ADCC SOC1:  ADCC1  pin 23 – GPIO15 muxed Vout W / Bypass Voltage B   */
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER1,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN1, 14U);
    /* ADCC SOC2:  ADCC2  pin 31 – GPIO15 muxed Output / Bypass Current W/B */
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER2,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN2, 14U);
    /* ADCC SOC3:  ADCC3  pin 30 – Input Current B Phase                   */
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER3,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN3, 14U);
    /* ADCC SOC4:  ADCC4  pin 29 – Spare Analog Input                      */
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER4,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN4, 14U);
    /* ADCC SOC5:  ADCC5  pin 28 – Inverter Voltage W Phase                */
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER5,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN5, 14U);
    /* ADCC SOC6:  ADCC6  pin 27 – legacy bypass voltage B input           */
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER6,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN6, 14U);
    /* ADCC SOC7:  ADCC7  pin 26 – Inverter Bridge Current W Phase (CMPSS-11)*/
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER7,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN7, 14U);
    /* ADCC SOC8:  ADCC8  pin 25 – Rectifier Bridge Current B Phase (CMPSS-10)*/
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER8,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN8, 14U);
    /* ADCC SOC9:  ADCC9  pin 24 – Input Voltage B Phase                   */
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER9,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN9, 14U);
}

/*============================================================================
 * DAC_DiagSetup()
 * Configure DACA and DACC as Modbus-selectable diagnostic outputs.
 *===========================================================================*/
void DAC_DiagSetup(void)
{
    DAC_setReferenceVoltage(DACA_BASE, DAC_REF_ADC_VREFHI);
    DAC_setLoadMode(DACA_BASE, DAC_LOAD_SYSCLK);
    DAC_setShadowValue(DACA_BASE, DAC_DIAG_MIDSCALE_RAW);
    DAC_enableOutput(DACA_BASE);

    DAC_setReferenceVoltage(DACC_BASE, DAC_REF_ADC_VREFHI);
    DAC_setLoadMode(DACC_BASE, DAC_LOAD_SYSCLK);
    DAC_setShadowValue(DACC_BASE, DAC_DIAG_MIDSCALE_RAW);
    DAC_enableOutput(DACC_BASE);
    DEVICE_DELAY_US(10.0);
}

void DAC_DiagUpdate(void)
{
    DAC_setShadowValue(DACA_BASE, DAC_DiagSelectRaw(Cpu2ToCpu1Data.dac_a_select));
    DAC_setShadowValue(DACC_BASE, DAC_DiagSelectRaw(Cpu2ToCpu1Data.dac_c_select));
}

/*============================================================================
 * CMPSS_Setup()
 * Configure CMPSS modules for hardware overcurrent trip, both directions.
 * Each CMPSS has a high comparator (COMPA) and low comparator (COMPB).
 * All 8 bridge-current channels (rectifier R/Y/B, inverter U/V/W,
 * buck-boost, DC-balancer) use BOTH comparators on the same analog pin:
 *   COMPA: trips when current > +X% of full scale (positive-half OC)
 *   COMPB: trips when current < -X% of full scale (negative-half OC)
 * Both outputs → ePWM trip zone (CBC mode) → force PWM outputs to safe
 * state for one switching cycle.
 *
 * Trip polarity: CMPSS output high when |input| exceeds threshold.
 * DAC threshold set from software via COMPDACCTL/COMPDACLCTL registers.
 *
 * Note: CMPSS8's low comparator is physically wired to ADCA8 (Rectifier-R
 * bridge current, same pin as its high comparator) per the hardware pin
 * map -- NOT to ADCA10 (DC bus positive voltage). DC-bus-OV fast
 * protection is provided in software instead, by CLA Task1 reading
 * ADCA10/ADCB10 directly (cla_tasks.cla), the same scheme already used for
 * the negative rail (which has no dedicated CMPSS instance either).
 *
 * Digital filter: every comparator here routes its trip through the
 * FILTERED path (CMPSS_TRIP_EPWM_DCAH/DCAL = CMPSS_TRIPOUT_FILTER |
 * CMPSS_TRIP_FILTER), so each one is configured and initialised per the
 * driverlib's required sequence (configFilterHigh/Low then
 * initFilterHigh/Low, before configOutputsHigh/Low) -- confirmed against
 * UPS_Rect_P65x's HAL_setupCMPSS() and AHF_P65x's equivalent, both of
 * which use the same samplePrescale=2, sampleWindow=30, threshold=20
 * (majority vote over a ~450 ns window at 200 MHz SYSCLK) and
 * CMPSS_setHysteresis(base, 2). Skipping this (as the code did before)
 * leaves the filter unconfigured and never started, risking glitches per
 * the driverlib's own documented warning. Each instance also ends with
 * CMPSS_clearFilterLatchHigh/Low(), matching both refs, so a stale latch
 * from power-up can't cause an immediate false trip.
 *===========================================================================*/
void CMPSS_Setup(void)
{
    uint16_t thresh;

    /* No switching blanking window is configured: explicitly disable blanking.
     * CBC uses the filtered CTRIP path; PWM trip flags retain short events. */

    /* Board pin map: doc/DSP Connections details of TMS320F28P650SH_UPS_33.csv.
     * CMPSS4 low is reserved for inverter U (A7), never DC balance (A14). */
    ASysCtl_selectCMPHPMux(ASYSCTL_CMPHPMUX_SELECT_2, 1U);
    ASysCtl_selectCMPLPMux(ASYSCTL_CMPLPMUX_SELECT_2, 1U);
    ASysCtl_selectCMPHPMux(ASYSCTL_CMPHPMUX_SELECT_4, 0U);
    ASysCtl_selectCMPLPMux(ASYSCTL_CMPLPMUX_SELECT_4, 3U);
    ASysCtl_selectCMPHPMux(ASYSCTL_CMPHPMUX_SELECT_5, 1U);
    ASysCtl_selectCMPLPMux(ASYSCTL_CMPLPMUX_SELECT_5, 1U);
    ASysCtl_selectCMPHPMux(ASYSCTL_CMPHPMUX_SELECT_7, 2U);
    ASysCtl_selectCMPLPMux(ASYSCTL_CMPLPMUX_SELECT_7, 2U);
    ASysCtl_selectCMPHPMux(ASYSCTL_CMPHPMUX_SELECT_8, 0U);
    ASysCtl_selectCMPLPMux(ASYSCTL_CMPLPMUX_SELECT_8, 0U);
    ASysCtl_selectCMPHPMux(ASYSCTL_CMPHPMUX_SELECT_9, 2U);
    ASysCtl_selectCMPHPMux(ASYSCTL_CMPHPMUX_SELECT_10, 2U);
    ASysCtl_selectCMPLPMux(ASYSCTL_CMPLPMUX_SELECT_10, 2U);
    ASysCtl_selectCMPHPMux(ASYSCTL_CMPHPMUX_SELECT_11, 1U);
    ASysCtl_selectCMPLPMux(ASYSCTL_CMPLPMUX_SELECT_11, 1U);

    /* -----------------------------------------------------------------------
     * CMPSS-2: ADCB8 – Rectifier Bridge Y Phase OC (both halves)
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS2_BASE);
    CMPSS_configDACHigh(CMPSS2_BASE,
        CMPSS_DACVAL_SYSCLK | CMPSS_DACREF_VDDA | CMPSS_DACSRC_SHDW);
    CMPSS_configDACLow(CMPSS2_BASE, CMPSS_DACSRC_SHDW);
    CMPSS_setHysteresis(CMPSS2_BASE, 2U);
    CMPSS_configHighComparator(CMPSS2_BASE,
        CMPSS_INSRC_DAC);  /* Non-inverted: trip when signal > DAC          */
    thresh = CMPSS_OcThreshCnt(RECT_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                RECT_BRIDGE_CURR_FULLSCALE_A);  /* 90% FS    */
    CMPSS_setDACValueHigh(CMPSS2_BASE, thresh);
    CMPSS_configFilterHigh(CMPSS2_BASE, 2U, 30U, 20U);
    CMPSS_initFilterHigh(CMPSS2_BASE);
    CMPSS_configOutputsHigh(CMPSS2_BASE, CMPSS_TRIP_EPWM_DCAH);

    CMPSS_configLowComparator(CMPSS2_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);  /* Trip when signal < DAC    */
    thresh = CMPSS_OcThreshCnt(-RECT_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                RECT_BRIDGE_CURR_FULLSCALE_A);  /* -90% FS   */
    CMPSS_setDACValueLow(CMPSS2_BASE, thresh);
    CMPSS_configFilterLow(CMPSS2_BASE, 2U, 30U, 20U);
    CMPSS_initFilterLow(CMPSS2_BASE);
    CMPSS_configOutputsLow(CMPSS2_BASE, CMPSS_TRIP_EPWM_DCAL);

    CMPSS_configLatchOnPWMSYNC(CMPSS2_BASE, true, true);
    CMPSS_disableBlankingHigh(CMPSS2_BASE);
    CMPSS_disableBlankingLow(CMPSS2_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS2_BASE);
    CMPSS_clearFilterLatchLow(CMPSS2_BASE);

    /* -----------------------------------------------------------------------
     * CMPSS-4: high = ADCA14 DC Balance positive OC; low = A7 inverter U negative OC
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS4_BASE);
    CMPSS_configDACHigh(CMPSS4_BASE,
        CMPSS_DACVAL_SYSCLK | CMPSS_DACREF_VDDA | CMPSS_DACSRC_SHDW);
    CMPSS_configDACLow(CMPSS4_BASE, CMPSS_DACSRC_SHDW);
    CMPSS_setHysteresis(CMPSS4_BASE, 2U);
    CMPSS_configHighComparator(CMPSS4_BASE,
        CMPSS_INSRC_DAC);  /* Non-inverted: trip when signal > DAC */
    thresh = CMPSS_OcThreshCnt(DCBAL_CURR_FULLSCALE_A * 0.85f,
                                DCBAL_CURR_FULLSCALE_A);
    CMPSS_setDACValueHigh(CMPSS4_BASE, thresh);
    CMPSS_configFilterHigh(CMPSS4_BASE, 2U, 30U, 20U);
    CMPSS_initFilterHigh(CMPSS4_BASE);
    CMPSS_configOutputsHigh(CMPSS4_BASE, CMPSS_TRIP_EPWM_DCAH);

    CMPSS_configLowComparator(CMPSS4_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
    thresh = CMPSS_OcThreshCnt(-INV_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                INV_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueLow(CMPSS4_BASE, thresh);
    CMPSS_configFilterLow(CMPSS4_BASE, 2U, 30U, 20U);
    CMPSS_initFilterLow(CMPSS4_BASE);
    CMPSS_configOutputsLow(CMPSS4_BASE, CMPSS_TRIP_EPWM_DCAL);

    CMPSS_configLatchOnPWMSYNC(CMPSS4_BASE, true, true);
    CMPSS_disableBlankingHigh(CMPSS4_BASE);
    CMPSS_disableBlankingLow(CMPSS4_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS4_BASE);
    CMPSS_clearFilterLatchLow(CMPSS4_BASE);

    /* -----------------------------------------------------------------------
     * CMPSS-5: ADCB4 – Buck/Boost Bridge OC (both halves)
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS5_BASE);
    CMPSS_configDACHigh(CMPSS5_BASE,
        CMPSS_DACVAL_SYSCLK | CMPSS_DACREF_VDDA | CMPSS_DACSRC_SHDW);
    CMPSS_configDACLow(CMPSS5_BASE, CMPSS_DACSRC_SHDW);
    CMPSS_setHysteresis(CMPSS5_BASE, 2U);
    CMPSS_configHighComparator(CMPSS5_BASE,
        CMPSS_INSRC_DAC);  /* Non-inverted: trip when signal > DAC */
    thresh = CMPSS_OcThreshCnt(BB_BRIDGE_CURR_FULLSCALE_A * 0.8f,
                                BB_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueHigh(CMPSS5_BASE, thresh);
    CMPSS_configFilterHigh(CMPSS5_BASE, 2U, 30U, 20U);
    CMPSS_initFilterHigh(CMPSS5_BASE);
    CMPSS_configOutputsHigh(CMPSS5_BASE, CMPSS_TRIP_EPWM_DCAH);

    CMPSS_configLowComparator(CMPSS5_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
    thresh = CMPSS_OcThreshCnt(-BB_BRIDGE_CURR_FULLSCALE_A * 0.8f,
                                BB_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueLow(CMPSS5_BASE, thresh);
    CMPSS_configFilterLow(CMPSS5_BASE, 2U, 30U, 20U);
    CMPSS_initFilterLow(CMPSS5_BASE);
    CMPSS_configOutputsLow(CMPSS5_BASE, CMPSS_TRIP_EPWM_DCAL);

    CMPSS_configLatchOnPWMSYNC(CMPSS5_BASE, true, true);
    CMPSS_disableBlankingHigh(CMPSS5_BASE);
    CMPSS_disableBlankingLow(CMPSS5_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS5_BASE);
    CMPSS_clearFilterLatchLow(CMPSS5_BASE);

    /* -----------------------------------------------------------------------
     * CMPSS-7: ADCB7 – Inverter Bridge V Phase OC (both halves)
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS7_BASE);
    CMPSS_configDACHigh(CMPSS7_BASE,
        CMPSS_DACVAL_SYSCLK | CMPSS_DACREF_VDDA | CMPSS_DACSRC_SHDW);
    CMPSS_configDACLow(CMPSS7_BASE, CMPSS_DACSRC_SHDW);
    CMPSS_setHysteresis(CMPSS7_BASE, 2U);
    CMPSS_configHighComparator(CMPSS7_BASE,
        CMPSS_INSRC_DAC);  /* Non-inverted: trip when signal > DAC */
    thresh = CMPSS_OcThreshCnt(INV_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                INV_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueHigh(CMPSS7_BASE, thresh);
    CMPSS_configFilterHigh(CMPSS7_BASE, 2U, 30U, 20U);
    CMPSS_initFilterHigh(CMPSS7_BASE);
    CMPSS_configOutputsHigh(CMPSS7_BASE, CMPSS_TRIP_EPWM_DCAH);

    CMPSS_configLowComparator(CMPSS7_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
    thresh = CMPSS_OcThreshCnt(-INV_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                INV_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueLow(CMPSS7_BASE, thresh);
    CMPSS_configFilterLow(CMPSS7_BASE, 2U, 30U, 20U);
    CMPSS_initFilterLow(CMPSS7_BASE);
    CMPSS_configOutputsLow(CMPSS7_BASE, CMPSS_TRIP_EPWM_DCAL);

    CMPSS_configLatchOnPWMSYNC(CMPSS7_BASE, true, true);
    CMPSS_disableBlankingHigh(CMPSS7_BASE);
    CMPSS_disableBlankingLow(CMPSS7_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS7_BASE);
    CMPSS_clearFilterLatchLow(CMPSS7_BASE);

    /* -----------------------------------------------------------------------
     * CMPSS-8: ADCA8 – Rectifier Bridge R Phase OC (both halves, COMPA+COMPB)
     *
     * Per the hardware pin map, CMPSS8's low comparator is physically wired
     * to ADCA8 -- the same pin as its high comparator -- not to ADCA10 (DC
     * bus positive voltage). DC-bus-OV fast protection is instead provided
     * in software by CLA Task1 reading ADCA10/ADCB10 directly
     * (cla_tasks.cla), the same scheme already used for the negative rail,
     * which has no dedicated CMPSS instance either.
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS8_BASE);
    CMPSS_configDACHigh(CMPSS8_BASE,
        CMPSS_DACVAL_SYSCLK | CMPSS_DACREF_VDDA | CMPSS_DACSRC_SHDW);
    CMPSS_configDACLow(CMPSS8_BASE, CMPSS_DACSRC_SHDW);
    CMPSS_setHysteresis(CMPSS8_BASE, 2U);
    /* COMPA: Rectifier R bridge positive-half OC */
    CMPSS_configHighComparator(CMPSS8_BASE,
        CMPSS_INSRC_DAC);  /* Non-inverted: trip when signal > DAC */
    thresh = CMPSS_OcThreshCnt(RECT_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                RECT_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueHigh(CMPSS8_BASE, thresh);
    CMPSS_configFilterHigh(CMPSS8_BASE, 2U, 30U, 20U);
    CMPSS_initFilterHigh(CMPSS8_BASE);
    CMPSS_configOutputsHigh(CMPSS8_BASE, CMPSS_TRIP_EPWM_DCAH);

    /* COMPB: Rectifier R bridge negative-half OC */
    CMPSS_configLowComparator(CMPSS8_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
    thresh = CMPSS_OcThreshCnt(-RECT_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                RECT_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueLow(CMPSS8_BASE, thresh);
    CMPSS_configFilterLow(CMPSS8_BASE, 2U, 30U, 20U);
    CMPSS_initFilterLow(CMPSS8_BASE);
    CMPSS_configOutputsLow(CMPSS8_BASE, CMPSS_TRIP_EPWM_DCAL);

    CMPSS_configLatchOnPWMSYNC(CMPSS8_BASE, true, true);
    CMPSS_disableBlankingHigh(CMPSS8_BASE);
    CMPSS_disableBlankingLow(CMPSS8_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS8_BASE);
    CMPSS_clearFilterLatchLow(CMPSS8_BASE);

    /* -----------------------------------------------------------------------
     * CMPSS-9: ADCA7 – Inverter Bridge U positive OC (negative uses CMPSS4 low)
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS9_BASE);
    CMPSS_configDACHigh(CMPSS9_BASE,
        CMPSS_DACVAL_SYSCLK | CMPSS_DACREF_VDDA | CMPSS_DACSRC_SHDW);
    CMPSS_configDACLow(CMPSS9_BASE, CMPSS_DACSRC_SHDW);
    CMPSS_setHysteresis(CMPSS9_BASE, 2U);
    CMPSS_configHighComparator(CMPSS9_BASE,
        CMPSS_INSRC_DAC);  /* Non-inverted: trip when signal > DAC */
    thresh = CMPSS_OcThreshCnt(INV_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                INV_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueHigh(CMPSS9_BASE, thresh);
    CMPSS_configFilterHigh(CMPSS9_BASE, 2U, 30U, 20U);
    CMPSS_initFilterHigh(CMPSS9_BASE);
    CMPSS_configOutputsHigh(CMPSS9_BASE, CMPSS_TRIP_EPWM_DCAH);

    CMPSS_configLowComparator(CMPSS9_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
    thresh = CMPSS_OcThreshCnt(-INV_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                INV_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueLow(CMPSS9_BASE, thresh);
    CMPSS_configFilterLow(CMPSS9_BASE, 2U, 30U, 20U);
    CMPSS_initFilterLow(CMPSS9_BASE);
    CMPSS_configOutputsLow(CMPSS9_BASE, CMPSS_TRIP_EPWM_DCAL);

    CMPSS_configLatchOnPWMSYNC(CMPSS9_BASE, true, true);
    CMPSS_disableBlankingHigh(CMPSS9_BASE);
    CMPSS_disableBlankingLow(CMPSS9_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS9_BASE);
    CMPSS_clearFilterLatchLow(CMPSS9_BASE);

    /* -----------------------------------------------------------------------
     * CMPSS-10: ADCC8 – Rectifier Bridge B Phase OC (both halves)
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS10_BASE);
    CMPSS_configDACHigh(CMPSS10_BASE,
        CMPSS_DACVAL_SYSCLK | CMPSS_DACREF_VDDA | CMPSS_DACSRC_SHDW);
    CMPSS_configDACLow(CMPSS10_BASE, CMPSS_DACSRC_SHDW);
    CMPSS_setHysteresis(CMPSS10_BASE, 2U);
    CMPSS_configHighComparator(CMPSS10_BASE,
        CMPSS_INSRC_DAC);  /* Non-inverted: trip when signal > DAC */
    thresh = CMPSS_OcThreshCnt(RECT_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                RECT_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueHigh(CMPSS10_BASE, thresh);
    CMPSS_configFilterHigh(CMPSS10_BASE, 2U, 30U, 20U);
    CMPSS_initFilterHigh(CMPSS10_BASE);
    CMPSS_configOutputsHigh(CMPSS10_BASE, CMPSS_TRIP_EPWM_DCAH);

    CMPSS_configLowComparator(CMPSS10_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
    thresh = CMPSS_OcThreshCnt(-RECT_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                RECT_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueLow(CMPSS10_BASE, thresh);
    CMPSS_configFilterLow(CMPSS10_BASE, 2U, 30U, 20U);
    CMPSS_initFilterLow(CMPSS10_BASE);
    CMPSS_configOutputsLow(CMPSS10_BASE, CMPSS_TRIP_EPWM_DCAL);

    CMPSS_configLatchOnPWMSYNC(CMPSS10_BASE, true, true);
    CMPSS_disableBlankingHigh(CMPSS10_BASE);
    CMPSS_disableBlankingLow(CMPSS10_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS10_BASE);
    CMPSS_clearFilterLatchLow(CMPSS10_BASE);

    /* -----------------------------------------------------------------------
     * CMPSS-11: ADCC7 – Inverter Bridge W Phase OC (both halves)
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS11_BASE);
    CMPSS_configDACHigh(CMPSS11_BASE,
        CMPSS_DACVAL_SYSCLK | CMPSS_DACREF_VDDA | CMPSS_DACSRC_SHDW);
    CMPSS_configDACLow(CMPSS11_BASE, CMPSS_DACSRC_SHDW);
    CMPSS_setHysteresis(CMPSS11_BASE, 2U);
    CMPSS_configHighComparator(CMPSS11_BASE,
        CMPSS_INSRC_DAC);  /* Non-inverted: trip when signal > DAC */
    thresh = CMPSS_OcThreshCnt(INV_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                INV_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueHigh(CMPSS11_BASE, thresh);
    CMPSS_configFilterHigh(CMPSS11_BASE, 2U, 30U, 20U);
    CMPSS_initFilterHigh(CMPSS11_BASE);
    CMPSS_configOutputsHigh(CMPSS11_BASE, CMPSS_TRIP_EPWM_DCAH);

    CMPSS_configLowComparator(CMPSS11_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
    thresh = CMPSS_OcThreshCnt(-INV_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                INV_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueLow(CMPSS11_BASE, thresh);
    CMPSS_configFilterLow(CMPSS11_BASE, 2U, 30U, 20U);
    CMPSS_initFilterLow(CMPSS11_BASE);
    CMPSS_configOutputsLow(CMPSS11_BASE, CMPSS_TRIP_EPWM_DCAL);

    CMPSS_configLatchOnPWMSYNC(CMPSS11_BASE, true, true);
    CMPSS_disableBlankingHigh(CMPSS11_BASE);
    CMPSS_disableBlankingLow(CMPSS11_BASE);
    CMPSS_clearFilterLatchHigh(CMPSS11_BASE);
    CMPSS_clearFilterLatchLow(CMPSS11_BASE);
}

void ADC_UpdateShadowFromResults(void)
{
    const volatile MbInvOffCal_t  *inv  = &Cpu2ToCpu1Data.inv_off_cal;
    const volatile MbRectAdcCal_t *rect = &Cpu2ToCpu1Data.rect_adc_cal;
    uint16_t mux_sample_select = s_adc_mux_sample_select;
    s_adc_mux_last_sample_select = mux_sample_select;

    /* Match the reference sensor polarities.  The inverter bridge-current
     * CTs below are the sole hardware-specific polarity exception. */
    g_adc_shadow.delta_i_u_A      = -BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER6), ADC_SCALE_DELTA_I_A,       inv->delta_i_u_off);
    g_adc_shadow.delta_i_v_A      = -BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER6), ADC_SCALE_DELTA_I_A,       inv->delta_i_v_off);
    g_adc_shadow.delta_i_w_A      = -BipolarFromRaw(ADC_RawC(ADC_SOC_NUMBER6), ADC_SCALE_DELTA_I_A,       inv->delta_i_w_off);
    {
        uint16_t raw_v_u = ADC_RawC(ADC_SOC_NUMBER4);
        uint16_t raw_v_v = ADC_RawB(ADC_SOC_NUMBER0);
        uint16_t raw_v_w = ADC_RawC(ADC_SOC_NUMBER0);
        uint16_t raw_a1 = ADC_RawA(ADC_SOC_NUMBER1);
        uint16_t raw_c1 = ADC_RawC(ADC_SOC_NUMBER1);
        uint16_t raw_a15 = ADC_RawA(ADC_SOC_NUMBER15);
        uint16_t raw_a2 = ADC_RawA(ADC_SOC_NUMBER2);
        uint16_t raw_b2 = ADC_RawB(ADC_SOC_NUMBER2);
        uint16_t raw_c2 = ADC_RawC(ADC_SOC_NUMBER2);

        g_adc_shadow.iout_u_A =
            -BipolarFromRaw(raw_a2, ADC_SCALE_OUTPUT_I_A, inv->out_i_u_off);
        g_adc_shadow.iout_v_A =
            -BipolarFromRaw(raw_b2, ADC_SCALE_OUTPUT_I_A, inv->out_i_v_off);
        g_adc_shadow.iout_w_A =
            -BipolarFromRaw(raw_c2, ADC_SCALE_OUTPUT_I_A, inv->out_i_w_off);

        if(mux_sample_select == ADC_VBYP_VOUT_MUX_OUTPUT)
        {
            float out_v_scale = g_inv.output_v_fullscale_V / (float)ADC_MIDSCALE_CNT;
            g_adc_shadow.vout_u_V =
                -BipolarFromRaw(raw_v_u, out_v_scale, inv->out_v_u_off);
            g_adc_shadow.vout_v_V =
                -BipolarFromRaw(raw_v_v, out_v_scale, inv->out_v_v_off);
            g_adc_shadow.vout_w_V =
                -BipolarFromRaw(raw_v_w, out_v_scale, inv->out_v_w_off);
            g_adc_shadow.spare_adca1_V =
                (float)raw_a1 * ADC_CNT_TO_V;
            g_adc_shadow.spare_adca15_V =
                (float)raw_a15 * ADC_CNT_TO_V;
            g_adc_shadow.spare_adcc1_V =
                (float)raw_c1 * ADC_CNT_TO_V;
        }
        else
        {
            float bypass_v_scale = g_inv.bypass_v_fullscale_V / (float)ADC_MIDSCALE_CNT;
            g_adc_shadow.vbypass_r_V =
                -BipolarFromRaw(raw_v_u, bypass_v_scale, inv->bypass_v_r_off);
            g_adc_shadow.vbypass_y_V =
                -BipolarFromRaw(raw_v_v, bypass_v_scale, inv->bypass_v_y_off);
            g_adc_shadow.vbypass_b_V =
                -BipolarFromRaw(raw_v_w, bypass_v_scale, inv->bypass_v_b_off);
            g_adc_shadow.ibypass_r_A =
                -BipolarFromRaw(raw_a1, ADC_SCALE_OUTPUT_I_A, inv->bypass_i_r_off);
            g_adc_shadow.ibypass_y_A =
                -BipolarFromRaw(raw_a15, ADC_SCALE_OUTPUT_I_A, inv->bypass_i_y_off);
            g_adc_shadow.ibypass_b_A =
                -BipolarFromRaw(raw_c1, ADC_SCALE_OUTPUT_I_A, inv->bypass_i_b_off);
        }
    }
    g_adc_shadow.iin_r_A          = -BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER3), ADC_SCALE_INPUT_I_A,       rect->input_i_r_off);
    g_adc_shadow.iin_y_A          = -BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER3), ADC_SCALE_INPUT_I_A,       rect->input_i_y_off);
    g_adc_shadow.iin_b_A          = -BipolarFromRaw(ADC_RawC(ADC_SOC_NUMBER3), ADC_SCALE_INPUT_I_A,       rect->input_i_b_off);
    {
        float ibatt_raw = BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER4),  ADC_SCALE_BATT_I_A,
                                          (int16_t)((rect->batt_i_pos_off + rect->batt_i_neg_off) / 2));
        g_adc_shadow.ibatt_A += 0.1f * (ibatt_raw - g_adc_shadow.ibatt_A);
    }
    {
        float inv_v_scale = g_inv.inv_v_fullscale_V / (float)ADC_MIDSCALE_CNT;
        g_adc_shadow.vinv_u_V     = BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER5),  inv_v_scale,        inv->inv_v_u_off);
        g_adc_shadow.vinv_v_V     = BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER5),  inv_v_scale,        inv->inv_v_v_off);
        g_adc_shadow.vinv_w_V     = BipolarFromRaw(ADC_RawC(ADC_SOC_NUMBER5),  inv_v_scale,        inv->inv_v_w_off);
    }
    {
        uint16_t raw_a7 = ADC_RawA(ADC_SOC_NUMBER7);
        int16_t inv_i_u_off = inv->inv_i_u_off;
        /* UPS_Inv_P65x negates these bridge-current ADC channels.  This new
         * inverter hardware has the opposite transducer polarity, so keep
         * the ADC conversion positive here.  The downstream reference
         * modulator retains its original `mod_cmd - g_invc * i_bridge`
         * damping equation. */
        /* Live scale from the Modbus-settable transducer full-scale (default
         * matches the old fixed ADC_SCALE_INV_BRIDGE_A constant), so this
         * stays consistent with CMPSS_SetOcThreshold()'s threshold calc. */
        float inv_bridge_scale = g_inv.bridge_curr_fullscale_A / (float)ADC_MIDSCALE_CNT;
        g_adc_shadow.ibridge_inv_u_A =
            BipolarFromRaw(raw_a7, inv_bridge_scale, inv_i_u_off);
        uint16_t raw_b7 = ADC_RawB(ADC_SOC_NUMBER7);
        int16_t inv_i_v_off = inv->inv_i_v_off;
        g_adc_shadow.ibridge_inv_v_A =
            BipolarFromRaw(raw_b7, inv_bridge_scale, inv_i_v_off);
        uint16_t raw_c7 = ADC_RawC(ADC_SOC_NUMBER7);
        int16_t inv_i_w_off = inv->inv_i_w_off;
        g_adc_shadow.ibridge_inv_w_A =
            BipolarFromRaw(raw_c7, inv_bridge_scale, inv_i_w_off);
    }
    {
        /* RESTORED (2026-12-05): reverted the 2026-12-05 negation. This
         * board's current transducer is opposite to UPS_Rect_P65x's own
         * convention, so keep the ADC conversion positive here instead of
         * negating -- matches the inverter bridge current's polarity. */
        /* Live scale from the Modbus-settable transducer full-scale (default
         * matches the old fixed ADC_SCALE_RECT_BRIDGE_A constant), so this
         * stays consistent with CMPSS_SetOcThreshold()'s threshold calc. */
        float rect_bridge_scale = g_rect.bridge_curr_fullscale_A / (float)ADC_MIDSCALE_CNT;
        uint16_t raw_a8 = ADC_RawA(ADC_SOC_NUMBER8);
        int16_t rect_i_r_off = rect->rect_bridge_i_r_off;
        g_adc_shadow.ibridge_rect_r_A =
            BipolarFromRaw(raw_a8, rect_bridge_scale, rect_i_r_off);
        uint16_t raw_b8 = ADC_RawB(ADC_SOC_NUMBER8);
        int16_t rect_i_y_off = rect->rect_bridge_i_y_off;
        g_adc_shadow.ibridge_rect_y_A =
            BipolarFromRaw(raw_b8, rect_bridge_scale, rect_i_y_off);
        uint16_t raw_c8 = ADC_RawC(ADC_SOC_NUMBER8);
        int16_t rect_i_b_off = rect->rect_bridge_i_b_off;
        g_adc_shadow.ibridge_rect_b_A =
            BipolarFromRaw(raw_c8, rect_bridge_scale, rect_i_b_off);
    }
    {
        float input_v_scale = g_rect.input_v_fullscale_V / (float)ADC_MIDSCALE_CNT;
        g_adc_shadow.vin_r_V      = BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER9),  input_v_scale,      rect->input_v_r_off);
        g_adc_shadow.vin_y_V      = BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER9),  input_v_scale,      rect->input_v_y_off);
        g_adc_shadow.vin_b_V      = BipolarFromRaw(ADC_RawC(ADC_SOC_NUMBER9),  input_v_scale,      rect->input_v_b_off);
    }
    {
        /* Light EMA filter on vdc_pos_V/vdc_neg_V/vbatt_V/ibatt_A below --
         * matches ref (UPS_Rect_P65x isr.h) exactly: EMAVG_MACRO(in, out,
         * 0.9) is out = (out-in)*0.9 + in, algebraically identical to
         * out += 0.1*(in-out) used here. Ref's own downstream consumers
         * (Volts/Amps conversion, check_rec_trip()'s Batt_OV/Batt_Low_Trip)
         * read the FILTERED value exclusively, never the raw one -- same
         * pattern followed here: g_adc_shadow.vdc_pos_V/vdc_neg_V/vbatt_V/
         * ibatt_A themselves become the filtered values, with no separate
         * raw copy kept, so every consumer (control loops, CPU2 metering
         * relay) gets ref's same light smoothing for free. */
        float dc_v_scale = g_rect.dc_v_fullscale_V / (float)ADC_FULLSCALE_CNT;
        uint16_t raw_a10 = ADC_RawA(ADC_SOC_NUMBER10);
        int16_t dc_v_pos_off = rect->dc_v_pos_off;
        float vdc_pos_raw = UnipolarFromRaw(raw_a10, dc_v_scale, dc_v_pos_off);
        g_adc_shadow.vdc_pos_V += 0.1f * (vdc_pos_raw - g_adc_shadow.vdc_pos_V);
        uint16_t raw_b10 = ADC_RawB(ADC_SOC_NUMBER10);
        int16_t dc_v_neg_off = rect->dc_v_neg_off;
        float vdc_neg_raw = UnipolarFromRaw(raw_b10, dc_v_scale, dc_v_neg_off);
        g_adc_shadow.vdc_neg_V += 0.1f * (vdc_neg_raw - g_adc_shadow.vdc_neg_V);
    }
    g_adc_shadow.vdc_total_V      = g_adc_shadow.vdc_pos_V + g_adc_shadow.vdc_neg_V;
    g_adc_shadow.vdc_midpoint_V   = g_adc_shadow.vdc_pos_V - g_adc_shadow.vdc_neg_V;
    {
        float vbatt_raw = UnipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER11), g_bb.batt_v_fullscale_V / (float)ADC_FULLSCALE_CNT, rect->batt_v_pos_off);
        g_adc_shadow.vbatt_V += 0.1f * (vbatt_raw - g_adc_shadow.vbatt_V);
    }
    g_adc_shadow.ibridge_dcbal_A  = ((float)ADC_RawA(ADC_SOC_NUMBER14) - (float)ADC_MIDSCALE_CNT) * ADC_SCALE_DCBAL_I_A;
    /* Live scale from the Modbus-settable transducer full-scale (default
     * matches the old fixed ADC_SCALE_BB_BRIDGE_A constant), so this stays
     * consistent with CMPSS_SetOcThreshold()'s threshold calc. */
    g_adc_shadow.ibridge_bb_A     = BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER4),
                                        g_bb.bridge_curr_fullscale_A / (float)ADC_MIDSCALE_CNT,
                                        rect->boost1_bridge_i_off);
    g_adc_shadow.temp_mux_V       = (float)ADC_RawB(ADC_SOC_NUMBER11) * ADC_SCALE_TEMP_MUX_V;
    g_adc_shadow.raw_vdc_pos_cnt  = ADC_RawA(ADC_SOC_NUMBER10);
    ADC_AdvanceVbypVoutMux();
}

void ADC_AutoOffsetService(void)
{
    if(s_auto_offset_mode == AUTO_OFFSET_MODE_NONE)
    {
        if((Cpu2ToCpu1Data.inv_auto_offset_req != 0U) &&
           (Cpu2ToCpu1Data.rect_auto_offset_req != 0U))
        {
            if(AutoOffsetCaptureSafe() != 0U) { AutoOffset_Start(AUTO_OFFSET_MODE_ALL); }
            else                              { AutoOffset_Abort(); }
        }
        else if(Cpu2ToCpu1Data.inv_auto_offset_req != 0U)
        {
            if(AutoOffsetCaptureSafe() != 0U) { AutoOffset_Start(AUTO_OFFSET_MODE_INV); }
            else                              { AutoOffset_Abort(); }
        }
        else if(Cpu2ToCpu1Data.rect_auto_offset_req != 0U)
        {
            if(AutoOffsetCaptureSafe() != 0U) { AutoOffset_Start(AUTO_OFFSET_MODE_RECT); }
            else                              { AutoOffset_Abort(); }
        }
        return;
    }

    if(((s_auto_offset_mode == AUTO_OFFSET_MODE_INV)  && (Cpu2ToCpu1Data.inv_auto_offset_req == 0U)) ||
       ((s_auto_offset_mode == AUTO_OFFSET_MODE_RECT) && (Cpu2ToCpu1Data.rect_auto_offset_req == 0U)) ||
       ((s_auto_offset_mode == AUTO_OFFSET_MODE_ALL) &&
        ((Cpu2ToCpu1Data.inv_auto_offset_req == 0U) || (Cpu2ToCpu1Data.rect_auto_offset_req == 0U))) ||
       (AutoOffsetCaptureSafe() == 0U))
    {
        AutoOffset_Abort();
        return;
    }

    AutoOffset_AccumulateSample();
    if(s_auto_offset_accum.sample_count < AUTO_OFFSET_AVG_SAMPLES)
    {
        return;
    }

    if(s_auto_offset_mode == AUTO_OFFSET_MODE_INV)
    {
        AutoOffset_FinishInv();
    }
    else if(s_auto_offset_mode == AUTO_OFFSET_MODE_ALL)
    {
        AutoOffset_FinishInv();
        AutoOffset_FinishRect();
    }
    else
    {
        AutoOffset_FinishRect();
    }

    s_auto_offset_mode = AUTO_OFFSET_MODE_NONE;
    memset(&s_auto_offset_accum, 0, sizeof(s_auto_offset_accum));
    Cpu1ToCpu2Data.auto_offset_busy = 0U;
    Cpu1ToCpu2Data.auto_offset_error = 0U;
}
