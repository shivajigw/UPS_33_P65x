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
 * CMPSS hardware OC trip:
 *   CMPSS-2:  ADCB8  Rectifier Bridge Y (CMPSS-2 COMPA)
 *   CMPSS-4:  ADCA14 DC Balance Bridge  (CMPSS-4 COMPA)
 *   CMPSS-5:  ADCB4  Buck/Boost Bridge  (CMPSS-5 COMPA)
 *   CMPSS-7:  ADCB7  Inverter Bridge V  (CMPSS-7 COMPA)
 *   CMPSS-8:  ADCA8  Rectifier Bridge R (CMPSS-8 COMPA)
 *             ADCA10 DC Bus Positive OV  (CMPSS-8 COMPB)
 *   CMPSS-9:  ADCA7  Inverter Bridge U  (CMPSS-9 COMPA)
 *   CMPSS-10: ADCC8  Rectifier Bridge B (CMPSS-10 COMPA)
 *   CMPSS-11: ADCC7  Inverter Bridge W  (CMPSS-11 COMPA)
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

typedef enum
{
    AUTO_OFFSET_MODE_NONE = 0U,
    AUTO_OFFSET_MODE_INV  = 1U,
    AUTO_OFFSET_MODE_RECT = 2U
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

static uint16_t AutoOffsetCaptureSafe(void)
{
    if(g_inv.enabled || g_rect.enabled || g_bb.enabled || g_dcbal.enabled)
    {
        return 0U;
    }
    if(g_adc_shadow.vdc_total_V > 50.0f)
    {
        return 0U;
    }
    if(g_adc_shadow.vbatt_V > 50.0f || g_adc_shadow.vbatt_V < -50.0f)
    {
        return 0U;
    }
    if(g_adc_shadow.ibatt_A > 5.0f || g_adc_shadow.ibatt_A < -5.0f)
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

    a->sum_delta_u       += ADC_RawA(ADC_SOC_NUMBER0);
    a->sum_delta_v       += ADC_RawB(ADC_SOC_NUMBER0);
    a->sum_delta_w       += ADC_RawC(ADC_SOC_NUMBER0);
    a->sum_vout_u        += ADC_RawA(ADC_SOC_NUMBER1);
    a->sum_vout_v        += ADC_RawB(ADC_SOC_NUMBER1);
    a->sum_vout_w        += ADC_RawC(ADC_SOC_NUMBER1);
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
    a->sum_vbypass_r     += ADC_RawA(ADC_SOC_NUMBER6);
    a->sum_vbypass_y     += ADC_RawB(ADC_SOC_NUMBER6);
    a->sum_vbypass_b     += ADC_RawC(ADC_SOC_NUMBER6);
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
    a->sample_count++;
}

static void AutoOffset_FinishInv(void)
{
    MbInvOffCal_t *dst = (MbInvOffCal_t *)&Cpu1ToCpu2Data.inv_auto_offset_result;

    dst->out_v_u_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vout_u, ADC_SCALE_OUTPUT_V_V);
    dst->out_v_v_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vout_v, ADC_SCALE_OUTPUT_V_V);
    dst->out_v_w_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vout_w, ADC_SCALE_OUTPUT_V_V);
    dst->out_i_u_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_iout_u, ADC_SCALE_OUTPUT_I_A);
    dst->out_i_v_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_iout_v, ADC_SCALE_OUTPUT_I_A);
    dst->out_i_w_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_iout_w, ADC_SCALE_OUTPUT_I_A);
    dst->inv_v_u_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vinv_u, ADC_SCALE_INV_V_V);
    dst->inv_v_v_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vinv_v, ADC_SCALE_INV_V_V);
    dst->inv_v_w_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vinv_w, ADC_SCALE_INV_V_V);
    dst->inv_i_u_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_inv_u, ADC_SCALE_INV_BRIDGE_A);
    dst->inv_i_v_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_inv_v, ADC_SCALE_INV_BRIDGE_A);
    dst->inv_i_w_off    = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_inv_w, ADC_SCALE_INV_BRIDGE_A);
    dst->bypass_v_r_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vbypass_r, ADC_SCALE_BYPASS_V_V);
    dst->bypass_v_y_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vbypass_y, ADC_SCALE_BYPASS_V_V);
    dst->bypass_v_b_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vbypass_b, ADC_SCALE_BYPASS_V_V);
    dst->dc_v_pos_off   = AutoOffsetFromUnipolarRaw(s_auto_offset_accum.sum_vdc_pos, ADC_SCALE_DCBUS_POS_V);
    dst->dc_v_neg_off   = AutoOffsetFromUnipolarRaw(s_auto_offset_accum.sum_vdc_neg, ADC_SCALE_DCBUS_NEG_V);
    dst->bypass_i_r_off = 0;
    dst->bypass_i_y_off = 0;
    dst->bypass_i_b_off = 0;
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
    dst->input_v_r_off       = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vin_r, ADC_SCALE_INPUT_V_V);
    dst->input_v_y_off       = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vin_y, ADC_SCALE_INPUT_V_V);
    dst->input_v_b_off       = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_vin_b, ADC_SCALE_INPUT_V_V);
    dst->batt_i_pos_off      = batt_i_off;
    dst->batt_i_neg_off      = batt_i_off;
    dst->batt_v_pos_off      = AutoOffsetFromUnipolarRaw(s_auto_offset_accum.sum_vbatt, ADC_SCALE_BATT_V_V);
    dst->batt_v_neg_off      = 0;
    dst->dc_v_pos_off        = AutoOffsetFromUnipolarRaw(s_auto_offset_accum.sum_vdc_pos, ADC_SCALE_DCBUS_POS_V);
    dst->dc_v_neg_off        = AutoOffsetFromUnipolarRaw(s_auto_offset_accum.sum_vdc_neg, ADC_SCALE_DCBUS_NEG_V);
    dst->rect_bridge_i_r_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_rect_r, ADC_SCALE_RECT_BRIDGE_A);
    dst->rect_bridge_i_y_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_rect_y, ADC_SCALE_RECT_BRIDGE_A);
    dst->rect_bridge_i_b_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_rect_b, ADC_SCALE_RECT_BRIDGE_A);
    dst->boost1_bridge_i_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_bb, ADC_SCALE_BB_BRIDGE_A);
    dst->boost2_bridge_i_off = AutoOffsetFromBipolarRaw(s_auto_offset_accum.sum_ibridge_bb, ADC_SCALE_BB_BRIDGE_A);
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
 * ADC_Setup()
 * Configure ADCA, ADCB, ADCC: power up, set resolution, assign SOCs, enable
 * interrupts.  All SOCs are software-triggered initially; EPWM1 SOCA trigger
 * is connected in pwm_setup.c after PWM is configured.
 *===========================================================================*/
void ADC_Setup(void)
{
    ADC_EnableAnalogSensePins();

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
    /* ADCA SOC1:  ADCA1  pin 42 – Total Output Voltage U Phase              */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER1,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN1, 14U);
    /* ADCA SOC2:  ADCA2  pin 41 – Output Current U Phase                   */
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
    /* ADCA SOC6:  ADCA6  pin 57 – Bypass Voltage R Phase                   */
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

    /* ADCA INT1: triggers after SOC0 completes → fires CLA Task1            */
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
    /* ADCB SOC1:  ADCB1  pin 47 – Total Output Voltage V Phase             */
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER1,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN1, 14U);
    /* ADCB SOC2:  ADCB2  pin 48 – Output Current V Phase                  */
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
    /* ADCB SOC6:  ADCB6  pin 55 – Bypass Voltage Y Phase                  */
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

    /* ADCB INT2: status flag polled by TempMux_ScanStep() (not PIE-routed).
     * Fires when SOC11 conversion completes; cleared by TempMux_ScanStep().  */
    ADC_setInterruptSource(ADCB_BASE, ADC_INT_NUMBER2, ADC_SOC_NUMBER11);
    ADC_enableInterrupt(ADCB_BASE, ADC_INT_NUMBER2);
    ADC_enableContinuousMode(ADCB_BASE, ADC_INT_NUMBER2);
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
    /* ADCC SOC1:  ADCC1  pin 23 – Total Output Voltage W Phase             */
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER1,  ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN1, 14U);
    /* ADCC SOC2:  ADCC2  pin 31 – Output Current W Phase                  */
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
    /* ADCC SOC6:  ADCC6  pin 27 – Bypass Voltage B Phase                  */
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
 * CMPSS_Setup()
 * Configure CMPSS modules for hardware overcurrent and DC OV trip.
 * Each CMPSS has a high comparator (COMPA) and low comparator (COMPB).
 * COMPA output → ePWM trip zone (CBC mode) → forces PWM outputs to safe state.
 *
 * Trip polarity: CMPSS output high when input > threshold (OC condition).
 * DAC threshold set from software via COMPDACCTL register.
 *===========================================================================*/
void CMPSS_Setup(void)
{
    uint16_t thresh;

    /* -----------------------------------------------------------------------
     * CMPSS-2: ADCB8 – Rectifier Bridge Y Phase OC
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS2_BASE);
    CMPSS_configHighComparator(CMPSS2_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);  /* Trip when signal > DAC    */
    thresh = CMPSS_OcThreshCnt(RECT_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                RECT_BRIDGE_CURR_FULLSCALE_A);  /* 90% FS    */
    CMPSS_setDACValueHigh(CMPSS2_BASE, thresh);
    CMPSS_configOutputsHigh(CMPSS2_BASE, CMPSS_TRIP_EPWM_DCAH);
    CMPSS_configLatchOnPWMSYNC(CMPSS2_BASE, true, false);
    CMPSS_enableBlanking(CMPSS2_BASE, true);     /* Blank during switching   */

    /* -----------------------------------------------------------------------
     * CMPSS-4: ADCA14 – DC Balance Bridge OC
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS4_BASE);
    CMPSS_configHighComparator(CMPSS4_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
    thresh = CMPSS_OcThreshCnt(DCBAL_CURR_FULLSCALE_A * 0.85f,
                                DCBAL_CURR_FULLSCALE_A);
    CMPSS_setDACValueHigh(CMPSS4_BASE, thresh);
    CMPSS_configOutputsHigh(CMPSS4_BASE, CMPSS_TRIP_EPWM_DCAH);
    CMPSS_configLatchOnPWMSYNC(CMPSS4_BASE, true, false);
    CMPSS_enableBlanking(CMPSS4_BASE, true);

    /* -----------------------------------------------------------------------
     * CMPSS-5: ADCB4 – Buck/Boost Bridge OC
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS5_BASE);
    CMPSS_configHighComparator(CMPSS5_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
    thresh = CMPSS_OcThreshCnt(BB_BRIDGE_CURR_FULLSCALE_A * 0.8f,
                                BB_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueHigh(CMPSS5_BASE, thresh);
    CMPSS_configOutputsHigh(CMPSS5_BASE, CMPSS_TRIP_EPWM_DCAH);
    CMPSS_configLatchOnPWMSYNC(CMPSS5_BASE, true, false);
    CMPSS_enableBlanking(CMPSS5_BASE, true);

    /* -----------------------------------------------------------------------
     * CMPSS-7: ADCB7 – Inverter Bridge V Phase OC
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS7_BASE);
    CMPSS_configHighComparator(CMPSS7_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
    thresh = CMPSS_OcThreshCnt(INV_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                INV_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueHigh(CMPSS7_BASE, thresh);
    CMPSS_configOutputsHigh(CMPSS7_BASE, CMPSS_TRIP_EPWM_DCAH);
    CMPSS_configLatchOnPWMSYNC(CMPSS7_BASE, true, false);
    CMPSS_enableBlanking(CMPSS7_BASE, true);

    /* -----------------------------------------------------------------------
     * CMPSS-8: ADCA8 – Rectifier Bridge R Phase OC  (COMPA)
     *          ADCA10 – DC Bus Positive OV           (COMPB)
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS8_BASE);
    /* COMPA: Rectifier R bridge OC */
    CMPSS_configHighComparator(CMPSS8_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
    thresh = CMPSS_OcThreshCnt(RECT_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                RECT_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueHigh(CMPSS8_BASE, thresh);
    CMPSS_configOutputsHigh(CMPSS8_BASE, CMPSS_TRIP_EPWM_DCAH);
    CMPSS_configLatchOnPWMSYNC(CMPSS8_BASE, true, false);
    CMPSS_enableBlanking(CMPSS8_BASE, true);

    /* COMPB: DC Bus positive-rail capacitor OV (ADCA10, 0=0V, 4095=1260V)
     * Per-cap threshold = OVERVOLT_DC_FAST_V / DCBUS_POS_FULLSCALE_V × 4095
     * = 450 / 1260 × 4095 ≈ 1464 counts.
     * Note: negative rail (ADCB10) has no dedicated CMPSS instance on this
     * device; it is covered by the CLA Task1 software check (ADCBRESULT10).   */
    CMPSS_configLowComparator(CMPSS8_BASE,
        CMPSS_INSRC_DAC);                        /* Not inverted – trip high  */
    uint16_t ov_thresh = (uint16_t)
        ((OVERVOLT_DC_FAST_V / (float)DCBUS_POS_FULLSCALE_V) * (float)ADC_FULLSCALE_CNT);
    CMPSS_setDACValueLow(CMPSS8_BASE, ov_thresh);
    CMPSS_configOutputsLow(CMPSS8_BASE, CMPSS_TRIP_EPWM_DCAL);
    CMPSS_configLatchOnPWMSYNC(CMPSS8_BASE, false, true);

    /* -----------------------------------------------------------------------
     * CMPSS-9: ADCA7 – Inverter Bridge U Phase OC
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS9_BASE);
    CMPSS_configHighComparator(CMPSS9_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
    thresh = CMPSS_OcThreshCnt(INV_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                INV_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueHigh(CMPSS9_BASE, thresh);
    CMPSS_configOutputsHigh(CMPSS9_BASE, CMPSS_TRIP_EPWM_DCAH);
    CMPSS_configLatchOnPWMSYNC(CMPSS9_BASE, true, false);
    CMPSS_enableBlanking(CMPSS9_BASE, true);

    /* -----------------------------------------------------------------------
     * CMPSS-10: ADCC8 – Rectifier Bridge B Phase OC
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS10_BASE);
    CMPSS_configHighComparator(CMPSS10_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
    thresh = CMPSS_OcThreshCnt(RECT_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                RECT_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueHigh(CMPSS10_BASE, thresh);
    CMPSS_configOutputsHigh(CMPSS10_BASE, CMPSS_TRIP_EPWM_DCAH);
    CMPSS_configLatchOnPWMSYNC(CMPSS10_BASE, true, false);
    CMPSS_enableBlanking(CMPSS10_BASE, true);

    /* -----------------------------------------------------------------------
     * CMPSS-11: ADCC7 – Inverter Bridge W Phase OC
     * ----------------------------------------------------------------------- */
    CMPSS_enableModule(CMPSS11_BASE);
    CMPSS_configHighComparator(CMPSS11_BASE,
        CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
    thresh = CMPSS_OcThreshCnt(INV_BRIDGE_CURR_FULLSCALE_A * 0.9f,
                                INV_BRIDGE_CURR_FULLSCALE_A);
    CMPSS_setDACValueHigh(CMPSS11_BASE, thresh);
    CMPSS_configOutputsHigh(CMPSS11_BASE, CMPSS_TRIP_EPWM_DCAH);
    CMPSS_configLatchOnPWMSYNC(CMPSS11_BASE, true, false);
    CMPSS_enableBlanking(CMPSS11_BASE, true);
}

void ADC_UpdateShadowFromResults(void)
{
    const volatile MbInvOffCal_t  *inv  = &Cpu2ToCpu1Data.inv_off_cal;
    const volatile MbRectAdcCal_t *rect = &Cpu2ToCpu1Data.rect_adc_cal;

    g_adc_shadow.delta_i_u_A      = BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER0),  ADC_SCALE_DELTA_I_A,      inv->delta_i_u_off);
    g_adc_shadow.delta_i_v_A      = BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER0),  ADC_SCALE_DELTA_I_A,      inv->delta_i_v_off);
    g_adc_shadow.delta_i_w_A      = BipolarFromRaw(ADC_RawC(ADC_SOC_NUMBER0),  ADC_SCALE_DELTA_I_A,      inv->delta_i_w_off);
    g_adc_shadow.vout_u_V         = BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER1),  ADC_SCALE_OUTPUT_V_V,     inv->out_v_u_off);
    g_adc_shadow.vout_v_V         = BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER1),  ADC_SCALE_OUTPUT_V_V,     inv->out_v_v_off);
    g_adc_shadow.vout_w_V         = BipolarFromRaw(ADC_RawC(ADC_SOC_NUMBER1),  ADC_SCALE_OUTPUT_V_V,     inv->out_v_w_off);
    g_adc_shadow.iout_u_A         = BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER2),  ADC_SCALE_OUTPUT_I_A,     inv->out_i_u_off);
    g_adc_shadow.iout_v_A         = BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER2),  ADC_SCALE_OUTPUT_I_A,     inv->out_i_v_off);
    g_adc_shadow.iout_w_A         = BipolarFromRaw(ADC_RawC(ADC_SOC_NUMBER2),  ADC_SCALE_OUTPUT_I_A,     inv->out_i_w_off);
    g_adc_shadow.iin_r_A          = BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER3),  ADC_SCALE_INPUT_I_A,      rect->input_i_r_off);
    g_adc_shadow.iin_y_A          = BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER3),  ADC_SCALE_INPUT_I_A,      rect->input_i_y_off);
    g_adc_shadow.iin_b_A          = BipolarFromRaw(ADC_RawC(ADC_SOC_NUMBER3),  ADC_SCALE_INPUT_I_A,      rect->input_i_b_off);
    g_adc_shadow.ibatt_A          = BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER4),  ADC_SCALE_BATT_I_A,
                                                   (int16_t)((rect->batt_i_pos_off + rect->batt_i_neg_off) / 2));
    g_adc_shadow.vinv_u_V         = BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER5),  ADC_SCALE_INV_V_V,        inv->inv_v_u_off);
    g_adc_shadow.vinv_v_V         = BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER5),  ADC_SCALE_INV_V_V,        inv->inv_v_v_off);
    g_adc_shadow.vinv_w_V         = BipolarFromRaw(ADC_RawC(ADC_SOC_NUMBER5),  ADC_SCALE_INV_V_V,        inv->inv_v_w_off);
    g_adc_shadow.vbypass_r_V      = BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER6),  ADC_SCALE_BYPASS_V_V,     inv->bypass_v_r_off);
    g_adc_shadow.vbypass_y_V      = BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER6),  ADC_SCALE_BYPASS_V_V,     inv->bypass_v_y_off);
    g_adc_shadow.vbypass_b_V      = BipolarFromRaw(ADC_RawC(ADC_SOC_NUMBER6),  ADC_SCALE_BYPASS_V_V,     inv->bypass_v_b_off);
    g_adc_shadow.ibridge_inv_u_A  = BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER7),  ADC_SCALE_INV_BRIDGE_A,   inv->inv_i_u_off);
    g_adc_shadow.ibridge_inv_v_A  = BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER7),  ADC_SCALE_INV_BRIDGE_A,   inv->inv_i_v_off);
    g_adc_shadow.ibridge_inv_w_A  = BipolarFromRaw(ADC_RawC(ADC_SOC_NUMBER7),  ADC_SCALE_INV_BRIDGE_A,   inv->inv_i_w_off);
    g_adc_shadow.ibridge_rect_r_A = BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER8),  ADC_SCALE_RECT_BRIDGE_A,  rect->rect_bridge_i_r_off);
    g_adc_shadow.ibridge_rect_y_A = BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER8),  ADC_SCALE_RECT_BRIDGE_A,  rect->rect_bridge_i_y_off);
    g_adc_shadow.ibridge_rect_b_A = BipolarFromRaw(ADC_RawC(ADC_SOC_NUMBER8),  ADC_SCALE_RECT_BRIDGE_A,  rect->rect_bridge_i_b_off);
    g_adc_shadow.vin_r_V          = BipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER9),  ADC_SCALE_INPUT_V_V,      rect->input_v_r_off);
    g_adc_shadow.vin_y_V          = BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER9),  ADC_SCALE_INPUT_V_V,      rect->input_v_y_off);
    g_adc_shadow.vin_b_V          = BipolarFromRaw(ADC_RawC(ADC_SOC_NUMBER9),  ADC_SCALE_INPUT_V_V,      rect->input_v_b_off);
    g_adc_shadow.vdc_pos_V        = UnipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER10), ADC_SCALE_DCBUS_POS_V,   rect->dc_v_pos_off);
    g_adc_shadow.vdc_neg_V        = UnipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER10), ADC_SCALE_DCBUS_NEG_V,   rect->dc_v_neg_off);
    g_adc_shadow.vdc_total_V      = g_adc_shadow.vdc_pos_V + g_adc_shadow.vdc_neg_V;
    g_adc_shadow.vdc_midpoint_V   = g_adc_shadow.vdc_pos_V - g_adc_shadow.vdc_neg_V;
    g_adc_shadow.vbatt_V          = UnipolarFromRaw(ADC_RawA(ADC_SOC_NUMBER11), ADC_SCALE_BATT_V_V,      rect->batt_v_pos_off);
    g_adc_shadow.ibridge_dcbal_A  = ((float)ADC_RawA(ADC_SOC_NUMBER14) - (float)ADC_MIDSCALE_CNT) * ADC_SCALE_DCBAL_I_A;
    g_adc_shadow.ibridge_bb_A     = BipolarFromRaw(ADC_RawB(ADC_SOC_NUMBER4),  ADC_SCALE_BB_BRIDGE_A,    rect->boost1_bridge_i_off);
    g_adc_shadow.temp_mux_V       = (float)ADC_RawB(ADC_SOC_NUMBER11) * ADC_SCALE_TEMP_MUX_V;
    g_adc_shadow.spare_adcc4_V    = (float)ADC_RawC(ADC_SOC_NUMBER4) * ADC_CNT_TO_V;
    g_adc_shadow.spare_adca15_V   = (float)ADC_RawA(ADC_SOC_NUMBER15) * ADC_CNT_TO_V;
    g_adc_shadow.raw_vdc_pos_cnt  = ADC_RawA(ADC_SOC_NUMBER10);
}

void ADC_AutoOffsetService(void)
{
    if(s_auto_offset_mode == AUTO_OFFSET_MODE_NONE)
    {
        if(Cpu2ToCpu1Data.inv_auto_offset_req != 0U)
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
    else
    {
        AutoOffset_FinishRect();
    }

    s_auto_offset_mode = AUTO_OFFSET_MODE_NONE;
    memset(&s_auto_offset_accum, 0, sizeof(s_auto_offset_accum));
    Cpu1ToCpu2Data.auto_offset_busy = 0U;
    Cpu1ToCpu2Data.auto_offset_error = 0U;
}
