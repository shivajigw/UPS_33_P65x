/*******************************************************************************
 * hmi_comm.c
 * TMS320F28P650DK8  -  UPS_33_P65x  CPU2
 * HMI Modbus RTU Slave - SCIB (GPIO14 TX pin6, GPIO11 RX pin2, GPIO51 DE pin95)
 * Baud rate: 38400, 8N1
 *
 * Supported Modbus functions:
 *   FC03: Read Holding Registers   - HMI setting parameters
 *   FC04: Read Input Registers     - metering map from Input Regs tab
 *   FC05: Write Single Coil        - command coils
 *   FC06: Write Single Register    - HMI setting parameters
 *   FC10: Write Multiple Registers - HMI setting parameters
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/modbus_regs.h"
#include "../include/rtc_ds1390.h"
#include "../include/ups_metering.h"
#include "../include/ipc_shared.h"
#include <string.h>

#define HMI_BAUD                 38400UL
#define HMI_SLAVE_ADDR_DEFAULT   1U
#define HMI_SLAVE_ADDR_MIN       1U
#define HMI_SLAVE_ADDR_MAX       247U
#define HMI_MAX_ADU              256U
#define HMI_MAX_READ_REGS        125U
#define HMI_MAX_WRITE_REGS       123U
#define HMI_RX_SILENCE_TICKS     5U
#define HMI_RX_TIMEOUT_TICKS     1000U
#define HMI_TX_GUARD_TICKS       4U
#define HMI_TX_DE_HOLD_TICKS     2U

#define HMI_FC_READ_HOLD_REGS    0x03U
#define HMI_FC_READ_INPUT_REGS   0x04U
#define HMI_FC_WRITE_SINGLE_COIL 0x05U
#define HMI_FC_WRITE_SINGLE_REG  0x06U
#define HMI_FC_WRITE_MULTI_REGS  0x10U

#define HMI_EX_ILLEGAL_FUNC      0x01U
#define HMI_EX_ILLEGAL_ADDR      0x02U
#define HMI_EX_ILLEGAL_VALUE     0x03U
#define HMI_EX_SLAVE_FAILURE     0x04U

#define HMI_COIL_CMD_ON          MB_COIL_CMD_ON
#define HMI_COIL_CMD_OFF         MB_COIL_CMD_OFF
#define HMI_COIL_CMD_FAULT_RESET MB_COIL_CMD_RESET
#define HMI_COIL_CMD_COUNT       3U
#define HMI_COIL_ON_VALUE        MB_COIL_ON_VALUE
#define HMI_COIL_OFF_VALUE       MB_COIL_OFF_VALUE
#define HMI_HOLD_REG_COUNT       MB_HOLD_TOTAL_REGS

#define HMI_DC_TOTAL_DISPLAY_MAX_V   1800.0f
#define HMI_DC_RAIL_DISPLAY_MAX_V    900.0f
#define HMI_BATT_DISPLAY_MAX_V       700.0f


/* Set CPU2_HMI_MONITOR_TEST_BITS_ENABLE to 1 only for UPS Monitor/HMI checks.
 * These values override the CPU1 fault/status input registers exported by HMI. */
#define CPU2_HMI_MONITOR_TEST_BITS_ENABLE   0U
#define CPU2_HMI_MONITOR_TEST_STATUS_FLAGS  (CPU1_STATUS_INV_RUNNING | \
                                             CPU1_STATUS_RECT_RUNNING | \
                                             CPU1_STATUS_BB_RUNNING | \
                                             CPU1_STATUS_BYPASS_SYNC | \
                                             CPU1_STATUS_GRID_LOCKED | \
                                             CPU1_STATUS_DC_BUS_OK | \
                                             CPU1_STATUS_INV_OL_ALARM | \
                                             CPU1_STATUS_BYP_UV | \
                                             CPU1_STATUS_OUT_OV)
#define CPU2_HMI_MONITOR_TEST_FAULT_FLAGS   (CPU1_FAULT_INV_OC | \
                                             CPU1_FAULT_DSAT_INV_U | \
                                             CPU1_FAULT_OUT_UV | \
                                             CPU1_FAULT_INV_OL | \
                                             CPU1_FAULT_RECT_CUR_IMBAL)

#define HMI_RS485_GPIO_BIT       (1UL << (51U - 32U))

static inline void HMI_TxEnable(void)
{
    HWREG(GPIODATA_BASE + GPIO_O_GPBSET) = HMI_RS485_GPIO_BIT;
}

static inline void HMI_RxEnable(void)
{
    HWREG(GPIODATA_BASE + GPIO_O_GPBCLEAR) = HMI_RS485_GPIO_BIT;
}

#pragma DATA_SECTION(s_hmi_tx_buf, ".hmi_buf")
static uint8_t s_hmi_tx_buf[HMI_MAX_ADU];

#pragma DATA_SECTION(s_hmi_rx_buf, ".hmi_buf")
static uint8_t s_hmi_rx_buf[HMI_MAX_ADU];

static uint16_t s_hmi_rx_len;
static uint16_t s_hmi_tx_len;
static uint16_t s_hmi_tx_ptr;
static volatile uint16_t s_hmi_frame_ready;
static volatile uint16_t s_hmi_tx_active;
static volatile uint16_t s_hmi_tx_shift_wait;
static uint16_t s_hmi_rx_silence;
static uint16_t s_hmi_rx_timeout;
static uint16_t s_hmi_tx_guard_ticks;
static uint16_t s_hmi_tx_de_hold_ticks;
static uint16_t s_hmi_input_regs[MB_METER_TOTAL_REGS];
static uint16_t s_hmi_cmd_coils[HMI_COIL_CMD_COUNT];
static uint8_t  s_req_slave_addr;

volatile uint32_t g_hmi_rx_frame_count;
volatile uint32_t g_hmi_rx_byte_count;
volatile uint32_t g_hmi_crc_error_count;
volatile uint32_t g_hmi_sci_error_count;
volatile uint32_t g_hmi_rx_extra_count;
volatile uint32_t g_hmi_addr_miss_count;
volatile uint32_t g_hmi_fc03_count;
volatile uint32_t g_hmi_fc04_count;
volatile uint16_t g_hmi_last_fc;
volatile uint16_t g_hmi_last_reg_addr;
volatile uint16_t g_hmi_last_reg_count;

extern MeteringData_t    g_meter;
extern SequencerState_t  g_seq_state;
extern RectSeqCtrl_t     g_rectseq;
extern StaticSwitchCtrl_t g_stsw;
extern volatile uint32_t g_cpu2_fault_flags;
extern volatile uint16_t g_cpu2_util_pct10;
extern volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;
extern volatile uint16_t g_pending_cmd;

extern void PublishCpu2ParamsFromModbus(void);
extern void Cpu2_OnHoldingRegsWritten(uint16_t start_reg, uint16_t count);
extern void Seq_SetStartCmd(void);
extern void Seq_SetStopCmd(void);
extern void Seq_SetBypassCmd(void);
extern void Seq_SetResetCmd(void);
extern uint16_t FRAM_ReadParamReg(uint16_t reg_addr);
extern uint16_t FRAM_ReadParamRange(uint16_t start_reg, uint16_t count,
                                    uint16_t *values);
extern uint16_t FRAM_WriteParamRange(uint16_t start_reg, uint16_t count);
extern uint16_t FRAM_SaveRunCommandState(uint16_t run_on);
extern uint16_t FRAM_LoadRunCommandState(void);

static uint16_t HMI_CRC16(const uint8_t *buf, uint16_t len);
static uint16_t HMI_IsValidSlaveAddr(uint16_t addr);
static uint8_t HMI_GetSlaveAddr(void);
static uint16_t HMI_IsAcceptedSlave(uint8_t addr);
static uint16_t HMI_CanonicalRegAddr(uint16_t addr);
static uint16_t HMI_IsRtcRange(uint16_t start_reg, uint16_t count);
static uint16_t HMI_IsHoldingRange(uint16_t start_reg, uint16_t count);
static void HMI_ProcessFrame(void);
static void HMI_SendResponse(uint16_t len);
static void HMI_SendException(uint8_t func, uint8_t exc);
static void HMI_FC03_ReadHolding(void);
static void HMI_FC04_ReadInput(void);
static void HMI_FC05_WriteSingleCoil(void);
static void HMI_FC06_WriteSingle(void);
static void HMI_FC10_WriteMultiple(void);
static void HMI_UpdateInputRegs(void);
void HMI_Task(void);
static uint16_t HMI_ToU16Scaled_U(float value, float scale);
static uint16_t HMI_ToU16_0p1_U(float value);
static uint16_t HMI_ToU16_0p1_U_Max(float value, float max_value);
static uint16_t HMI_ToS16Scaled(float value, float scale);
static uint16_t HMI_CommitRangeToFram(uint16_t start_reg, uint16_t count);
static void HMI_RestoreRangeFromFram(uint16_t start_reg, uint16_t count);
static uint16_t HMI_IsSeqCommandCoil(uint16_t coil_addr);
static uint16_t HMI_ApplySeqCommandCoil(uint16_t coil_addr, uint16_t value);
static uint16_t HMI_CRC16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i, b;

    for(i = 0U; i < len; i++)
    {
        crc ^= (uint16_t)buf[i];
        for(b = 0U; b < 8U; b++)
        {
            if((crc & 0x0001U) != 0U) { crc = (crc >> 1U) ^ 0xA001U; }
            else                      { crc >>= 1U; }
        }
    }

    return crc;
}

static uint16_t HMI_IsValidSlaveAddr(uint16_t addr)
{
    return ((addr >= HMI_SLAVE_ADDR_MIN) && (addr <= HMI_SLAVE_ADDR_MAX)) ? 1U : 0U;
}

static uint8_t HMI_GetSlaveAddr(void)
{
    uint16_t addr = g_mb_inv_nominal.modbus_id;

    if(HMI_IsValidSlaveAddr(addr) == 0U)
    {
        addr = HMI_SLAVE_ADDR_DEFAULT;
    }

    return (uint8_t)addr;
}

static uint16_t HMI_IsAcceptedSlave(uint8_t addr)
{
    if((addr == HMI_GetSlaveAddr()) || (addr == HMI_SLAVE_ADDR_DEFAULT))
    {
        return 1U;
    }

    return (addr == 0U) ? 1U : 0U;
}

static uint16_t HMI_CanonicalRegAddr(uint16_t addr)
{
    return addr;
}

static uint16_t HMI_IsRtcRange(uint16_t start_reg, uint16_t count)
{
    uint32_t end_reg = (uint32_t)start_reg + (uint32_t)count;

    return ((count != 0U) &&
            ((uint32_t)start_reg >= (uint32_t)MB_RTC_BASE) &&
            (end_reg <= ((uint32_t)MB_RTC_BASE + (uint32_t)MB_RTC_REG_COUNT))) ? 1U : 0U;
}

static uint16_t HMI_IsHoldingRange(uint16_t start_reg, uint16_t count)
{
    return ((((uint32_t)start_reg + (uint32_t)count) <= (uint32_t)MB_TOTAL_REGS) ||
            (HMI_IsRtcRange(start_reg, count) != 0U)) ? 1U : 0U;
}

static uint16_t HMI_ToU16Scaled_U(float value, float scale)
{
    float scaled;

    if(!(value > 0.0f))
    {
        return 0U;
    }

    scaled = value * scale;
    if(scaled > 65535.0f)
    {
        return 65535U;
    }

    return (uint16_t)scaled;
}

static uint16_t HMI_ToU16_0p1_U(float value)
{
    return HMI_ToU16Scaled_U(value, 10.0f);
}

static uint16_t HMI_ToU16_0p1_U_Max(float value, float max_value)
{
    if(value < 0.0f)
    {
        return 0U;
    }
    if(value > max_value)
    {
        value = max_value;
    }

    return HMI_ToU16_0p1_U(value);
}

static uint16_t HMI_ToS16Scaled(float value, float scale)
{
    float scaled = value * scale;

    if(scaled > 32767.0f)
    {
        return 32767U;
    }
    if(scaled < -32768.0f)
    {
        return 0x8000U;
    }

    return (uint16_t)((int16_t)scaled);
}

static uint16_t HMI_CommitRangeToFram(uint16_t start_reg, uint16_t count)
{
    uint32_t end_reg;

    if(start_reg >= MB_PARAM_REGS)
    {
        return 1U;  /* Entire range is reserved compatibility space. */
    }

    end_reg = (uint32_t)start_reg + (uint32_t)count;
    if(end_reg > (uint32_t)MB_PARAM_REGS)
    {
        count = (uint16_t)(MB_PARAM_REGS - start_reg);
    }

    return (FRAM_WriteParamRange(start_reg, count) != 0U) ? 1U : 0U;
}

static void HMI_RestoreRangeFromFram(uint16_t start_reg, uint16_t count)
{
    uint16_t i;

    for(i = 0U; i < count; i++)
    {
        uint16_t addr = start_reg + i;
        uint16_t canonical_addr = HMI_CanonicalRegAddr(addr);
        uint16_t *ptr = MB_RegPtr(canonical_addr);
        if(ptr)
        {
            *ptr = FRAM_ReadParamReg(canonical_addr);
        }
    }
}

static uint16_t HMI_IsSeqCommandCoil(uint16_t coil_addr)
{
    return ((coil_addr >= HMI_COIL_CMD_ON) &&
            (coil_addr <= HMI_COIL_CMD_FAULT_RESET)) ? 1U : 0U;
}

static uint16_t HMI_ApplySeqCommandCoil(uint16_t coil_addr, uint16_t value)
{
    uint16_t coil_state = (value == HMI_COIL_ON_VALUE) ? 1U : 0U;
    uint16_t coil_index = (uint16_t)(coil_addr - HMI_COIL_CMD_ON);
    s_hmi_cmd_coils[coil_index] = coil_state;

    if(value == HMI_COIL_OFF_VALUE)
    {
        return 1U;
    }

    if(coil_addr == HMI_COIL_CMD_ON)
    {
        /* Do not start if the ON request cannot be made persistent. */
        if(FRAM_SaveRunCommandState(1U) == 0U)
        {
            s_hmi_cmd_coils[coil_index] = 0U;
            return 0U;
        }
        s_hmi_cmd_coils[HMI_COIL_CMD_OFF - HMI_COIL_CMD_ON] = 0U;
        Seq_SetStartCmd();
    }
    else if(coil_addr == HMI_COIL_CMD_OFF)
    {
        uint16_t saved;

        /* Stopping is fail-safe and must not depend on FRAM availability. */
        s_hmi_cmd_coils[HMI_COIL_CMD_ON - HMI_COIL_CMD_ON] = 0U;
        Seq_SetStopCmd();
        saved = FRAM_SaveRunCommandState(0U);
        return saved;
    }
    else if(coil_addr == HMI_COIL_CMD_FAULT_RESET)
    {
        Seq_SetResetCmd();
    }

    return 1U;
}
void HMI_Init(void)
{
    SCI_setConfig(SCIB_BASE, LSPCLK_HZ, HMI_BAUD,
                  SCI_CONFIG_WLEN_8 | SCI_CONFIG_STOP_ONE | SCI_CONFIG_PAR_NONE);
    SCI_enableFIFO(SCIB_BASE);
    SCI_setFIFOInterruptLevel(SCIB_BASE, SCI_FIFO_TX0, SCI_FIFO_RX1);
    SCI_resetRxFIFO(SCIB_BASE);
    SCI_resetTxFIFO(SCIB_BASE);
    SCI_resetChannels(SCIB_BASE);
    SCI_enableModule(SCIB_BASE);

    HMI_RxEnable();

    s_hmi_rx_len = 0U;
    s_hmi_tx_len = 0U;
    s_hmi_tx_ptr = 0U;
    s_hmi_frame_ready = 0U;
    s_hmi_tx_active = 0U;
    s_hmi_tx_shift_wait = 0U;
    s_hmi_rx_silence = 0U;
    s_hmi_rx_timeout = 0U;
    s_hmi_tx_guard_ticks = 0U;
    s_hmi_tx_de_hold_ticks = 0U;
    memset(s_hmi_input_regs, 0, sizeof(s_hmi_input_regs));
    memset(s_hmi_cmd_coils, 0, sizeof(s_hmi_cmd_coils));
    if(FRAM_LoadRunCommandState() != 0U)
    {
        s_hmi_cmd_coils[HMI_COIL_CMD_ON - HMI_COIL_CMD_ON] = 1U;
    }
    else
    {
        s_hmi_cmd_coils[HMI_COIL_CMD_OFF - HMI_COIL_CMD_ON] = 1U;
    }
    g_hmi_rx_frame_count = 0UL;
    g_hmi_rx_byte_count = 0UL;
    g_hmi_crc_error_count = 0UL;
    g_hmi_sci_error_count = 0UL;
    g_hmi_rx_extra_count = 0UL;
    g_hmi_addr_miss_count = 0UL;
    g_hmi_fc03_count = 0UL;
    g_hmi_fc04_count = 0UL;
    g_hmi_last_fc = 0U;
    g_hmi_last_reg_addr = 0U;
    g_hmi_last_reg_count = 0U;
}

static void HMI_SendResponse(uint16_t len)
{
    uint16_t crc = HMI_CRC16(s_hmi_tx_buf, len);

    s_hmi_tx_buf[len]      = (uint8_t)(crc & 0xFFU);
    s_hmi_tx_buf[len + 1U] = (uint8_t)(crc >> 8U);

    s_hmi_tx_len = (uint16_t)(len + 2U);
    s_hmi_tx_ptr = 0U;
    s_hmi_tx_active = 1U;

    HMI_TxEnable();
}

static void HMI_SendException(uint8_t func, uint8_t exc)
{
    if(s_req_slave_addr == 0U)
    {
        return;
    }

    s_hmi_tx_buf[0] = s_req_slave_addr;
    s_hmi_tx_buf[1] = (uint8_t)(func | 0x80U);
    s_hmi_tx_buf[2] = exc;
    HMI_SendResponse(3U);
}

static void HMI_UpdateInputRegs(void)
{
    MbMeterRegs_t *m = (MbMeterRegs_t *)s_hmi_input_regs;
    uint16_t pwm_enable = 0U;
    uint32_t cpu1_fault_flags;
    uint32_t cpu1_status_flags;
    uint16_t ch;

    memset(s_hmi_input_regs, 0, sizeof(s_hmi_input_regs));

    if(Cpu1ToCpu2Data.pwm_inv_enabled)   { pwm_enable |= 0x0001U; }
    if(Cpu1ToCpu2Data.pwm_rect_enabled)  { pwm_enable |= 0x0002U; }
    if(Cpu1ToCpu2Data.pwm_bb_enabled)    { pwm_enable |= 0x0004U; }
    if(Cpu1ToCpu2Data.pwm_dcbal_enabled) { pwm_enable |= 0x0008U; }

#if CPU2_HMI_MONITOR_TEST_BITS_ENABLE
    cpu1_fault_flags  = CPU2_HMI_MONITOR_TEST_FAULT_FLAGS;
    cpu1_status_flags = CPU2_HMI_MONITOR_TEST_STATUS_FLAGS;
#else
    cpu1_fault_flags  = Cpu1ToCpu2Data.fault_flags;
    cpu1_status_flags = Cpu1ToCpu2Data.status_flags;
#endif

    m->seq_state      = (uint16_t)g_seq_state;
    m->cpu1_fault_lo  = (uint16_t)(cpu1_fault_flags & 0xFFFFUL);
    m->cpu1_fault_hi  = (uint16_t)(cpu1_fault_flags >> 16U);
    m->cpu2_fault_lo  = (uint16_t)(g_cpu2_fault_flags & 0xFFFFUL);
    m->vout_u_rms     = (uint16_t)(g_meter.vout_u_rms_V * 10.0f);
    m->vout_v_rms     = (uint16_t)(g_meter.vout_v_rms_V * 10.0f);
    m->vout_w_rms     = (uint16_t)(g_meter.vout_w_rms_V * 10.0f);
    m->iout_u_rms     = (uint16_t)(g_meter.iout_u_rms_A * 10.0f);
    m->iout_v_rms     = (uint16_t)(g_meter.iout_v_rms_A * 10.0f);
    m->iout_w_rms     = (uint16_t)(g_meter.iout_w_rms_A * 10.0f);
    m->vin_r_rms      = (uint16_t)(g_meter.vin_r_rms_V * 10.0f);
    m->vin_y_rms      = (uint16_t)(g_meter.vin_y_rms_V * 10.0f);
    m->vin_b_rms      = (uint16_t)(g_meter.vin_b_rms_V * 10.0f);
    m->vdc_total      = HMI_ToU16_0p1_U_Max(g_meter.vdc_total_V, HMI_DC_TOTAL_DISPLAY_MAX_V);
    m->vbatt          = HMI_ToU16_0p1_U_Max(g_meter.vbatt_V, HMI_BATT_DISPLAY_MAX_V);
    m->ibatt          = HMI_ToS16Scaled(g_meter.ibatt_A, 10.0f);
    m->ibridge_bb     = HMI_ToS16Scaled(g_meter.ibridge_bb_A, 10.0f);
    m->batt_soc_pct   = (uint16_t)(g_meter.batt_soc_pct * 10.0f);
    /* Signed: active power direction matters (import/export, forward/
     * regen) -- same reasoning as batt_power_kW below; the unsigned _U
     * helper clamped any non-positive value to 0. */
    m->pout_total_kW  = HMI_ToS16Scaled(g_meter.pout_total_kW, 100.0f);
    m->sout_total_kVA = HMI_ToU16Scaled_U(g_meter.sout_total_kVA, 100.0f);
    m->pout_pf        = HMI_ToU16Scaled_U(g_meter.pout_pf, 1000.0f);
    m->pout_load_pct  = HMI_ToU16Scaled_U(g_meter.pout_load_pct, 10.0f);
    m->input_freq_hz  = HMI_ToU16Scaled_U(g_meter.grid_freq_hz, 100.0f);
    m->temp_max       = (uint16_t)(g_meter.temp_max_c * 10.0f);
    m->temp_max_ch    = g_meter.temp_max_ch;
    m->cpu1_status_lo = (uint16_t)(cpu1_status_flags & 0xFFFFUL);
    m->cpu1_status_hi = (uint16_t)(cpu1_status_flags >> 16U);
    m->pwm_enable     = pwm_enable;
    m->vout_avg_rms   = (uint16_t)(g_meter.vout_avg_rms_V * 10.0f);
    m->vout_unbal_pct = (uint16_t)(g_meter.vout_unbal_pct * 10.0f);
    m->vin_avg_rms    = (uint16_t)(g_meter.vin_avg_rms_V * 10.0f);
    m->vbypass_r_rms  = (uint16_t)(g_meter.vbypass_r_rms_V * 10.0f);
    m->vbypass_y_rms  = (uint16_t)(g_meter.vbypass_y_rms_V * 10.0f);
    m->vbypass_b_rms  = (uint16_t)(g_meter.vbypass_b_rms_V * 10.0f);
    m->vdc_pos        = HMI_ToU16_0p1_U_Max(g_meter.vdc_pos_V, HMI_DC_RAIL_DISPLAY_MAX_V);
    m->vdc_neg        = HMI_ToU16_0p1_U_Max(g_meter.vdc_neg_V, HMI_DC_RAIL_DISPLAY_MAX_V);
    m->batt_power_kW  = HMI_ToS16Scaled(g_meter.batt_power_kW, 100.0f);
    m->iout_avg_rms   = (uint16_t)(g_meter.iout_avg_rms_A * 10.0f);
    m->iin_r_rms      = (uint16_t)(g_meter.iin_r_rms_A * 10.0f);
    m->iin_y_rms      = (uint16_t)(g_meter.iin_y_rms_A * 10.0f);
    m->iin_b_rms      = (uint16_t)(g_meter.iin_b_rms_A * 10.0f);
    m->pout_u_kW      = HMI_ToS16Scaled(g_meter.pout_u_kW, 100.0f);
    m->pout_v_kW      = HMI_ToS16Scaled(g_meter.pout_v_kW, 100.0f);
    m->pout_w_kW      = HMI_ToS16Scaled(g_meter.pout_w_kW, 100.0f);
    m->qout_total_kVAR = HMI_ToU16Scaled_U(g_meter.qout_total_kVAR, 100.0f);
    m->pin_total_kW   = HMI_ToS16Scaled(g_meter.pin_total_kW, 100.0f);
    m->efficiency_pct = HMI_ToU16Scaled_U(g_meter.efficiency_pct, 10.0f);
    m->output_freq_hz = HMI_ToU16Scaled_U(g_meter.output_freq_hz, 100.0f);
    m->bypass_freq_hz = HMI_ToU16Scaled_U(g_meter.bypass_freq_hz, 100.0f);

    for(ch = 0U; ch < 16U; ch++)
    {
        m->temp_ch[ch] = HMI_ToU16Scaled_U(g_meter.temp_c[ch], 10.0f);
    }

    /* Legacy HMI read window ends at register 64. Mirror the extended
     * winding-OT bits here; the full word remains at registers 80/81. */
    m->winding_ot_faults  = (uint16_t)(Cpu1ToCpu2Data.fault_flags_ext &
                                       (CPU1_FAULT2_WOUND_OT_BB |
                                        CPU1_FAULT2_WOUND_OT_INV |
                                        CPU1_FAULT2_WOUND_OT_DCBAL));
    m->ibypass_r_rms      = HMI_ToU16_0p1_U(g_meter.ibypass_r_rms_A);
    m->ibypass_y_rms      = HMI_ToU16_0p1_U(g_meter.ibypass_y_rms_A);
    m->ibypass_b_rms      = HMI_ToU16_0p1_U(g_meter.ibypass_b_rms_A);
    m->vinv_u_rms         = HMI_ToU16_0p1_U(g_meter.vinv_u_rms_V);
    m->vinv_v_rms         = HMI_ToU16_0p1_U(g_meter.vinv_v_rms_V);
    m->vinv_w_rms         = HMI_ToU16_0p1_U(g_meter.vinv_w_rms_V);
    m->ibridge_inv_u_rms  = HMI_ToU16_0p1_U(g_meter.ibridge_inv_u_rms_A);
    m->ibridge_inv_v_rms  = HMI_ToU16_0p1_U(g_meter.ibridge_inv_v_rms_A);
    m->ibridge_inv_w_rms  = HMI_ToU16_0p1_U(g_meter.ibridge_inv_w_rms_A);
    m->ibridge_rect_r_rms = HMI_ToU16_0p1_U(g_meter.ibridge_rect_r_rms_A);
    m->ibridge_rect_y_rms = HMI_ToU16_0p1_U(g_meter.ibridge_rect_y_rms_A);
    m->ibridge_rect_b_rms = HMI_ToU16_0p1_U(g_meter.ibridge_rect_b_rms_A);
    m->cpu1_utilization   = Cpu1ToCpu2Data.cpu1_isr_util_pct10;
    m->cpu2_utilization   = g_cpu2_util_pct10;
    m->cla_utilization    = Cpu1ToCpu2Data.cla_util_pct10;
    m->cpu1_fault_lo2     = (uint16_t)(Cpu1ToCpu2Data.fault_flags_ext & 0xFFFFUL);
    m->cpu1_fault_hi2     = (uint16_t)(Cpu1ToCpu2Data.fault_flags_ext >> 16U);

    m->vin_ry_vll_rms  = HMI_ToU16_0p1_U(g_meter.vin_ry_vll_rms_V);
    m->vin_yb_vll_rms  = HMI_ToU16_0p1_U(g_meter.vin_yb_vll_rms_V);
    m->vin_br_vll_rms  = HMI_ToU16_0p1_U(g_meter.vin_br_vll_rms_V);
    m->vout_uv_vll_rms = HMI_ToU16_0p1_U(g_meter.vout_uv_vll_rms_V);
    m->vout_vw_vll_rms = HMI_ToU16_0p1_U(g_meter.vout_vw_vll_rms_V);
    m->vout_wu_vll_rms = HMI_ToU16_0p1_U(g_meter.vout_wu_vll_rms_V);

    m->pin_r_kW  = HMI_ToS16Scaled(g_meter.pin_r_kW, 100.0f);
    m->pin_y_kW  = HMI_ToS16Scaled(g_meter.pin_y_kW, 100.0f);
    m->pin_b_kW  = HMI_ToS16Scaled(g_meter.pin_b_kW, 100.0f);
    m->pin_r_pf  = HMI_ToU16Scaled_U(g_meter.pin_r_pf, 1000.0f);
    m->pin_y_pf  = HMI_ToU16Scaled_U(g_meter.pin_y_pf, 1000.0f);
    m->pin_b_pf  = HMI_ToU16Scaled_U(g_meter.pin_b_pf, 1000.0f);
    m->pout_u_pf = HMI_ToU16Scaled_U(g_meter.pout_u_pf, 1000.0f);
    m->pout_v_pf = HMI_ToU16Scaled_U(g_meter.pout_v_pf, 1000.0f);
    m->pout_w_pf = HMI_ToU16Scaled_U(g_meter.pout_w_pf, 1000.0f);
    m->bb_debug_flags    = Cpu1ToCpu2Data.bb_debug_flags;
    m->bb_epwm15_cmpa    = Cpu1ToCpu2Data.bb_epwm15_cmpa;
    m->bb_epwm15_tzflg   = Cpu1ToCpu2Data.bb_epwm15_tzflg;
    m->bb_gpio38_level   = Cpu1ToCpu2Data.bb_gpio38_level;
    m->cpu1_fw_marker    = Cpu1ToCpu2Data.cpu1_fw_marker;

    {
        uint32_t seq_time = Seq_GetStateTimeMs();
        uint32_t trip_reasons = Cpu1ToCpu2Data.trip_reason_flags |
                                Seq_GetTripReasonFlags();
        uint16_t rect_flags = 0U;
        uint16_t stsw_flags = 0U;

        if(g_rectseq.enable_req != 0U)              { rect_flags |= 0x0001U; }
        if(g_rectseq.ss_con_cmd != 0U)              { rect_flags |= 0x0002U; }
        if(g_rectseq.main_con_cmd != 0U)            { rect_flags |= 0x0004U; }
        if(g_rectseq.prechg_ok != 0U)               { rect_flags |= 0x0008U; }
        if(g_rectseq.auto_retry != 0U)              { rect_flags |= 0x0010U; }
        if(g_rectseq.precharge_fail_latched != 0U)  { rect_flags |= 0x0020U; }
        if(g_stsw.transfer_ok != 0U)                { stsw_flags |= 0x0001U; }
        if(g_stsw.gpio_cmd != 0U)                   { stsw_flags |= 0x0002U; }
        if(g_stsw.output_cmd != 0U)                 { stsw_flags |= 0x0004U; }
        if(g_stsw.bypass_cmd != 0U)                 { stsw_flags |= 0x0008U; }
        if(g_stsw.bypass_held != 0U)                { stsw_flags |= 0x0010U; }
        if(g_stsw.track_enable != 0U)               { stsw_flags |= 0x0020U; }

        m->system_operating_mode = Seq_GetSystemOperatingMode();
        m->configured_mode       = Seq_GetConfiguredMode();
        m->configured_mode_flags = Seq_GetConfiguredModeFlags();
        m->seq_previous_state    = (uint16_t)Seq_GetPreviousState();
        m->seq_state_time_lo     = (uint16_t)(seq_time & 0xFFFFUL);
        m->seq_state_time_hi     = (uint16_t)(seq_time >> 16U);
        m->rect_seq_state        = (uint16_t)g_rectseq.state;
        m->rect_timer_lo         = (uint16_t)(g_rectseq.timer_ms & 0xFFFFUL);
        m->rect_timer_hi         = (uint16_t)(g_rectseq.timer_ms >> 16U);
        m->rect_grid_ok_lo       = (uint16_t)(g_rectseq.grid_ok_ms & 0xFFFFUL);
        m->rect_grid_ok_hi       = (uint16_t)(g_rectseq.grid_ok_ms >> 16U);
        m->rect_seq_flags        = rect_flags;
        m->stsw_state            = (uint16_t)g_stsw.state;
        m->bypass_state          = (uint16_t)g_stsw.bypass_state;
        m->bypass_hold_reason    = (uint16_t)g_stsw.hold_reason;
        m->stsw_flags            = stsw_flags;
        m->stsw_sync_error       = (int16_t)HMI_ToS16Scaled(g_stsw.sync_error_V, 10.0f);
        m->transfer_count_ms     = g_stsw.transfer_count_ms;
        m->retransfer_count_ms   = g_stsw.retransfer_count_ms;
        m->overlap_ms            = g_stsw.overlap_ms;
        m->wait_bus_count_ms     = g_stsw.wait_bus_count_ms;
        m->bb_mode               = Cpu1ToCpu2Data.bb_mode;
        m->bb_hw_state           = Cpu1ToCpu2Data.bb_hw_state;
        m->bb_charge_phase       = Cpu1ToCpu2Data.bb_charge_phase;
        m->protection_state      = Cpu1ToCpu2Data.protection_state;
        m->parallel_sync_state   = Cpu1ToCpu2Data.parallel_sync_state;
        m->parallel_sync_flags   = Cpu1ToCpu2Data.parallel_sync_flags;
        m->cpu2_fault_hi         = (uint16_t)(g_cpu2_fault_flags >> 16U);
        m->cpu1_status_lo2       = (uint16_t)(Cpu1ToCpu2Data.status_flags_ext & 0xFFFFUL);
        m->cpu1_status_hi2       = (uint16_t)(Cpu1ToCpu2Data.status_flags_ext >> 16U);
        m->rect_qualifier_flags  =
            ((Cpu1ToCpu2Data.rect_input_ok != 0U) ? 0x0001U : 0U) |
            ((Cpu1ToCpu2Data.rect_sync_ok != 0U)  ? 0x0002U : 0U);
        m->seq_transition_reason = Seq_GetLastTransitionReason();
        m->trip_reason_lo        = (uint16_t)(trip_reasons & 0xFFFFUL);
        m->trip_reason_hi        = (uint16_t)(trip_reasons >> 16U);
        m->cbc_inv_count         = Cpu1ToCpu2Data.cbc_inv_count;
        m->cbc_rect_count        = Cpu1ToCpu2Data.cbc_rect_count;
        m->cbc_bb_count          = Cpu1ToCpu2Data.cbc_bb_count;
    }
}

static void HMI_FC03_ReadHolding(void)
{
    uint16_t reg_addr = ((uint16_t)s_hmi_rx_buf[2] << 8U) | s_hmi_rx_buf[3];
    uint16_t reg_cnt  = ((uint16_t)s_hmi_rx_buf[4] << 8U) | s_hmi_rx_buf[5];
    uint16_t fram_values[HMI_MAX_READ_REGS];
    uint16_t use_fram_burst = 0U;
    uint16_t tx_len;
    uint16_t i;

    g_hmi_fc03_count++;
    g_hmi_last_fc = HMI_FC_READ_HOLD_REGS;
    g_hmi_last_reg_addr = reg_addr;
    g_hmi_last_reg_count = reg_cnt;

    if((reg_cnt == 0U) || (reg_cnt > HMI_MAX_READ_REGS) ||
       (HMI_IsHoldingRange(reg_addr, reg_cnt) == 0U))
    {
        HMI_SendException(HMI_FC_READ_HOLD_REGS, HMI_EX_ILLEGAL_ADDR);
        return;
    }

    if((HMI_IsRtcRange(reg_addr, reg_cnt) == 0U) &&
       (((uint32_t)reg_addr + (uint32_t)reg_cnt) <= (uint32_t)MB_PARAM_REGS))
    {
        uint32_t end_reg = (uint32_t)reg_addr + (uint32_t)reg_cnt;

        if(!((reg_addr <= 11U) && (end_reg > 11U)))
        {
            if(FRAM_ReadParamRange(HMI_CanonicalRegAddr(reg_addr), reg_cnt,
                                   fram_values) == 0U)
            {
                HMI_SendException(HMI_FC_READ_HOLD_REGS, HMI_EX_SLAVE_FAILURE);
                return;
            }
            use_fram_burst = 1U;
        }
    }

    s_hmi_tx_buf[0] = s_req_slave_addr;
    s_hmi_tx_buf[1] = HMI_FC_READ_HOLD_REGS;
    s_hmi_tx_buf[2] = (uint8_t)(reg_cnt * 2U);
    tx_len = 3U;

    for(i = 0U; i < reg_cnt; i++)
    {
        uint16_t addr = reg_addr + i;
        uint16_t canonical_addr = HMI_CanonicalRegAddr(addr);
        uint16_t *ptr = MB_RegPtr(canonical_addr);
        uint16_t val;

        if(HMI_IsRtcRange(addr, 1U) != 0U)
        {
            if(MB_RTC_ReadRegister(addr, &val) == 0U)
            {
                val = 0U;
            }
        }
        else
        {
            val = ptr ? ((use_fram_burst != 0U) ? fram_values[i]
                                                   : FRAM_ReadParamReg(canonical_addr))
                      : 0U;
        }

        s_hmi_tx_buf[tx_len++] = (uint8_t)(val >> 8U);
        s_hmi_tx_buf[tx_len++] = (uint8_t)(val & 0xFFU);
    }

    HMI_SendResponse(tx_len);
}

static void HMI_FC04_ReadInput(void)
{
    uint16_t reg_addr = ((uint16_t)s_hmi_rx_buf[2] << 8U) | s_hmi_rx_buf[3];
    uint16_t reg_cnt  = ((uint16_t)s_hmi_rx_buf[4] << 8U) | s_hmi_rx_buf[5];
    uint16_t tx_len;
    uint16_t i;

    g_hmi_fc04_count++;
    g_hmi_last_fc = HMI_FC_READ_INPUT_REGS;
    g_hmi_last_reg_addr = reg_addr;
    g_hmi_last_reg_count = reg_cnt;

    if((reg_cnt == 0U) || (reg_cnt > HMI_MAX_READ_REGS) ||
       ((uint32_t)reg_addr + (uint32_t)reg_cnt > (uint32_t)MB_METER_TOTAL_REGS))
    {
        HMI_SendException(HMI_FC_READ_INPUT_REGS, HMI_EX_ILLEGAL_ADDR);
        return;
    }

    HMI_UpdateInputRegs();

    s_hmi_tx_buf[0] = s_req_slave_addr;
    s_hmi_tx_buf[1] = HMI_FC_READ_INPUT_REGS;
    s_hmi_tx_buf[2] = (uint8_t)(reg_cnt * 2U);
    tx_len = 3U;

    for(i = 0U; i < reg_cnt; i++)
    {
        uint16_t val = s_hmi_input_regs[reg_addr + i];
        s_hmi_tx_buf[tx_len++] = (uint8_t)(val >> 8U);
        s_hmi_tx_buf[tx_len++] = (uint8_t)(val & 0xFFU);
    }

    HMI_SendResponse(tx_len);
}

static void HMI_FC05_WriteSingleCoil(void)
{
    uint16_t coil_addr = ((uint16_t)s_hmi_rx_buf[2] << 8U) | s_hmi_rx_buf[3];
    uint16_t val       = ((uint16_t)s_hmi_rx_buf[4] << 8U) | s_hmi_rx_buf[5];

    if(HMI_IsSeqCommandCoil(coil_addr) == 0U)
    {
        HMI_SendException(HMI_FC_WRITE_SINGLE_COIL, HMI_EX_ILLEGAL_ADDR);
        return;
    }

    if((val != HMI_COIL_ON_VALUE) && (val != HMI_COIL_OFF_VALUE))
    {
        HMI_SendException(HMI_FC_WRITE_SINGLE_COIL, HMI_EX_ILLEGAL_VALUE);
        return;
    }

    if(HMI_ApplySeqCommandCoil(coil_addr, val) == 0U)
    {
        HMI_SendException(HMI_FC_WRITE_SINGLE_COIL, HMI_EX_SLAVE_FAILURE);
        return;
    }
    if(val == HMI_COIL_ON_VALUE)
    {
        g_pending_cmd = 1U;
    }

    if(s_req_slave_addr != 0U)
    {
        memcpy(s_hmi_tx_buf, s_hmi_rx_buf, 6U);
        HMI_SendResponse(6U);
    }
}

static void HMI_FC06_WriteSingle(void)
{
    uint16_t reg_addr = ((uint16_t)s_hmi_rx_buf[2] << 8U) | s_hmi_rx_buf[3];
    uint16_t val      = ((uint16_t)s_hmi_rx_buf[4] << 8U) | s_hmi_rx_buf[5];
    uint16_t *ptr;

    if(HMI_IsHoldingRange(reg_addr, 1U) == 0U)
    {
        HMI_SendException(HMI_FC_WRITE_SINGLE_REG, HMI_EX_ILLEGAL_ADDR);
        return;
    }

    if(HMI_IsRtcRange(reg_addr, 1U) != 0U)
    {
        if(MB_RTC_WriteRegisters(reg_addr, 1U, &val) == 0U)
        {
            HMI_SendException(HMI_FC_WRITE_SINGLE_REG, HMI_EX_SLAVE_FAILURE);
            return;
        }

        if(s_req_slave_addr != 0U)
        {
            memcpy(s_hmi_tx_buf, s_hmi_rx_buf, 6U);
            HMI_SendResponse(6U);
        }
        return;
    }

    ptr = MB_RegPtr(HMI_CanonicalRegAddr(reg_addr));
    if(ptr == NULL)
    {
        /* Reserved address: accept the request and ignore the value. */
        if(s_req_slave_addr != 0U)
        {
            memcpy(s_hmi_tx_buf, s_hmi_rx_buf, 6U);
            HMI_SendResponse(6U);
        }
        return;
    }

    *ptr = val;

    if(HMI_CommitRangeToFram(HMI_CanonicalRegAddr(reg_addr), 1U) == 0U)
    {
        HMI_RestoreRangeFromFram(reg_addr, 1U);
        PublishCpu2ParamsFromModbus();
        IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);
        HMI_SendException(HMI_FC_WRITE_SINGLE_REG, HMI_EX_SLAVE_FAILURE);
        return;
    }

    PublishCpu2ParamsFromModbus();
    IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);
    Cpu2_OnHoldingRegsWritten(reg_addr, 1U);
    g_pending_cmd = 1U;

    if(s_req_slave_addr != 0U)
    {
        memcpy(s_hmi_tx_buf, s_hmi_rx_buf, 6U);
        HMI_SendResponse(6U);
    }
}

static void HMI_FC10_WriteMultiple(void)
{
    uint16_t reg_addr = ((uint16_t)s_hmi_rx_buf[2] << 8U) | s_hmi_rx_buf[3];
    uint16_t reg_cnt  = ((uint16_t)s_hmi_rx_buf[4] << 8U) | s_hmi_rx_buf[5];
    uint16_t byte_cnt;
    uint16_t i;

    if((reg_cnt == 0U) || (reg_cnt > HMI_MAX_WRITE_REGS) ||
       (HMI_IsHoldingRange(reg_addr, reg_cnt) == 0U))
    {
        HMI_SendException(HMI_FC_WRITE_MULTI_REGS, HMI_EX_ILLEGAL_ADDR);
        return;
    }

    if(s_hmi_rx_len < 9U)
    {
        HMI_SendException(HMI_FC_WRITE_MULTI_REGS, HMI_EX_ILLEGAL_VALUE);
        return;
    }

    byte_cnt = s_hmi_rx_buf[6];
    if((byte_cnt != (uint16_t)(reg_cnt * 2U)) ||
       (s_hmi_rx_len != (uint16_t)(9U + byte_cnt)))
    {
        HMI_SendException(HMI_FC_WRITE_MULTI_REGS, HMI_EX_ILLEGAL_VALUE);
        return;
    }

    if(HMI_IsRtcRange(reg_addr, reg_cnt) != 0U)
    {
        uint16_t values[MB_RTC_REG_COUNT];

        for(i = 0U; i < reg_cnt; i++)
        {
            uint16_t idx = 7U + (uint16_t)(i * 2U);
            values[i] = ((uint16_t)s_hmi_rx_buf[idx] << 8U) |
                         (uint16_t)s_hmi_rx_buf[idx + 1U];
        }

        if(MB_RTC_WriteRegisters(reg_addr, reg_cnt, values) == 0U)
        {
            HMI_SendException(HMI_FC_WRITE_MULTI_REGS, HMI_EX_SLAVE_FAILURE);
            return;
        }

        if(s_req_slave_addr != 0U)
        {
            s_hmi_tx_buf[0] = s_req_slave_addr;
            s_hmi_tx_buf[1] = HMI_FC_WRITE_MULTI_REGS;
            s_hmi_tx_buf[2] = (uint8_t)(reg_addr >> 8U);
            s_hmi_tx_buf[3] = (uint8_t)(reg_addr & 0xFFU);
            s_hmi_tx_buf[4] = (uint8_t)(reg_cnt >> 8U);
            s_hmi_tx_buf[5] = (uint8_t)(reg_cnt & 0xFFU);
            HMI_SendResponse(6U);
        }
        return;
    }

    for(i = 0U; i < reg_cnt; i++)
    {
        uint16_t idx  = 7U + (uint16_t)(i * 2U);
        uint16_t addr = reg_addr + i;
        uint16_t val  = ((uint16_t)s_hmi_rx_buf[idx] << 8U) | s_hmi_rx_buf[idx + 1U];
        uint16_t *ptr = MB_RegPtr(HMI_CanonicalRegAddr(addr));

        if(ptr != NULL)
        {
            *ptr = val;
        }
    }

    if(HMI_CommitRangeToFram(HMI_CanonicalRegAddr(reg_addr), reg_cnt) == 0U)
    {
        HMI_RestoreRangeFromFram(reg_addr, reg_cnt);
        PublishCpu2ParamsFromModbus();
        IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);
        HMI_SendException(HMI_FC_WRITE_MULTI_REGS, HMI_EX_SLAVE_FAILURE);
        return;
    }

    PublishCpu2ParamsFromModbus();
    IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);
    Cpu2_OnHoldingRegsWritten(reg_addr, reg_cnt);
    g_pending_cmd = 1U;

    if(s_req_slave_addr != 0U)
    {
        s_hmi_tx_buf[0] = s_req_slave_addr;
        s_hmi_tx_buf[1] = HMI_FC_WRITE_MULTI_REGS;
        s_hmi_tx_buf[2] = (uint8_t)(reg_addr >> 8U);
        s_hmi_tx_buf[3] = (uint8_t)(reg_addr & 0xFFU);
        s_hmi_tx_buf[4] = (uint8_t)(reg_cnt >> 8U);
        s_hmi_tx_buf[5] = (uint8_t)(reg_cnt & 0xFFU);
        HMI_SendResponse(6U);
    }
}

static void HMI_ProcessFrame(void)
{
    uint8_t fc;
    fc = s_hmi_rx_buf[1];

    if((s_req_slave_addr == 0U) &&
       ((fc == HMI_FC_READ_HOLD_REGS) || (fc == HMI_FC_READ_INPUT_REGS)))
    {
        return;
    }

    switch(fc)
    {
        case HMI_FC_READ_HOLD_REGS:   HMI_FC03_ReadHolding();   break;
        case HMI_FC_READ_INPUT_REGS:  HMI_FC04_ReadInput();     break;
        case HMI_FC_WRITE_SINGLE_COIL:HMI_FC05_WriteSingleCoil();break;
        case HMI_FC_WRITE_SINGLE_REG: HMI_FC06_WriteSingle();   break;
        case HMI_FC_WRITE_MULTI_REGS: HMI_FC10_WriteMultiple(); break;
        default:
            HMI_SendException(fc, HMI_EX_ILLEGAL_FUNC);
            break;
    }
}

void HMI_Comm_10ms(const MeteringData_t *m, SequencerState_t state)
{
    (void)m;
    (void)state;

    if(s_hmi_tx_shift_wait != 0U)
    {
        if(SCI_isTransmitterBusy(SCIB_BASE))
        {
            return;
        }
        if(s_hmi_tx_de_hold_ticks > 0U)
        {
            s_hmi_tx_de_hold_ticks--;
            return;
        }
        HMI_RxEnable();
        s_hmi_tx_shift_wait = 0U;
        s_hmi_tx_guard_ticks = HMI_TX_GUARD_TICKS;
        return;
    }

    if(s_hmi_tx_guard_ticks > 0U)
    {
        SCI_resetRxFIFO(SCIB_BASE);
        SCI_clearInterruptStatus(SCIB_BASE, SCI_INT_RXFF);
        s_hmi_rx_len = 0U;
        s_hmi_rx_silence = 0U;
        s_hmi_rx_timeout = 0U;
        s_hmi_tx_guard_ticks--;
        return;
    }

    if(s_hmi_tx_active != 0U)
    {
        return;
    }

    if(s_hmi_frame_ready != 0U)
    {
        return;
    }

    if(s_hmi_rx_len > 0U)
    {
        if(++s_hmi_rx_timeout >= HMI_RX_TIMEOUT_TICKS)
        {
            SCI_resetRxFIFO(SCIB_BASE);
            SCI_clearInterruptStatus(SCIB_BASE, SCI_INT_RXFF);
            s_hmi_rx_len = 0U;
            s_hmi_rx_silence = 0U;
            s_hmi_rx_timeout = 0U;
            return;
        }
    }
    else
    {
        s_hmi_rx_timeout = 0U;
    }

    while(SCI_getRxFIFOStatus(SCIB_BASE) != SCI_FIFO_RX0)
    {
        uint16_t rxst = SCI_getRxStatus(SCIB_BASE);
        uint16_t rxbyte = SCI_readCharNonBlocking(SCIB_BASE);

        if((rxst & SCI_RXSTATUS_ERROR) != 0U)
        {
            g_hmi_sci_error_count++;
            SCI_performSoftwareReset(SCIB_BASE);
            SCI_resetRxFIFO(SCIB_BASE);
            SCI_resetTxFIFO(SCIB_BASE);
            SCI_resetChannels(SCIB_BASE);
            SCI_enableModule(SCIB_BASE);
            HMI_RxEnable();
            s_hmi_rx_len = 0U;
            s_hmi_rx_silence = 0U;
            s_hmi_rx_timeout = 0U;
            return;
        }

        if(s_hmi_rx_len < HMI_MAX_ADU)
        {
            s_hmi_rx_buf[s_hmi_rx_len++] = (uint8_t)(rxbyte & 0xFFU);
            g_hmi_rx_byte_count++;
            s_hmi_rx_silence = 0U;
        }
        else
        {
            SCI_resetRxFIFO(SCIB_BASE);
            s_hmi_rx_len = 0U;
            s_hmi_rx_silence = 0U;
            s_hmi_rx_timeout = 0U;
            return;
        }
    }

    SCI_clearInterruptStatus(SCIB_BASE, SCI_INT_RXFF);

    if(s_hmi_rx_len > 0U)
    {
        if(++s_hmi_rx_silence >= HMI_RX_SILENCE_TICKS)
        {
            s_hmi_frame_ready = 1U;
        }
    }
}

void HMI_Task(void)
{
    if(s_hmi_tx_active != 0U)
    {
        while(s_hmi_tx_ptr < s_hmi_tx_len)
        {
            if(SCI_getTxFIFOStatus(SCIB_BASE) == SCI_FIFO_TX16)
            {
                return;
            }
            SCI_writeCharNonBlocking(SCIB_BASE, s_hmi_tx_buf[s_hmi_tx_ptr++]);
        }

        s_hmi_tx_active = 0U;
        s_hmi_tx_de_hold_ticks = HMI_TX_DE_HOLD_TICKS;
        s_hmi_tx_shift_wait = 1U;
        return;
    }

    if(s_hmi_tx_shift_wait != 0U)
    {
        return;
    }

    if(s_hmi_frame_ready != 0U)
    {
        if((s_hmi_rx_len >= 6U) && (HMI_IsAcceptedSlave(s_hmi_rx_buf[0]) != 0U))
        {
            uint16_t crc_rx   = (uint16_t)s_hmi_rx_buf[s_hmi_rx_len - 2U] |
                               ((uint16_t)s_hmi_rx_buf[s_hmi_rx_len - 1U] << 8U);
            uint16_t crc_calc = HMI_CRC16(s_hmi_rx_buf, s_hmi_rx_len - 2U);

            if(crc_rx == crc_calc)
            {
                s_req_slave_addr = s_hmi_rx_buf[0];
                g_hmi_rx_frame_count++;
                HMI_ProcessFrame();   /* may set tx_active via HMI_SendResponse */
            }
            else
            {
                g_hmi_crc_error_count++;
            }
        }
        else if(s_hmi_rx_len >= 6U)
        {
            g_hmi_addr_miss_count++;
        }

        s_hmi_rx_len = 0U;
        s_hmi_rx_silence = 0U;
        s_hmi_rx_timeout = 0U;
        s_hmi_frame_ready = 0U;
    }
}
