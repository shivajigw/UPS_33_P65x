/*******************************************************************************
 * modbus_rtu.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * Modbus RTU Slave – SCIA (GPIO12 TX pin4, GPIO13 RX pin5, GPIO53 DE pin97)
 * Baud rate: 38400 (fixed at MB_Init() call site in main_cpu2.c; 9600/19200
 * are also supported by SCI_SetupPort() below but not Modbus-settable --
 * there is no holding register or FRAM field for it today, just this
 * compile-time choice)
 * RS-485 direction: GPIO53 (1=TX, 0=RX)
 *
 * Architecture (follows AHF_P65x modbus_rtu.c pattern):
 *   MB_Init()      – one-shot init: configure SCIA, zero state
 *   MB_RxTick()    – polls/drains RX FIFO from CPU1 IPC and CPU2 Timer0 ISRs
 *   MB_TimeTick1ms()– stable CPU2 Timer0 protocol timebase, independent of PWM
 *   MB_Task()      – called from background loop; feeds TX FIFO, performs the
 *                    time-critical RS-485 turnaround, and dispatches frames
 *
 * Register map:
 * ─────────────────────────────────────────────────────────────────────────────
 * Holding Registers (FC03 read, FC06/FC10 write):
 *   0x0000–0x024E: Parameters and reserve gaps (see modbus_regs.h).
 *   0x07CD–0x07CF: Compatibility sequence command registers.
 *
 * Input Registers (FC04 read only):
 *   Live UPS metering – see MbMeterRegs_t in modbus_regs.h
 * ─────────────────────────────────────────────────────────────────────────────
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/modbus_regs.h"
#include "../include/ups_metering.h"
#include "../include/ipc_shared.h"
#include "../include/rtc_ds1390.h"
#include <string.h>

extern volatile uint16_t g_cpu2_util_pct10;
extern uint16_t g_fram_load_status;
extern uint16_t g_fram_last_magic;
extern uint16_t g_fram_last_stored_crc;
extern uint16_t g_fram_last_computed_crc;

/* Individual holding-register group globals — defined here, extern'd via modbus_regs.h.
 * No padding arrays: MB_RegPtr() handles compact group bases and reserve gaps
 * in software. */
MbIdentity_t    g_mb_identity;
MbVersion_t     g_mb_version;
MbInvNominal_t  g_mb_inv_nominal;
MbInvUser_t     g_mb_inv_user;
MbInvCal_t      g_mb_inv_cal;
MbInvOffCal_t   g_mb_inv_off_cal;
MbInvAlarm_t    g_mb_inv_alarm;
MbInvHarm_t     g_mb_inv_harm;
MbInvPid_t      g_mb_inv_pid;
MbOpMode_t      g_mb_op_mode;
MbInvExpert_t   g_mb_inv_expert;
MbRectNominal_t g_mb_rect_nominal;
MbRectUser_t    g_mb_rect_user;
MbRectCal_t     g_mb_rect_cal;
MbRectAdcCal_t  g_mb_rect_adc_cal;
MbRectAlarm_t   g_mb_rect_alarm;
MbRectHarm_t    g_mb_rect_harm;
MbRectPid_t     g_mb_rect_pid;
MbRectOpMode_t  g_mb_rect_op_mode;
MbRectExpert_t  g_mb_rect_expert;

/*============================================================================
 * MB_RegPtr() — map a Modbus holding register address to its storage location.
 *
 * Each group struct starts at its MB_BASE_* address.  Addresses in a group's
 * trailing reserve gap return NULL.  On read, NULL → 0; writes are ignored.
 *
 * C28x note: sizeof() returns word (16-bit) count; uint16_t* arithmetic is
 * word-based, so the offset arithmetic is correct without any byte/word scaling.
 *===========================================================================*/
uint16_t *MB_RegPtr(uint16_t addr)
{
    uint16_t off;
    if      (addr < MB_BASE_VERSION)      { off = addr - MB_BASE_IDENTITY;      if(off < (uint16_t)sizeof(MbIdentity_t))    return (uint16_t*)&g_mb_identity     + off; }
    else if (addr < MB_BASE_INV_NOMINAL)  { off = addr - MB_BASE_VERSION;       if(off < (uint16_t)sizeof(MbVersion_t))     return (uint16_t*)&g_mb_version      + off; }
    else if (addr < MB_BASE_INV_USER)     { off = addr - MB_BASE_INV_NOMINAL;   if(off < (uint16_t)sizeof(MbInvNominal_t))  return (uint16_t*)&g_mb_inv_nominal  + off; }
    else if (addr < MB_BASE_INV_CAL)      { off = addr - MB_BASE_INV_USER;      if(off < (uint16_t)sizeof(MbInvUser_t))     return (uint16_t*)&g_mb_inv_user     + off; }
    else if (addr < MB_BASE_INV_OFF_CAL)  { off = addr - MB_BASE_INV_CAL;       if(off < (uint16_t)sizeof(MbInvCal_t))      return (uint16_t*)&g_mb_inv_cal      + off; }
    else if (addr < MB_BASE_INV_ALARM)    { off = addr - MB_BASE_INV_OFF_CAL;   if(off < (uint16_t)sizeof(MbInvOffCal_t))   return (uint16_t*)&g_mb_inv_off_cal  + off; }
    else if (addr < MB_BASE_INV_HARM)     { off = addr - MB_BASE_INV_ALARM;     if(off < (uint16_t)sizeof(MbInvAlarm_t))    return (uint16_t*)&g_mb_inv_alarm    + off; }
    else if (addr < MB_BASE_INV_PID)      { off = addr - MB_BASE_INV_HARM;      if(off < (uint16_t)sizeof(MbInvHarm_t))     return (uint16_t*)&g_mb_inv_harm     + off; }
    else if (addr < MB_BASE_OP_MODE)      { off = addr - MB_BASE_INV_PID;       if(off < (uint16_t)sizeof(MbInvPid_t))      return (uint16_t*)&g_mb_inv_pid      + off; }
    else if (addr < MB_BASE_INV_EXPERT)   { off = addr - MB_BASE_OP_MODE;       if(off < (uint16_t)sizeof(MbOpMode_t))      return (uint16_t*)&g_mb_op_mode      + off; }
    else if (addr < MB_BASE_RECT_NOMINAL) { off = addr - MB_BASE_INV_EXPERT;    if(off < (uint16_t)sizeof(MbInvExpert_t))   return (uint16_t*)&g_mb_inv_expert   + off; }
    else if (addr < MB_BASE_RECT_USER)    { off = addr - MB_BASE_RECT_NOMINAL;  if(off < (uint16_t)sizeof(MbRectNominal_t)) return (uint16_t*)&g_mb_rect_nominal + off; }
    else if (addr < MB_BASE_RECT_CAL)     { off = addr - MB_BASE_RECT_USER;     if(off < (uint16_t)sizeof(MbRectUser_t))    return (uint16_t*)&g_mb_rect_user    + off; }
    else if (addr < MB_BASE_RECT_ADC_CAL) { off = addr - MB_BASE_RECT_CAL;      if(off < (uint16_t)sizeof(MbRectCal_t))     return (uint16_t*)&g_mb_rect_cal     + off; }
    else if (addr < MB_BASE_RECT_ALARM)   { off = addr - MB_BASE_RECT_ADC_CAL;  if(off < (uint16_t)sizeof(MbRectAdcCal_t))  return (uint16_t*)&g_mb_rect_adc_cal + off; }
    else if (addr < MB_BASE_RECT_HARM)    { off = addr - MB_BASE_RECT_ALARM;    if(off < (uint16_t)sizeof(MbRectAlarm_t))   return (uint16_t*)&g_mb_rect_alarm   + off; }
    else if (addr < MB_BASE_RECT_PID)     { off = addr - MB_BASE_RECT_HARM;     if(off < (uint16_t)sizeof(MbRectHarm_t))    return (uint16_t*)&g_mb_rect_harm    + off; }
    else if (addr < MB_BASE_RECT_OP_MODE) { off = addr - MB_BASE_RECT_PID;      if(off < (uint16_t)sizeof(MbRectPid_t))     return (uint16_t*)&g_mb_rect_pid     + off; }
    else if (addr < MB_BASE_RECT_EXPERT)  { off = addr - MB_BASE_RECT_OP_MODE;  if(off < (uint16_t)sizeof(MbRectOpMode_t))  return (uint16_t*)&g_mb_rect_op_mode + off; }
    else if (addr < MB_PARAM_REGS)        { off = addr - MB_BASE_RECT_EXPERT;   if(off < (uint16_t)sizeof(MbRectExpert_t))  return (uint16_t*)&g_mb_rect_expert  + off; }
    return NULL;
}

/*============================================================================
 * MODBUS PROTOCOL CONSTANTS
 *===========================================================================*/
#define MB_SLAVE_ADDR_DEFAULT   1U
#define MB_SLAVE_ADDR_MIN       1U
#define MB_SLAVE_ADDR_MAX       247U
#define MB_BAUD_DEFAULT         38400UL   /* Matches MB_Init() in main_cpu2.c */

/* Stable 1 ms protocol timebase.  At 38400 baud the Modbus RTU 3.5-character
 * interval is about 0.91 ms; two ticks guarantee at least one complete gap. */
#define MB_RX_SILENCE_TICKS     2U
/* Incomplete-frame watchdog: discard partial frame after 1 s.                */
#define MB_RX_TIMEOUT_TICKS     1000U
#define MB_MAX_PDU              256U

/* Function codes */
#define MB_FC_READ_HOLD_REGS    0x03U
#define MB_FC_READ_INPUT_REGS   0x04U
#define MB_FC_WRITE_SINGLE_COIL 0x05U
#define MB_FC_WRITE_SINGLE_REG  0x06U
#define MB_FC_WRITE_MULTI_REGS  0x10U

/* Exception codes */
#define MB_EX_ILLEGAL_FUNC      0x01U
#define MB_EX_ILLEGAL_ADDR      0x02U
#define MB_EX_ILLEGAL_VALUE     0x03U
#define MB_EX_SLAVE_FAILURE     0x04U

/* Register counts */
#define MB_HOLD_REG_COUNT       MB_HOLD_TOTAL_REGS
#define MB_INPUT_REG_COUNT      MB_METER_TOTAL_REGS /* input register count   */
#define MB_MAX_READ_REGS        125U
#define MB_MAX_WRITE_REGS       123U
#define MB_DC_TOTAL_DISPLAY_MAX_V   1800.0f
#define MB_DC_RAIL_DISPLAY_MAX_V    900.0f
#define MB_BATT_DISPLAY_MAX_V       700.0f

/*============================================================================
 * MODBUS SLAVE STATE OBJECT
 * Encapsulates all communication state for one slave port.
 *===========================================================================*/
typedef struct
{
    uint8_t  slave_addr;
    uint8_t  rx_buf[MB_MAX_PDU];
    uint8_t  tx_buf[MB_MAX_PDU];
    uint16_t rx_len;
    uint16_t tx_len;
    uint16_t tx_ptr;
    volatile uint16_t frame_ready;    /* ISR: 1 when silence gap detected     */
    volatile uint16_t tx_active;      /* 1 = draining tx_buf into SCI FIFO   */
    volatile uint16_t tx_shift_wait;  /* 1 = FIFO empty, waiting shift reg   */
    uint16_t rx_silence;              /* ticks since last byte received       */
    uint16_t rx_timeout;              /* ticks since first byte of frame      */
    uint32_t rx_frame_count;
    uint32_t crc_error_count;
    uint32_t exception_count;
    uint32_t sci_error_count;
} MBSlave_t;

static MBSlave_t s_mb;
static uint16_t  s_input_regs[MB_INPUT_REG_COUNT];
static uint8_t   s_req_slave_addr;

static inline void MB_TxEnable(void)
{
    GPIO_writePin(53U, 1U);
}
static inline void MB_RxEnable(void)
{
    GPIO_writePin(53U, 0U);
}

/* SCI_isTransmitterBusy() checks only TX FIFO occupancy when FIFO mode is
 * enabled.  RS-485 DE must remain asserted until both the FIFO and the shift
 * register are empty, otherwise the final response byte can be truncated. */
static inline uint16_t MB_TxCompletelyIdle(void)
{
    return (uint16_t)((SCI_getTxFIFOStatus(SCIA_BASE) == SCI_FIFO_TX0) &&
                      ((HWREGH(SCIA_BASE + SCI_O_CTL2) & SCI_CTL2_TXEMPTY) != 0U));
}

/*============================================================================
 * EXTERN REFERENCES
 *===========================================================================*/
extern MeteringData_t    g_meter;
extern SequencerState_t  g_seq_state;
extern RectSeqCtrl_t     g_rectseq;
extern StaticSwitchCtrl_t g_stsw;
extern volatile uint32_t g_cpu2_fault_flags;
extern volatile uint16_t g_cpu2_util_pct10;
extern volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;
extern volatile Cpu2ToCpu1_t Cpu2ToCpu1Data;
extern volatile uint16_t g_pending_cmd;
extern void PublishCpu2ParamsFromModbus(void);
extern void AutoOffset_TriggerFromModbus(uint16_t start_reg, uint16_t count);
extern void Seq_SetStartCmd(void);
extern void Seq_SetStopCmd(void);
extern void Seq_SetBypassCmd(void);
extern void Seq_SetResetCmd(void);
extern uint16_t FRAM_ReadParamReg(uint16_t reg_addr);
extern uint16_t FRAM_ReadParamRange(uint16_t start_reg, uint16_t count,
                                    uint16_t *values);
extern uint16_t FRAM_WriteParamRange(uint16_t start_reg, uint16_t count);
extern uint16_t FRAM_SaveRunCommandState(uint16_t run_on);

/*============================================================================
 * FORWARD DECLARATIONS
 *===========================================================================*/
static uint16_t MB_ExpectedRxLen(void)
{
    uint8_t fc;

    if(s_mb.rx_len < 2U)
    {
        return 0U;
    }

    fc = s_mb.rx_buf[1];
    if((fc == MB_FC_READ_HOLD_REGS) ||
       (fc == MB_FC_READ_INPUT_REGS) ||
       (fc == MB_FC_WRITE_SINGLE_COIL) ||
       (fc == MB_FC_WRITE_SINGLE_REG))
    {
        return 8U;
    }

    if(fc == MB_FC_WRITE_MULTI_REGS)
    {
        if(s_mb.rx_len >= 7U)
        {
            return (uint16_t)(9U + (uint16_t)s_mb.rx_buf[6]);
        }
        return 0U;
    }

    return 0U;
}
static void MB_ProcessFrame(void);
static uint16_t MB_ExpectedRxLen(void);
static void MB_SendResponse(uint16_t len);
static void MB_SendException(uint8_t func, uint8_t exc);
static uint16_t MB_IsValidSlaveAddr(uint16_t addr);
static uint16_t MB_CanonicalRegAddr(uint16_t addr);
static void MB_FC03_ReadHolding(void);
static void MB_FC04_ReadInput(void);
static void MB_FC05_WriteSingleCoil(void);
static void MB_FC06_WriteSingle(void);
static void MB_FC10_WriteMultiple(void);
static uint16_t MB_IsAcceptedSlave(uint8_t addr);
static uint16_t MB_IsRtcRange(uint16_t start_reg, uint16_t count);
static uint16_t MB_IsHoldingRange(uint16_t start_reg, uint16_t count);
static uint16_t MB_ToU16_Scaled_U(float value, float scale);
static uint16_t MB_ToU16_0p1_U(float value);
static uint16_t MB_ToU16_0p1_U_Max(float value, float max_value);
static uint16_t MB_ToS16_0p1(float value);
static uint16_t MB_ToS16_1(float value);
static uint16_t MB_CommitRangeToFram(uint16_t start_reg, uint16_t count);
static void MB_RestoreRangeFromFram(uint16_t start_reg, uint16_t count);
static uint16_t MB_RangeIncludesAutoOffsetReg(uint16_t start_reg, uint16_t count);
static uint16_t MB_IsSeqCommandReg(uint16_t reg_addr);
static void MB_ApplySeqCommand(uint16_t reg_addr, uint16_t value);

/*============================================================================
 * MB_CRC16() — Modbus CRC (polynomial 0xA001)
 *===========================================================================*/
static uint16_t MB_CRC16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i, b;
    for(i = 0U; i < len; i++)
    {
        crc ^= (uint16_t)buf[i];
        for(b = 0U; b < 8U; b++)
        {
            if(crc & 0x0001U) { crc = (crc >> 1U) ^ 0xA001U; }
            else               { crc >>= 1U; }
        }
    }
    return crc;
}

static uint16_t MB_IsAcceptedSlave(uint8_t addr)
{
    uint16_t inv_addr  = g_mb_inv_nominal.modbus_id;
    uint16_t rect_addr = g_mb_rect_nominal.modbus_id;
    uint16_t inv_valid = ((inv_addr >= MB_SLAVE_ADDR_MIN) &&
                          (inv_addr <= MB_SLAVE_ADDR_MAX)) ? 1U : 0U;
    uint16_t rect_valid = ((rect_addr >= MB_SLAVE_ADDR_MIN) &&
                           (rect_addr <= MB_SLAVE_ADDR_MAX)) ? 1U : 0U;

    /* The UPS monitor addresses the inverter and rectifier as two logical
     * Modbus slaves on the same physical CPU2/SCIA port.  Reply using the
     * address present in the request (s_req_slave_addr), so both logical
     * devices work without maintaining two protocol state machines. */
    if(((inv_valid != 0U) && (addr == (uint8_t)inv_addr)) ||
       ((rect_valid != 0U) && (addr == (uint8_t)rect_addr)))
    {
        return 1U;
    }

    /* Keep the initialization address available only when neither stored
     * address is usable, allowing recovery from an invalid FRAM image. */
    if((inv_valid == 0U) && (rect_valid == 0U) &&
       (addr == s_mb.slave_addr))
    {
        return 1U;
    }

    return 0U;
}

static uint16_t MB_IsValidSlaveAddr(uint16_t addr)
{
    return ((addr >= MB_SLAVE_ADDR_MIN) && (addr <= MB_SLAVE_ADDR_MAX)) ? 1U : 0U;
}

static uint16_t MB_CanonicalRegAddr(uint16_t addr)
{
    /* The compact map is canonical.  Keep this helper at call sites so a
     * future protocol alias can be added without changing persistence code. */
    return addr;
}

static uint16_t MB_IsRtcRange(uint16_t start_reg, uint16_t count)
{
    uint32_t end_reg = (uint32_t)start_reg + (uint32_t)count;

    return ((count != 0U) &&
            ((uint32_t)start_reg >= (uint32_t)MB_RTC_BASE) &&
            (end_reg <= ((uint32_t)MB_RTC_BASE + (uint32_t)MB_RTC_REG_COUNT))) ? 1U : 0U;
}

static uint16_t MB_IsHoldingRange(uint16_t start_reg, uint16_t count)
{
    return ((((uint32_t)start_reg + (uint32_t)count) <= (uint32_t)MB_TOTAL_REGS) ||
            (MB_IsRtcRange(start_reg, count) != 0U)) ? 1U : 0U;
}

static uint16_t MB_ToU16_0p1_U(float value)
{
    return MB_ToU16_Scaled_U(value, 10.0f);
}

static uint16_t MB_ToU16_Scaled_U(float value, float scale)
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

static uint16_t MB_ToU16_0p1_U_Max(float value, float max_value)
{
    if(value < 0.0f)
    {
        return 0U;
    }
    if(value > max_value)
    {
        value = max_value;
    }

    return MB_ToU16_0p1_U(value);
}

static uint16_t MB_ToS16_0p1(float value)
{
    float scaled = value * 10.0f;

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

static uint16_t MB_ToS16_1(float value)
{
    if(value > 32767.0f)
    {
        return 32767U;
    }
    if(value < -32768.0f)
    {
        return 0x8000U;
    }

    return (uint16_t)((int16_t)value);
}

static uint16_t MB_CommitRangeToFram(uint16_t start_reg, uint16_t count)
{
    uint32_t end_reg;

    if(start_reg >= MB_PARAM_REGS)
    {
        return 1U;  /* Entire range is reserved/command space. */
    }

    end_reg = (uint32_t)start_reg + (uint32_t)count;
    if(end_reg > (uint32_t)MB_PARAM_REGS)
    {
        count = (uint16_t)(MB_PARAM_REGS - start_reg);
    }

    return (FRAM_WriteParamRange(MB_CanonicalRegAddr(start_reg), count) != 0U) ? 1U : 0U;
}

static void MB_RestoreRangeFromFram(uint16_t start_reg, uint16_t count)
{
    uint16_t i;

    for(i = 0U; i < count; i++)
    {
        uint16_t addr = start_reg + i;
        uint16_t canonical_addr = MB_CanonicalRegAddr(addr);
        uint16_t *ptr = MB_RegPtr(canonical_addr);
        if(ptr)
        {
            *ptr = FRAM_ReadParamReg(canonical_addr);
        }
    }
}

static uint16_t MB_RangeIncludesAutoOffsetReg(uint16_t start_reg, uint16_t count)
{
    uint32_t end_reg = (uint32_t)start_reg + (uint32_t)count;

    if(count == 0U)
    {
        return 0U;
    }

    if(((uint32_t)start_reg <= (uint32_t)MB_REG_INV_AUTO_OFFSET_CAL) &&
       (end_reg > (uint32_t)MB_REG_INV_AUTO_OFFSET_CAL))
    {
        return 1U;
    }

    if(((uint32_t)start_reg <= (uint32_t)MB_REG_RECT_AUTO_OFFSET_CAL) &&
       (end_reg > (uint32_t)MB_REG_RECT_AUTO_OFFSET_CAL))
    {
        return 1U;
    }

    return 0U;
}

static uint16_t MB_IsSeqCommandReg(uint16_t reg_addr)
{
    return ((reg_addr == MB_REG_RUN_CMD) ||
            (reg_addr == MB_REG_BYPASS_CMD) ||
            (reg_addr == MB_REG_RESET_CMD)) ? 1U : 0U;
}

static void MB_ApplySeqCommand(uint16_t reg_addr, uint16_t value)
{
    if(reg_addr == MB_REG_RUN_CMD)
    {
        if(value != 0U) { Seq_SetStartCmd(); }
        else           { Seq_SetStopCmd();  }
    }
    else if((reg_addr == MB_REG_BYPASS_CMD) && (value != 0U))
    {
        Seq_SetBypassCmd();
    }
    else if((reg_addr == MB_REG_RESET_CMD) && (value != 0U))
    {
        Seq_SetResetCmd();
    }
}

/*============================================================================
 * MB_UpdateInputRegs() — snapshot live metering into the input register array
 *===========================================================================*/
void MB_UpdateInputRegs(void)
{
    MbMeterRegs_t *m = (MbMeterRegs_t *)s_input_regs;
    uint16_t pwm_enable = 0U;
    uint16_t ch;

    memset(s_input_regs, 0, sizeof(s_input_regs));

    if(Cpu1ToCpu2Data.pwm_inv_enabled)   { pwm_enable |= 0x0001U; }
    if(Cpu1ToCpu2Data.pwm_rect_enabled)  { pwm_enable |= 0x0002U; }
    if(Cpu1ToCpu2Data.pwm_bb_enabled)    { pwm_enable |= 0x0004U; }
    if(Cpu1ToCpu2Data.pwm_dcbal_enabled) { pwm_enable |= 0x0008U; }

    m->seq_state      = (uint16_t)g_seq_state;
    m->cpu1_fault_lo  = (uint16_t)(Cpu1ToCpu2Data.fault_flags & 0xFFFFUL);
    m->cpu1_fault_hi  = (uint16_t)(Cpu1ToCpu2Data.fault_flags >> 16U);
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
    m->vdc_total      = MB_ToU16_0p1_U_Max(g_meter.vdc_total_V, MB_DC_TOTAL_DISPLAY_MAX_V);
    m->vbatt          = MB_ToU16_0p1_U_Max(g_meter.vbatt_V, MB_BATT_DISPLAY_MAX_V);
    m->ibatt          = MB_ToS16_0p1(g_meter.ibatt_A);
    m->ibridge_bb     = MB_ToS16_0p1(g_meter.ibridge_bb_A);
    m->batt_soc_pct   = (uint16_t)(g_meter.batt_soc_pct * 10.0f);
    /* Signed: active power direction (import/export, or forward/regen)
     * matters here, same reasoning already applied to batt_power_kW below
     * -- the unsigned _U helper clamps any non-positive value straight to
     * 0, which is why reversed/negative power flow was showing as 0. */
    m->pout_total_kW  = MB_ToS16_1(g_meter.pout_total_kW * 100.0f);
    m->sout_total_kVA = MB_ToU16_Scaled_U(g_meter.sout_total_kVA, 100.0f);
    m->pout_pf        = MB_ToU16_Scaled_U(g_meter.pout_pf, 1000.0f);
    m->pout_load_pct  = MB_ToU16_Scaled_U(g_meter.pout_load_pct, 10.0f);
    m->input_freq_hz  = MB_ToU16_Scaled_U(g_meter.grid_freq_hz, 100.0f);
    m->temp_max       = (uint16_t)(g_meter.temp_max_c * 10.0f);
    m->temp_max_ch    = g_meter.temp_max_ch;
    m->cpu1_status_lo = (uint16_t)(Cpu1ToCpu2Data.status_flags & 0xFFFFUL);
    m->cpu1_status_hi = (uint16_t)(Cpu1ToCpu2Data.status_flags >> 16U);
    m->pwm_enable     = pwm_enable;
    m->vout_avg_rms   = (uint16_t)(g_meter.vout_avg_rms_V * 10.0f);
    m->vout_unbal_pct = (uint16_t)(g_meter.vout_unbal_pct * 10.0f);
    m->vin_avg_rms    = (uint16_t)(g_meter.vin_avg_rms_V * 10.0f);
    m->vbypass_r_rms  = (uint16_t)(g_meter.vbypass_r_rms_V * 10.0f);
    m->vbypass_y_rms  = (uint16_t)(g_meter.vbypass_y_rms_V * 10.0f);
    m->vbypass_b_rms  = (uint16_t)(g_meter.vbypass_b_rms_V * 10.0f);
    m->vdc_pos        = MB_ToU16_0p1_U_Max(g_meter.vdc_pos_V, MB_DC_RAIL_DISPLAY_MAX_V);
    m->vdc_neg        = MB_ToU16_0p1_U_Max(g_meter.vdc_neg_V, MB_DC_RAIL_DISPLAY_MAX_V);
    m->batt_power_kW  = MB_ToS16_1(g_meter.batt_power_kW * 100.0f);
    m->iout_avg_rms   = (uint16_t)(g_meter.iout_avg_rms_A * 10.0f);
    m->iin_r_rms      = (uint16_t)(g_meter.iin_r_rms_A * 10.0f);
    m->iin_y_rms      = (uint16_t)(g_meter.iin_y_rms_A * 10.0f);
    m->iin_b_rms      = (uint16_t)(g_meter.iin_b_rms_A * 10.0f);
    m->pout_u_kW      = MB_ToS16_1(g_meter.pout_u_kW * 100.0f);
    m->pout_v_kW      = MB_ToS16_1(g_meter.pout_v_kW * 100.0f);
    m->pout_w_kW      = MB_ToS16_1(g_meter.pout_w_kW * 100.0f);
    m->qout_total_kVAR = MB_ToU16_Scaled_U(g_meter.qout_total_kVAR, 100.0f);
    m->pin_total_kW   = MB_ToS16_1(g_meter.pin_total_kW * 100.0f);
    m->efficiency_pct = MB_ToU16_Scaled_U(g_meter.efficiency_pct, 10.0f);
    m->output_freq_hz = MB_ToU16_Scaled_U(g_meter.output_freq_hz, 100.0f);
    m->bypass_freq_hz = MB_ToU16_Scaled_U(g_meter.bypass_freq_hz, 100.0f);

    for(ch = 0U; ch < 16U; ch++)
    {
        m->temp_ch[ch] = MB_ToU16_Scaled_U(g_meter.temp_c[ch], 10.0f);
    }

    /* Compact legacy-window mirror; full extended fault word stays at
     * input registers 80/81. */
    m->winding_ot_faults  = (uint16_t)(Cpu1ToCpu2Data.fault_flags_ext &
                                       (CPU1_FAULT2_WOUND_OT_BB |
                                        CPU1_FAULT2_WOUND_OT_INV |
                                        CPU1_FAULT2_WOUND_OT_DCBAL));
    m->ibypass_r_rms      = MB_ToU16_0p1_U(g_meter.ibypass_r_rms_A);
    m->ibypass_y_rms      = MB_ToU16_0p1_U(g_meter.ibypass_y_rms_A);
    m->ibypass_b_rms      = MB_ToU16_0p1_U(g_meter.ibypass_b_rms_A);
    m->vinv_u_rms         = MB_ToU16_0p1_U(g_meter.vinv_u_rms_V);
    m->vinv_v_rms         = MB_ToU16_0p1_U(g_meter.vinv_v_rms_V);
    m->vinv_w_rms         = MB_ToU16_0p1_U(g_meter.vinv_w_rms_V);
    m->ibridge_inv_u_rms  = MB_ToU16_0p1_U(g_meter.ibridge_inv_u_rms_A);
    m->ibridge_inv_v_rms  = MB_ToU16_0p1_U(g_meter.ibridge_inv_v_rms_A);
    m->ibridge_inv_w_rms  = MB_ToU16_0p1_U(g_meter.ibridge_inv_w_rms_A);
    m->ibridge_rect_r_rms = MB_ToU16_0p1_U(g_meter.ibridge_rect_r_rms_A);
    m->ibridge_rect_y_rms = MB_ToU16_0p1_U(g_meter.ibridge_rect_y_rms_A);
    m->ibridge_rect_b_rms = MB_ToU16_0p1_U(g_meter.ibridge_rect_b_rms_A);
    m->cpu1_utilization   = Cpu1ToCpu2Data.cpu1_isr_util_pct10;
    m->cpu2_utilization   = g_cpu2_util_pct10;
    m->cla_utilization    = Cpu1ToCpu2Data.cla_util_pct10;
    m->cpu1_fault_lo2     = (uint16_t)(Cpu1ToCpu2Data.fault_flags_ext & 0xFFFFUL);
    m->cpu1_fault_hi2     = (uint16_t)(Cpu1ToCpu2Data.fault_flags_ext >> 16U);

    m->vin_ry_vll_rms  = MB_ToU16_0p1_U(g_meter.vin_ry_vll_rms_V);
    m->vin_yb_vll_rms  = MB_ToU16_0p1_U(g_meter.vin_yb_vll_rms_V);
    m->vin_br_vll_rms  = MB_ToU16_0p1_U(g_meter.vin_br_vll_rms_V);
    m->vout_uv_vll_rms = MB_ToU16_0p1_U(g_meter.vout_uv_vll_rms_V);
    m->vout_vw_vll_rms = MB_ToU16_0p1_U(g_meter.vout_vw_vll_rms_V);
    m->vout_wu_vll_rms = MB_ToU16_0p1_U(g_meter.vout_wu_vll_rms_V);

    m->pin_r_kW  = MB_ToS16_1(g_meter.pin_r_kW * 100.0f);
    m->pin_y_kW  = MB_ToS16_1(g_meter.pin_y_kW * 100.0f);
    m->pin_b_kW  = MB_ToS16_1(g_meter.pin_b_kW * 100.0f);
    m->pin_r_pf  = MB_ToU16_Scaled_U(g_meter.pin_r_pf, 1000.0f);
    m->pin_y_pf  = MB_ToU16_Scaled_U(g_meter.pin_y_pf, 1000.0f);
    m->pin_b_pf  = MB_ToU16_Scaled_U(g_meter.pin_b_pf, 1000.0f);
    m->pout_u_pf = MB_ToU16_Scaled_U(g_meter.pout_u_pf, 1000.0f);
    m->pout_v_pf = MB_ToU16_Scaled_U(g_meter.pout_v_pf, 1000.0f);
    m->pout_w_pf = MB_ToU16_Scaled_U(g_meter.pout_w_pf, 1000.0f);

    /* Read-only snapshot of the most recent boot-time FRAM validation. */
    m->fram_load_status  = g_fram_load_status;
    m->fram_last_magic   = g_fram_last_magic;
    m->fram_stored_crc   = g_fram_last_stored_crc;
    m->fram_computed_crc = g_fram_last_computed_crc;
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
        m->stsw_sync_error       = (int16_t)MB_ToS16_0p1(g_stsw.sync_error_V);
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

#if BENCH_DISABLE_ALL_FAULTS
    /* Temporary bench diagnostics at FC04 input registers 82..96.  These
     * replace zero/no-power metering values only in the bench build. */
    m->vin_ry_vll_rms   = (uint16_t)(Cpu1ToCpu2Data.bench_pwm_calls & 0xFFFFUL);
    m->vin_yb_vll_rms   = (uint16_t)(Cpu1ToCpu2Data.bench_pwm_calls >> 16U);
    m->vin_br_vll_rms   = Cpu1ToCpu2Data.bench_rect_tbctr;
    m->vout_uv_vll_rms  = Cpu1ToCpu2Data.bench_rect_tbprd;
    m->vout_vw_vll_rms  = Cpu1ToCpu2Data.bench_rect_cmpa;
    m->vout_wu_vll_rms  = Cpu1ToCpu2Data.bench_rect_tzflg;
    m->pin_r_kW         = Cpu1ToCpu2Data.bench_rect_aqcsfrc;
    m->pin_y_kW         = Cpu1ToCpu2Data.bench_inv_tbctr;
    m->pin_b_kW         = Cpu1ToCpu2Data.bench_inv_tbprd;
    m->pin_r_pf         = Cpu1ToCpu2Data.bench_inv_cmpa;
    m->pin_y_pf         = Cpu1ToCpu2Data.bench_inv_tzflg;
    m->pin_b_pf         = Cpu1ToCpu2Data.bench_inv_aqcsfrc;
    m->pout_u_pf        = Cpu1ToCpu2Data.bench_block_levels;
    m->pout_v_pf        = Cpu1ToCpu2Data.bench_rect_pin_levels;
    m->pout_w_pf        = Cpu1ToCpu2Data.bench_inv_pin_levels;
#endif
}

/*============================================================================
 * SCI_SetupPort() — configure one SCI peripheral for Modbus RTU 8N1.
 * Uses DEVICE_SYSCLK_FREQ/4 for LSPCLK (50 MHz at 200 MHz sysclk).
 *===========================================================================*/
void SCI_SetupPort(uint32_t sci_base, uint32_t baud, uint8_t use_rs485,
                   uint16_t rs485_dir_pin)
{
    SCI_setConfig(sci_base,
                  (uint32_t)(DEVICE_SYSCLK_FREQ / 4U),
                  baud,
                  SCI_CONFIG_WLEN_8 | SCI_CONFIG_STOP_ONE | SCI_CONFIG_PAR_NONE);
    SCI_enableFIFO(sci_base);
    SCI_setFIFOInterruptLevel(sci_base, SCI_FIFO_TX0, SCI_FIFO_RX1);
    SCI_resetRxFIFO(sci_base);
    SCI_resetTxFIFO(sci_base);
    SCI_resetChannels(sci_base);
    SCI_enableModule(sci_base);
    if(use_rs485)
    {
        GPIO_writePin(rs485_dir_pin, 0U);   /* default: receive */
    }
}

/*============================================================================
 * MB_Init() — one-time init: zero state, configure SCIA for Modbus.
 * Called from main() before FRAM_LoadParams() so default holding regs are
 * available before the FRAM load overwrites them.
 *===========================================================================*/
void MB_Init(uint8_t addr, uint32_t baud)
{
    memset(&s_mb,        0, sizeof(s_mb));
    memset(s_input_regs, 0, sizeof(s_input_regs));

    s_mb.slave_addr = (uint8_t)((MB_IsValidSlaveAddr(addr) != 0U) ? addr : MB_SLAVE_ADDR_DEFAULT);

    SCI_SetupPort(SCIA_BASE, baud, 1U, 53U);

    MB_RxEnable();   /* RS-485 default: receive */
}

/*============================================================================
 * RESPONSE HELPERS
 *===========================================================================*/

/* MB_SendResponse() — append CRC to tx_buf and arm the TX engine.
 * MB_Task() drains bytes into the SCI FIFO on subsequent background calls.  */
static void MB_SendResponse(uint16_t len)
{
    uint16_t crc = MB_CRC16(s_mb.tx_buf, len);

    s_mb.tx_buf[len]      = (uint8_t)(crc & 0xFFU);
    s_mb.tx_buf[len + 1U] = (uint8_t)(crc >> 8U);
    s_mb.tx_len  = len + 2U;
    s_mb.tx_ptr  = 0U;
    MB_TxEnable();
    s_mb.tx_active = 1U;
}

/* MB_SendException() — send standard Modbus exception response.             */
static void MB_SendException(uint8_t func, uint8_t exc)
{
    s_mb.tx_buf[0] = s_req_slave_addr;
    s_mb.tx_buf[1] = (uint8_t)(func | 0x80U);
    s_mb.tx_buf[2] = exc;
    MB_SendResponse(3U);
    s_mb.exception_count++;
}

/*============================================================================
 * FC03 — Read Holding Registers
 *===========================================================================*/
static void MB_FC03_ReadHolding(void)
{
    uint16_t reg_addr = ((uint16_t)s_mb.rx_buf[2] << 8U) | s_mb.rx_buf[3];
    uint16_t reg_cnt  = ((uint16_t)s_mb.rx_buf[4] << 8U) | s_mb.rx_buf[5];
    uint16_t tx_len;
    uint16_t i;

    if((reg_cnt == 0U) || (reg_cnt > MB_MAX_READ_REGS) ||
       (MB_IsHoldingRange(reg_addr, reg_cnt) == 0U))
    {
        MB_SendException(MB_FC_READ_HOLD_REGS, MB_EX_ILLEGAL_ADDR);
        return;
    }

    s_mb.tx_buf[0] = s_req_slave_addr;
    s_mb.tx_buf[1] = MB_FC_READ_HOLD_REGS;
    s_mb.tx_buf[2] = (uint8_t)(reg_cnt * 2U);
    tx_len = 3U;

    for(i = 0U; i < reg_cnt; i++)
    {
        uint16_t  addr = reg_addr + i;
        uint16_t canonical_addr = MB_CanonicalRegAddr(addr);
        uint16_t *ptr  = MB_RegPtr(canonical_addr);
        uint16_t  val;
        if(MB_IsRtcRange(addr, 1U) != 0U)
        {
            if(MB_RTC_ReadRegister(addr, &val) == 0U)
            {
                val = 0U;
            }
        }
        else
        {
            /* Holding registers represent the live control parameter image.
             * Reading FRAM here could report a stale stored value after boot
             * validation had rejected that image and installed safe defaults
             * in RAM, making the HMI disagree with the state machines. */
            val = ptr ? *ptr : 0U;
        }

        s_mb.tx_buf[tx_len++] = (uint8_t)(val >> 8U);
        s_mb.tx_buf[tx_len++] = (uint8_t)(val & 0xFFU);
    }
    MB_SendResponse(tx_len);
}

/*============================================================================
 * FC04 — Read Input Registers (live metering)
 *===========================================================================*/
static void MB_FC04_ReadInput(void)
{
    uint16_t reg_addr = ((uint16_t)s_mb.rx_buf[2] << 8U) | s_mb.rx_buf[3];
    uint16_t reg_cnt  = ((uint16_t)s_mb.rx_buf[4] << 8U) | s_mb.rx_buf[5];
    uint16_t tx_len;
    uint16_t i;

    if((reg_cnt == 0U) || (reg_cnt > MB_MAX_READ_REGS) ||
       ((uint32_t)reg_addr + (uint32_t)reg_cnt > (uint32_t)MB_INPUT_REG_COUNT))
    {
        MB_SendException(MB_FC_READ_INPUT_REGS, MB_EX_ILLEGAL_ADDR);
        return;
    }

    MB_UpdateInputRegs();

    s_mb.tx_buf[0] = s_req_slave_addr;
    s_mb.tx_buf[1] = MB_FC_READ_INPUT_REGS;
    s_mb.tx_buf[2] = (uint8_t)(reg_cnt * 2U);
    tx_len = 3U;

    for(i = 0U; i < reg_cnt; i++)
    {
        uint16_t val = s_input_regs[reg_addr + i];
        s_mb.tx_buf[tx_len++] = (uint8_t)(val >> 8U);
        s_mb.tx_buf[tx_len++] = (uint8_t)(val & 0xFFU);
    }
    MB_SendResponse(tx_len);
}

/*============================================================================
 * FC06 — Write Single Holding Register
 *===========================================================================*/


/*============================================================================
 * FC05 (0x05) - Write Single Coil
 * Common ON/OFF/RESET command map shared with the SCIB HMI port.
 *===========================================================================*/
static void MB_FC05_WriteSingleCoil(void)
{
    uint16_t coil_addr = ((uint16_t)s_mb.rx_buf[2] << 8U) |
                          (uint16_t)s_mb.rx_buf[3];
    uint16_t value = ((uint16_t)s_mb.rx_buf[4] << 8U) |
                      (uint16_t)s_mb.rx_buf[5];

    if((coil_addr < MB_COIL_CMD_ON) || (coil_addr > MB_COIL_CMD_RESET))
    {
        MB_SendException(MB_FC_WRITE_SINGLE_COIL, MB_EX_ILLEGAL_ADDR);
        return;
    }

    if((value != MB_COIL_ON_VALUE) && (value != MB_COIL_OFF_VALUE))
    {
        MB_SendException(MB_FC_WRITE_SINGLE_COIL, MB_EX_ILLEGAL_VALUE);
        return;
    }

    if(value == MB_COIL_ON_VALUE)
    {
        if(coil_addr == MB_COIL_CMD_ON)
        {
            if(FRAM_SaveRunCommandState(1U) == 0U)
            {
                MB_SendException(MB_FC_WRITE_SINGLE_COIL, MB_EX_SLAVE_FAILURE);
                return;
            }
            Seq_SetStartCmd();
        }
        else if(coil_addr == MB_COIL_CMD_OFF)
        {
            /* Stop first: safe shutdown must not depend on FRAM health. */
            Seq_SetStopCmd();
            if(FRAM_SaveRunCommandState(0U) == 0U)
            {
                MB_SendException(MB_FC_WRITE_SINGLE_COIL, MB_EX_SLAVE_FAILURE);
                return;
            }
        }
        else
        {
            Seq_SetResetCmd();
        }
        g_pending_cmd = 1U;
    }

    memcpy(s_mb.tx_buf, s_mb.rx_buf, 6U);
    MB_SendResponse(6U);
}

static void MB_FC06_WriteSingle(void)
{
    uint16_t reg_addr = ((uint16_t)s_mb.rx_buf[2] << 8U) | s_mb.rx_buf[3];
    uint16_t val      = ((uint16_t)s_mb.rx_buf[4] << 8U) | s_mb.rx_buf[5];

    if(MB_IsHoldingRange(reg_addr, 1U) == 0U)
    {
        MB_SendException(MB_FC_WRITE_SINGLE_REG, MB_EX_ILLEGAL_ADDR);
        return;
    }

    if(MB_IsRtcRange(reg_addr, 1U) != 0U)
    {
        if(MB_RTC_WriteRegisters(reg_addr, 1U, &val) == 0U)
        {
            MB_SendException(MB_FC_WRITE_SINGLE_REG, MB_EX_SLAVE_FAILURE);
            return;
        }

        memcpy(s_mb.tx_buf, s_mb.rx_buf, 6U);
        MB_SendResponse(6U);
        return;
    }

    if(MB_IsSeqCommandReg(reg_addr) != 0U)
    {
        MB_ApplySeqCommand(reg_addr, val);
        g_pending_cmd = 1U;

        memcpy(s_mb.tx_buf, s_mb.rx_buf, 6U);
        MB_SendResponse(6U);
        return;
    }
    {
        uint16_t *ptr = MB_RegPtr(MB_CanonicalRegAddr(reg_addr));
        if(ptr)
        {
            *ptr = val;
        }
        else
        {
            /* Reserved address: accept the request and ignore the value. */
            memcpy(s_mb.tx_buf, s_mb.rx_buf, 6U);
            MB_SendResponse(6U);
            return;
        }
    }

    if(MB_CommitRangeToFram(reg_addr, 1U) == 0U)
    {
        MB_RestoreRangeFromFram(reg_addr, 1U);
        PublishCpu2ParamsFromModbus();
        MB_SendException(MB_FC_WRITE_SINGLE_REG, MB_EX_SLAVE_FAILURE);
        return;
    }

    PublishCpu2ParamsFromModbus();
    IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);
    if(MB_RangeIncludesAutoOffsetReg(reg_addr, 1U) != 0U)
    {
        AutoOffset_TriggerFromModbus(reg_addr, 1U);
    }
    g_pending_cmd     = 1U;

    // Echo-back: copy request bytes to response (Modbus standard)
    memcpy(s_mb.tx_buf, s_mb.rx_buf, 6U);
    MB_SendResponse(6U);
}

/*============================================================================
 * FC10 (0x10) — Write Multiple Holding Registers
 *===========================================================================*/
/*============================================================================
 * FC10 (0x10) — Write Multiple Holding Registers
 *===========================================================================*/
static void MB_FC10_WriteMultiple(void)
{
    uint16_t reg_addr;
    uint16_t reg_cnt;
    uint16_t byte_cnt;
    uint16_t i;

    /*
     * FC10 request format:
     *
     * rx_buf[0] = Slave address
     * rx_buf[1] = Function code 0x10
     * rx_buf[2] = Start address HI
     * rx_buf[3] = Start address LO
     * rx_buf[4] = Register count HI
     * rx_buf[5] = Register count LO
     * rx_buf[6] = Byte count
     * rx_buf[7] = Register 0 HI
     * rx_buf[8] = Register 0 LO
     * ...
     * Last two bytes = CRC
     */

    reg_addr = ((uint16_t)s_mb.rx_buf[2] << 8U) |
               (uint16_t)s_mb.rx_buf[3];

    reg_cnt  = ((uint16_t)s_mb.rx_buf[4] << 8U) |
               (uint16_t)s_mb.rx_buf[5];

    /*----------------------------------------------------------------------
     * Validate register address/count
     *--------------------------------------------------------------------*/
    if((reg_cnt == 0U) ||
       (reg_cnt > MB_MAX_WRITE_REGS) ||
       (MB_IsHoldingRange(reg_addr, reg_cnt) == 0U))
    {
        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                         MB_EX_ILLEGAL_ADDR);
        return;
    }


    /*----------------------------------------------------------------------
     * Minimum FC10 request:
     *
     * Slave + FC + Addr(2) + Count(2) + ByteCount + CRC(2)
     * = 9 bytes minimum
     *--------------------------------------------------------------------*/
    if(s_mb.rx_len < 9U)
    {
        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                         MB_EX_ILLEGAL_VALUE);
        return;
    }


    /*----------------------------------------------------------------------
     * Check byte count
     *--------------------------------------------------------------------*/
    byte_cnt = (uint16_t)s_mb.rx_buf[6];

    if((byte_cnt != (uint16_t)(reg_cnt * 2U)) ||
       (s_mb.rx_len != (uint16_t)(9U + byte_cnt)))
    {
        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                         MB_EX_ILLEGAL_VALUE);
        return;
    }

    if(MB_IsRtcRange(reg_addr, reg_cnt) != 0U)
    {
        uint16_t values[MB_RTC_REG_COUNT];

        for(i = 0U; i < reg_cnt; i++)
        {
            uint16_t idx = 7U + (uint16_t)(i * 2U);
            values[i] = ((uint16_t)s_mb.rx_buf[idx] << 8U) |
                         (uint16_t)s_mb.rx_buf[idx + 1U];
        }

        if(MB_RTC_WriteRegisters(reg_addr, reg_cnt, values) == 0U)
        {
            MB_SendException(MB_FC_WRITE_MULTI_REGS, MB_EX_SLAVE_FAILURE);
            return;
        }

        s_mb.tx_buf[0] = s_req_slave_addr;
        s_mb.tx_buf[1] = MB_FC_WRITE_MULTI_REGS;
        s_mb.tx_buf[2] = (uint8_t)(reg_addr >> 8U);
        s_mb.tx_buf[3] = (uint8_t)(reg_addr & 0x00FFU);
        s_mb.tx_buf[4] = (uint8_t)(reg_cnt >> 8U);
        s_mb.tx_buf[5] = (uint8_t)(reg_cnt & 0x00FFU);
        MB_SendResponse(6U);
        return;
    }


    /*======================================================================
     * FIRST:
     * Copy all received register values into RAM.
     *
     * This MUST happen before MB_ApplyRtcSetTime().
     *====================================================================*/
    for(i = 0U; i < reg_cnt; i++)
    {
        uint16_t idx;
        uint16_t addr;
        uint16_t val;
        uint16_t canonical_addr;
        uint16_t *ptr;

        idx  = 7U + (uint16_t)(i * 2U);
        addr = reg_addr + i;

        /*
         * Modbus register data is MSB first.
         */
        val = ((uint16_t)s_mb.rx_buf[idx] << 8U) |
               (uint16_t)s_mb.rx_buf[idx + 1U];

        canonical_addr = MB_CanonicalRegAddr(addr);

        ptr = MB_RegPtr(canonical_addr);

        /* Store active registers; silently ignore reserved addresses. */
        if(ptr != (uint16_t *)0)
        {
            *ptr = val;
        }
    }


    /*======================================================================
     * Normal parameter registers
     *
     *====================================================================*/

    /*
     * Save normal configuration parameters into FRAM.
     */
    if(MB_CommitRangeToFram(reg_addr, reg_cnt) == 0U)
    {
        /*
         * FRAM write failed.
         * Restore original RAM values from FRAM.
         */
        MB_RestoreRangeFromFram(reg_addr, reg_cnt);

        PublishCpu2ParamsFromModbus();

        MB_SendException(MB_FC_WRITE_MULTI_REGS,
                         MB_EX_SLAVE_FAILURE);
        return;
    }


    /*
     * Publish new parameters to CPU2/control code.
     */
    PublishCpu2ParamsFromModbus();
    IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R_BASE, IPC_FLAG_CPU2_PARAM_UPDATE);


    /*
     * Handle ADC auto-offset command if this register
     * range contains the trigger register.
     */
    if(MB_RangeIncludesAutoOffsetReg(reg_addr, reg_cnt) != 0U)
    {
        AutoOffset_TriggerFromModbus(reg_addr,
                                    reg_cnt);
    }


    g_pending_cmd = 1U;


    /*======================================================================
     * Send normal FC10 response
     *====================================================================*/
    s_mb.tx_buf[0] = s_req_slave_addr;
    s_mb.tx_buf[1] = MB_FC_WRITE_MULTI_REGS;

    s_mb.tx_buf[2] = (uint8_t)(reg_addr >> 8U);
    s_mb.tx_buf[3] = (uint8_t)(reg_addr & 0x00FFU);

    s_mb.tx_buf[4] = (uint8_t)(reg_cnt >> 8U);
    s_mb.tx_buf[5] = (uint8_t)(reg_cnt & 0x00FFU);

    MB_SendResponse(6U);
}
/*============================================================================
 * MB_ProcessFrame() — dispatch a validated frame to its FC handler.
 *===========================================================================*/
static void MB_ProcessFrame(void)
{
    uint8_t fc = s_mb.rx_buf[1];

    switch(fc)
    {
        case MB_FC_READ_HOLD_REGS:   MB_FC03_ReadHolding();   break;
        case MB_FC_READ_INPUT_REGS:  MB_FC04_ReadInput();     break;
        case MB_FC_WRITE_SINGLE_COIL:MB_FC05_WriteSingleCoil();break;
        case MB_FC_WRITE_SINGLE_REG: MB_FC06_WriteSingle();   break;
        case MB_FC_WRITE_MULTI_REGS: MB_FC10_WriteMultiple(); break;
        default:
            MB_SendException(fc, MB_EX_ILLEGAL_FUNC);
            break;
    }
}

/*============================================================================
 * MB_RxTick()  –  Poll/drain SCIA RX FIFO
 *
 * TX completion and DE release are serviced by MB_Task() in the fast
 * background loop.  This routine has no event-count timing dependency.
 *===========================================================================*/
#pragma CODE_SECTION(MB_RxTick, ".TI.ramfunc")
void MB_RxTick(void)
{

    /* Skip RX for the complete transmit/turnaround interval. */
    if(s_mb.tx_active || s_mb.tx_shift_wait) return;

    /* MB_Task has not yet consumed the last complete frame                    */
    if(s_mb.frame_ready) return;

    /* ── Drain SCIA RX FIFO                                                    */
    while((SCI_getRxFIFOStatus(SCIA_BASE) != SCI_FIFO_RX0) &&
          (s_mb.rx_len < MB_MAX_PDU))
    {
        uint16_t rxst   = SCI_getRxStatus(SCIA_BASE);
        uint16_t rxbyte = SCI_readCharNonBlocking(SCIA_BASE);

        if(rxst & SCI_RXSTATUS_ERROR)
        {
            s_mb.sci_error_count++;
            SCI_performSoftwareReset(SCIA_BASE);
            SCI_resetRxFIFO(SCIA_BASE);
            SCI_resetTxFIFO(SCIA_BASE);
            SCI_resetChannels(SCIA_BASE);
            SCI_enableModule(SCIA_BASE);
            MB_RxEnable();
            s_mb.rx_len     = 0U;
            s_mb.rx_silence = 0U;
            s_mb.rx_timeout = 0U;
            return;
        }

        s_mb.rx_buf[s_mb.rx_len++] = (uint8_t)(rxbyte & 0xFFU);
        s_mb.rx_silence = 0U;   /* Reset silence counter on each received byte */
    }
    SCI_clearInterruptStatus(SCIA_BASE, SCI_INT_RXFF);

    /* Mark common Modbus request frames complete by length. This keeps SCIA
     * responsive even if the 1 ms timer cadence is disturbed. */
    {
        uint16_t expected_len = MB_ExpectedRxLen();
        if((expected_len != 0U) && (s_mb.rx_len >= expected_len))
        {
            s_mb.frame_ready = 1U;
            return;
        }
    }

}

/*============================================================================
 * MB_TimeTick1ms() – Stable Modbus timing from CPU2 Timer0
 *
 * RX polling may run faster from the CPU1 IPC ISR, but silence and timeout
 * durations must never vary with CPU1 switching/PWM frequency.
 *===========================================================================*/
#pragma CODE_SECTION(MB_TimeTick1ms, ".TI.ramfunc")
void MB_TimeTick1ms(void)
{
    if(s_mb.tx_active || s_mb.tx_shift_wait || s_mb.frame_ready)
        return;

    if(s_mb.rx_len == 0U)
    {
        s_mb.rx_silence = 0U;
        s_mb.rx_timeout = 0U;
        return;
    }

    if(++s_mb.rx_timeout >= MB_RX_TIMEOUT_TICKS)
    {
        SCI_resetRxFIFO(SCIA_BASE);
        SCI_clearInterruptStatus(SCIA_BASE, SCI_INT_RXFF);
        s_mb.rx_len     = 0U;
        s_mb.rx_silence = 0U;
        s_mb.rx_timeout = 0U;
        return;
    }

    if((s_mb.rx_len >= 6U) && (++s_mb.rx_silence >= MB_RX_SILENCE_TICKS))
    {
        s_mb.frame_ready = 1U;
    }
}

/*============================================================================
 * MB_Task()  –  Called from the background loop
 *
 * Stage 1 (TX): Feed bytes from tx_buf into the SCI FIFO non-blocking, then
 *               poll true hardware TX completion and release RS-485 DE.
 *
 * Stage 2 (RX): Process a completed frame when MB_RxTick() sets frame_ready.
 *               Validates address and CRC, dispatches to MB_ProcessFrame().
 *===========================================================================*/
void MB_Task(void)
{

    /* ── Stage 1: drain tx_buf into SCI TX FIFO (non-blocking)                 */
    if(s_mb.tx_active)
    {
        while(s_mb.tx_ptr < s_mb.tx_len)
        {
            if(SCI_getTxFIFOStatus(SCIA_BASE) == SCI_FIFO_TX16)
                return;   /* FIFO full — resume next MB_Task call */
            SCI_writeCharNonBlocking(SCIA_BASE, s_mb.tx_buf[s_mb.tx_ptr++]);
        }
        /* All bytes queued into FIFO — transition to shift-register drain     */
        s_mb.tx_shift_wait = 1U;
        s_mb.tx_active     = 0U;
        return;
    }

    /* Poll in the fast background loop so DE is released promptly after the
     * final stop bit.  Keep tx_shift_wait asserted until the one-time echo
     * flush is complete, so the RX ISR cannot race this handoff. */
    if(s_mb.tx_shift_wait)
    {
        if(MB_TxCompletelyIdle() == 0U)
            return;

        MB_RxEnable();
        SCI_resetRxFIFO(SCIA_BASE);
        SCI_clearInterruptStatus(SCIA_BASE, SCI_INT_RXFF);
        s_mb.rx_len       = 0U;
        s_mb.rx_silence   = 0U;
        s_mb.rx_timeout   = 0U;
        s_mb.tx_shift_wait = 0U;
        return;
    }

    /* ── Stage 2: process frame flagged by MB_RxTick()                         */
    if(!s_mb.frame_ready)
        return;

    /* Validate: minimum frame size (addr+fc+data+crc = 6 bytes) and address  */
    if((s_mb.rx_len >= 6U) && (MB_IsAcceptedSlave(s_mb.rx_buf[0]) != 0U))
    {
        uint16_t crc_rx   = (uint16_t)s_mb.rx_buf[s_mb.rx_len - 2U] |
                           ((uint16_t)s_mb.rx_buf[s_mb.rx_len - 1U] << 8U);
        uint16_t crc_calc = MB_CRC16(s_mb.rx_buf, s_mb.rx_len - 2U);

        if(crc_rx == crc_calc)
        {
            s_req_slave_addr = s_mb.rx_buf[0];
            s_mb.rx_frame_count++;
            MB_ProcessFrame();   /* may set tx_active via MB_SendResponse     */
        }
        else
        {
            s_mb.crc_error_count++;
        }
    }

    /* Reset data first and release frame_ready last.  This flag is the
     * ISR/background ownership handoff for the RX buffer and counters. */
    s_mb.rx_len      = 0U;
    s_mb.rx_silence  = 0U;
    s_mb.rx_timeout  = 0U;
    s_mb.frame_ready = 0U;
}
