/*******************************************************************************
 * modbus_rtu.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * Modbus RTU Slave – SCIB (GPIO14 TX pin6, GPIO11 RX pin2, GPIO51 DE pin95)
 * Baud rate: 9600 / 19200 / 38400 (Modbus-settable, default 19200)
 * RS-485 direction: GPIO51 (1=TX, 0=RX)
 *
 * Register map:
 * ─────────────────────────────────────────────────────────────────────────────
 * Holding Registers (0x03 read, 0x06/0x10 write):
 *   0x0000: UPS Start/Stop command (1=start, 0=stop)
 *   0x0001: Bypass command (1=bypass)
 *   0x0002: Fault reset command (1=reset, auto-clears)
 *   0x0003: DC bus voltage reference (V × 10, e.g. 8000 = 800.0 V)
 *   0x0004: DC bus mode (0=fixed, 1=variable)
 *   0x0005: Switching frequency (Hz, 5000–10000)
 *   0x0006: Battery charge current reference (A × 10)
 *   0x0007: Battery charge voltage reference (V × 10)
 *   0x0008: Battery test DOD (% × 10)
 *   0x0009: DC OV slow threshold (V × 10)
 *   0x000A: DC OV slow delay (ms)
 *   0x000B–0x001F: Reserved
 *   0x0020–0x002F: Baud rate, address, misc config (stored in FRAM)
 *
 * Input Registers (0x04 read only):
 *   0x0000: Sequencer state
 *   0x0001: CPU1 fault flags low word
 *   0x0002: CPU1 fault flags high word
 *   0x0003: CPU2 fault flags low word
 *   0x0004: Output voltage U RMS (V × 10)
 *   0x0005: Output voltage V RMS (V × 10)
 *   0x0006: Output voltage W RMS (V × 10)
 *   0x0007: Output current U RMS (A × 10)
 *   0x0008: Output current V RMS (A × 10)
 *   0x0009: Output current W RMS (A × 10)
 *   0x000A: Input voltage R RMS (V × 10)
 *   0x000B: Input voltage Y RMS (V × 10)
 *   0x000C: Input voltage B RMS (V × 10)
 *   0x000D: DC bus voltage (V × 10)
 *   0x000E: Battery voltage (V × 10)
 *   0x000F: Battery current (A × 10, signed)
 *   0x0010: Battery SOC (% × 10)
 *   0x0011: Output active power (kW × 100)
 *   0x0012: Output apparent power (kVA × 100)
 *   0x0013: Output power factor (× 1000)
 *   0x0014: Output load (% × 10)
 *   0x0015: Grid frequency (Hz × 100)
 *   0x0016: Max temperature (°C × 10)
 *   0x0017: Max temperature channel
 * ─────────────────────────────────────────────────────────────────────────────
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/modbus_regs.h"
#include "../include/ups_metering.h"
#include "../include/ipc_shared.h"
#include <string.h>

/* Central Modbus parameter store — defined here, extern'd in fram.c and others */
MbParams_t g_mb_params;

/*============================================================================
 * MODBUS PROTOCOL CONSTANTS
 *===========================================================================*/
#define MB_SLAVE_ADDR_DEFAULT   1U
#define MB_BAUD_DEFAULT         19200U
#define MB_RX_SILENCE_TICKS     35U    /* 3.5 char times at 19200 baud, 1ms tick */
#define MB_RX_TIMEOUT_TICKS     1000U  /* 1 s frame timeout */
#define MB_MAX_PDU              256U

/* Function codes */
#define MB_FC_READ_HOLD_REGS    0x03U
#define MB_FC_READ_INPUT_REGS   0x04U
#define MB_FC_WRITE_SINGLE_REG  0x06U
#define MB_FC_WRITE_MULTI_REGS  0x10U

/* Holding register count */
#define MB_HOLD_REG_COUNT       48U
#define MB_INPUT_REG_COUNT      MB_METER_TOTAL_REGS

/*============================================================================
 * MODULE STATE
 *===========================================================================*/
static uint8_t  s_slave_addr   = MB_SLAVE_ADDR_DEFAULT;
static uint8_t  s_rx_buf[MB_MAX_PDU];
static uint8_t  s_tx_buf[MB_MAX_PDU];
static uint16_t s_rx_len       = 0U;
static uint16_t s_silence_cnt  = 0U;
static uint16_t s_frame_ready  = 0U;
static uint16_t s_hold_regs[MB_HOLD_REG_COUNT];
static uint16_t s_input_regs[MB_INPUT_REG_COUNT];

/* Extern references */
extern MeteringData_t    g_meter;
extern SequencerState_t  g_seq_state;
extern volatile uint32_t g_cpu2_fault_flags;
extern volatile Cpu1ToCpu2_t Cpu1ToCpu2Data;
extern volatile Cpu2ToCpu1_t Cpu2ToCpu1Data;
extern volatile uint16_t g_pending_cmd;

/* Sequencer command functions (defined in sequencer.c) */
extern void Seq_SetStartCmd(void);
extern void Seq_SetStopCmd(void);
extern void Seq_SetBypassCmd(void);
extern void Seq_SetResetCmd(void);

/*============================================================================
 * HELPER: CRC-16 (Modbus polynomial 0xA001)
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

/*============================================================================
 * HELPER: Update input registers from live metering data
 *===========================================================================*/
static void MB_UpdateInputRegs(void)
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
    m->vdc_total      = (uint16_t)(g_meter.vdc_total_V * 10.0f);
    m->vbatt          = (uint16_t)(g_meter.vbatt_V * 10.0f);
    m->ibatt          = (uint16_t)((int16_t)(g_meter.ibatt_A * 10.0f));
    m->batt_soc_pct   = (uint16_t)(g_meter.batt_soc_pct * 10.0f);
    m->pout_total_kW  = (uint16_t)(g_meter.pout_total_kW * 100.0f);
    m->sout_total_kVA = (uint16_t)(g_meter.sout_total_kVA * 100.0f);
    m->pout_pf        = (uint16_t)(g_meter.pout_pf * 1000.0f);
    m->pout_load_pct  = (uint16_t)(g_meter.pout_load_pct * 10.0f);
    m->grid_freq_hz   = (uint16_t)(g_meter.grid_freq_hz * 100.0f);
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
    m->vdc_pos        = (uint16_t)(g_meter.vdc_pos_V * 10.0f);
    m->vdc_neg        = (uint16_t)(g_meter.vdc_neg_V * 10.0f);
    m->batt_power_kW  = (uint16_t)((int16_t)(g_meter.batt_power_kW * 100.0f));
    m->iout_avg_rms   = (uint16_t)(g_meter.iout_avg_rms_A * 10.0f);
    m->iin_r_rms      = (uint16_t)(g_meter.iin_r_rms_A * 10.0f);
    m->iin_y_rms      = (uint16_t)(g_meter.iin_y_rms_A * 10.0f);
    m->iin_b_rms      = (uint16_t)(g_meter.iin_b_rms_A * 10.0f);
    m->pout_u_kW      = (uint16_t)((int16_t)(g_meter.pout_u_kW * 100.0f));
    m->pout_v_kW      = (uint16_t)((int16_t)(g_meter.pout_v_kW * 100.0f));
    m->pout_w_kW      = (uint16_t)((int16_t)(g_meter.pout_w_kW * 100.0f));
    m->qout_total_kVAR = (uint16_t)(g_meter.qout_total_kVAR * 100.0f);
    m->pin_total_kW   = (uint16_t)(g_meter.pin_total_kW * 100.0f);
    m->efficiency_pct = (uint16_t)(g_meter.efficiency_pct * 10.0f);
    m->output_freq_hz = (uint16_t)(g_meter.output_freq_hz * 100.0f);
    m->bypass_freq_hz = (uint16_t)(g_meter.bypass_freq_hz * 100.0f);

    for(ch = 0U; ch < 16U; ch++)
    {
        m->temp_ch[ch] = (uint16_t)(g_meter.temp_c[ch] * 10.0f);
    }
}

/*============================================================================
 * MB_Init()
 *===========================================================================*/
void MB_Init(void)
{
    memset(s_rx_buf,    0, sizeof(s_rx_buf));
    memset(s_tx_buf,    0, sizeof(s_tx_buf));
    memset(s_hold_regs, 0, sizeof(s_hold_regs));

    /* Load default holding register values */
    s_hold_regs[3]  = 8000U;    /* DC bus ref: 800.0 V × 10 */
    s_hold_regs[4]  = 0U;       /* Fixed mode */
    s_hold_regs[5]  = 8000U;    /* Switching freq 8000 Hz */
    s_hold_regs[6]  = 100U;     /* Charge current 10.0 A × 10 */
    s_hold_regs[7]  = 5520U;    /* Charge voltage 552.0 V × 10 */
    s_hold_regs[8]  = 800U;     /* DOD 80.0 % × 10 */
    s_hold_regs[9]  = 8500U;    /* OV slow 850.0 V × 10 */
    s_hold_regs[10] = 10U;      /* OV slow delay 10 ms */

    /* Configure SCIB for RS-485 Modbus */
    SCI_setConfig(SCIB_BASE, LSPCLK_HZ, MB_BAUD_DEFAULT,
                  SCI_CONFIG_WLEN_8 | SCI_CONFIG_STOP_ONE | SCI_CONFIG_PAR_NONE);
    SCI_enableModule(SCIB_BASE);
    SCI_enableFIFO(SCIB_BASE);
    SCI_resetRxFIFO(SCIB_BASE);
    SCI_resetTxFIFO(SCIB_BASE);

    s_rx_len      = 0U;
    s_silence_cnt = 0U;
    s_frame_ready = 0U;
}

/*============================================================================
 * MB_RxTick()  –  Called from ISR_CPU2_TIMER0 every 1 ms
 * Reads available bytes from SCIB FIFO; detects frame end via silence gap.
 *===========================================================================*/
void MB_RxTick(void)
{
    /* Drain SCIB RX FIFO */
    while(SCI_getRxFIFOStatus(SCIB_BASE) != SCI_FIFO_RX0)
    {
        if(s_rx_len < (uint16_t)MB_MAX_PDU)
        {
            s_rx_buf[s_rx_len++] = (uint8_t)(SCI_readCharNonBlocking(SCIB_BASE) & 0xFFU);
        }
        else
        {
            (void)SCI_readCharNonBlocking(SCIB_BASE);   /* Discard overflow  */
        }
        s_silence_cnt = 0U;
    }

    /* Silence gap detection */
    if(s_rx_len > 0U)
    {
        s_silence_cnt++;
        if(s_silence_cnt >= MB_RX_SILENCE_TICKS)
        {
            s_frame_ready = 1U;
            s_silence_cnt = 0U;
        }
    }
}

/*============================================================================
 * MB_ProcessFrame()  –  Called from background loop
 * Validates and responds to a complete Modbus frame.
 *===========================================================================*/
void MB_ProcessFrame(void)
{
    if(!s_frame_ready) { return; }
    s_frame_ready = 0U;

    uint16_t len = s_rx_len;
    s_rx_len = 0U;

    /* Minimum frame: addr(1) + fc(1) + data(min 2) + crc(2) = 6 bytes */
    if(len < 6U) { return; }

    /* Check slave address */
    if(s_rx_buf[0] != s_slave_addr) { return; }

    /* Verify CRC */
    uint16_t rx_crc = ((uint16_t)s_rx_buf[len-1U] << 8U) | s_rx_buf[len-2U];
    uint16_t calc_crc = MB_CRC16(s_rx_buf, len - 2U);
    if(rx_crc != calc_crc) { return; }

    uint8_t  fc      = s_rx_buf[1];
    uint16_t reg_addr = ((uint16_t)s_rx_buf[2] << 8U) | s_rx_buf[3];
    uint16_t reg_cnt  = ((uint16_t)s_rx_buf[4] << 8U) | s_rx_buf[5];
    uint16_t tx_len   = 0U;

    MB_UpdateInputRegs();

    switch(fc)
    {
        case MB_FC_READ_INPUT_REGS:
        {
            if(reg_addr + reg_cnt > (uint16_t)MB_INPUT_REG_COUNT) { return; }
            s_tx_buf[0] = s_slave_addr;
            s_tx_buf[1] = fc;
            s_tx_buf[2] = (uint8_t)(reg_cnt * 2U);
            tx_len = 3U;
            uint16_t i;
            for(i = 0U; i < reg_cnt; i++)
            {
                s_tx_buf[tx_len++] = (uint8_t)(s_input_regs[reg_addr + i] >> 8U);
                s_tx_buf[tx_len++] = (uint8_t)(s_input_regs[reg_addr + i] & 0xFFU);
            }
            break;
        }

        case MB_FC_READ_HOLD_REGS:
        {
            if(reg_addr + reg_cnt > (uint16_t)MB_HOLD_REG_COUNT) { return; }
            s_tx_buf[0] = s_slave_addr;
            s_tx_buf[1] = fc;
            s_tx_buf[2] = (uint8_t)(reg_cnt * 2U);
            tx_len = 3U;
            uint16_t i;
            for(i = 0U; i < reg_cnt; i++)
            {
                s_tx_buf[tx_len++] = (uint8_t)(s_hold_regs[reg_addr + i] >> 8U);
                s_tx_buf[tx_len++] = (uint8_t)(s_hold_regs[reg_addr + i] & 0xFFU);
            }
            break;
        }

        case MB_FC_WRITE_SINGLE_REG:
        {
            uint16_t val = ((uint16_t)s_rx_buf[4] << 8U) | s_rx_buf[5];
            if(reg_addr >= (uint16_t)MB_HOLD_REG_COUNT) { return; }
            s_hold_regs[reg_addr] = val;
            /* Act on write */
            if(reg_addr == 0U) {
                if(val == 1U) Seq_SetStartCmd();
                else          Seq_SetStopCmd();
            }
            if(reg_addr == 1U && val == 1U)  Seq_SetBypassCmd();
            if(reg_addr == 2U && val == 1U)  Seq_SetResetCmd();
            if(reg_addr == 3U) {
                Cpu2ToCpu1Data.vdc_ref_V = (float)val * 0.1f;
                g_pending_cmd = 1U;
            }
            if(reg_addr == 5U) {
                Cpu2ToCpu1Data.sw_freq_hz = (float)val;
                g_pending_cmd = 1U;
            }
            /* Echo back single register write */
            memcpy(s_tx_buf, s_rx_buf, 6U);
            tx_len = 6U;
            break;
        }

        default:
            return;   /* Unsupported function code – no response              */
    }

    if(tx_len == 0U) { return; }

    /* Append CRC and transmit */
    uint16_t resp_crc = MB_CRC16(s_tx_buf, tx_len);
    s_tx_buf[tx_len++] = (uint8_t)(resp_crc & 0xFFU);
    s_tx_buf[tx_len++] = (uint8_t)(resp_crc >> 8U);

    /* Assert RS-485 TX direction */
    GPIO_writePin(51U, 1U);

    uint16_t i;
    for(i = 0U; i < tx_len; i++)
    {
        SCI_writeCharBlockingFIFO(SCIB_BASE, s_tx_buf[i]);
    }
    /* Wait for TX complete then release bus */
    while(SCI_getTxFIFOStatus(SCIB_BASE) != SCI_FIFO_TX0) {}
    GPIO_writePin(51U, 0U);   /* RX mode */
}
