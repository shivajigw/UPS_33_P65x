/*******************************************************************************
 * hmi_comm.c
 * TMS320F28P650DK8  –  UPS_33_P65x  CPU2
 * HMI Communication – SCIA (GPIO12 TX pin4, GPIO13 RX pin5, GPIO53 DE pin97)
 * Protocol: Custom RS-485 ASCII or binary protocol for HMI display panel.
 * Baud rate: 115200 (HMI panel setting).
 *
 * Frame format (binary, little-endian):
 *   [0x55][0xAA][LEN(1)][CMD(1)][PAYLOAD(LEN bytes)][CRC8(1)]
 *
 * Commands from HMI:
 *   0x01: Request status page
 *   0x02: Request metering page
 *   0x03: Request fault log
 *   0x10: Set time (sync RTC)
 *   0x20: Send control command (start/stop/reset)
 *
 * Response from UPS:
 *   0x81: Status page data
 *   0x82: Metering page data
 *   0x83: Fault log page
 ******************************************************************************/

#include "../include/F28P65x_Device.h"
#include "../include/ups_metering.h"
#include <string.h>

#define HMI_BAUD            115200U
#define HMI_SOF1            0x55U
#define HMI_SOF2            0xAAU
#define HMI_MAX_PAYLOAD     128U
#define HMI_FRAME_OVERHEAD  5U   /* SOF1+SOF2+LEN+CMD+CRC = 5 bytes */

#define HMI_CMD_STATUS      0x01U
#define HMI_CMD_METERING    0x02U
#define HMI_CMD_FAULT_LOG   0x03U
#define HMI_CMD_SET_TIME    0x10U
#define HMI_CMD_CONTROL     0x20U

#define HMI_RESP_STATUS     0x81U
#define HMI_RESP_METERING   0x82U
#define HMI_RESP_FAULT_LOG  0x83U

#pragma DATA_SECTION(s_hmi_tx_buf, ".hmi_buf")
static uint8_t s_hmi_tx_buf[HMI_MAX_PAYLOAD + HMI_FRAME_OVERHEAD];

#pragma DATA_SECTION(s_hmi_rx_buf, ".hmi_buf")
static uint8_t s_hmi_rx_buf[HMI_MAX_PAYLOAD + HMI_FRAME_OVERHEAD];

static uint16_t s_rx_idx      = 0U;
static uint16_t s_rx_ready    = 0U;

extern MeteringData_t   g_meter;
extern SequencerState_t g_seq_state;

/* RTC sync callback (implemented in rtc_comm.c) */
extern void RTC_SetTime(uint16_t year, uint8_t month, uint8_t day,
                        uint8_t hour, uint8_t minute, uint8_t second);

/* Sequencer command callbacks */
extern void Seq_SetStartCmd(void);
extern void Seq_SetStopCmd(void);
extern void Seq_SetResetCmd(void);

/*============================================================================
 * HMI_CRC8()
 *===========================================================================*/
static uint8_t HMI_CRC8(const uint8_t *buf, uint16_t len)
{
    uint8_t crc = 0x00U;
    uint16_t i, b;
    for(i = 0U; i < len; i++)
    {
        crc ^= buf[i];
        for(b = 0U; b < 8U; b++)
        {
            if(crc & 0x80U) { crc = (uint8_t)((crc << 1U) ^ 0x07U); }
            else              { crc <<= 1U; }
        }
    }
    return crc;
}

/*============================================================================
 * HMI_Init()
 *===========================================================================*/
void HMI_Init(void)
{
    SCI_setConfig(SCIA_BASE, LSPCLK_HZ, HMI_BAUD,
                  SCI_CONFIG_WLEN_8 | SCI_CONFIG_STOP_ONE | SCI_CONFIG_PAR_NONE);
    SCI_enableModule(SCIA_BASE);
    SCI_enableFIFO(SCIA_BASE);
    SCI_resetRxFIFO(SCIA_BASE);
    SCI_resetTxFIFO(SCIA_BASE);
    s_rx_idx   = 0U;
    s_rx_ready = 0U;
}

/*============================================================================
 * HMI_SendFrame()  –  Build and transmit a framed response
 *===========================================================================*/
static void HMI_SendFrame(uint8_t cmd, const uint8_t *payload, uint16_t pay_len)
{
    if(pay_len > HMI_MAX_PAYLOAD) { return; }
    uint16_t i;
    s_hmi_tx_buf[0] = HMI_SOF1;
    s_hmi_tx_buf[1] = HMI_SOF2;
    s_hmi_tx_buf[2] = (uint8_t)pay_len;
    s_hmi_tx_buf[3] = cmd;
    for(i = 0U; i < pay_len; i++) { s_hmi_tx_buf[4U + i] = payload[i]; }
    s_hmi_tx_buf[4U + pay_len] = HMI_CRC8(s_hmi_tx_buf, 4U + pay_len);
    uint16_t total = 5U + pay_len;

    GPIO_writePin(53U, 1U);   /* TX direction */
    for(i = 0U; i < total; i++)
    {
        SCI_writeCharBlockingFIFO(SCIA_BASE, s_hmi_tx_buf[i]);
    }
    while(SCI_getTxFIFOStatus(SCIA_BASE) != SCI_FIFO_TX0) {}
    GPIO_writePin(53U, 0U);   /* RX direction */
}

/*============================================================================
 * HMI_SendStatus()  –  Pack and send current UPS status
 *===========================================================================*/
static void HMI_SendStatus(void)
{
    uint8_t buf[20];
    buf[0]  = (uint8_t)g_seq_state;
    buf[1]  = (uint8_t)((uint16_t)(g_meter.vout_u_rms_V) >> 8U);
    buf[2]  = (uint8_t)((uint16_t)(g_meter.vout_u_rms_V) & 0xFFU);
    buf[3]  = (uint8_t)((uint16_t)(g_meter.vout_avg_rms_V) >> 8U);
    buf[4]  = (uint8_t)((uint16_t)(g_meter.vout_avg_rms_V) & 0xFFU);
    buf[5]  = (uint8_t)((uint16_t)(g_meter.pout_total_kW * 10.0f) >> 8U);
    buf[6]  = (uint8_t)((uint16_t)(g_meter.pout_total_kW * 10.0f) & 0xFFU);
    buf[7]  = (uint8_t)((uint16_t)(g_meter.pout_load_pct * 10.0f) >> 8U);
    buf[8]  = (uint8_t)((uint16_t)(g_meter.pout_load_pct * 10.0f) & 0xFFU);
    buf[9]  = (uint8_t)((uint16_t)(g_meter.batt_soc_pct * 10.0f) >> 8U);
    buf[10] = (uint8_t)((uint16_t)(g_meter.batt_soc_pct * 10.0f) & 0xFFU);
    buf[11] = (uint8_t)((uint16_t)(g_meter.vbatt_V) >> 8U);
    buf[12] = (uint8_t)((uint16_t)(g_meter.vbatt_V) & 0xFFU);
    buf[13] = (uint8_t)((uint16_t)(g_meter.vdc_total_V) >> 8U);
    buf[14] = (uint8_t)((uint16_t)(g_meter.vdc_total_V) & 0xFFU);
    buf[15] = (uint8_t)((uint16_t)(g_meter.temp_max_c * 10.0f) >> 8U);
    buf[16] = (uint8_t)((uint16_t)(g_meter.temp_max_c * 10.0f) & 0xFFU);
    buf[17] = (uint8_t)((uint16_t)(g_meter.grid_freq_hz * 100.0f) >> 8U);
    buf[18] = (uint8_t)((uint16_t)(g_meter.grid_freq_hz * 100.0f) & 0xFFU);
    buf[19] = (uint8_t)(g_meter.pout_pf * 100.0f);
    HMI_SendFrame(HMI_RESP_STATUS, buf, 20U);
}

/*============================================================================
 * HMI_ProcessRx()  –  Parse received HMI command
 *===========================================================================*/
static void HMI_ProcessRx(void)
{
    if(s_rx_idx < 5U) { return; }
    if(s_hmi_rx_buf[0] != HMI_SOF1 || s_hmi_rx_buf[1] != HMI_SOF2) {
        s_rx_idx = 0U; return;
    }
    uint16_t pay_len = s_hmi_rx_buf[2];
    uint16_t total   = 5U + pay_len;
    if(s_rx_idx < total) { return; }

    /* Verify CRC */
    uint8_t rx_crc   = s_hmi_rx_buf[total - 1U];
    uint8_t calc_crc = HMI_CRC8(s_hmi_rx_buf, total - 1U);
    if(rx_crc != calc_crc) { s_rx_idx = 0U; return; }

    uint8_t cmd = s_hmi_rx_buf[3];
    switch(cmd)
    {
        case HMI_CMD_STATUS:   HMI_SendStatus();  break;
        case HMI_CMD_CONTROL:
            if(pay_len >= 1U) {
                if(s_hmi_rx_buf[4] == 0x01U) Seq_SetStartCmd();
                if(s_hmi_rx_buf[4] == 0x00U) Seq_SetStopCmd();
                if(s_hmi_rx_buf[4] == 0x02U) Seq_SetResetCmd();
            }
            break;
        case HMI_CMD_SET_TIME:
            if(pay_len >= 7U) {
                uint16_t yr = ((uint16_t)s_hmi_rx_buf[4] << 8U) | s_hmi_rx_buf[5];
                RTC_SetTime(yr, s_hmi_rx_buf[6], s_hmi_rx_buf[7],
                            s_hmi_rx_buf[8], s_hmi_rx_buf[9], s_hmi_rx_buf[10]);
            }
            break;
        default: break;
    }
    s_rx_idx = 0U;
}

/*============================================================================
 * HMI_Comm_10ms()  –  Called from 10ms background
 *===========================================================================*/
void HMI_Comm_10ms(const MeteringData_t *m, SequencerState_t state)
{
    (void)m; (void)state;

    /* Drain SCIA RX FIFO */
    while(SCI_getRxFIFOStatus(SCIA_BASE) != SCI_FIFO_RX0)
    {
        if(s_rx_idx < (uint16_t)(HMI_MAX_PAYLOAD + HMI_FRAME_OVERHEAD))
        {
            s_hmi_rx_buf[s_rx_idx++] = (uint8_t)(SCI_readCharNonBlocking(SCIA_BASE));
        }
        else
        {
            (void)SCI_readCharNonBlocking(SCIA_BASE);
            s_rx_idx = 0U;
        }
    }

    /* Try to process a complete frame */
    HMI_ProcessRx();

    /* Periodic unsolicited status push every ~1 s (called at 10ms → 100 ticks) */
    static uint16_t s_push_cnt = 0U;
    s_push_cnt++;
    if(s_push_cnt >= 100U)
    {
        s_push_cnt = 0U;
        HMI_SendStatus();
    }
}
