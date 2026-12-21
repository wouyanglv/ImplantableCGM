/******************************************************************************

@file  app_data_stream.c

@brief Application layer for the Data Stream profile: parses a custom
       framed command protocol coming in over DataIn, and sends ADC
       readings back out over DataOut notifications.

Packet format (same framing as used on the reference Zephyr/NUS project):
  [0xAA][0x55][CMD_ID][TOTAL][SEQ][LEN][Payload...][CRC_L][CRC_H]
    TOTAL = total number of packets in this transfer (1 for single-packet)
    SEQ   = packet sequence number, starting at 0
    LEN   = byte count from the header through the end of Payload
             (i.e. total packet length minus the 2 CRC bytes)
    CRC   = CRC-16/CCITT over bytes [0 .. LEN-1], little-endian (L, H)

Commands handled here:
  CMD 0x01 - Read ADC: no payload needed. Replies on DataOut with a
             CMD 0x81 packet (matches the phone app's existing
             processVoltageCurrentData parser) whose payload is:
               float voltage (mV, little-endian) = V(A10) - V(A11)
               float current (nA, little-endian) = voltage / 500k ohm
             i.e. the differential voltage across a 500k sense resistor
             between A10 and A11, and the resulting current through it.

Group: WCS, BTS
Target Device: cc23xx

******************************************************************************/

//*****************************************************************************
//! Includes
//*****************************************************************************
#include <string.h>
#include <stdint.h>
#include <stdio.h>
#include "ti_ble_config.h"
#include "ti/ble/stack_util/icall/app/icall.h"
#include "ti/ble/app_util/framework/bleapputil_api.h"
#include <ti/ble/profiles/data_stream/data_stream_profile.h>
#include "ti/ble/app_util/menu/menu_module.h"
#include <app_main.h>

//*****************************************************************************
//! Defines
//*****************************************************************************
#define PKT_HEADER_0   0xAA
#define PKT_HEADER_1   0x55
#define PKT_IDX_CMD    2
#define PKT_IDX_TOTAL  3
#define PKT_IDX_SEQ    4
#define PKT_IDX_LEN    5
#define PKT_FIXED_HDR  6    /* AA 55 CMD TOTAL SEQ LEN */
#define PKT_CRC_SIZE   2
#define PKT_MIN_TOTAL  (PKT_FIXED_HDR + PKT_CRC_SIZE)

#define CMD_READ_ADC          0x01
#define CMD_SET_CHRONO_PARAMS 0x02
#define CMD_READ_ADC_REPLY    0x81
#define CMD_CHRONO_DATA       0x84 /* matches the phone app's processPacketType84 */

#define ADC_REF_MV          2500.0f   /* internal fixed 2.5V ADC reference - must match ReadAdcChannel() in main_freertos.c */
#define ADC_MAX_CODE        4095.0f   /* 12-bit */
#define SENSE_RESISTOR_OHM  500000.0f /* 500k ohm between A10 and A11 */

//*****************************************************************************
//! Typedefs
//*****************************************************************************
typedef struct {
    float se0_potential;      /* SE electrode potential setpoint (mV) - not applied by this ADC-only build, kept for protocol compatibility */
    float re0_potential;      /* RE electrode potential setpoint (mV) - same, not applied */
    float sampling_rate;      /* Sampling rate (Hz) - actually drives StartChronoSampling() */
    float sampling_duration;  /* Sampling duration (s) - actually drives StartChronoSampling() */
    float current_range;      /* Current range - not applied, SENSE_RESISTOR_OHM above is fixed */
    float pga_gain;           /* PGA gain - not applied by this ADC-only build */
} chrono_params_t;

/* Heap-allocated (ICall_malloc) and handed to BLEAppUtil_invokeFunction so
 * SendChronoDataCB runs safely on BLEAppUtil_Task. The framework frees this
 * automatically after the callback returns - do not free it ourselves. */
typedef struct {
    float timeS;
    float currentUA;
} ChronoDataMsg_t;

//*****************************************************************************
//! Externs
//*****************************************************************************
/* Implemented in main_freertos.c - reads a single 12-bit ADC channel
 * (channel is the device's analog input number: 1, 7, 10 or 11). */
extern uint16_t ReadAdcChannel(uint8_t channel);
/* Implemented in main_freertos.c - acquire/release ADC0 power. Call
 * AdcPowerOn() before a batch of ReadAdcChannel() calls and AdcPowerOff()
 * right after, so the ADC domain is only powered while actually in use. */
extern void AdcPowerOn(void);
extern void AdcPowerOff(void);
/* Implemented in main_freertos.c - blocking print over UART0 (DIO18). */
extern void DebugUart_print(const char *str);
/* Implemented in main_freertos.c - kicks off the ChronoSampleTask_fxn
 * task to run a timed A10/A11 current-sampling sweep. Returns immediately;
 * does not block BLEAppUtil_Task. */
extern void StartChronoSampling(float rateHz, float durationS, uint32_t oversampleCount);
/* Oversampling count used when CMD 0x02 has no 7th field (e.g. the iOS app's
 * 24-byte payload). Defined in main_freertos.c. */
extern const uint32_t ChronoDefaultOversampleCount;

//*****************************************************************************
//! Local functions
//*****************************************************************************
static void DS_onCccUpdateCB(uint16 connHandle, uint16 pValue);
static void DS_incomingDataCB(uint16 connHandle, char *pValue, uint16 len);
static void ProcessPacket(const uint8_t *buf, uint16_t totalLen);
static void HandleReadAdcCmd(void);
static void HandleSetChronoParamsCmd(const uint8_t *payload, uint8_t payloadLen);
static void SendPacket(uint8_t cmdId, const uint8_t *payload, uint8_t payloadLen);
static void SendChronoDataCB(char *pData);
static void RequestPowerSavingConnParamsCB(char *pData);

//*****************************************************************************
//! Globals
//*****************************************************************************
/* Most recently received chronoamperometry parameters (CMD 0x02) */
static chrono_params_t chronoParams;

//*****************************************************************************
//! Application callback
//*****************************************************************************
static DSP_cb_t dataStream_profileCBs =
{
  DS_onCccUpdateCB,
  DS_incomingDataCB
};

//*****************************************************************************
//! CRC-16/CCITT (poly 0x1021, init 0xFFFF)
//*****************************************************************************
static uint16_t Crc16Calc(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    uint16_t i;
    int j;

    for (i = 0; i < len; i++)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (j = 0; j < 8; j++)
        {
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
        }
    }
    return crc;
}

//*****************************************************************************
//! Build and send one single-packet frame over DataOut
//*****************************************************************************
static void SendPacket(uint8_t cmdId, const uint8_t *payload, uint8_t payloadLen)
{
    uint8_t pktLen = PKT_FIXED_HDR + payloadLen;
    uint8_t buf[PKT_FIXED_HDR + 64 + PKT_CRC_SIZE]; /* 64 bytes of payload headroom */
    uint16_t crc;

    if (payloadLen > 64)
    {
        return;
    }

    buf[0] = PKT_HEADER_0;
    buf[1] = PKT_HEADER_1;
    buf[2] = cmdId;
    buf[3] = 1;  /* TOTAL */
    buf[4] = 0;  /* SEQ */
    buf[5] = pktLen;
    if (payloadLen > 0)
    {
        memcpy(buf + PKT_FIXED_HDR, payload, payloadLen);
    }

    crc = Crc16Calc(buf, pktLen);
    buf[pktLen]     = (uint8_t)(crc & 0xFF);
    buf[pktLen + 1] = (uint8_t)(crc >> 8);

    DSP_sendData(buf, pktLen + PKT_CRC_SIZE);
}

//*****************************************************************************
//! Runs on BLEAppUtil_Task (via BLEAppUtil_invokeFunction) - safe to touch
//! the BLE stack here. pData is freed automatically by the framework after
//! this returns; do not free it here.
//*****************************************************************************
static void SendChronoDataCB(char *pData)
{
    ChronoDataMsg_t *msg = (ChronoDataMsg_t *)pData;
    uint8_t payload[8];

    memcpy(payload,     &msg->timeS,     4);
    memcpy(payload + 4, &msg->currentUA, 4);

    SendPacket(CMD_CHRONO_DATA, payload, sizeof(payload));
}

//*****************************************************************************
//! Called from ChronoSampleTask_fxn (main_freertos.c) - a different task
//! than BLEAppUtil_Task, so it cannot call BLE stack APIs directly here.
//! Instead it hands the data off via BLEAppUtil_invokeFunction, which calls
//! SendChronoDataCB from the correct (BLEAppUtil_Task) context.
//*****************************************************************************
void SendChronoDataPacket(float timeS, float currentUA)
{
    ChronoDataMsg_t *msg = (ChronoDataMsg_t *)ICall_malloc(sizeof(ChronoDataMsg_t));

    if (msg == NULL)
    {
        return;
    }

    msg->timeS = timeS;
    msg->currentUA = currentUA;

    BLEAppUtil_invokeFunction(SendChronoDataCB, (char *)msg);
}

/* DEFAULT_DESIRED_CONN_TIMEOUT (600 * 10ms = 6s) is too short to pair with
 * DEFAULT_DESIRED_MAX_CONN_INTERVAL (800 * 1.25ms = 1s) and
 * DEFAULT_DESIRED_PERIPHERAL_LATENCY (4): the BLE spec requires
 * connTimeout > 2 * (connLatency + 1) * connIntervalMax, i.e. > 10s here.
 * Using the SysConfig-generated timeout as-is makes this request invalid,
 * so the stack rejects it before it ever reaches the peer - silently, since
 * the status below isn't checked. 1100 (11s) clears the 10s floor. */
#define POWER_SAVING_CONN_TIMEOUT 1100

//*****************************************************************************
//! Runs on BLEAppUtil_Task - requests the SysConfig-desired (power-saving)
//! connection interval/latency. Without this, a connection left idle after a
//! burst of Chrono notifications stays parked at whatever (possibly much
//! faster) interval the phone bumped it to for the transfer, so current
//! never drops back down while still connected.
//*****************************************************************************
static void RequestPowerSavingConnParamsCB(char *pData)
{
    uint16_t connHandle = Connection_getConnhandle(0);

    if (connHandle != LINKDB_CONNHANDLE_INVALID)
    {
        gapUpdateLinkParamReq_t req =
        {
            .connectionHandle = connHandle,
            .intervalMin      = DEFAULT_DESIRED_MIN_CONN_INTERVAL,
            .intervalMax      = DEFAULT_DESIRED_MAX_CONN_INTERVAL,
            .connLatency      = DEFAULT_DESIRED_PERIPHERAL_LATENCY,
            .connTimeout      = POWER_SAVING_CONN_TIMEOUT
        };

        BLEAppUtil_paramUpdateReq(&req);
    }
}

//*****************************************************************************
//! Called from ChronoSampleTask_fxn (main_freertos.c) right after a sampling
//! run finishes - a different task than BLEAppUtil_Task, so it cannot call
//! BLE stack APIs directly here.
//*****************************************************************************
void RequestPowerSavingConnParams(void)
{
    BLEAppUtil_invokeFunctionNoData(RequestPowerSavingConnParamsCB);
}

//*****************************************************************************
//! CMD 0x01 handler: A10/A11 differential voltage -> current over 500k,
//! reply with CMD 0x81 (voltage mV, current uA - both little-endian floats)
//*****************************************************************************
static void HandleReadAdcCmd(void)
{
    uint16_t codeA10, codeA11;
    float vA10_mV, vA11_mV, diff_mV, current_uA;
    uint8_t payload[8];
    char line[96];

    AdcPowerOn();
    codeA10 = ReadAdcChannel(10);
    codeA11 = ReadAdcChannel(11);
    AdcPowerOff();

    vA10_mV = ((float)codeA10 * ADC_REF_MV) / ADC_MAX_CODE;
    vA11_mV = ((float)codeA11 * ADC_REF_MV) / ADC_MAX_CODE;
    diff_mV = vA10_mV - vA11_mV;

    /* I = V / R. V is in mV (1e-3 V), R is in ohm, so I is in 1e-3 A (mA)...
     * convert to uA: I_uA = (diff_mV * 1e-3 / R) * 1e6 = diff_mV * 1e3 / R */
    current_uA = (diff_mV * 1.0e3f) / SENSE_RESISTOR_OHM;

    snprintf(line, sizeof(line),
             "DataStream: A10=%.2fmV A11=%.2fmV diff=%.2fmV current=%.2fuA\r\n",
             vA10_mV, vA11_mV, diff_mV, current_uA);
    DebugUart_print(line);

    /* Pack as two little-endian IEEE-754 floats: voltage, then current */
    memcpy(payload,     &diff_mV,    4);
    memcpy(payload + 4, &current_uA, 4);

    SendPacket(CMD_READ_ADC_REPLY, payload, sizeof(payload));
}

//*****************************************************************************
//! CMD 0x02 handler: parse payload as chrono_params_t and store it
//*****************************************************************************
static void HandleSetChronoParamsCmd(const uint8_t *payload, uint8_t payloadLen)
{
    char line[160];

    if (payloadLen < (uint8_t)sizeof(chrono_params_t))
    {
        snprintf(line, sizeof(line),
                 "DataStream: CMD 0x02 payload too short (%u < %u)\r\n",
                 payloadLen, (unsigned int)sizeof(chrono_params_t));
        DebugUart_print(line);
        return;
    }

    memcpy(&chronoParams, payload, sizeof(chrono_params_t));

    /* Optional 7th field [24..27] of the payload: oversampling count N,
     * uint32 little-endian (sent by the PC host for the 8mm Board). Without
     * it the previous fixed count is kept, so older senders behave as before. */
    uint32_t oversampleCount = ChronoDefaultOversampleCount;
    if (payloadLen >= (uint8_t)(sizeof(chrono_params_t) + sizeof(uint32_t)))
    {
        memcpy(&oversampleCount, payload + sizeof(chrono_params_t), sizeof(uint32_t));
    }

    snprintf(line, sizeof(line),
             "DataStream: chrono params se0=%.2f re0=%.2f rate=%.2f dur=%.2f range=%.2f gain=%.2f N=%u\r\n",
             chronoParams.se0_potential,
             chronoParams.re0_potential,
             chronoParams.sampling_rate,
             chronoParams.sampling_duration,
             chronoParams.current_range,
             chronoParams.pga_gain,
             (unsigned int)oversampleCount);
    DebugUart_print(line);

    /* Kick off the timed sampling run (non-blocking - runs on its own task).
     * chronoParams.sampling_duration arrives from the PC host in seconds. */
    StartChronoSampling(chronoParams.sampling_rate, chronoParams.sampling_duration, oversampleCount);
}

//*****************************************************************************
//! Parse and validate one incoming frame, then dispatch on CMD_ID
//*****************************************************************************
static void ProcessPacket(const uint8_t *buf, uint16_t totalLen)
{
    uint8_t pktLen;
    uint16_t crcCalc;
    uint16_t crcRecv;
    uint8_t cmdId;
    char line[64];
    uint16_t i;

    /* Print the raw bytes received, regardless of whether they parse ok.
     * One byte at a time (like the reference code) - no accumulating
     * buffer index, so there is nothing here that can overflow. */
    snprintf(line, sizeof(line), "RX [%u bytes]:", totalLen);
    DebugUart_print(line);
    for (i = 0; i < totalLen; i++)
    {
        snprintf(line, sizeof(line), " %02X", buf[i]);
        DebugUart_print(line);
    }
    DebugUart_print("\r\n");

    if (totalLen < PKT_MIN_TOTAL)
    {
        DebugUart_print("DataStream: packet too short\r\n");
        return;
    }

    if (buf[0] != PKT_HEADER_0 || buf[1] != PKT_HEADER_1)
    {
        DebugUart_print("DataStream: bad header\r\n");
        return;
    }

    pktLen = buf[PKT_IDX_LEN];
    if (totalLen != (uint16_t)(pktLen + PKT_CRC_SIZE))
    {
        DebugUart_print("DataStream: length mismatch\r\n");
        return;
    }

    crcCalc = Crc16Calc(buf, pktLen);
    crcRecv = ((uint16_t)buf[pktLen + 1] << 8) | buf[pktLen];
    if (crcCalc != crcRecv)
    {
        snprintf(line, sizeof(line), "DataStream: CRC error (calc=0x%04X recv=0x%04X)\r\n",
                 crcCalc, crcRecv);
        DebugUart_print(line);
        return;
    }

    cmdId = buf[PKT_IDX_CMD];
    snprintf(line, sizeof(line), "DataStream: valid packet, CMD=0x%02X\r\n", cmdId);
    DebugUart_print(line);

    switch (cmdId)
    {
        case CMD_READ_ADC:
            HandleReadAdcCmd();
            break;

        case CMD_SET_CHRONO_PARAMS:
            HandleSetChronoParamsCmd(buf + PKT_FIXED_HDR, (uint8_t)(pktLen - PKT_FIXED_HDR));
            break;

        default:
            snprintf(line, sizeof(line), "DataStream: unknown CMD 0x%02X\r\n", cmdId);
            DebugUart_print(line);
            break;
    }
}

//*****************************************************************************
//! Callback from Data_Stream_Profile: client characteristic config update
//*****************************************************************************
static void DS_onCccUpdateCB(uint16 connHandle, uint16 pValue)
{
    char line[64];
    snprintf(line, sizeof(line), "DataStream: CCC update, connHandle=%u value=%u\r\n",
             connHandle, pValue);
    DebugUart_print(line);
}

//*****************************************************************************
//! Callback from Data_Stream_Profile: data written by the peer (phone)
//*****************************************************************************
static void DS_incomingDataCB(uint16 connHandle, char *pValue, uint16 len)
{
    ProcessPacket((const uint8_t *)pValue, len);
}

//*****************************************************************************
//! DataStream_start - called from App_StackInitDoneHandler
//*****************************************************************************
bStatus_t DataStream_start(void)
{
    return DSP_start(&dataStream_profileCBs);
}
