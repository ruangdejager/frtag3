/*
 * FrKernel.c
 *
 * Device command interface Worker - the TAG side of kernelV2. The operator's
 * end lives in FrKernelConsole.c; the frame format and the single-letter
 * command table both ends share live in FrKernel_Protocol.h and
 * FrKernel_Commands.c.
 *
 * What changed from v1, and why
 * -----------------------------
 * v1 opened a "session" on ANY addressed command, at any time the radio
 * happened to be listening - including in the middle of a discovery campaign,
 * on every tag that heard a "tag -devicereq" scan, and on every tag that heard
 * a bulk "tag * ..." command. Each of those sessions held its tag awake for
 * five minutes, and nothing stood the rest of the firmware down while it ran:
 * campaigns, GPS, scheduled wakes and the kernel all fought over the radio,
 * and the campaign-end TX flush then threw the kernel's replies away. Bulk
 * mode was supposed to be silent but two commands still replied, every bulk
 * session ended in a herd-wide "session timed out" transmission, and the
 * reply to a log-stream request was queued behind the stream it started.
 *
 * kernelV2 makes the session explicit and exclusive:
 *
 *   IDLE --(CONNECT inside a connect window, or any UART command)--> ACTIVE
 *   ACTIVE --("x", 5 min without a command, sleep/radio-test command)--> IDLE
 *
 * Connect windows are opened by DeviceDiscovery (see FrKernel.h): 2 min after
 * the shake sequence, and the first 5 s of every discovery wake. While ACTIVE
 * the kernel owns the device - DeviceDiscovery cancels and skips everything
 * else, and MeshNetwork drops all non-kernel, non-OTA traffic - and the AppTask
 * is notified (DEVICE_DISCOVERY_NOTIFY_KERNEL) on every transition, so it
 * reacts at once instead of on a 500 ms poll.
 *
 * Reply rule: a tag replies to a frame if and only if the frame carried its
 * own id. Bulk frames (FRK_ID_BULK) are executed silently and their result is
 * DBG_LOGged locally. One function, FRKERNEL_vReply, applies that rule, so no
 * command handler can bypass it the way v1's "flash recover" did.
 *
 * Transports
 * ----------
 *   UART  UART2_vNotifyOnRX() (overrides the weak HAL callback) -> thread flag
 *         -> drain ring -> accumulate a line -> parse on CR/LF. The line is a
 *         command letter and an optional argument, exactly what the console
 *         would send. Replies go straight back out the UART.
 *   LoRa  MESHNETWORK_vOnFrKernelPacket() (overrides the weak MeshNetwork
 *         callback, parser task) filters the frame - version, direction,
 *         address - and only then queues it, so other tags' replies and log
 *         streams never occupy the 4-slot queue. Replies are REPLY frames.
 * Each command carries a FrkCtx_t saying which transport it came in on and
 * whether it may be answered, so the answer goes back the same way.
 */

#include "FrKernel.h"
#include "FrKernel_Config.h"
#include "FrKernel_Protocol.h"

#include "build_config.h"

/* The console build has its own implementation of the task and the callbacks
 * (FrKernelConsole.c). This file only supplies the tag-side session queries
 * there, as constant "no session" answers, because DeviceDiscovery and
 * MeshNetwork are still compiled into that image and link against them. */
#if defined(FRKERNEL_INTERFACE_LORA_CONSOLE)

void FRKERNEL_vOpenWindow(FrKernelWindow_e eWindow, uint32_t u32Ms) { (void)eWindow; (void)u32Ms; }
void FRKERNEL_vCloseWindow(void) { }
bool FRKERNEL_bWindowOpen(void)  { return false; }
bool FRKERNEL_bIsActive(void)    { return false; }
bool FRKERNEL_bHoldsDevice(void) { return false; }
void FRKERNEL_vEndSession(const char *pcReason) { (void)pcReason; }

#else /* tag: FRKERNEL_INTERFACE_UART and/or FRKERNEL_INTERFACE_LORA */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <inttypes.h>

#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

#include "Battery.h"
#include "SolarPower.h"
#include "MeshNetwork.h"
#include "LoraRadio.h"
#include "DeviceDiscovery.h"

#include "version_config.h"
#include "DbgLog.h"
#include "Log.h"
#include "SelfTest.h"
#include "RadioTestMode.h"     /* RSSI test (kernel B, Q)                    */
#include "stm32wlxx_hal.h"     /* TAMP->BKP2R, HAL_GetUIDw*                  */
#include "Fota.h"
#include "Fota_Config.h"       /* OTA_LORA_CHUNK_LEN, for 'z otx'            */
#include "Flash.h"             /* flash health query / on-demand recovery   */
#include "Flash_SelfTest.h"    /* flash self-test + stress harness          */
#include "Identity.h"          /* serial number: 'n', 'N', status line      */
#include "LoRaWan.h"           /* DevEUI and join state: 'l'                */
#include "Movement.h"          /* filtered-output stream: 'g'               */
#include "SelfTest.h"          /* production test: 'u'                      */

#ifdef FRKERNEL_INTERFACE_UART
#  include "Debug.h"
#endif
#ifdef FR9_LINK_ON_DEBUG_UART
#  include "Farmranger.h"      /* FARMRANGER_vSimRxLine: '@' lines            */
#endif

/* -------------------------------------------------------------------------- */

#define FRKERNEL_FLAG_UART  0x01U
#define FRKERNEL_FLAG_LORA  0x02U

typedef enum {
    FRKERNEL_XPORT_UART,
    FRKERNEL_XPORT_LORA,
} FrKernelXport_e;

/* Where a command came from and whether it may be answered. */
typedef struct {
    FrKernelXport_e eXport;
    bool            bReply;   /* false for a bulk-addressed frame */
    uint8_t         u8Seq;    /* echoed in a LoRa reply           */
} FrkCtx_t;

static osThreadId_t      s_taskHandle      = NULL;

/* Session. Written by the FrKernel task (open/close) and read from every
 * task, so each is a single aligned word; FRKERNEL_vEndSession from another
 * task only ever requests, via s_bEndRequested, and the FrKernel task does
 * the actual teardown. */
static volatile bool     s_bActive         = false;
static volatile bool     s_bSingle         = false;   /* a CONNECT named us  */
static volatile uint8_t  s_eSessionXport   = FRKERNEL_XPORT_LORA;
static volatile uint32_t s_u32LastActivity = 0U;
static volatile bool     s_bEndRequested   = false;
static const char *volatile s_pcEndReason  = NULL;

/* Connect window. */
static volatile uint8_t  s_eWindow         = FRKERNEL_WINDOW_NONE;
static volatile uint32_t s_u32WindowEnd    = 0U;

#ifdef FRKERNEL_INTERFACE_LORA
/* Duplicate suppression: the console resends an unanswered command with the
 * same seq, so the same seq twice in a row is a retry, not a new command. */
static uint8_t           s_u8LastSeq       = 0U;
static bool              s_bSeqValid       = false;

typedef struct {
    uint8_t data[FRKERNEL_RX_ITEM_LEN];
    uint8_t len;
} FrKernelPkt_t;

static osMessageQueueId_t s_rxQueue        = NULL;
static volatile uint16_t  s_u16StreamFrames = 0U;
static volatile uint16_t  s_u16RxDrops      = 0U;   /* queue full */
#endif

#ifdef FRKERNEL_INTERFACE_UART
static char    s_lineBuf[FRKERNEL_LINE_BUF_LEN];
static uint8_t s_lineIdx = 0U;
#endif

static void FRKERNEL_vTask(void *arg);
static void FRKERNEL_vCloseSession(const char *pcReason, bool bNotify);

/* -------------------------------------------------------------------------- */
/* Session / window queries                                                   */
/* -------------------------------------------------------------------------- */

bool FRKERNEL_bIsActive(void)
{
    return s_bActive;
}

bool FRKERNEL_bWindowOpen(void)
{
    if (s_eWindow == FRKERNEL_WINDOW_NONE)
        return false;
    return (int32_t)(s_u32WindowEnd - osKernelGetTickCount()) > 0;
}

bool FRKERNEL_bHoldsDevice(void)
{
    return s_bActive ||
           ((s_eWindow == FRKERNEL_WINDOW_SHAKE) && FRKERNEL_bWindowOpen());
}

void FRKERNEL_vOpenWindow(FrKernelWindow_e eWindow, uint32_t u32Ms)
{
    if (s_bActive || (eWindow == FRKERNEL_WINDOW_NONE))
        return;

    uint32_t u32End = osKernelGetTickCount() + u32Ms;

    taskENTER_CRITICAL();
    bool bOpen = FRKERNEL_bWindowOpen();
    if (!bOpen || ((int32_t)(u32End - s_u32WindowEnd) > 0))
        s_u32WindowEnd = u32End;
    if (!bOpen || (eWindow > (FrKernelWindow_e)s_eWindow))
        s_eWindow = (uint8_t)eWindow;
    taskEXIT_CRITICAL();
}

void FRKERNEL_vCloseWindow(void)
{
    s_eWindow = FRKERNEL_WINDOW_NONE;
}

void FRKERNEL_vEndSession(const char *pcReason)
{
    if (!s_bActive)
        return;
    s_pcEndReason   = pcReason;
    s_bEndRequested = true;
    if (s_taskHandle != NULL)
        osThreadFlagsSet(s_taskHandle, FRKERNEL_FLAG_UART | FRKERNEL_FLAG_LORA);
}

/* -------------------------------------------------------------------------- */
/* Init                                                                       */
/* -------------------------------------------------------------------------- */

void FRKERNEL_vInit(void)
{
#ifdef FRKERNEL_INTERFACE_LORA
    s_rxQueue = osMessageQueueNew(FRKERNEL_LORA_QUEUE_LEN, sizeof(FrKernelPkt_t), NULL);
    configASSERT(s_rxQueue != NULL);
#endif

    static const osThreadAttr_t attr = {
        .name       = "FrKernel",
        /* CMSIS-RTOS v2 stack_size is BYTES; configMINIMAL_STACK_SIZE is a
         * WORD count, so every other task in this codebase multiplies by
         * sizeof(StackType_t). The v1 task once didn't, and ran on a quarter
         * of the intended ~3 KB until the production-sleep call chain
         * overran it. */
        .stack_size = configMINIMAL_STACK_SIZE * 6U * sizeof(StackType_t),
        .priority   = osPriorityLow,
    };
    s_taskHandle = osThreadNew(FRKERNEL_vTask, NULL, &attr);
    configASSERT(s_taskHandle != NULL);
}

/* -------------------------------------------------------------------------- */
/* Output                                                                     */
/* -------------------------------------------------------------------------- */

#ifdef FRKERNEL_INTERFACE_LORA
/* Build one v2 frame from this tag. */
static void FRKERNEL_vBuildFrame(LoraRadio_Packet_t *pPkt, FrkKind_e eKind,
                                 uint8_t u8Seq, const uint8_t *pu8Data,
                                 uint16_t u16Len)
{
    memset(pPkt, 0, sizeof(*pPkt));
    pPkt->buffer[0] = (uint8_t)MeshPktType_FrKernel;
    uint8_t *pF = &pPkt->buffer[1];
    pF[FRK_OFS_VERSION] = FRK_PROTO_VERSION;
    pF[FRK_OFS_KIND]    = (uint8_t)eKind;
    FRK_vPutU32(&pF[FRK_OFS_ID], LORARADIO_u32GetDeviceId());
    pF[FRK_OFS_SEQ]     = u8Seq;
    if (u16Len > FRK_MAX_PAYLOAD)
        u16Len = FRK_MAX_PAYLOAD;
    if (u16Len > 0U)
        memcpy(&pF[FRK_OFS_PAYLOAD], pu8Data, u16Len);
    pPkt->length = (uint8_t)(1U + FRK_HDR_LEN + u16Len);
}

/* Send text as REPLY frames, split across as many frames as it needs - v1
 * clamped every reply to one 253 B packet, which cut its own help text to the
 * first four of ~25 commands. Blocking enqueue with a bound, so a reply is not
 * dropped just because a stream frame is momentarily occupying the queue.
 * Never transmits during a FOTA session: MeshNetwork drops kernel traffic
 * then anyway, and a TX in the middle of a chunk stream is exactly the
 * radio-near-flash disturbance the OTA code is built to avoid. */
static void FRKERNEL_vLoraReply(uint8_t u8Seq, const char *pcMsg)
{
    if (FOTA_bSessionActive())
    {
        DBG_LOG("FrKernel: reply suppressed during FOTA: %s", pcMsg);
        return;
    }

    uint16_t u16Len = (uint16_t)strlen(pcMsg);
    do
    {
        uint16_t n = (u16Len > FRK_MAX_PAYLOAD) ? FRK_MAX_PAYLOAD : u16Len;
        LoraRadio_Packet_t tPkt;
        FRKERNEL_vBuildFrame(&tPkt, FRK_KIND_REPLY, u8Seq, (const uint8_t *)pcMsg, n);
        if (!LORARADIO_bTxPacketWait(&tPkt, 2000U))
        {
            DBG_LOG("FrKernel: reply dropped, TX queue busy\r\n");
            return;
        }
        pcMsg  += n;
        u16Len  = (uint16_t)(u16Len - n);
    } while (u16Len > 0U);
}

/* Wait (bounded) until the radio has nothing of ours left to send, so a final
 * reply actually leaves before the device is handed back for deep sleep. */
static void FRKERNEL_vDrainTx(void)
{
    uint32_t u32Start = osKernelGetTickCount();
    while (!LORARADIO_bTxQuiet(0U) &&
           ((osKernelGetTickCount() - u32Start) < FRKERNEL_TX_DRAIN_MAX_MS))
        osDelay(20);
}
#endif /* FRKERNEL_INTERFACE_LORA */

#ifdef FRKERNEL_INTERFACE_UART
/* UART output goes through DbgLog's plain path, so the DbgLog consumer stays
 * the only writer of the debug UART. v1 wrote it directly from this task,
 * racing the consumer on HAL_UART_vTxPutByte's unlocked ring head. Messages
 * are capped at 255 B by DbgLog; every reply and help line is shorter. */
static void FRKERNEL_vUartPutLine(const char *pcLine)
{
    /* Paced to the DbgLog consumer: '?' prints ~30 lines at once, more than
     * the 1 KB ring holds, and its second half was being dropped. 200 ms is
     * far longer than the ring takes to drain at 115200 baud (~90 ms), so the
     * timeout only fires if the consumer is stuck - and then the line goes in
     * (or is counted as dropped) as before. */
    (void)DBGLOG_bWaitForRoom((uint16_t)strlen(pcLine), 200U);
    _DBG_("%s", pcLine);
}
#endif

/* The one reply path. bReply false (bulk) never transmits. */
static void FRKERNEL_vReply(const FrkCtx_t *pCtx, const char *pcMsg)
{
    if (!pCtx->bReply)
    {
        size_t len = strlen(pcMsg);
        while ((len > 0U) && ((pcMsg[len - 1U] == '\r') || (pcMsg[len - 1U] == '\n')))
            len--;
        DBG_LOG("FrKernel bulk: %.*s\r\n", (int)len, pcMsg);
        return;
    }

#ifdef FRKERNEL_INTERFACE_UART
    if (pCtx->eXport == FRKERNEL_XPORT_UART)
    {
        FRKERNEL_vUartPutLine(pcMsg);
        return;
    }
#endif
#ifdef FRKERNEL_INTERFACE_LORA
    if (pCtx->eXport == FRKERNEL_XPORT_LORA)
        FRKERNEL_vLoraReply(pCtx->u8Seq, pcMsg);
#endif
}

/* -------------------------------------------------------------------------- */
/* Session open / close                                                       */
/* -------------------------------------------------------------------------- */

static void FRKERNEL_vNotifyApp(bool bOpened)
{
    DEVICE_DISCOVERY_vOnKernelSession(bOpened);
}

static void FRKERNEL_vOpenSession(FrKernelXport_e eXport, bool bSingle)
{
    s_eWindow         = FRKERNEL_WINDOW_NONE;
    s_eSessionXport   = (uint8_t)eXport;
    s_bSingle         = bSingle;
#ifdef FRKERNEL_INTERFACE_LORA
    s_bSeqValid       = false;
#endif
    s_bEndRequested   = false;
    s_u32LastActivity = osKernelGetTickCount();
    s_bActive         = true;

    DBG_LOG("FrKernel: session OPEN (%s, %s)\r\n",
            (eXport == FRKERNEL_XPORT_UART) ? "uart" : "lora",
            bSingle ? "single" : "bulk");
    FRKERNEL_vNotifyApp(true);
}

/* Tear down a session. bNotify: tell a single LoRa console why (bulk never
 * hears anything; the UART operator gets the line anyway). Everything the
 * session may have left running is stopped here, in one place, for every way
 * a session can end. */
static void FRKERNEL_vCloseSession(const char *pcReason, bool bNotify)
{
    if (!s_bActive)
        return;

    DBGLOG_vCancelDump();
    MOVE_vStopStream();

    /* An explicit "w" arm belongs to this session. v1 left it set after
     * release/timeout, so a later unrelated session (a log download) could
     * start an OTA receive on a stray OtaPrep - the exact case the hold loop
     * comment said must not happen. */
    if (FOTA_bAcceptanceArmedViaKernel())
        FOTA_vDisarmAcceptance();

    char acMsg[64];
    (void)snprintf(acMsg, sizeof(acMsg), "kernel closed: %s\r\n", pcReason);

#ifdef FRKERNEL_INTERFACE_UART
    if (s_eSessionXport == FRKERNEL_XPORT_UART)
        FRKERNEL_vUartPutLine(acMsg);
#endif
#ifdef FRKERNEL_INTERFACE_LORA
    if ((s_eSessionXport == FRKERNEL_XPORT_LORA) && bNotify && s_bSingle &&
        !FOTA_bSessionActive())
    {
        LoraRadio_Packet_t tPkt;
        FRKERNEL_vBuildFrame(&tPkt, FRK_KIND_BYE, 0U, (const uint8_t *)acMsg,
                             (uint16_t)strlen(acMsg));
        (void)LORARADIO_bTxPacketWait(&tPkt, 2000U);
    }
    FRKERNEL_vDrainTx();
#endif

    s_bActive = false;
    s_bSingle = false;
    DBG_LOG("FrKernel: session CLOSED (%s)\r\n", pcReason);
    FRKERNEL_vNotifyApp(false);
}

/* -------------------------------------------------------------------------- */
/* Log streaming                                                              */
/* -------------------------------------------------------------------------- */

#ifdef FRKERNEL_INTERFACE_LORA
/* DbgLog's dump sink for a LoRa stream. Runs on the DbgLog consumer task.
 * Each chunk becomes STREAM frames with a running seq, so the console can
 * count lost frames instead of showing a silently holed log. Returns false -
 * stopping the stream - when the session has ended or the radio cannot take a
 * frame within FRKERNEL_STREAM_TX_WAIT_MS. */
static bool FRKERNEL_bLoraStreamSink(const uint8_t *pu8Data, uint16_t u16Len)
{
    while (u16Len > 0U)
    {
        if (!s_bActive)
            return false;

        uint16_t n = (u16Len > FRK_MAX_PAYLOAD) ? FRK_MAX_PAYLOAD : u16Len;
        LoraRadio_Packet_t tPkt;
        FRKERNEL_vBuildFrame(&tPkt, FRK_KIND_STREAM,
                             (uint8_t)s_u16StreamFrames, pu8Data, n);
        if (!LORARADIO_bTxPacketWait(&tPkt, FRKERNEL_STREAM_TX_WAIT_MS))
            return false;
        s_u16StreamFrames++;

        /* Keep the next flash read off the PA - see
         * FRKERNEL_STREAM_READ_SETTLE_MS. Bounded by the same wait. */
        uint32_t u32Start = osKernelGetTickCount();
        while (!LORARADIO_bTxQuiet(FRKERNEL_STREAM_READ_SETTLE_MS))
        {
            if ((osKernelGetTickCount() - u32Start) >= FRKERNEL_STREAM_TX_WAIT_MS)
                return false;
            osDelay(10);
        }

        /* An outbound stream is activity the operator is waiting on. */
        s_u32LastActivity = osKernelGetTickCount();

        pu8Data += n;
        u16Len   = (uint16_t)(u16Len - n);
    }
    return true;
}

/* End-of-stream report, on the DbgLog consumer task. seq carries the frame
 * count (mod 256) so the console can check it against what it received. */
static void FRKERNEL_vLoraStreamDone(const LogStreamResult_t *pRes)
{
    char acMsg[128];
    int  n = snprintf(acMsg, sizeof(acMsg),
                      "stream %s: %lu of %lu bytes, %u frames, %u read fail(s)\r\n",
                      pRes->bAborted ? "ABORTED" : "complete",
                      (unsigned long)pRes->u32Bytes, (unsigned long)pRes->u32Total,
                      (unsigned)s_u16StreamFrames, (unsigned)pRes->u16ReadFails);
    DBG_LOG("FrKernel: %s", acMsg);

    if (!s_bActive || FOTA_bSessionActive() || (n <= 0))
        return;

    LoraRadio_Packet_t tPkt;
    FRKERNEL_vBuildFrame(&tPkt, FRK_KIND_STREAM_END, (uint8_t)s_u16StreamFrames,
                         (const uint8_t *)acMsg, (uint16_t)n);
    (void)LORARADIO_bTxPacketWait(&tPkt, FRKERNEL_STREAM_TX_WAIT_MS);
}
#endif

static void FRKERNEL_vStartStream(const FrkCtx_t *pCtx, uint8_t u8Percent, char *resp, size_t szResp)
{
    if (DBGLOG_bDumpBusy())
    {
        FRKERNEL_vReply(pCtx, "stream already running - 's' stops it\r\n");
        return;
    }

    uint32_t u32Used  = LOG_u32GetUsedBytes();
    uint32_t u32Bytes = (uint32_t)(((uint64_t)u32Used * u8Percent) / 100U);

    /* The acknowledgement goes out BEFORE the stream is requested. v1 asked
     * for the dump first; the consumer (osPriorityAboveNormal) preempted this
     * task at once and filled the radio queue, so the ack was almost always
     * dropped, and when it was not it landed inside the log body. */
    (void)snprintf(resp, szResp, "streaming latest %u%% of log: ~%lu of %lu bytes\r\n",
                   (unsigned)u8Percent, (unsigned long)u32Bytes, (unsigned long)u32Used);
    FRKERNEL_vReply(pCtx, resp);

#ifdef FRKERNEL_INTERFACE_LORA
    if (pCtx->eXport == FRKERNEL_XPORT_LORA)
    {
        s_u16StreamFrames = 0U;
        if (!DBGLOG_bRequestDumpVia(FRKERNEL_bLoraStreamSink, u8Percent,
                                    FRKERNEL_vLoraStreamDone))
            FRKERNEL_vReply(pCtx, "stream could not start (busy)\r\n");
        return;
    }
#endif
    if (!DBGLOG_bRequestDump(u8Percent))
        FRKERNEL_vReply(pCtx, "stream could not start (busy)\r\n");
}

/* -------------------------------------------------------------------------- */
/* Flash stress test (bench diagnostics, build-gated)                         */
/* -------------------------------------------------------------------------- */

#ifdef ENABLE_FLASH_STRESS_TEST
/* ---- Stress-test disturbance callbacks ------------------------------------
 *
 * These exist so the thing being blamed for the post-TX read corruption is
 * INJECTED rather than assumed. The stress loop itself names neither the radio
 * nor the power-down path; it just calls whichever of these the operator asked
 * for, which is what makes the three runs comparable:
 *
 *   z <N>        quiet baseline. Anything that shows up here is a property of
 *                the bus at 12 MHz, not of the radio.
 *   z tx <N>     a real PA pulse between every read.
 *   z park <N>   a deep-power-down park (B9h) and wake (ABh) between every
 *                read, with no radio activity at all.
 *
 * The second and third are the discriminating pair. The existing field
 * evidence, gathered on frtag2 (V2) hardware (see OTA_LORA_CHUNK_GAP_MS in
 * Fota_Config.h), is consistent with either a TX-coupled disturbance or an
 * unhonoured flash recovery time, because in production the two always happen
 * close together - a DBG_LOG in a radio gap parks the chip, and the next read
 * wakes it. Separating them is the point. "TX-coupled" deliberately names no
 * path: the PA-current rail-sag explanation was never tested and TX was not
 * shown to sag the rail, and noise on the very long MISO/MOSI runs over a
 * non-continuous ground plane is the likelier one. A "tx" run that corrupts
 * reads while "park" stays clean still says the radio is involved, not how.
 *
 * Single-connection only (FRK_CMDF_SINGLE): v1 accepted it under bulk, where
 * "tx" keyed the PA of every tag in earshot thousands of times at once.
 * -------------------------------------------------------------------------- */

/* Key the PA and wait until it has actually fired, not merely been queued.
 * LORARADIO_bTxPacket only enqueues; the radio task's carrier sense can defer
 * the real transmission by up to LORA_TX_CARRIER_WAIT_MS. LORARADIO_bTxQuiet(0)
 * going true means nothing is queued, nothing is in flight, and the pulse is
 * behind us. The frame is a v2 REPLY carrying "S", which a console prints as
 * a stray line and every tag ignores. */
static void FRKERNEL_vStressTxCallback(void)
{
#ifdef FRKERNEL_INTERFACE_LORA
    LoraRadio_Packet_t tPkt;
    FRKERNEL_vBuildFrame(&tPkt, FRK_KIND_REPLY, 0U, (const uint8_t *)"S", 1U);
    if (!LORARADIO_bTxPacketWait(&tPkt, 1000U))
        return;

    uint32_t u32Start = osKernelGetTickCount();
    while (!LORARADIO_bTxQuiet(0U) &&
           ((osKernelGetTickCount() - u32Start) < 2000U))
        osDelay(5);
#endif
}

/* Park the flash and let the next read wake it, with the radio untouched.
 * FLASH_vDeepPowerDown is a no-op while an OTA session holds the inhibit, so
 * this measures nothing during a firmware transfer - which is correct, and
 * worth knowing if a run reports suspiciously clean numbers. */
static void FRKERNEL_vStressParkCallback(void)
{
    FLASH_vDeepPowerDown();
}

/* ---- 'z otx <N>': flash reads during and right after an OTA-sized TX ------
 *
 * 'z tx' keys the PA, waits for the TX to finish, and only then reads, so it
 * measures the read straight after a TX and never a read that overlaps the
 * burst. Its frame is also tiny (a 1-byte payload), so the PA is on for a few
 * ms. On a primary distributing firmware neither holds: the radio task fires
 * the PA whenever carrier sense lets it, decoupled from FOTA_bSendChunk's
 * reads, and every OtaChunk is OTA_PKT_CHUNK_HDR_LEN + OTA_LORA_CHUNK_LEN
 * bytes on the air. This mode reproduces that: per cycle it queues one frame
 * of exactly that length and reads the reference page continuously (one read
 * per tick) from the enqueue until FRK_OTX_AFTER_MS after the TX is done.
 *
 * Every read is sorted by what the radio was doing:
 *   during  the PA was keyed at the start or the end of the read
 *           (LORARADIO_bPaActive), i.e. the read overlapped the burst;
 *   after   the TX of this cycle is done and less than FRK_OTX_AFTER_MS has
 *           passed - the window in which frtag2 (V2) read wrong bytes, 15 ms
 *           not being enough and ~65 ms clean (see OTA_LORA_CHUNK_GAP_MS);
 *   other   queued or in carrier sense, PA not yet on - a control bucket.
 *
 * The frame is a v2 REPLY of 'S' bytes, which a console prints as a stray
 * line and every tag ignores, as for 'z tx'. Built for the V3 RevA
 * characterisation of the TX-correlated read corruption, the result that
 * decides whether the frtag2-era read guards in Fota.c and the driver can go.
 * -------------------------------------------------------------------------- */
#define FRK_OTX_FRAME_LEN    (8U + OTA_LORA_CHUNK_LEN) /* = an OtaChunk on air */
#define FRK_OTX_AFTER_MS     100U    /* post-TX window, OTA_LORA_CHUNK_GAP_MS  */
#define FRK_OTX_CYCLE_MAX_MS 7000U   /* > LORA_TX_CARRIER_WAIT_MS + airtime    */
#define FRK_OTX_MAX_CYCLES   2000UL  /* ~0.4 s each: ~13 min                   */

static void FRKERNEL_vStressAdd(Flash_StressStats_t *ptDst,
                                const Flash_StressStats_t *ptOne,
                                uint32_t u32GlobalRead)
{
    ptDst->u32Cycles   += ptOne->u32Cycles;
    ptDst->u32Mismatch += ptOne->u32Mismatch;
    ptDst->u32AllFF    += ptOne->u32AllFF;
    ptDst->u32All00    += ptOne->u32All00;
    ptDst->u32Shifted  += ptOne->u32Shifted;
    ptDst->u32Noise    += ptOne->u32Noise;
    ptDst->u32ReadFail += ptOne->u32ReadFail;
    if ((ptDst->u32FirstBadCycle == 0UL) &&
        ((ptOne->u32Mismatch + ptOne->u32ReadFail) != 0UL))
        ptDst->u32FirstBadCycle = u32GlobalRead;
    ptDst->u16DriverRetries = (uint16_t)((ptDst->u16DriverRetries + ptOne->u16DriverRetries > UINT16_MAX)
                            ? UINT16_MAX : (ptDst->u16DriverRetries + ptOne->u16DriverRetries));
    ptDst->u16DriverFails   = (uint16_t)((ptDst->u16DriverFails + ptOne->u16DriverFails > UINT16_MAX)
                            ? UINT16_MAX : (ptDst->u16DriverFails + ptOne->u16DriverFails));
}

static void FRKERNEL_vStressLine(char *resp, size_t szResp, const char *pcName,
                                 const Flash_StressStats_t *ptS)
{
    (void)snprintf(resp, szResp,
                   "  %-6s reads=%lu bad=%lu (FF=%lu 00=%lu shift=%lu noise=%lu) "
                   "readFail=%lu first=%lu drvRetry=%u drvFail=%u\r\n",
                   pcName,
                   (unsigned long)ptS->u32Cycles,   (unsigned long)ptS->u32Mismatch,
                   (unsigned long)ptS->u32AllFF,    (unsigned long)ptS->u32All00,
                   (unsigned long)ptS->u32Shifted,  (unsigned long)ptS->u32Noise,
                   (unsigned long)ptS->u32ReadFail, (unsigned long)ptS->u32FirstBadCycle,
                   (unsigned)ptS->u16DriverRetries, (unsigned)ptS->u16DriverFails);
}

static void FRKERNEL_vRunStressOtx(const FrkCtx_t *pCtx, char *resp, size_t szResp,
                                   const char *pcArg)
{
#ifdef FRKERNEL_INTERFACE_LORA
    /* Static: three stats blocks, a packet and a payload are ~600 B, which the
     * kernel task's stack is not sized for. Single-connection command, so
     * never re-entered. */
    static Flash_StressStats_t tDuring, tAfter, tOther, tOne;
    static LoraRadio_Packet_t  tPkt;
    static uint8_t             au8Payload[FRK_MAX_PAYLOAD];

    uint32_t u32Tx = (uint32_t)strtoul(pcArg, NULL, 10);
    if (u32Tx == 0UL)                u32Tx = 100UL;
    if (u32Tx > FRK_OTX_MAX_CYCLES)  u32Tx = FRK_OTX_MAX_CYCLES;

    if (!FLASH_bStressBegin(&tDuring))
    {
        FRKERNEL_vReply(pCtx, "flash stress: reference page not programmed - "
                              "run 'p' in a build with ENABLE_FLASH_SELFTEST_DESTRUCTIVE\r\n");
        return;
    }
    memset(&tAfter, 0, sizeof(tAfter));
    memset(&tOther, 0, sizeof(tOther));

    const uint16_t u16PayLen = (uint16_t)(FRK_OTX_FRAME_LEN - 1U - FRK_HDR_LEN);
    memset(au8Payload, 'S', sizeof(au8Payload));

    uint32_t u32Sent = 0UL, u32Lost = 0UL, u32PaMsSum = 0UL, u32PaMsMax = 0UL;
    uint32_t u32Reads = 0UL;

    for (uint32_t u32c = 0UL; u32c < u32Tx; u32c++)
    {
        const uint32_t u32PrevDone = LORARADIO_u32GetLastTxTick();
        FRKERNEL_vBuildFrame(&tPkt, FRK_KIND_REPLY, 0U, au8Payload, u16PayLen);
        if (!LORARADIO_bTxPacket(&tPkt))
        {
            u32Lost++;
            osDelay(50);
            continue;
        }

        const uint32_t u32Start  = osKernelGetTickCount();
        uint32_t       u32PaOn   = 0UL, u32PaOff = 0UL;
        bool           bDone     = false;
        uint32_t       u32DoneAt = 0UL;

        while ((osKernelGetTickCount() - u32Start) < FRK_OTX_CYCLE_MAX_MS)
        {
            const bool bPa0 = LORARADIO_bPaActive();
            memset(&tOne, 0, sizeof(tOne));
            (void)FLASH_bStressReadOnce(&tOne);
            const bool bPa1 = LORARADIO_bPaActive();
            const uint32_t u32Now = osKernelGetTickCount();
            u32Reads++;

            if (bPa0 || bPa1)
            {
                if (u32PaOn == 0UL) u32PaOn = u32Now;
                u32PaOff = u32Now;
            }
            if (!bDone && (LORARADIO_u32GetLastTxTick() != u32PrevDone))
            {
                bDone     = true;
                u32DoneAt = LORARADIO_u32GetLastTxTick();
            }

            Flash_StressStats_t *ptBucket = (bPa0 || bPa1) ? &tDuring
                                          : (bDone ? &tAfter : &tOther);
            FRKERNEL_vStressAdd(ptBucket, &tOne, u32Reads);

            if (bDone && !bPa1 && ((u32Now - u32DoneAt) >= FRK_OTX_AFTER_MS))
                break;
            /* Carrier sense gave up: the radio task drops the packet without
             * a TX, so the done tick never moves. */
            if (!bDone && ((u32Now - u32Start) > 200U) &&
                !LORARADIO_bTxInProgress() && (LORARADIO_u16GetTxQueueDepth() == 0U))
                break;

            osDelay(1);   /* lets the radio task run; ~1 read per tick */
        }

        if (bDone)
        {
            u32Sent++;
            const uint32_t u32PaMs = (u32PaOn != 0UL) ? (u32PaOff - u32PaOn) : 0UL;
            u32PaMsSum += u32PaMs;
            if (u32PaMs > u32PaMsMax) u32PaMsMax = u32PaMs;
        }
        else
        {
            u32Lost++;
        }
    }

    (void)snprintf(resp, szResp,
                   "flash stress otx: %lu/%lu tx sent (%u B frames), lost=%lu, "
                   "PA seen avg %lu ms max %lu ms\r\n",
                   (unsigned long)u32Sent, (unsigned long)u32Tx,
                   (unsigned)FRK_OTX_FRAME_LEN, (unsigned long)u32Lost,
                   (unsigned long)((u32Sent != 0UL) ? (u32PaMsSum / u32Sent) : 0UL),
                   (unsigned long)u32PaMsMax);
    FRKERNEL_vReply(pCtx, resp);
    FRKERNEL_vStressLine(resp, szResp, "during", &tDuring);
    FRKERNEL_vReply(pCtx, resp);
    FRKERNEL_vStressLine(resp, szResp, "after", &tAfter);
    FRKERNEL_vReply(pCtx, resp);
    FRKERNEL_vStressLine(resp, szResp, "other", &tOther);
    FRKERNEL_vReply(pCtx, resp);
#else
    (void)resp; (void)szResp; (void)pcArg;
    FRKERNEL_vReply(pCtx, "flash stress otx: needs FRKERNEL_INTERFACE_LORA\r\n");
#endif
}

static void FRKERNEL_vRunStress(const FrkCtx_t *pCtx, char *resp, size_t szResp,
                                const char *pcArg)
{
    void      (*pfnCb)(void) = NULL;
    const char *pcLabel      = "quiet";

    if (strncmp(pcArg, "otx", 3) == 0)
    {
        FRKERNEL_vRunStressOtx(pCtx, resp, szResp, pcArg + 3);
        return;
    }

    if (strncmp(pcArg, "tx", 2) == 0)
    {
        pfnCb   = FRKERNEL_vStressTxCallback;
        pcLabel = "tx";
        pcArg  += 2;
    }
    else if (strncmp(pcArg, "park", 4) == 0)
    {
        pfnCb   = FRKERNEL_vStressParkCallback;
        pcLabel = "park";
        pcArg  += 4;
    }

    uint32_t u32Cycles = (uint32_t)strtoul(pcArg, NULL, 10);
    if (u32Cycles == 0UL)     u32Cycles = 100UL;
    if (u32Cycles > 10000UL)  u32Cycles = 10000UL;   /* ~10 s at 1 ms/cycle */

    Flash_StressStats_t tStats;
    if (!FLASH_bStressTest(u32Cycles, pfnCb, &tStats))
    {
        /* 'p' only programs the reference page in a build with the
         * destructive self-test; telling the operator to run it in any other
         * build sent them round in a circle (seen 2026-12-10). */
#ifdef ENABLE_FLASH_SELFTEST_DESTRUCTIVE
        FRKERNEL_vReply(pCtx, "flash stress: reference page not programmed - "
                              "run 'p' (flash self-test) first\r\n");
#else
        FRKERNEL_vReply(pCtx, "flash stress: reference page not programmed - needs a build "
                              "with ENABLE_FLASH_SELFTEST_DESTRUCTIVE, then 'p'\r\n");
#endif
        return;
    }

    /* One line, every classification. A bare mismatch count would not
     * distinguish the hypotheses this run exists to separate.
     *
     * READ drvRetry FIRST when ENABLE_FLASH_READ_CRC is on. The driver's own
     * read-verify retries corruption away before this loop ever sees it, so
     * "bad" is the RESIDUAL - what survived three attempts - and drvRetry is
     * the sensitive measure of how often the bus lied at all. A run with
     * bad=0 and drvRetry=40 is not a clean run; it is forty disturbances that
     * were caught. With the option off, "bad" carries the whole signal. */
    (void)snprintf(resp, szResp,
                   "flash stress %s: %lu cycles, %lu bad (FF=%lu 00=%lu shift=%lu "
                   "noise=%lu) readFail=%lu first=%lu drvRetry=%u drvFail=%u\r\n",
                   pcLabel,
                   (unsigned long)tStats.u32Cycles,
                   (unsigned long)tStats.u32Mismatch,
                   (unsigned long)tStats.u32AllFF,
                   (unsigned long)tStats.u32All00,
                   (unsigned long)tStats.u32Shifted,
                   (unsigned long)tStats.u32Noise,
                   (unsigned long)tStats.u32ReadFail,
                   (unsigned long)tStats.u32FirstBadCycle,
                   (unsigned)tStats.u16DriverRetries,
                   (unsigned)tStats.u16DriverFails);
    FRKERNEL_vReply(pCtx, resp);
}
#endif /* ENABLE_FLASH_STRESS_TEST */

/* -------------------------------------------------------------------------- */
/* Commands                                                                   */
/* -------------------------------------------------------------------------- */

static const char *FRKERNEL_pcProdState(void)
{
    switch (DEVICE_DISCOVERY_eGetProductionState())
    {
        case PRODUCTION_SLEEP:  return "sleep";
        case PRODUCTION_ACTIVE: return "active";
        default:                return "ready";
    }
}

/* One line that answers most first questions about a tag. Also the reply to a
 * single CONNECT, so the operator learns what they connected to without
 * spending a command on it. The 96-bit UID is included so that what the radio
 * id was derived from (see LORARADIO_u32GetRadioId) is on record, and so two
 * tags answering one 16-bit id show up as two UIDs.
 *
 * bat/sol read "na" on a primary, as in the production-test PT line
 * (SelfTest.c): the daughter board has no battery or solar divider - its
 * VBAT comes from the fr9, which measures its own battery - so the 0 mV the
 * idle Battery/SolarPower modules report there is not a reading. Until
 * 2026-12-11 the line printed that 0 mV, and the production station showed
 * "bat 0 mV" for every primary.
 *
 * On a secondary they are real readings. Right after a boot the workers may
 * not have sampled yet, and their getters then read 0, so the line waits up
 * to FRKERNEL_STATUS_SAMPLE_WAIT_MS for both first samples. One still
 * missing after that prints "none" - never a 0 mV that looks like a flat
 * battery or a dark panel. */
static void FRKERNEL_vFormatStatus(char *resp, size_t szResp)
{
    const bool bPrimary = (DEVICE_DISCOVERY_eGetDeviceRole() == DEVICE_ROLE_PRIMARY);
    char acBat[8] = "na";
    char acSol[8] = "na";
    if (!bPrimary)
    {
        for (uint32_t u32Waited = 0U;
             (u32Waited < FRKERNEL_STATUS_SAMPLE_WAIT_MS) &&
             !(BAT_bHasValidSample() && SOLAR_bHasValidSample());
             u32Waited += 10U)
        {
            osDelay(10U);
        }
        if (BAT_bHasValidSample())
            (void)snprintf(acBat, sizeof(acBat), "%umV", (unsigned)BAT_u16GetVoltage());
        else
            (void)snprintf(acBat, sizeof(acBat), "none");
        if (SOLAR_bHasValidSample())
            (void)snprintf(acSol, sizeof(acSol), "%umV", (unsigned)SOLAR_u16GetVSolarMV());
        else
            (void)snprintf(acSol, sizeof(acSol), "none");
    }
    (void)snprintf(resp, szResp,
                   "%08" PRIX32 " sn=%08lX %s fw=v%u.%u.%u bl=v%lu bat=%s sol=%s "
                   "state=%s int=%umin log=%u%% uid=%08lX%08lX%08lX\r\n",
                   LORARADIO_u32GetRadioId(),
                   (unsigned long)IDENTITY_u32GetSerial(),
                   bPrimary ? "PRIMARY" : "secondary",
                   (unsigned)VERSION_SW_MAJOR, (unsigned)VERSION_SW_MINOR,
                   (unsigned)VERSION_SW_PATCH,
                   (unsigned long)TAMP->BKP2R,
                   acBat, acSol,
                   FRKERNEL_pcProdState(),
                   (unsigned)MESHNETWORK_u8GetWakeupInterval(),
                   (unsigned)LOG_u8GetUsedPercent(),
                   (unsigned long)HAL_GetUIDw2(), (unsigned long)HAL_GetUIDw1(),
                   (unsigned long)HAL_GetUIDw0());
}

/* Split a settings argument "<value>[ lock]" into the value and the lock
 * request. False when the value is empty or does not fit acVal. Used by 'd'
 * and 'm', so the two read "lock" the same way. */
static bool FRKERNEL_bSplitLockArg(const char *pcArg, char *acVal, size_t szVal, bool *pbLock)
{
    static const char acSuffix[] = " lock";
    size_t szArg    = strlen(pcArg);
    size_t szSuffix = sizeof(acSuffix) - 1U;

    *pbLock = (szArg > szSuffix) && (strcmp(&pcArg[szArg - szSuffix], acSuffix) == 0);
    if (*pbLock) szArg -= szSuffix;
    while ((szArg > 0U) && (pcArg[szArg - 1U] == ' ')) szArg--;

    if ((szArg == 0U) || (szArg >= szVal)) return false;
    memcpy(acVal, pcArg, szArg);
    acVal[szArg] = '\0';
    return true;
}

/* SelfTestReply_f adapter: the production test streams several lines, each
 * going back on the transport the command came in on. */
static void FRKERNEL_vSelfTestReply(void *pvCtx, const char *pcLine)
{
    FRKERNEL_vReply((const FrkCtx_t *)pvCtx, pcLine);
}

/* A command that hands the device to something else ends the session after
 * its reply has gone out. */
static void FRKERNEL_vTerminal(const char *pcReason)
{
    /* bNotify: the console gets a BYE, so it drops back to idle instead of
     * retrying commands into a tag that has just gone to sleep. */
    FRKERNEL_vCloseSession(pcReason, true);
}

static void FRKERNEL_vDispatch(const FrkCtx_t *pCtx, char cLetter, const char *pcArg)
{
    char resp[FRKERNEL_RESP_BUF_LEN];
    const FrkCmd_t *pCmd = FRK_ptFindCmd(cLetter);

    if (pCmd == NULL)
    {
        (void)snprintf(resp, sizeof(resp), "unknown command '%c' - '?' lists them\r\n",
                       (cLetter >= ' ' && cLetter <= '~') ? cLetter : '.');
        FRKERNEL_vReply(pCtx, resp);
        return;
    }

    /* The console refuses these under bulk already; this is the tag's own
     * guard, so a bulk frame from anything else still cannot reach them. */
    if (!pCtx->bReply && (pCmd->u8Flags & FRK_CMDF_SINGLE))
    {
        DBG_LOG("FrKernel: '%c' is single-connection only - ignored under bulk\r\n", cLetter);
        return;
    }

    switch (cLetter)
    {
    case '?':
#ifdef FRKERNEL_INTERFACE_UART
        if (pCtx->eXport == FRKERNEL_XPORT_UART)
        {
            FRK_vPrintHelp(FRKERNEL_vUartPutLine, false);
            break;
        }
#endif
        /* Over LoRa the console prints the table itself; sending ~1.5 KB of
         * help over the air on every '?' would be pure waste. */
        FRKERNEL_vReply(pCtx, "help is printed by the console - type ? there\r\n");
        break;

    case 'i':
        FRKERNEL_vFormatStatus(resp, sizeof(resp));
        FRKERNEL_vReply(pCtx, resp);
        break;

    case 'n':
    {
        Identity_Status_t tId;
        IDENTITY_vGetStatus(&tId);
        if (tId.eSource == IDENTITY_SRC_NONE)
            (void)snprintf(resp, sizeof(resp), "serial: none  id=%08lX  otp free=%u\r\n",
                           (unsigned long)LORARADIO_u32GetRadioId(), (unsigned)tId.u8OtpFree);
        else
            (void)snprintf(resp, sizeof(resp),
                           "serial: %08lX  id=%08lX  src=%s  otp slot=%u free=%u  mirror=%s%s\r\n",
                           (unsigned long)tId.u32Serial,
                           (unsigned long)LORARADIO_u32GetRadioId(),
                           IDENTITY_pcSourceText(tId.eSource),
                           (unsigned)tId.u8OtpSlot, (unsigned)tId.u8OtpFree,
                           tId.bMirrorOk ? "ok" : "BAD",
                           tId.bRadioIdMatch ? "" : "  RADIO-ID-MISMATCH");
        FRKERNEL_vReply(pCtx, resp);
        break;
    }

    case 'u':
    {
        /* u [hold s] - production test. Blocks this task for the checks and
         * the hold; the session stays open throughout, so nothing else can
         * start on the device meanwhile. */
        char    *pcEnd;
        uint32_t u32Hold = SELFTEST_PROD_HOLD_DEFAULT_S;
        if (*pcArg != '\0')
        {
            u32Hold = (uint32_t)strtoul(pcArg, &pcEnd, 10);
            if ((pcEnd == pcArg) || (*pcEnd != '\0'))
            {
                FRKERNEL_vReply(pCtx, "usage: u [hold seconds, 0..120]\r\n");
                break;
            }
        }
        (void)SELFTEST_bRunProductionTest(u32Hold, FRKERNEL_vSelfTestReply, (void *)pCtx);
        break;
    }

    case 'g':
    {
        /* g            stream for MOVE_STREAM_DEFAULT_MIN
         * g <min>      stream for min, held to MOVE_STREAM_MAX_MIN
         * g off        stop
         *
         * The Movement task prints the samples (format in Movement.h); this
         * only starts and stops it. A running stream keeps the session open
         * (FRKERNEL_bBusy) until its time limit, "g off", "x" or anything else
         * that closes the session, which also stops it.
         *
         * UART only: 25 lines/s is ~1 KB/s, several times what a LoRa link
         * moves, and the lines are written to the debug UART regardless of
         * where the command came from. Secondary only: a primary has no
         * accelerometer and does not run the Movement task. */
        if (pCtx->eXport != FRKERNEL_XPORT_UART)
        {
            FRKERNEL_vReply(pCtx, "g: UART only - 25 lines/s does not fit over LoRa\r\n");
            break;
        }
        if (strcmp(pcArg, "off") == 0)
        {
            const bool bWasOn = MOVE_bStreamActive();
            MOVE_vStopStream();
            FRKERNEL_vReply(pCtx, bWasOn ? "movement stream stopped\r\n"
                                         : "no movement stream running\r\n");
            break;
        }
        if (DEVICE_DISCOVERY_eGetDeviceRole() != DEVICE_ROLE_SECONDARY)
        {
            FRKERNEL_vReply(pCtx, "g: secondary only (no accelerometer on a primary)\r\n");
            break;
        }

        unsigned long ulMin = MOVE_STREAM_DEFAULT_MIN;
        if (*pcArg != '\0')
        {
            char *pcEnd;
            ulMin = strtoul(pcArg, &pcEnd, 10);
            if ((pcEnd == pcArg) || (*pcEnd != '\0') || (ulMin == 0UL))
            {
                (void)snprintf(resp, sizeof(resp), "usage: g  or  g <minutes 1..%u>  or  g off\r\n",
                               (unsigned)MOVE_STREAM_MAX_MIN);
                FRKERNEL_vReply(pCtx, resp);
                break;
            }
            if (ulMin > MOVE_STREAM_MAX_MIN)
                ulMin = MOVE_STREAM_MAX_MIN;
        }

        /* Ack first, so it lands ahead of the stream's header. */
        (void)snprintf(resp, sizeof(resp),
                       "movement stream: 25 lines/s for %lu min - 'g off' stops it\r\n", ulMin);
        FRKERNEL_vReply(pCtx, resp);
        MOVE_vStartStream((uint16_t)ulMin);
        break;
    }

    case 'N':
    {
        /* N <serial, 8 hex digits> <radio id, hex> [fix]
         *
         * The serial must be exactly 8 hex digits (format in
         * Identity_Config.h). Exactly 8, so a decimal number typed by habit -
         * the old format was decimal - is refused rather than read as hex.
         *
         * The third digit is the product class and must match this board's
         * role strap: F on a primary (radio add-on, 3RFnnnnn), anything else
         * on a secondary (tag). IDENTITY_eSetSerial refuses the other series.
         *
         * The radio id is required, not optional, and must be the full 8-digit
         * one: it is what stops a production station from serialising the
         * wrong unit when more than one can hear it. The reply echoes all of it
         * so the station can log exactly what this unit accepted. */
        char       *pcEnd;
        const char *pc        = pcArg;
        uint32_t    u32Serial = (uint32_t)strtoul(pc, &pcEnd, 16);
        bool        bParsed   = ((pcEnd - pc) == 8) && (*pcEnd == ' ');

        pc = pcEnd;
        while (*pc == ' ') pc++;
        uint32_t u32Id = (uint32_t)strtoul(pc, &pcEnd, 16);
        bParsed = bParsed && (pcEnd != pc);

        pc = pcEnd;
        while (*pc == ' ') pc++;
        bool bFix = false;
        if (strcmp(pc, "fix") == 0) bFix = true;
        else if (*pc != '\0')       bParsed = false;

        if (!bParsed)
        {
            FRKERNEL_vReply(pCtx, "usage: N <serial, 8 hex> <radio id> [fix]  e.g. N 31000001 0A3C1A2B (primary: N 31F00001 ...)\r\n");
            break;
        }

        Identity_SetResult_e eRes = IDENTITY_eSetSerial(u32Serial, u32Id, bFix);
        Identity_Status_t tId;
        IDENTITY_vGetStatus(&tId);
        (void)snprintf(resp, sizeof(resp), "N %08lX %08lX: %s (serial now %08lX, otp free=%u)\r\n",
                       (unsigned long)u32Serial, (unsigned long)u32Id,
                       IDENTITY_pcSetResultText(eRes),
                       (unsigned long)tId.u32Serial, (unsigned)tId.u8OtpFree);
        FRKERNEL_vReply(pCtx, resp);
        break;
    }

    case 'e':
        /* GPS and ACC answer from the memoized boot-time run; flash is live
         * from the driver gate (it can close and reopen after boot), plus the
         * boot reason code - "FAIL" alone sends an operator to guess,
         * "FAIL:wrong-part" sends them to the BOM. */
        (void)snprintf(resp, sizeof(resp), "selftest: gps=%s acc=%s flash=%s (boot: %s)\r\n",
                       SELFTEST_bGpsApplicable()   ? (SELFTEST_bGpsOk()   ? "OK" : "FAIL") : "n/a",
                       SELFTEST_bAccApplicable()   ? (SELFTEST_bAccOk()   ? "OK" : "FAIL") : "n/a",
                       SELFTEST_bFlashApplicable() ? (SELFTEST_bFlashOk() ? "OK" : "FAIL") : "n/a",
                       SELFTEST_pcFlashDetail());
        FRKERNEL_vReply(pCtx, resp);
        break;

    case 'f':
    {
        /* Full flash health over the air. A tag whose flash has gated off has
         * lost its log - the one place this would otherwise be recorded - and
         * cannot be reached with a UART in the field. */
        Flash_Health_t tHealth;
        FLASH_vGetHealth(&tHealth);
        (void)snprintf(resp, sizeof(resp),
                       "flash: %s id=%02X%02X%02X tries=%u absent=%u recov=%u "
                       "probeFail=%u wprot=%u unprotFail=%u eraseVfy=%u "
                       "crcRetry=%u crcFail=%u\r\n",
                       tHealth.bPresent ? "USABLE" : "GATED-OFF",
                       tHealth.au8LastId[0], tHealth.au8LastId[1], tHealth.au8LastId[2],
                       (unsigned)tHealth.u8LastAttempts,
                       (unsigned)tHealth.bEverAbsent,
                       (unsigned)tHealth.u16Recoveries,
                       (unsigned)tHealth.u16ProbeFailures,
                       (unsigned)tHealth.bWriteProtected,
                       (unsigned)tHealth.bUnprotectFailed,
                       (unsigned)tHealth.u16EraseVerifyFails,
                       (unsigned)tHealth.u16ReadCrcRetries,
                       (unsigned)tHealth.u16ReadCrcFails);
        FRKERNEL_vReply(pCtx, resp);
        break;
    }

    case 'k':
    {
        /* Reading clears, so two reads bracket whatever happened in between -
         * which is how to attribute corruption to an OTA session, a log stream
         * or a TX burst rather than to "sometime since boot". */
        uint16_t u16Retries = 0U;
        uint16_t u16Fails   = 0U;
        (void)FLASH_u32GetAndClearReadCrcStats(&u16Retries, &u16Fails);
        (void)snprintf(resp, sizeof(resp), "flash crc: retries=%u fails=%u (cleared)\r\n",
                       (unsigned)u16Retries, (unsigned)u16Fails);
        FRKERNEL_vReply(pCtx, resp);
        break;
    }

    case 'a': FRKERNEL_vStartStream(pCtx, FRK_STREAM_ALL_PCT,     resp, sizeof(resp)); break;
    case 'h': FRKERNEL_vStartStream(pCtx, FRK_STREAM_HALF_PCT,    resp, sizeof(resp)); break;
    case 'q': FRKERNEL_vStartStream(pCtx, FRK_STREAM_QUARTER_PCT, resp, sizeof(resp)); break;
    case 't': FRKERNEL_vStartStream(pCtx, FRK_STREAM_TENTH_PCT,   resp, sizeof(resp)); break;

    case 's':
        if (DBGLOG_bDumpBusy())
        {
            DBGLOG_vCancelDump();
            FRKERNEL_vReply(pCtx, "stream stop requested\r\n");
        }
        else
        {
            FRKERNEL_vReply(pCtx, "no stream running\r\n");
        }
        break;

    case 'r':
    {
        /* Force a probe + bring-up now, ignoring the re-probe cooldown. */
        uint8_t au8Id[3]   = {0};
        uint8_t u8Attempts = 0U;
        bool    bOk        = FLASH_bRecoverDevice(au8Id, &u8Attempts);
        (void)snprintf(resp, sizeof(resp),
                       "flash recover: %s id=%02X%02X%02X after %u attempt(s)\r\n",
                       bOk ? "USABLE" : "STILL GATED-OFF",
                       au8Id[0], au8Id[1], au8Id[2], (unsigned)u8Attempts);
        FRKERNEL_vReply(pCtx, resp);
        break;
    }

    case 'p':
    {
        /* Re-runs the boot self-test on demand, which also leaves the known
         * pattern at FLASH_SELFTEST_ADDR for the stress variants. Destructive
         * to the reserved sector only, and only where the build asked for the
         * destructive half (ENABLE_FLASH_SELFTEST_DESTRUCTIVE). */
        Flash_SelfTestResult_t eRes = FLASH_eSelfTest();
        (void)snprintf(resp, sizeof(resp), "flash test: %s\r\n", FLASH_pcSelfTestResult(eRes));
        FRKERNEL_vReply(pCtx, resp);
        break;
    }

#ifdef ENABLE_FLASH_STRESS_TEST
    case 'z':
        FRKERNEL_vRunStress(pCtx, resp, sizeof(resp), pcArg);
        break;
#endif

    case 'd':
    {
        /* d                  show
         * d <min> [lock]     set; "lock" also pins it against fr9/TimeSync
         * d unlock           hand it back to the system's settings
         *
         * Bulk-capable ("d 60 lock" on a bulk connection): every connected tag
         * applies it. Unlocked, a single tag's value is overwritten by the
         * primary's next TimeSync, which broadcasts whatever interval the
         * PRIMARY holds - for a lasting change, set it on the primary (or the
         * fr9's minWindow), or lock it here. A lock lasts until "d unlock" or
         * the next reboot (see MESHNETWORK_vLockWakeupInterval).
         *
         * Validity is a separate flag, not a sentinel enum value (review F25,
         * 2026-11-13): WAKEUP_INTERVAL_MAX_COUNT aliases WAKEUP_INTERVAL_240_MIN. */
        if (*pcArg == '\0')
        {
            (void)snprintf(resp, sizeof(resp), "discovery interval: %u min%s\r\n",
                           (unsigned)MESHNETWORK_u8GetWakeupInterval(),
                           MESHNETWORK_bWakeupIntervalLocked() ? " (locked)" : "");
            FRKERNEL_vReply(pCtx, resp);
            break;
        }
        if (strcmp(pcArg, "unlock") == 0)
        {
            MESHNETWORK_vLockWakeupInterval(false);
            (void)snprintf(resp, sizeof(resp), "discovery interval unlocked (%u min until the next settings update)\r\n",
                           (unsigned)MESHNETWORK_u8GetWakeupInterval());
            FRKERNEL_vReply(pCtx, resp);
            break;
        }

        bool bLock = false;
        char acVal[16];
        if (!FRKERNEL_bSplitLockArg(pcArg, acVal, sizeof(acVal), &bLock))
        {
            FRKERNEL_vReply(pCtx, "usage: d [15|30|60|120|240 [lock] | unlock]\r\n");
            break;
        }

        char    *pcEnd;
        uint32_t u32Mins = (uint32_t)strtoul(acVal, &pcEnd, 10);
        WakeupInterval eNew = WAKEUP_INTERVAL_15_MIN;
        bool bValid = (pcEnd != acVal) && (*pcEnd == '\0');
        if      (u32Mins == 15U)  eNew = WAKEUP_INTERVAL_15_MIN;
        else if (u32Mins == 30U)  eNew = WAKEUP_INTERVAL_30_MIN;
        else if (u32Mins == 60U)  eNew = WAKEUP_INTERVAL_60_MIN;
        else if (u32Mins == 120U) eNew = WAKEUP_INTERVAL_120_MIN;
        else if (u32Mins == 240U) eNew = WAKEUP_INTERVAL_240_MIN;
        else                      bValid = false;

        if (bValid)
        {
            MESHNETWORK_vSetWakeupInterval(eNew);
            if (bLock) MESHNETWORK_vLockWakeupInterval(true);
            DBG_LOG("FrKernel: discovery interval set to %u min%s\r\n", (unsigned)u32Mins,
                    MESHNETWORK_bWakeupIntervalLocked() ? " (locked)" : "");
            (void)snprintf(resp, sizeof(resp), "discovery interval set to %u min%s\r\n",
                           (unsigned)u32Mins,
                           MESHNETWORK_bWakeupIntervalLocked() ? " (locked)" : "");
        }
        else
        {
            (void)snprintf(resp, sizeof(resp),
                           "invalid interval '%s' - allowed: 15,30,60,120,240\r\n", acVal);
        }
        FRKERNEL_vReply(pCtx, resp);
        break;
    }

    case 'm':
    {
        /* m                       show
         * m adv|lora [lock]       set; "lock" also pins it against fr9/TimeSync
         * m unlock                hand it back to the system's settings
         *
         * Same lock rules as 'd'. This is the bench route into LoRaWAN mode: a
         * lone secondary has no primary to send it a TimeSync, so "m lora"
         * (lock optional there, as nothing will override it) is the only way
         * in. It joins at the next 15-minute report slot and sends its first
         * report at the slot after. On a primary it changes what the primary
         * runs and what its TimeSync hands every secondary. */
        if (*pcArg == '\0')
        {
            (void)snprintf(resp, sizeof(resp), "discovery mode: %s%s\r\n",
                           (MESHNETWORK_eGetDiscoveryMode() == DISCOVERY_MODE_LORAWAN) ? "lorawan" : "advanced",
                           MESHNETWORK_bDiscoveryModeLocked() ? " (locked)" : "");
            FRKERNEL_vReply(pCtx, resp);
            break;
        }
        if (strcmp(pcArg, "unlock") == 0)
        {
            MESHNETWORK_vLockDiscoveryMode(false);
            (void)snprintf(resp, sizeof(resp), "discovery mode unlocked (%s until the next settings update)\r\n",
                           (MESHNETWORK_eGetDiscoveryMode() == DISCOVERY_MODE_LORAWAN) ? "lorawan" : "advanced");
            FRKERNEL_vReply(pCtx, resp);
            break;
        }

        bool bLock = false;
        char acVal[16];
        DiscoveryMode_e eNew = DISCOVERY_MODE_ADVANCED;
        bool bValid = FRKERNEL_bSplitLockArg(pcArg, acVal, sizeof(acVal), &bLock);
        if (bValid)
        {
            if      ((strcmp(acVal, "adv")  == 0) || (strcmp(acVal, "advanced") == 0)) eNew = DISCOVERY_MODE_ADVANCED;
            else if ((strcmp(acVal, "lora") == 0) || (strcmp(acVal, "lorawan")  == 0)) eNew = DISCOVERY_MODE_LORAWAN;
            else bValid = false;
        }
        if (!bValid)
        {
            FRKERNEL_vReply(pCtx, "usage: m [adv|lora [lock] | unlock]\r\n");
            break;
        }

        MESHNETWORK_vSetDiscoveryMode(eNew);
        if (bLock) MESHNETWORK_vLockDiscoveryMode(true);
        DBG_LOG("FrKernel: discovery mode set to %s%s\r\n",
                (eNew == DISCOVERY_MODE_LORAWAN) ? "lorawan" : "advanced",
                MESHNETWORK_bDiscoveryModeLocked() ? " (locked)" : "");
        (void)snprintf(resp, sizeof(resp), "discovery mode set to %s%s\r\n",
                       (eNew == DISCOVERY_MODE_LORAWAN) ? "lorawan" : "advanced",
                       MESHNETWORK_bDiscoveryModeLocked() ? " (locked)" : "");
        FRKERNEL_vReply(pCtx, resp);
        break;
    }

    case 'l':
    {
        /* LoRaWAN identity and state: the DevEUI to register in TTN, whether
         * this boot has joined, and the mode. Never the AppKey - it is not
         * extractable (lorawan_conf.h, KEY_EXTRACTABLE 0). */
        uint8_t au8Eui[8];
        LORAWAN_vGetDevEui(au8Eui);
        (void)snprintf(resp, sizeof(resp),
                       "lorawan: DevEUI=%02X%02X%02X%02X%02X%02X%02X%02X joined=%u mode=%s%s\r\n",
                       au8Eui[0], au8Eui[1], au8Eui[2], au8Eui[3],
                       au8Eui[4], au8Eui[5], au8Eui[6], au8Eui[7],
                       (unsigned)LORAWAN_bIsJoined(),
                       (MESHNETWORK_eGetDiscoveryMode() == DISCOVERY_MODE_LORAWAN) ? "lorawan" : "advanced",
                       MESHNETWORK_bDiscoveryModeLocked() ? " (locked)" : "");
        FRKERNEL_vReply(pCtx, resp);
        break;
    }

    case 'w':
        if (strcmp(pcArg, "off") == 0)
        {
            FOTA_vDisarmAcceptance();
            FRKERNEL_vReply(pCtx, "firmware acceptance disarmed\r\n");
        }
        else if (*pcArg != '\0')
        {
            FRKERNEL_vReply(pCtx, "usage: w  or  w off\r\n");
        }
        else if (DEVICE_DISCOVERY_eGetDeviceRole() != DEVICE_ROLE_SECONDARY)
        {
            FRKERNEL_vReply(pCtx, "w: secondary only\r\n");
        }
        else
        {
            /* The session stays open; the AppTask's session loop runs the
             * receive when the primary's OtaPrep arrives. */
            FOTA_vArmAcceptanceKernel();
            FRKERNEL_vReply(pCtx, "firmware acceptance ARMED - awaiting OtaPrep\r\n");
        }
        break;

    case 'o':
        if (DEVICE_DISCOVERY_eGetDeviceRole() != DEVICE_ROLE_PRIMARY)
            FRKERNEL_vReply(pCtx, "o: primary only\r\n");
        else if (FOTA_bRequestDistribute())
            FRKERNEL_vReply(pCtx, "firmware distribute requested\r\n");
        else
            FRKERNEL_vReply(pCtx, "o: no valid image staged\r\n");
        break;

    case 'x':
        if (RADIOTESTMODE_bActive())
            RADIOTESTMODE_vExit("kernel exit");
        FRKERNEL_vReply(pCtx, "bye - resuming schedule\r\n");
        FRKERNEL_vTerminal("exit");
        break;

    case 'E':
        /* Routed through the DbgLog consumer so it can't race log writes. */
        DBGLOG_vRequestErase();
        FRKERNEL_vReply(pCtx, "ext-flash log erase requested\r\n");
        break;

    case 'W':
        /* Log, settings/identity mirror AND the OTA scratchpad/metadata.
         * Destroys a staged-but-not-installed image - a deliberate field
         * reset. Not a chip erase any more: the LoRaWAN DevNonce journal
         * survives it (review LW04, see LOG_vEraseAll), so this command
         * cannot lock a tag out of TTN. */
        DBGLOG_vRequestEraseAll();
        FRKERNEL_vReply(pCtx, "ext-flash erase requested (log + settings + OTA image; nonce kept)\r\n");
        break;

    case 'P':
    case 'S':
    {
        const bool bProd = (cLetter == 'P');
        bool bOk = bProd ? DEVICE_DISCOVERY_bEnterProductionSleep()
                         : DEVICE_DISCOVERY_bEnterSolarSleep();
        if (!bOk)
        {
            /* v1 acked "ProductionSleep entered" on a primary that had just
             * refused it. */
            FRKERNEL_vReply(pCtx, bProd ? "P: secondary only\r\n" : "S: secondary only\r\n");
            break;
        }
        FRKERNEL_vReply(pCtx, bProd ? "production sleep - wakes on solar >= 3000 mV or shake\r\n"
                                    : "solar sleep - wakes on shake only\r\n");
        FRKERNEL_vTerminal(bProd ? "production sleep" : "solar sleep");
        break;
    }

    case 'B':
        /* RSSI test, measured by an external meter. "B" is the basic setup,
         * "B gps" also holds the GPS on and sends the live position (secondary
         * only).
         *
         * Entered BEFORE the ack so the reply reflects what happened: the
         * entry flushes the radio TX queue, which would otherwise discard an
         * ack queued ahead of it. TX still works once the mode is up - it is
         * only the receive path the test closes.
         *
         * Single-connection only (FRK_CMDF_SINGLE): over bulk it would make
         * every tag in earshot deaf to the radio until each was found and
         * shaken by hand. A primary has no accelerometer, so on one the way
         * out is 'Q' over the UART, a reset, or the 1 h limit. */
        if ((*pcArg != '\0') && (strcmp(pcArg, "gps") != 0))
        {
            FRKERNEL_vReply(pCtx, "usage: B  or  B gps\r\n");
        }
        else if (RADIOTESTMODE_bEnter(strcmp(pcArg, "gps") == 0))
        {
            const bool bGps = (strcmp(pcArg, "gps") == 0);
            FRKERNEL_vReply(pCtx,
                (DEVICE_DISCOVERY_eGetDeviceRole() == DEVICE_ROLE_PRIMARY)
                    ? "rssi test: beacon every 10 s for 1 h - 'Q' on UART ends it\r\n"
                    : bGps ? "rssi test (gps): beacon every 10 s for 1 h, position once fixed - shake to end\r\n"
                           : "rssi test: beacon every 10 s for 1 h - shake to end\r\n");
            FRKERNEL_vTerminal("rssi test");
        }
        else
        {
            /* The reason matters: this reply is very likely the ONLY thing a
             * remote operator ever sees of the failure. */
            (void)snprintf(resp, sizeof(resp), "rssi test: could not enter (%s)\r\n",
                           RADIOTESTMODE_pcLastEnterError());
            FRKERNEL_vReply(pCtx, resp);
        }
        break;

    case 'C':
    {
        /* CW test: an unmodulated carrier for "C" 1 min, "C <n>" n min, held
         * to RADIOTESTMODE_CW_MAX_MIN. Entered first so the reply reflects
         * what happened; the carrier itself only starts once this ack and the
         * session's BYE have left the radio (RadioTestMode), so the console
         * hears both. Single-connection only, like B. */
        unsigned long ulMin = RADIOTESTMODE_CW_DEFAULT_MIN;
        if (*pcArg != '\0')
        {
            char *pcEnd;
            ulMin = strtoul(pcArg, &pcEnd, 10);
            if ((pcEnd == pcArg) || (*pcEnd != '\0') || (ulMin == 0UL))
            {
                (void)snprintf(resp, sizeof(resp), "usage: C  or  C <minutes 1..%u>\r\n",
                               (unsigned)RADIOTESTMODE_CW_MAX_MIN);
                FRKERNEL_vReply(pCtx, resp);
                break;
            }
            if (ulMin > RADIOTESTMODE_CW_MAX_MIN)
                ulMin = RADIOTESTMODE_CW_MAX_MIN;
        }

        if (RADIOTESTMODE_bEnterCw((uint8_t)ulMin))
        {
            (void)snprintf(resp, sizeof(resp), "cw test: carrier for %lu min - %s\r\n", ulMin,
                           (DEVICE_DISCOVERY_eGetDeviceRole() == DEVICE_ROLE_PRIMARY)
                               ? "'Q' on UART ends it sooner" : "shake to end sooner");
            FRKERNEL_vReply(pCtx, resp);
            FRKERNEL_vTerminal("cw test");
        }
        else
        {
            (void)snprintf(resp, sizeof(resp), "cw test: could not enter (%s)\r\n",
                           RADIOTESTMODE_pcLastEnterError());
            FRKERNEL_vReply(pCtx, resp);
        }
        break;
    }

    case 'Q':
        /* Reaches a tag in a test only over the UART: over LoRa it is deaf. */
        if (RADIOTESTMODE_bActive())
        {
            RADIOTESTMODE_vExit("Q");
            FRKERNEL_vReply(pCtx, "radio test stopped\r\n");
        }
        else
        {
            FRKERNEL_vReply(pCtx, "no radio test running\r\n");
        }
        break;

    default:
        /* In the table but not handled - a build that compiled the table
         * entry without its handler. */
        (void)snprintf(resp, sizeof(resp), "'%c' not available in this build\r\n", cLetter);
        FRKERNEL_vReply(pCtx, resp);
        break;
    }
}

/* Split "<letter>[ <arg>]" and dispatch. Leading/trailing blanks ignored. */
static void FRKERNEL_vRunLine(const FrkCtx_t *pCtx, char *pcLine)
{
    while (*pcLine == ' ')
        pcLine++;
    size_t len = strlen(pcLine);
    while ((len > 0U) && (pcLine[len - 1U] == ' '))
        pcLine[--len] = '\0';
    if (len == 0U)
        return;

    char cLetter = pcLine[0];
    const char *pcArg = "";
    if (len > 1U)
    {
        if (pcLine[1] != ' ')
        {
            char resp[48];
            (void)snprintf(resp, sizeof(resp), "commands are one letter - '?' lists them\r\n");
            FRKERNEL_vReply(pCtx, resp);
            return;
        }
        pcArg = &pcLine[2];
        while (*pcArg == ' ')
            pcArg++;
    }
    FRKERNEL_vDispatch(pCtx, cLetter, pcArg);
}

/* -------------------------------------------------------------------------- */
/* LoRa frame handling                                                        */
/* -------------------------------------------------------------------------- */

#ifdef FRKERNEL_INTERFACE_LORA
/* Status line with a prefix, as a reply. Its own (non-inlined) frame so the
 * 256 B buffer is not on the stack underneath a command's dispatch - the
 * FrKernel task's deepest chain (frame -> dispatch -> session close -> reply
 * -> DBG_LOG formatting) has to fit its 3 KB. */
static void __attribute__((noinline)) FRKERNEL_vReplyStatus(const FrkCtx_t *pCtx,
                                                             const char *pcPrefix)
{
    char resp[FRKERNEL_RESP_BUF_LEN];
    int  n = snprintf(resp, sizeof(resp), "%s", pcPrefix);
    if ((n < 0) || ((size_t)n >= sizeof(resp)))
        n = 0;
    FRKERNEL_vFormatStatus(&resp[n], sizeof(resp) - (size_t)n);
    FRKERNEL_vReply(pCtx, resp);
}

static void FRKERNEL_vHandleFrame(const uint8_t *pu8, uint8_t u8Len)
{
    const FrkKind_e eKind  = (FrkKind_e)pu8[FRK_OFS_KIND];
    const uint32_t  u32Id  = FRK_u32GetU32(&pu8[FRK_OFS_ID]);
    const uint8_t   u8Seq  = pu8[FRK_OFS_SEQ];
    /* LORARADIO_bIsOwnId, not equality: a console can address a tag by the
     * 16-bit id an operator reads off an older label or log. */
    const bool      bForMe = LORARADIO_bIsOwnId(u32Id);
    char            resp[48];

    switch (eKind)
    {
    case FRK_KIND_CONNECT:
        if (!s_bActive)
        {
            if (!FRKERNEL_bWindowOpen())
                return;              /* not listening for a connect right now */
            FRKERNEL_vOpenSession(FRKERNEL_XPORT_LORA, bForMe);
        }
        else if (bForMe)
        {
            /* Already in a session (e.g. joined by a bulk connect): a single
             * connect to us upgrades it so we reply from now on. A repeated
             * bulk CONNECT is not activity - see FRKERNEL_INACTIVITY_TIMEOUT_MS. */
            s_bSingle         = true;
            s_eSessionXport   = FRKERNEL_XPORT_LORA;
            s_u32LastActivity = osKernelGetTickCount();
        }

        if (bForMe)
        {
            /* A (re)connecting console may have restarted its seq counter
             * (rebooted), so its first command could otherwise collide with
             * the last seq seen and be dropped as a repeat. Only on a single
             * connect: a bulk console repeats CONNECT every second, which
             * would defeat the dedupe of its own repeated commands. */
            s_bSeqValid = false;
            FrkCtx_t tCtx = { FRKERNEL_XPORT_LORA, true, u8Seq };
            FRKERNEL_vReplyStatus(&tCtx, "connected: ");
        }
        break;

    case FRK_KIND_SCAN:
        /* Answer only where the operator is plausibly standing next to the
         * tag - just shaken, or already connected. A tag in its 5 s wake
         * window stays quiet: that window is open on the whole herd at once. */
        if (s_bActive ||
            ((s_eWindow == FRKERNEL_WINDOW_SHAKE) && FRKERNEL_bWindowOpen()))
        {
            osDelay(MESHNETWORK_u32Random() % (FRKERNEL_SCAN_JITTER_MAX_MS + 1U));
            FrkCtx_t tCtx = { FRKERNEL_XPORT_LORA, true, u8Seq };
            FRKERNEL_vReplyStatus(&tCtx, s_bActive ? "scan (connected): " : "scan (shaken): ");
        }
        break;

    case FRK_KIND_CMD:
    {
        if (!s_bActive || (u8Len <= FRK_HDR_LEN))
            return;

        s_u32LastActivity = osKernelGetTickCount();
        if (bForMe)
            s_eSessionXport = FRKERNEL_XPORT_LORA;

        FrkCtx_t tCtx = { FRKERNEL_XPORT_LORA, bForMe, u8Seq };

        if (s_bSeqValid && (u8Seq == s_u8LastSeq))
        {
            /* A retry (single) or a repeat (bulk). Re-running an action would
             * do it twice; re-running a pure read is harmless and gives the
             * console the answer it missed. */
            const char cL = (char)pu8[FRK_OFS_PAYLOAD];
            if (bForMe && ((cL == 'i') || (cL == 'e') || (cL == 'f') || (cL == '?')))
                break;   /* fall out and re-run below */
            if (bForMe)
            {
                (void)snprintf(resp, sizeof(resp), "'%c' already done (repeat ignored)\r\n",
                               (cL >= ' ' && cL <= '~') ? cL : '.');
                FRKERNEL_vReply(&tCtx, resp);
            }
            return;
        }
        break;
    }

    default:
        return;
    }

    if (eKind == FRK_KIND_CMD)
    {
        s_u8LastSeq = u8Seq;
        s_bSeqValid = true;

        char acLine[FRKERNEL_RX_ITEM_LEN];
        uint8_t n = (uint8_t)(u8Len - FRK_HDR_LEN);
        if (n >= sizeof(acLine))
            n = (uint8_t)(sizeof(acLine) - 1U);
        memcpy(acLine, &pu8[FRK_OFS_PAYLOAD], n);
        acLine[n] = '\0';

        FrkCtx_t tCtx = { FRKERNEL_XPORT_LORA, bForMe, u8Seq };
        FRKERNEL_vRunLine(&tCtx, acLine);
    }
}

/* Override the weak MeshNetwork callback - called from the parser task.
 * Everything that is not a console->tag frame addressed to us (or to all) is
 * dropped HERE, before it takes a queue slot: v1 queued every FrKernel packet
 * it heard, including other tags' replies and log streams, so a 4-deep queue
 * could be full of chatter when the operator's command arrived. */
void MESHNETWORK_vOnFrKernelPacket(const uint8_t *buf, uint8_t len)
{
    if ((s_rxQueue == NULL) || (len < FRK_HDR_LEN) ||
        (buf[FRK_OFS_VERSION] != FRK_PROTO_VERSION))
        return;

    const uint8_t u8Kind = buf[FRK_OFS_KIND];
    if ((u8Kind != (uint8_t)FRK_KIND_CONNECT) && (u8Kind != (uint8_t)FRK_KIND_SCAN) &&
        (u8Kind != (uint8_t)FRK_KIND_CMD))
        return;

    const uint32_t u32Id = FRK_u32GetU32(&buf[FRK_OFS_ID]);
    if (!LORARADIO_bIsOwnId(u32Id) && (u32Id != FRK_ID_BULK))
        return;

    /* Cheap pre-filter so an idle tag does not wake its task for every
     * CONNECT beacon of a console in range: a CONNECT/CMD can only matter
     * while a window is open or a session is active. */
    if ((u8Kind != (uint8_t)FRK_KIND_SCAN) && !s_bActive && !FRKERNEL_bWindowOpen())
        return;

    FrKernelPkt_t tPkt;
    tPkt.len = (len < (uint8_t)sizeof(tPkt.data)) ? len : (uint8_t)sizeof(tPkt.data);
    memcpy(tPkt.data, buf, tPkt.len);
    if (osMessageQueuePut(s_rxQueue, &tPkt, 0U, 0U) != osOK)
    {
        if (s_u16RxDrops < UINT16_MAX)
            s_u16RxDrops++;
        return;
    }
    if (s_taskHandle != NULL)
        osThreadFlagsSet(s_taskHandle, FRKERNEL_FLAG_LORA);
}
#endif /* FRKERNEL_INTERFACE_LORA */

/* -------------------------------------------------------------------------- */
/* UART                                                                       */
/* -------------------------------------------------------------------------- */

#ifdef FRKERNEL_INTERFACE_UART
/* Override the weak HAL callback - called from the USART2 ISR. */
void UART2_vNotifyOnRX(void)
{
    if (s_taskHandle != NULL)
        osThreadFlagsSet(s_taskHandle, FRKERNEL_FLAG_UART);
}

static void FRKERNEL_vServiceUart(void)
{
    uint8_t byte;
    while (DEBUG_bReadByte(&byte))
    {
        if ((byte == '\r') || (byte == '\n'))
        {
            if (s_lineIdx > 0U)
            {
                s_lineBuf[s_lineIdx] = '\0';
                s_lineIdx = 0U;

#ifdef FR9_LINK_ON_DEBUG_UART
                /* A simulated fr9's line (build_config.h): hand it to the
                 * Farmranger driver and leave the session alone - opening
                 * one would stop the very campaign the fr9 is answering. */
                if (s_lineBuf[0] == '@')
                {
                    FARMRANGER_vSimRxLine(&s_lineBuf[1]);
                    continue;
                }
#endif

                /* The bench UART has no connect window: the operator is
                 * holding the cable, which is consent enough. */
                if (!s_bActive)
                    FRKERNEL_vOpenSession(FRKERNEL_XPORT_UART, true);
                s_eSessionXport   = FRKERNEL_XPORT_UART;
                s_u32LastActivity = osKernelGetTickCount();

                FrkCtx_t tCtx = { FRKERNEL_XPORT_UART, true, 0U };
                FRKERNEL_vRunLine(&tCtx, s_lineBuf);
            }
        }
        else if ((byte < 0x20U) || (byte > 0x7EU))
        {
            /* Not part of any command: every kernel line and every simulated
             * fr9 line is printable ASCII. Dropped rather than stored because
             * the debug RX pin is re-armed from analog at each scheduled wake
             * (it is parked for STOP2), and that edge can clock in one junk
             * byte with no line end after it. Stored, it sat at the front of
             * the next line: on the first V3 RevA primary (2026-12-10) the
             * simulated fr9's "@RDY,B", 41 s later, arrived as "<junk>@RDY,B",
             * missed the '@' test below, opened a kernel session - which stops
             * the campaign - and the upload failed for want of RDY. */
        }
        else if (s_lineIdx < (FRKERNEL_LINE_BUF_LEN - 1U))
        {
            s_lineBuf[s_lineIdx++] = (char)byte;
        }
    }
}
#endif

/* -------------------------------------------------------------------------- */
/* Main task                                                                  */
/* -------------------------------------------------------------------------- */

/* Work in progress that the operator is waiting on keeps the session alive
 * even though no command arrives: a log stream, a movement stream, a FOTA
 * receive/distribute. (The RSSI test is not one: entering it ends the
 * session.) The movement stream carries its own time limit, so it cannot hold
 * a session open for ever. */
static bool FRKERNEL_bBusy(void)
{
    return DBGLOG_bDumpBusy() || MOVE_bStreamActive() || FOTA_bSessionActive();
}

/* -------------------------------------------------------------------------- */
/* Presence beacon                                                            */
/* -------------------------------------------------------------------------- */

#if defined(ENABLE_KERNEL_PRESENCE_BEACON) && defined(FRKERNEL_INTERFACE_LORA)
/* Tick the next beacon is due. Runs on this task only. Starts "due now", so
 * the first beacon goes out as soon as the device is first idle. */
static uint32_t s_u32NextPresence = 0U;

static uint32_t FRKERNEL_u32PresenceGapMs(void)
{
    return FRKERNEL_PRESENCE_MIN_MS +
           (MESHNETWORK_u32Random() %
            (FRKERNEL_PRESENCE_MAX_MS - FRKERNEL_PRESENCE_MIN_MS + 1U));
}

/* How long this task may block while idle: until the next beacon is due. */
static uint32_t FRKERNEL_u32IdleWaitMs(void)
{
    int32_t i32Left = (int32_t)(s_u32NextPresence - osKernelGetTickCount());
    return (i32Left > 0) ? (uint32_t)i32Left : 1U;
}

/* Send a presence beacon if one is due and the device is free for it. A
 * beacon that is due but not allowed is not sent late: the next one is simply
 * scheduled a full random gap later, so a tag never fires a burst of beacons
 * the moment it comes free (and a herd waking together does not beacon in
 * step afterwards).
 *
 * The connect window is opened BEFORE the radio is asked for the beacon: the
 * console's CONNECT can be parsed within ~50 ms of the request, and it must
 * not find the window still closed. If the radio refuses (it is not asleep -
 * someone owns it), the window is taken back. */
static void FRKERNEL_vServicePresence(void)
{
    const uint32_t u32Now = osKernelGetTickCount();
    if ((int32_t)(s_u32NextPresence - u32Now) > 0)
        return;
    s_u32NextPresence = u32Now + FRKERNEL_u32PresenceGapMs();

    if (s_bActive || FRKERNEL_bWindowOpen() || !DEVICE_DISCOVERY_bPresenceAllowed())
        return;

    uint8_t au8Frame[FRK_PRESENCE_LEN];
    au8Frame[0] = (uint8_t)MeshPktType_Presence;
    FRK_vPutU32(&au8Frame[FRK_PRESENCE_OFS_ID], LORARADIO_u32GetDeviceId());
    au8Frame[FRK_PRESENCE_OFS_FLAGS] = (uint8_t)(
        ((DEVICE_DISCOVERY_eGetDeviceRole() == DEVICE_ROLE_PRIMARY) ? FRK_PRESENCE_F_PRIMARY : 0U) |
        ((MESHNETWORK_eGetDiscoveryMode() == DISCOVERY_MODE_LORAWAN) ? FRK_PRESENCE_F_LORAWAN : 0U));

    FRKERNEL_vOpenWindow(FRKERNEL_WINDOW_PRESENCE, FRKERNEL_PRESENCE_CONNECT_MS);
    if (!LORARADIO_bStartBeaconWindow(au8Frame, (uint8_t)sizeof(au8Frame),
                                      FRKERNEL_PRESENCE_LISTEN_MS))
    {
        if (s_eWindow == FRKERNEL_WINDOW_PRESENCE)
            FRKERNEL_vCloseWindow();
    }
}

/* Radio-task hook (LoraRadio.h): a packet arrived in the beacon's listen
 * window. Keep the radio awake only for a CONNECT that is about to open a
 * session here - the same test FRKERNEL_vHandleFrame applies - so a foreign
 * frame that happened to land in the window never leaves the chip burning RX
 * with no owner to sleep it again. Reads only volatile state; does not block. */
bool LORARADIO_bKeepAwakeAfterWindow(const LoraRadio_Packet_t *pRx)
{
    if ((pRx->length < (1U + FRK_HDR_LEN)) ||
        (pRx->buffer[0] != (uint8_t)MeshPktType_FrKernel))
        return false;

    const uint8_t *pF = &pRx->buffer[1];
    if ((pF[FRK_OFS_VERSION] != FRK_PROTO_VERSION) ||
        (pF[FRK_OFS_KIND] != (uint8_t)FRK_KIND_CONNECT))
        return false;

    const uint32_t u32Id = FRK_u32GetU32(&pF[FRK_OFS_ID]);
    if (!LORARADIO_bIsOwnId(u32Id) && (u32Id != FRK_ID_BULK))
        return false;

    return !s_bActive && (s_eWindow == FRKERNEL_WINDOW_PRESENCE) && FRKERNEL_bWindowOpen();
}
#endif /* ENABLE_KERNEL_PRESENCE_BEACON && FRKERNEL_INTERFACE_LORA */

static void FRKERNEL_vTask(void *arg)
{
    (void)arg;

    for (;;)
    {
#if defined(ENABLE_KERNEL_PRESENCE_BEACON) && defined(FRKERNEL_INTERFACE_LORA)
        const uint32_t u32IdleWait = FRKERNEL_u32IdleWaitMs();
#else
        const uint32_t u32IdleWait = osWaitForever;
#endif
        (void)osThreadFlagsWait(FRKERNEL_FLAG_UART | FRKERNEL_FLAG_LORA,
                                osFlagsWaitAny,
                                s_bActive ? FRKERNEL_POLL_INTERVAL_MS : u32IdleWait);

#ifdef FRKERNEL_INTERFACE_UART
        FRKERNEL_vServiceUart();
#endif

#ifdef FRKERNEL_INTERFACE_LORA
        FrKernelPkt_t tPkt;
        while (osMessageQueueGet(s_rxQueue, &tPkt, NULL, 0U) == osOK)
            FRKERNEL_vHandleFrame(tPkt.data, tPkt.len);
#endif

        if (!s_bActive)
        {
#if defined(ENABLE_KERNEL_PRESENCE_BEACON) && defined(FRKERNEL_INTERFACE_LORA)
            FRKERNEL_vServicePresence();
#endif
            continue;
        }

        if (s_bEndRequested)
        {
            s_bEndRequested = false;
            FRKERNEL_vCloseSession((s_pcEndReason != NULL) ? s_pcEndReason : "ended", true);
            continue;
        }

        if (FRKERNEL_bBusy())
        {
            s_u32LastActivity = osKernelGetTickCount();
        }
        else if ((osKernelGetTickCount() - s_u32LastActivity) >= FRKERNEL_INACTIVITY_TIMEOUT_MS)
        {
            FRKERNEL_vCloseSession("5 min inactivity", true);
        }
    }
}

#endif /* tag build */
