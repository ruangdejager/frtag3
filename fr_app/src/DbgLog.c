/*
 * DbgLog.c
 *
 * Application-level debug/log output with a single buffered consumer.
 *
 *   Producers (any task): DBGLOG_vPut() formats the line with vsnprintf and
 *   pushes [dest][len][payload] into a RAM ring buffer under a short mutex,
 *   then returns. The whole message is enqueued atomically; if the ring is
 *   full the message is dropped (never a partial line, never a block).
 *
 *   Consumer (one task): drains the ring and performs the slow output —
 *   UART byte-stream (Debug service) and/or external-flash text log (Log
 *   service). All transport latency lives here, off every producer's path.
 */

#include "DbgLog.h"
#include "Debug.h"
#include "Log.h"
#include "build_config.h"

#include "platform_rtc.h"
#include "Battery.h"

#include "stm32wlxx.h"     /* __get_IPSR() */
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdbool.h>
#include <time.h>

/* ---- Ring buffer (power-of-two size for cheap masking) ----
 * 4096 -> 1024 for LoRaWAN mode (frtag2 v2.5.0). The ring only has to absorb
 * what arrives while the consumer is stalled on a flash program/erase, and
 * the log no longer carries per-packet mesh traffic - campaigns report
 * diagnostic counter lines instead - so bursts are a few lines, not hundreds.
 * 1024 holds ~4 max-length (255 B) messages or ~8-10 typical ones; 512 would
 * hold two long lines. The 3 KB went to the LoRaWAN MAC. Drops are never
 * silent: the consumer writes an "[N lines dropped]" marker, which is the
 * thing to watch for if this ever turns out too small. */
#define DBGLOG_RING_SIZE   1024U
#define DBGLOG_RING_MASK   (DBGLOG_RING_SIZE - 1U)
#define DBGLOG_MSG_MAX     255U          /* length field is one byte */
#define DBGLOG_WAKE_FLAG   0x0001U

static uint8_t           au8Ring[DBGLOG_RING_SIZE];
static volatile uint16_t u16Head;        /* producer publishes here */
static volatile uint16_t u16Tail;        /* consumer advances here  */

static char              acFmt[DBGLOG_MSG_MAX + 1];   /* shared format scratch */
static osMutexId_t       xFmtMutex   = NULL;
static osThreadId_t      xConsumer   = NULL;
static volatile bool     bDumpRequested = false;
static volatile bool     bEraseRequested = false;
static volatile bool     bEraseAllRequested = false;
/* The pending/running stream. The request fields are written before
 * bDumpRequested is raised and snapshotted by the consumer before it is
 * cleared, so a request can never be half-seen; bDumpRunning covers the
 * stream itself, so a second request while one runs is refused rather than
 * queued behind it. The old single pfnDumpSink was cleared unconditionally
 * when a stream ended, which silently redirected a second LoRa request made
 * during the first one to the tag's own debug UART. */
static volatile bool      bDumpRunning = false;
static LogSink_t volatile pfnDumpSink  = NULL;
static volatile uint8_t   u8DumpPct    = 100U;
static void (* volatile   pfnDumpDone)(const LogStreamResult_t *pRes) = NULL;

/* Count of whole messages dropped because the ring was full. Incremented under
 * xFmtMutex (on the producer push path); snapshotted+cleared under the same
 * mutex by the consumer, which then emits a single "[N lines dropped]" marker.
 * A bounded RAM ring + a slow flash sink can always be overrun by a long enough
 * burst, so the contract is "never silent": we preserve when we can and record
 * precisely when we couldn't, instead of falsely promising zero loss. */
static uint16_t          u16Dropped  = 0U;

static void DBGLOG_vConsumerTask(void *arg);

/* -------------------------------------------------------------------------- */

void DBGLOG_vInit(void)
{
    DEBUG_vInit();

    xFmtMutex = osMutexNew(NULL);
    configASSERT(xFmtMutex != NULL);

    /* osPriorityLow let campaign-burst traffic (MeshNetwork TX runs at
     * osPriorityAboveNormal) starve this task across a flash SPI
     * transaction's 1 s HAL timeout, causing CS to be deasserted mid
     * command/data and corrupting the flash-resident log. Match the
     * busiest producer's priority so SPI2 transactions complete promptly. */
    static const osThreadAttr_t consumer_attr = {
        .name       = "DbgLog",
        .stack_size = configMINIMAL_STACK_SIZE * 4 * sizeof(StackType_t),
        .priority   = osPriorityAboveNormal,
    };
    xConsumer = osThreadNew(DBGLOG_vConsumerTask, NULL, &consumer_attr);
    configASSERT(xConsumer != NULL);
}

/* -------------------------------------------------------------------------- */

/* Frame and publish the first `len` bytes of the shared acFmt scratch buffer
 * into the ring as one [dest][len][payload] message. Caller MUST hold
 * xFmtMutex (the scratch buffer and this push share the same lock). */
static void DBGLOG_vPushFmtLocked(uint8_t dest, int len)
{
    if (len <= 0) return;
    if (len > (int)DBGLOG_MSG_MAX) len = (int)DBGLOG_MSG_MAX;

    uint16_t u16Used = (uint16_t)((u16Head - u16Tail) & DBGLOG_RING_MASK);
    uint16_t u16Free = (uint16_t)(DBGLOG_RING_SIZE - 1U - u16Used);

    /* All-or-nothing: only enqueue if the whole framed message fits. */
    if (u16Free >= (uint16_t)(2 + len))
    {
        uint16_t h = u16Head;
        au8Ring[h] = dest;              h = (uint16_t)((h + 1) & DBGLOG_RING_MASK);
        au8Ring[h] = (uint8_t)len;      h = (uint16_t)((h + 1) & DBGLOG_RING_MASK);
        for (int i = 0; i < len; i++)
        {
            au8Ring[h] = (uint8_t)acFmt[i];
            h = (uint16_t)((h + 1) & DBGLOG_RING_MASK);
        }
        u16Head = h;                   /* publish atomically */
    }
    else
    {
        /* Ring full — drop this whole message (never a partial line) and
         * count it so the consumer can emit a visible marker. Saturate
         * rather than wrap so the count never under-reports. */
        if (u16Dropped != 0xFFFFU)
            u16Dropped++;
    }
}

/* -------------------------------------------------------------------------- */

void DBGLOG_vPut(uint8_t dest, const char *format, ...)
{
    /* vsnprintf + mutex are not ISR-safe; drop ISR-context lines. Also skip
     * until the consumer/mutex exist (calls before DBGLOG_vInit). */
    if (__get_IPSR() != 0U)  return;
    if (xConsumer == NULL)   return;

    osMutexAcquire(xFmtMutex, osWaitForever);

    va_list ap;
    va_start(ap, format);
    int len = vsnprintf(acFmt, sizeof(acFmt), format, ap);
    va_end(ap);

    DBGLOG_vPushFmtLocked(dest, len);

    osMutexRelease(xFmtMutex);

    osThreadFlagsSet(xConsumer, DBGLOG_WAKE_FLAG);
}

/* -------------------------------------------------------------------------- */

bool DBGLOG_bWaitForRoom(uint16_t u16Bytes, uint32_t u32TimeoutMs)
{
    if (__get_IPSR() != 0U)  return false;
    if (xConsumer == NULL)   return false;

    /* +2: the [dest][len] frame header. Head and tail are read without the
     * mutex - each is one aligned 16-bit volatile, and a stale value only
     * makes this wait a poll longer or let one line through that the push
     * then counts as dropped, exactly as without the wait. */
    const uint16_t u16Need = (uint16_t)(((u16Bytes > DBGLOG_MSG_MAX) ? DBGLOG_MSG_MAX : u16Bytes) + 2U);
    uint32_t u32Waited = 0U;
    for (;;)
    {
        uint16_t u16Used = (uint16_t)((u16Head - u16Tail) & DBGLOG_RING_MASK);
        if ((uint16_t)(DBGLOG_RING_SIZE - 1U - u16Used) >= u16Need)
            return true;
        if (u32Waited >= u32TimeoutMs)
            return false;
        osThreadFlagsSet(xConsumer, DBGLOG_WAKE_FLAG);
        osDelay(2U);
        u32Waited += 2U;
    }
}

/* -------------------------------------------------------------------------- */

/* See DBGLOG_vMuteVerboseUart. */
static volatile bool bVerboseUartMuted = false;

void DBGLOG_vMuteVerboseUart(bool bMute)
{
    bVerboseUartMuted = bMute;
}

void DBGLOG_vPutVerbose(uint8_t dest, const char *format, ...)
{
    /* Same restrictions as DBGLOG_vPut. */
    if (__get_IPSR() != 0U)  return;
    if (xConsumer == NULL)   return;

    if (bVerboseUartMuted)
    {
        dest = (uint8_t)(dest & (uint8_t)~DBGLOG_DEST_UART);
        if (dest == 0U)
            return;
    }

    /* Build the "<date> <time> <mv>mV " prefix on a small local buffer, then
     * format the caller's message *directly after it* into the shared acFmt
     * scratch under the mutex. The old code put a full DBGLOG_MSG_MAX+1 (256B)
     * buffer on the *caller's* stack and formatted twice; that 256-byte frame
     * is what overflowed the 1KB Timer-Service ("Tmr Svc") task when a software
     * timer callback (e.g. the beacon TX) logged. Prefixing in place keeps the
     * caller's stack footprint to ~acTime[20] + struct tm, with no large
     * intermediate message buffer. */
    time_t    rawtime = (time_t)RTC_u64GetUTC();
    struct tm ts      = *localtime(&rawtime);
    char      acTime[20];
    strftime(acTime, sizeof(acTime), "%Y-%m-%d %H:%M:%S", &ts);
    unsigned  uMv = (unsigned)BAT_u16GetVoltage();

    osMutexAcquire(xFmtMutex, osWaitForever);

    int pfx = snprintf(acFmt, sizeof(acFmt), "%s %umV ", acTime, uMv);
    if (pfx < 0) pfx = 0;
    if (pfx > (int)DBGLOG_MSG_MAX) pfx = (int)DBGLOG_MSG_MAX;

    va_list ap;
    va_start(ap, format);
    int body = vsnprintf(acFmt + pfx, sizeof(acFmt) - (size_t)pfx, format, ap);
    va_end(ap);

    DBGLOG_vPushFmtLocked(dest, (body > 0) ? (pfx + body) : pfx);

    osMutexRelease(xFmtMutex);

    osThreadFlagsSet(xConsumer, DBGLOG_WAKE_FLAG);
}

/* -------------------------------------------------------------------------- */

void DBGLOG_vPutDebug(const char *format, ...)
{
    va_list ap;
    char    buf[DBGLOG_MSG_MAX + 1];
    va_start(ap, format);
    int len = vsnprintf(buf, sizeof(buf), format, ap);
    va_end(ap);
    if (len > 0)
        DBGLOG_vPut(DBGLOG_DEST_UART, "%s", buf);
}

void DBGLOG_vPutLog(const char *format, ...)
{
    va_list ap;
    char    buf[DBGLOG_MSG_MAX + 1];
    va_start(ap, format);
    int len = vsnprintf(buf, sizeof(buf), format, ap);
    va_end(ap);
    if (len > 0)
        DBGLOG_vPut(DBGLOG_DEST_FLASH, "%s", buf);
}

/* -------------------------------------------------------------------------- */

bool DBGLOG_bRequestDump(uint8_t u8Percent)
{
    return DBGLOG_bRequestDumpVia(NULL, u8Percent, NULL);
}

bool DBGLOG_bRequestDumpVia(LogSink_t sink, uint8_t u8Percent,
                            void (*pfnDone)(const LogStreamResult_t *pRes))
{
    if (bDumpRequested || bDumpRunning)
        return false;

    pfnDumpSink = sink;
    u8DumpPct   = u8Percent;
    pfnDumpDone = pfnDone;
    bDumpRequested = true;
    if (xConsumer != NULL)
        osThreadFlagsSet(xConsumer, DBGLOG_WAKE_FLAG);
    return true;
}

bool DBGLOG_bDumpBusy(void)
{
    return bDumpRequested || bDumpRunning;
}

void DBGLOG_vCancelDump(void)
{
    /* Not yet started: withdraw the request. Running: ask the stream loop to
     * stop at its next chunk. The consumer runs above every caller of this
     * (FrKernel is osPriorityLow), so it cannot be preempted between seeing
     * the request and marking itself running. */
    bDumpRequested = false;
    if (bDumpRunning)
        LOG_vAbortStream();
}

void DBGLOG_vRequestErase(void)
{
    bEraseRequested = true;
    if (xConsumer != NULL)
        osThreadFlagsSet(xConsumer, DBGLOG_WAKE_FLAG);
}

void DBGLOG_vRequestEraseAll(void)
{
    bEraseAllRequested = true;
    if (xConsumer != NULL)
        osThreadFlagsSet(xConsumer, DBGLOG_WAKE_FLAG);
}

/* -------------------------------------------------------------------------- */

static void DBGLOG_vConsumerTask(void *arg)
{
    (void)arg;
    uint8_t au8Msg[DBGLOG_MSG_MAX + 1];

    for (;;)
    {
        osThreadFlagsWait(DBGLOG_WAKE_FLAG, osFlagsWaitAny, osWaitForever);

        /* Erase the log on request — done here so it never races the consumer's
         * own log writes on the shared storage device. */
        if (bEraseRequested)
        {
            bEraseRequested = false;
            LOG_vErase();
        }

        /* Whole-device erase (log + OTA scratchpad/metadata) — same
         * consumer-task rationale, flash backend only (see LOG_vEraseAll). */
        if (bEraseAllRequested)
        {
            bEraseAllRequested = false;
            LOG_vEraseAll();
        }

        /* Stream the persisted log on request — done here so the consumer
         * remains the only writer of the debug transport. */
        if (bDumpRequested)
        {
            LogSink_t sink  = pfnDumpSink;
            uint8_t   u8Pct = u8DumpPct;
            void    (*pfnDone)(const LogStreamResult_t *) = pfnDumpDone;

            bDumpRunning   = true;
            bDumpRequested = false;

            if (sink != NULL)
            {
                LogStreamResult_t tRes;
                LOG_vStreamViaSink(sink, u8Pct, &tRes);
                if (pfnDone != NULL)
                    pfnDone(&tRes);
            }
            else
            {
                LOG_vStreamToDebug(u8Pct);
            }
            bDumpRunning = false;
        }

        /* Drain every complete frame currently published. */
        while (((u16Head - u16Tail) & DBGLOG_RING_MASK) != 0U)
        {
            uint16_t t = u16Tail;
            uint8_t  dest = au8Ring[t];  t = (uint16_t)((t + 1) & DBGLOG_RING_MASK);
            uint8_t  len  = au8Ring[t];  t = (uint16_t)((t + 1) & DBGLOG_RING_MASK);

            for (uint8_t i = 0; i < len; i++)
            {
                au8Msg[i] = au8Ring[t];
                t = (uint16_t)((t + 1) & DBGLOG_RING_MASK);
            }
            u16Tail = t;                  /* release the consumed frame */

            if (dest & DBGLOG_DEST_UART)
            {
                DEBUG_vPutBuffer(au8Msg, len);
            }
            if (dest & DBGLOG_DEST_FLASH)
            {
                LOG_vWrite((const char *)au8Msg, len);
            }
        }

        /* Ring drained. If producers had to drop any messages while it was
         * full, emit one visible marker (to both transports) so the gap in
         * the log is never silent. Snapshot+clear under the format mutex so
         * the count can't be lost against a concurrent producer drop. */
        osMutexAcquire(xFmtMutex, osWaitForever);
        uint16_t u16Lost = u16Dropped;
        u16Dropped = 0U;
        osMutexRelease(xFmtMutex);

        if (u16Lost != 0U)
        {
            int n = snprintf((char *)au8Msg, sizeof(au8Msg),
                             "[%u log line%s dropped - ring full]\r\n",
                             (unsigned)u16Lost, (u16Lost == 1U) ? "" : "s");
            if (n > 0)
            {
                if (n > (int)sizeof(au8Msg)) n = (int)sizeof(au8Msg);
                DEBUG_vPutBuffer(au8Msg, (uint16_t)n);
                LOG_vWrite((const char *)au8Msg, (uint16_t)n);
            }
        }

        /* Queue (and any drop marker) now drained — park the NOR flash into
         * deep-power-down for the idle/STOP2 period that follows. No-op if it
         * was never woken. This is the consumer's last act before it blocks
         * again, so the device is parked by the time the system reaches
         * STOP2. */
        LOG_vPark();
    }
}
