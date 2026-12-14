/*
 * LoraRadio.h
 *
 * LoRa radio device layer — application-level API.
 *
 * This layer sits above LoraRadio_Driver (SX126x/SUBGRF) and manages the
 * radio task, TX/RX queues and carrier-sense back-off using CMSIS-RTOS v2.
 */

#ifndef DEVICE_LORARADIO_LORARADIO_H_
#define DEVICE_LORARADIO_LORARADIO_H_

#include "cmsis_os2.h"
#include <stdint.h>
#include <stdbool.h>

#include "LoraRadio_Config.h"

/* Radio event bits — used with osThreadFlagsSet / osThreadFlagsWait */
#define RADIO_EVT_RX_DONE       (1UL << 0)
#define RADIO_EVT_TX_DONE       (1UL << 1)
#define RADIO_EVT_CRC_ERROR     (1UL << 2)
#define RADIO_EVT_HEADER_ERROR  (1UL << 3)
#define RADIO_EVT_TIMEOUT       (1UL << 4)
#define RADIO_EVT_CAD_CLEAR     (1UL << 5)
#define RADIO_EVT_CAD_BUSY      (1UL << 6)
#define RADIO_EVT_TX_PENDING    (1UL << 7)
#define RADIO_EVT_BEACON_WINDOW (1UL << 8)   /* run a beacon + listen window */
#define RADIO_EVT_CW_START      (1UL << 9)   /* start an unmodulated carrier */
#define RADIO_EVT_CW_STOP       (1UL << 10)  /* stop it, back to receive     */

typedef struct {
    uint8_t  buffer[LORA_MAX_PACKET_SIZE];
    uint8_t  length;
    int16_t  rssi;
    int8_t   snr;
    /* Tick at which this packet was queued for TX. Set by the radio layer on
     * enqueue (callers leave it alone); used to discard packets that sat in
     * the queue so long that sending them is pointless — see
     * LORA_TX_MAX_AGE_MS. Unused on the RX path. */
    uint32_t u32QueuedTick;
    /* Channel noise floor in dBm, sampled by the radio task on the last idle
     * pass before this packet arrived — i.e. with the channel quiet, which is
     * what makes it a noise floor rather than just another RSSI. Compare
     * against rssi for the link margin. RX path only, and only populated while
     * sampling is switched on (see LORARADIO_vSetNoiseFloorSampling);
     * LORA_NOISE_FLOOR_INVALID otherwise. */
    int16_t  i16NoiseFloor;
} LoraRadio_Packet_t;

/* No sample available: sampling is off, or the radio task has not yet reached
 * an idle pass since it was switched on. */
#define LORA_NOISE_FLOOR_INVALID   INT16_MIN

void     LORARADIO_vInit(void);
bool     LORARADIO_bRxPacket(LoraRadio_Packet_t *packet);
bool     LORARADIO_bTxPacket(LoraRadio_Packet_t *packet);

/* Same as LORARADIO_bTxPacket, but blocks the calling task (instead of
 * dropping the packet) when the TX queue is momentarily full, up to
 * timeoutMs. The queue only frees a slot once the radio task has actually
 * finished with the packet ahead of it (transmitted or dropped after
 * carrier-sense/back-off), so this lets a bulk sender (e.g. streaming the
 * ext-flash log over LoRa) pace itself off real radio progress instead of a
 * guessed fixed delay between sends. Not for latency-sensitive single
 * responses -- those should keep using the non-blocking LORARADIO_bTxPacket. */
bool     LORARADIO_bTxPacketWait(LoraRadio_Packet_t *packet, uint32_t timeoutMs);

void     LORARADIO_vRadioTask(void *arg);
/* This tag's 32-bit radio id, derived from the silicon: wafer number and lot
 * hash in the high half, the original 16-bit id in the low half. See the
 * comment above the definition in LoraRadio.c for the layout and why. Never 0
 * and never 0xFFFFFFFF. Fixed for the life of the die, so it is what binds a
 * serial number to a unit (Identity) and what the production station checks;
 * it is not what the unit is called on the air - see LORARADIO_u32GetDeviceId. */
uint32_t LORARADIO_u32GetRadioId(void);

/* The id this unit goes by on the air and on the server: its serial number
 * when it has one, its radio id otherwise. Every place that names this unit
 * to a peer, the fr9 or the backend uses this one. Never 0, never 0xFFFFFFFF,
 * never a high half of 0. */
uint32_t LORARADIO_u32GetDeviceId(void);

/* Hand in the serial number (Identity does, at boot and after kernel 'N'), or 0
 * for none. The caller only passes a serial that passed
 * IDENTITY_bSerialFormatOk, whose high half is never 0. */
void     LORARADIO_vSetDeviceId(uint32_t u32Serial);

/* The legacy 16-bit id, i.e. the low half of LORARADIO_u32GetDeviceId(). Only
 * for the places that are 16 bits on the air and must stay so for older peers:
 * the top half of mesh message ids and DReq ids, and the DReq sender id. Never
 * use it to decide whether a packet is addressed to this tag. */
uint16_t LORARADIO_u16GetShortId(void);

/* True when two ids can name the same tag: equal, or the same low half where
 * one side's high half is 0. A high half of 0 means the id came from (or was
 * relayed by) firmware that only knew the 16-bit id, so "same 16 bits" is the
 * most that can be said - exactly the match every tag made before the id was widened. */
bool     LORARADIO_bSameDevice(uint32_t u32A, uint32_t u32B);

/* LORARADIO_bSameDevice(u32Id, LORARADIO_u32GetDeviceId()). */
bool     LORARADIO_bIsOwnId(uint32_t u32Id);

/* Switch channel noise-floor sampling on or off. Off by default, and left off
 * in normal operation: when on, the radio task issues one extra SUBGRF RSSI
 * read on each idle pass of its 50 ms loop. Only the radio-test paths turn it
 * on, so production timing and SPI traffic are untouched until they do. */
void     LORARADIO_vSetNoiseFloorSampling(bool bEnable);

/* Latest noise-floor sample in dBm, LORA_NOISE_FLOOR_INVALID when sampling is
 * off or has not produced a reading yet. Needs the radio awake in RX: the
 * sample is taken on the radio task's idle passes. The production test uses it
 * as proof that the SUBGHZ SPI and the receiver front end work. */
int16_t  LORARADIO_i16GetNoiseFloor(void);

/* Packets currently sitting in the TX queue, waiting for the radio task to
 * even start on them. Read-only, non-blocking.
 *
 * NOT sufficient on its own to answer "is a previous TX still unresolved":
 * the radio task dequeues a packet BEFORE it carrier-senses and transmits it,
 * so this reads zero for the entire multi-second window a packet can spend in
 * LORARADIO_bCarrierSenseAndWait. Pair it with LORARADIO_bTxInProgress() for
 * that; see the caller in RadioTestMode.c for why it matters there —
 * LORA_TX_CARRIER_WAIT_MS happens to equal the radio-test beacon period, so a
 * naive "every 5 s" scheduler can otherwise queue a second beacon before the
 * radio task has finished trying (and possibly failing) to send the first. */
uint16_t LORARADIO_u16GetTxQueueDepth(void);

/* True from the moment the radio task pulls a packet off the TX queue until
 * it is done with it — sent, or dropped after carrier-sense failed. This is
 * the state LORARADIO_u16GetTxQueueDepth() cannot see; the two together are
 * "is anything of mine still outstanding on this radio". */
bool     LORARADIO_bTxInProgress(void);

void LORARADIO_vEventRxDone(void);
void LORARADIO_vEventTxDone(void);
void LORARADIO_vEventCrcError(void);
void LORARADIO_vEventHeaderError(void);
void LORARADIO_vEventTimeout(void);
void LORARADIO_vEventCADDetected(void);
void LORARADIO_vEventCADClear(void);

uint32_t LORARADIO_u32GetRandomNumber(uint32_t max_value);
bool     LORARADIO_bCarrierSense(void);
bool     LORARADIO_bCarrierSenseAndWait(uint32_t maxWaitMs);

/* Number of CAD attempts that timed out (no CAD result inside the 300 ms
 * window) since the last call; reading clears the tally. Reported once per
 * campaign in the mesh stats line rather than logged per occurrence, which
 * under congestion ran to hundreds of lines and buried everything else. */
uint16_t LORARADIO_u16GetAndClearCadTimeouts(void);

/* Packets discarded unsent since the last call — aged out of the TX queue or
 * dropped by LORARADIO_vFlushTxQueue(). Reading clears the tally. Reported
 * alongside the CAD count in the per-campaign mesh stats line. */
uint16_t LORARADIO_u16GetAndClearTxStaleDrops(void);

/* osKernelGetTickCount() at the moment the PA was last actually fired, or 0
 * if it has not transmitted since boot. Does NOT clear on read.
 *
 * Diagnostic: this is the only way to correlate a flash-read fault with the
 * TX that OTA_LORA_CHUNK_GAP_MS was measured against, because queue time and
 * PA time are decoupled by the mesh jitter (20-1500 ms) plus carrier sense
 * (up to LORA_TX_CARRIER_WAIT_MS). Compare against a read window with signed
 * tick arithmetic so wrap is handled. */
uint32_t LORARADIO_u32GetLastTxTick(void);

/* True only while the PA is keyed for a transmission (not during carrier
 * sense, not after TX done). Bench diagnostic for the flash stress mode
 * 'z otx', which uses it to sort each flash read into "during the PA burst"
 * or "after it". Volatile read, no locking, safe to poll. */
bool     LORARADIO_bPaActive(void);

/* True when no PA pulse is pending or recent: nothing queued, nothing already
 * dequeued and awaiting carrier sense, and at least u32SettleMs has passed
 * since the last transmission actually fired. With 0 it means "everything I
 * queued has gone out": FOTA_bSendChunk uses it that way to pace chunks, and
 * the flash stress mode 'z tx' to read straight after a TX.
 * Cheap: three reads of volatile state, no locking, safe to poll. */
bool     LORARADIO_bTxQuiet(uint32_t u32SettleMs);

/* Discard everything still queued for TX. Call when the work that queued it
 * is over (campaign end / before sleep): otherwise the radio task keeps
 * carrier-sensing its way through a stale backlog for minutes afterwards,
 * burning power and — because carrier sense runs the chip in CAD rather than
 * RX — staying deaf well into the next event it should have heard. */
void LORARADIO_vFlushTxQueue(void);

void LORARADIO_vEnterDeepSleep(void);
void LORARADIO_vWakeUp(void);

/* Hold the radio out of deep sleep, or release that hold.
 *
 * The chip has several owners on different tasks (DeviceDiscovery's campaign
 * tail, its sleep-mode entry, the LoRaWAN session), and each of them calls
 * LORARADIO_vEnterDeepSleep() when ITS work is done — which is not the same as
 * the radio being idle. A long-running user of the radio that outlives those
 * owners takes this for its duration; while it is held,
 * LORARADIO_vEnterDeepSleep() does nothing.
 *
 * This is the RADIO's power state, and is independent of
 * SYSTEM_vSleepLockAcquire(), which holds the MCU out of STOP2. A radio test
 * needs both: the sleep lock keeps the core running and the debug UART alive,
 * this keeps the transceiver able to answer a CAD. Not nested — a single
 * boolean, because there is exactly one such user. */
void LORARADIO_vSetKeepAwake(bool bEnable);

/* True while the chip is in deep sleep as far as this layer knows: set by
 * LORARADIO_vEnterDeepSleep, cleared by LORARADIO_vWakeUp (and by a beacon
 * window that ends with the radio kept awake, see below). */
bool LORARADIO_bIsAsleep(void);

/* ---- Beacon + listen window (kernel presence beacon) ----
 *
 * Ask the radio task to wake the SLEEPING chip, transmit pu8Frame (no carrier
 * sense, no log line), listen for u32ListenMs, and put the chip back to sleep.
 * Returns false, doing nothing, unless the radio is asleep, not held awake and
 * no other window is running - so it can never disturb an owner that has the
 * radio awake (a campaign, a kernel session, a LoRaWAN session). Non-blocking;
 * the window runs on the radio task and takes ~50-70 ms.
 *
 * A packet received in the window goes to the RX queue like any other. If
 * LORARADIO_bKeepAwakeAfterWindow() says it is one the receiver must act on
 * (a CONNECT for this tag), the chip is left awake in RX instead of being slept
 * - the kernel session that follows needs it, and is from then on its owner.
 *
 * LORARADIO_vWakeUp and LORARADIO_vEnterDeepSleep wait (bounded) for a window
 * in progress, so a scheduled wake that lands mid-window simply follows it. */
bool LORARADIO_bStartBeaconWindow(const uint8_t *pu8Frame, uint8_t u8Len,
                                  uint32_t u32ListenMs);

/* Hook, radio task: a packet just arrived in a beacon window. Return true to
 * keep the radio awake in RX afterwards. Weak default: false. FrKernel.c
 * overrides it to say yes to a CONNECT that opens a session. */
bool LORARADIO_bKeepAwakeAfterWindow(const LoraRadio_Packet_t *pRx);

/* Hook, radio task: a packet just arrived (normal RX). Fill pu8Reply with up
 * to LORA_FAST_REPLY_MAX_LEN bytes (no CRC, the radio adds it) and return true
 * to transmit it AT ONCE - before the packet is even queued, with no carrier
 * sense and a LORA_FAST_REPLY_PREAMBLE_LENGTH preamble - so it lands in the
 * sender's beacon listen window. Weak default: false. Runs on the radio task:
 * must not block. FrKernelConsole.c overrides it to answer a presence beacon
 * with a CONNECT. */
bool LORARADIO_bFastReply(const LoraRadio_Packet_t *pRx, uint8_t *pu8Reply,
                          uint8_t *pu8ReplyLen);

/* ---- Continuous wave (CW test, RadioTestMode) ----
 *
 * Start an unmodulated carrier on RF_FREQUENCY at TX_OUTPUT_POWER, or stop it
 * and return to receive. Both run on the radio task, the chip's one owner, so
 * no other task can issue a SUBGRF command into the carrier. While it is on,
 * the radio task ignores receive events and drops everything queued for TX -
 * a carrier interrupted by a stray packet would not be a CW test.
 *
 * Start refuses (false) while the chip is asleep: the caller must hold it
 * awake (LORARADIO_vSetKeepAwake) and have woken it first. Stop waits (bounded)
 * until the carrier is really off, so the caller may then release the radio.
 * No IRQ ends a carrier; only Stop (or a deep sleep) does. */
bool LORARADIO_bStartCw(void);
void LORARADIO_vStopCw(void);
bool LORARADIO_bCwActive(void);

#endif /* DEVICE_LORARADIO_LORARADIO_H_ */
