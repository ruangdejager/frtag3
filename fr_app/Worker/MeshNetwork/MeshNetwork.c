/*
 * MeshNetwork.c
 *
 * LoRa mesh network layer — discovery protocol, packet encoding/decoding,
 * neighbor table management and TX jitter queue.
 *
 * Uses CMSIS-RTOS v2 throughout:
 *   osMutex         — protects forward ring and neighbor table
 *   osMessageQueue  — TX jitter queue
 *   osTimer         — periodic beacon and primary-ACK timers
 *   osThreadNew     — parser and TX worker tasks
 *   osKernelGetTickCount instead of xTaskGetTickCount
 *   uint32_t instead of TickType_t (1 tick == 1 ms)
 *
 * The TimeSync handler notifies the DeviceDiscovery AppTask via
 * osThreadFlagsSet (DEVICE_DISCOVERY_NOTIFY_TIMESYNC).
 */

#include "MeshNetwork.h"
#include "LoraRadio.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"   /* configMINIMAL_STACK_SIZE */
#include "task.h"

#include <string.h>
#include <stdio.h>     /* snprintf, for the un-acked roster line */

#include "dbg_log.h"
#include "DeviceDiscovery.h"
#include "hal_rtc.h"
#include "hal_system.h"  /* system LED setting */
#include "Battery.h"
#include "flashLog.h"

#include "build_config.h"
#include "Fota.h"
#include "version_config.h"

#include "GPS.h"
#include "Movement.h"
#include "RadioTestMode.h"   /* RSSI test gates */
#include "FrKernel.h"        /* kernelV2 exclusivity gate */
#include "DiscoveryStore.h"  /* primary's union beyond the RAM table */

/* ---- DBeacon flags byte (byte 15) ---- */
#define MESH_BEACON_FLAG_STILL      0x01U   /* bit0: 1 = still, 0 = moving */
#define MESH_BEACON_FLAG_GPS_VALID  0x02U   /* bit1: 1 = lat/lon present   */
#define MESH_BEACON_FLAG_RSSI_SRC   0x04U   /* bit2: 1 = best-RSSI src id present */
#define MESH_BEACON_FLAG_ID_HI      0x08U   /* bit3: 1 = device id high half present */
#define MESH_BEACON_FLAG_MOVE_CNT   0x10U   /* bit4: 1 = daily move trigger count present */
#define MESH_BEACON_FLAG_RSSI_SRC_HI 0x20U  /* bit5: 1 = best-RSSI src id high half present */

/* DBeacon on-wire sizes.
 *
 * Layout:
 *   [0]       type
 *   [1..4]    DreqId
 *   [5..6]    BatMv
 *   [7]       HopCount
 *   [8..9]    Rssi
 *   [10..13]  BeaconMsgId
 *   [14]      dreqWaveDisc
 *   [15]      flags (STILL, GPS_VALID)
 *   [16]      u8FwPatch      (sender's VERSION_SW_PATCH — sent on every beacon)
 *   [17..20]  i32LatUDeg     (only if GPS_VALID)
 *   [21..24]  i32LonUDeg     (only if GPS_VALID)
 *   [17..18]  u16BestRssiSrcId  (only if RSSI_SRC and NOT GPS_VALID)
 *   [25..26]  u16BestRssiSrcId  (only if RSSI_SRC and GPS_VALID)
 *   [+0..+1]  u16DeviceIdHi     (only if ID_HI; straight after whatever of the
 *                                above is present, i.e. at 17, 19, 25 or 27)
 *   [+0..+1]  u16MoveCnt        (only if MOVE_CNT; straight after whatever of
 *                                the above is present — the originator's
 *                                high-activity trigger count since its local
 *                                midnight, MOVE_u16GetDailyTriggerCount)
 *   [+0..+1]  u16BestRssiSrcHi  (only if RSSI_SRC_HI, which is only set with
 *                                RSSI_SRC; straight after whatever of the
 *                                above is present)
 *
 * Longest frame: 17 + 8 GPS + 2 src + 2 id hi + 2 move count + 2 src hi
 * = 33 bytes.
 *
 * The src id is split the same way as the device id, for the same reason. It
 * was 16 bits when that was the whole id; since the device id became the
 * serial number, the low half alone no longer tells a primary from a tag (tag
 * 31000001 and primary 31F00001 are both 0001), so the high half rides at the
 * very end under its own flag and an older decoder ignores it. A src whose
 * high half never reached us (an older DReq sender or beacon forwarder) stays
 * 16 bits with a high half of 0, which is what it always was.
 *
 * A decoder that sees fewer than MESH_BEACON_LEN_BASE bytes (an older peer
 * that hasn't been updated yet) still parses cleanly — see the length-guarded
 * reads in MESHNETWORK_vHandleDBeacon.
 *
 * The src id is APPENDED after the GPS block rather than inserted at [17],
 * which is why its offset depends on GPS_VALID. Inserting it at [17] and
 * shifting lat/lon to [19..26] would be read by an un-updated peer at the old
 * fixed offsets — those are hardcoded literals in both encoder and decoder —
 * and yield a plausible but wrong position. A field that only ever lands past
 * everything an older decoder reads can be ignored by it instead.
 *
 * The device id high half follows the same rule, for the same reason. A beacon
 * never carried its sender's id as a field: the receiver took the top half of
 * BeaconMsgId, which is the 16-bit id. Widening the id to 32 bits (see
 * LORARADIO_u32GetDeviceId - the serial number once the unit has one, the
 * radio id until then) needs only the other 16 bits on the wire, so they
 * ride at the very end under their own flag. An older decoder ignores both the
 * flag bit and the two trailing bytes and keeps reading the 16-bit id, which is
 * still the low half of the 32-bit one. An older FORWARDER re-encodes from its
 * decoded struct and so drops them; the primary then knows only the 16 bits,
 * stores the id with a high half of 0, and NEIGHBOR_vAddOrUpdate and the
 * secondary's ack match treat that as "same tag" via LORARADIO_bSameDevice. */
#define MESH_BEACON_LEN_BASE        17U     /* through the FwPatch byte    */
#define MESH_BEACON_LEN_GPS         25U     /* with lat/lon appended       */
#define MESH_BEACON_LEN_BASE_SRC    19U     /* base + src id, no GPS       */
#define MESH_BEACON_LEN_GPS_SRC     27U     /* GPS + src id                */

/* DReq on-wire sizes.
 *
 * Layout:
 *   [0]      type
 *   [1..4]   DreqId          (origin primary's 16-bit id in the top half)
 *   [5]      SenderHopCount
 *   [6]      WaveCnt
 *   [7..8]   u16SenderId     (low half of this hop's own device id — see below)
 *   [9..10]  u16SenderIdHi   (high half of the same id)
 *
 * DreqId keeps the legacy 16-bit id (LORARADIO_u16GetShortId) in its top half:
 * it only names a campaign, every older peer reads it at a fixed offset, and
 * the one place that compares it with our own id is limited to primaries (see
 * MESHNETWORK_vHandleDReq), which never share a low half with each other.
 *
 * The sender id is the full 32-bit device id, split so that an older peer still
 * finds the 16 bits it always read at [7..8] and never looks past them. It has
 * to be full width: it ends up on the server as the RSSI source (beacon
 * RSSI_SRC, AT+BLOG), and since the device id became the serial number the low
 * half alone cannot tell primary N from tag N.
 *
 * The sender id is what makes a beacon's best-RSSI source reportable. DreqId
 * names the primary that STARTED the campaign, and every relay re-emits it
 * unchanged, so before this field a receiver could not tell which of its
 * neighbours had actually transmitted the frame it just heard — the strongest
 * DReq of a wave is very often a peer's relay, not the primary. Each hop now
 * stamps its own id here, so the field is per-hop by construction.
 *
 * Length-gated like every other field in this protocol: an older peer's 7-byte
 * DReq is still accepted (the floor is MESH_DREQ_LEN_BASE) and reports a sender
 * of 0 = unknown, and an older peer accepts a 9-byte DReq and ignores [7..8].
 * A 9-byte DReq (a sender on firmware before the high half) gives a sender id
 * with a high half of 0, i.e. "only the 16 bits are known". Every peer back to
 * frtag2 2.1.x only checks a minimum length, so the two extra bytes are safe. */
#define MESH_DREQ_LEN_BASE          7U
#define MESH_DREQ_LEN_SRC           9U
#define MESH_DREQ_LEN_SRC_HI        11U

/* Maximum age of a GPS fix that may be stamped into an originated beacon.
 * The GPS pre-trigger fires DEVICE_DISCOVERY_GPS_PRETRIGGER_S (180 s) before
 * each scheduled wake, so a fix taken during it is ~120-180 s old by the time
 * the beacon goes out. A fix older than 5 minutes therefore came from an
 * earlier cycle (the last pre-trigger failed) and is stale — drop it and send
 * the beacon with no GPS rather than a position that no longer reflects where
 * the animal is. */
#define MESH_GPS_FIX_MAX_AGE_S      300U

/* ---- TX queue item ----
 * Item buffer 64 (was 128): the largest mesh frame is a full D-Ack at
 * 10 + 12*4 = 58 B (beacon 31, DReq 9, TimeSync 11); FrKernel responses bypass
 * this queue entirely. 24 x 64 B saves ~1.5 KB of heap vs 128. */
#define MESH_TX_QUEUE_LEN        24
#define MESH_TX_MAX_PACKET_SIZE  64

/* ---- MeshTx task thread flags ----
 * The periodic beacon/ack software-timer callbacks run in the FreeRTOS Timer
 * Service ("Tmr Svc") task, which has only a small stack. Building a packet
 * there (struct + encode + verbose DBG_LOG -> vsnprintf/localtime/strftime,
 * which carry hundreds of bytes of library stack frames) overflows it. So the
 * callbacks do nothing but set one of these flags; the MeshTx task — which has
 * a full-size stack — does the actual construction and enqueue. */
#define MESH_TX_FLAG_QUEUE       0x0001U   /* an item was put on xMeshTxQueue   */
#define MESH_TX_FLAG_BEACON      0x0002U   /* build + enqueue this node's beacon*/
#define MESH_TX_FLAG_ACK         0x0004U   /* build + enqueue a primary D-Ack   */
#define MESH_TX_FLAG_ANY         (MESH_TX_FLAG_QUEUE | MESH_TX_FLAG_BEACON | \
                                  MESH_TX_FLAG_ACK)

typedef struct {
    uint8_t  u8Buf[MESH_TX_MAX_PACKET_SIZE];
    uint16_t u16Len;
    uint32_t u32ReadyTick;   /* transmit not before this tick */
} MeshTxItem_t;

/* ---- CMSIS-RTOS v2 objects ---- */
static osMessageQueueId_t xMeshTxQueue         = NULL;
static osThreadId_t       xMeshTxTaskHandle    = NULL;

/* True while the TX worker may be holding an item it has taken off
 * xMeshTxQueue but not yet handed to the radio - it sits out the item's TX
 * jitter (up to MESH_TX_JITTER_BUSY_MS) with the packet in a local, where
 * neither queue count can see it. Set BEFORE each dequeue attempt, so an item
 * is always either counted in the queue or covered by this flag. Read by
 * MESHNETWORK_bTxDrained. */
static volatile bool      bMeshTxHolding       = false;
static osThreadId_t       xParserTaskHandle    = NULL;
static osTimerId_t        xBeaconTimer         = NULL;
static osTimerId_t        xPrimaryAckTimer     = NULL;
static osMutexId_t        xForwardRingMutex    = NULL;
static osMutexId_t        xNeighborTableMutex  = NULL;
/* Guards the beacon/role scalar state (bNodeBeaconing, eNodeRole,
 * u32NodeBeaconDreqId, u8NodeHopCount, R2 beacon counters). Timer/flag calls
 * are always done OUTSIDE this lock (they take kernel locks of their own). */
static osMutexId_t        xRoleMutex           = NULL;

/* ---- Protocol state ---- */
static ForwardRing_t    tForwardRing;
static NeighborEntry_t  tNeighborTable[MESH_MAX_NEIGHBORS];
static uint16_t         u16NeighborCount      = 0;
/* Serialises everything that moves an entry between the RAM table and the
 * discovery store, and every DiscoveryStore call: the parser task's spills and
 * take-backs, and the AppTask's reset, final spill and upload reads. Never
 * taken inside xNeighborTableMutex. */
static osMutexId_t      xNeighborSpillMutex   = NULL;
/* Set by MESHNETWORK_vFinalizeDiscovered once the union has been written out
 * for the upload; cleared by MESHNETWORK_vClearDiscoveredNeighbors. */
static volatile bool    bUnionFrozen          = false;
/* Highest u8DreqWaveDiscovered of any tag in the union, RAM or store. Kept as
 * it goes because the store is not scanned for it. */
static uint8_t          u8MaxWaveDiscovered   = 0U;
/* Spilled tags that beaconed again and were taken back, this campaign. */
static uint16_t         u16StatTakenBack      = 0U;
static uint32_t         tLastBeaconHeardTick  = 0;

/* Size tripwires. NeighborEntry_t is also the discovery store's record body
 * (DiscoveryStore_Config.h checks that it fits); MeshDiscoveredNeighbor_t is
 * what the upload reads one at a time. Update the expected sizes only together
 * with the record layout and a measured .bss figure. */
_Static_assert(sizeof(NeighborEntry_t) == 28,
               "NeighborEntry_t changed size: check the discovery store record "
               "and the RAM budget.");
_Static_assert(sizeof(MeshDiscoveredNeighbor_t) == 28,
               "MeshDiscoveredNeighbor_t changed size.");
/* A full D-Ack must fit one TX queue item. 10 header bytes + 4 per id; the
 * queue silently refuses anything longer (see MESHNETWORK_bSendPacketDelayed),
 * which would make every ack of a full batch vanish with no distinguishable
 * error. */
_Static_assert(10 + 4 * MESH_MAX_ACK_IDS_PER_PACKET <= MESH_TX_MAX_PACKET_SIZE,
               "A full D-Ack no longer fits a mesh TX queue item.");
/* u8AckTries is two bits, and it is two bits because that is what was spare in
 * a byte NeighborEntry_t already had; widening it would grow both the table
 * and the discovery store record. */
_Static_assert(MESH_ACK_TRIES_MAX <= 3U,
               "MESH_ACK_TRIES_MAX does not fit NeighborEntry_t.u8AckTries.");
/* The whole point of folding ids to 16 bits was to double the slot count
 * WITHOUT spending RAM. If this ever grows, the trade has silently been lost
 * and the collision risk is being paid for nothing. */
_Static_assert(sizeof(ForwardRing_t) <= 100,
               "ForwardRing_t grew past the 96 B the 24-slot 32-bit ring used; "
               "the 16-bit fold exists to keep 48 slots at that size.");
/* u8Head/u8Count index the ring as uint8_t. */
_Static_assert(FORWARD_RING_SIZE <= 255,
               "FORWARD_RING_SIZE exceeds the uint8_t head/count indices.");

static bool       bNodeBeaconing      = false;
static uint32_t   u32NodeBeaconDreqId = 0;
static uint8_t    u8NodeHopCount      = 0;
static NodeRole_e eNodeRole           = NODE_ROLE_UNKNOWN;

/* Beacons already sent in the CURRENT beaconing episode - the n of
 * MESH_BEACON_BASE_MS's interval(n). Guarded by xRoleMutex together with the
 * scalars above, and zeroed by every start and every stop, so the invariant
 * "not beaconing implies n == 0" holds unconditionally and no path can arm the
 * timer with a stale backed-off period. Saturates rather than wrapping: at
 * MESH_BEACON_MAX_MS the interval stops growing anyway, so the count past that
 * point carries no information and a wrap to 0 would silently restore the fast
 * cadence to a node that has been beaconing unheard for minutes. */
static uint8_t    u8NodeBeaconSeq     = 0;

/* Survives the stop that bStopBeaconingLocked performs (which zeroes
 * u32NodeBeaconDreqId), so after we stop we still know which primary we were
 * talking to — needed to match a D-Ack that arrives after the campaign window
 * already closed this node's beaconing. */
static uint32_t   u32LastBeaconDreqId    = 0;

/* True once a D-Ack for this campaign has been matched. Suppresses the
 * per-wave re-arm: being acked means the primary has us, so further beacons
 * would be pure wasted air time. Cleared per campaign in vResetNodeRole. */
static bool       bNodeAckedThisCampaign = false;

/* Multi-primary: "first TimeSync per wake" gate (secondaries only).
 * Reset by DeviceDiscovery at the start of each wake cycle. */
static bool       bTimeSyncAcceptedThisWake = false;

/* I2: TimeSync dedup. Previously the raw UTC timestamp was inserted into the
 * shared forward ring alongside msg-ids of the form (deviceId16<<16)|ctr —
 * epoch seconds numerically collide with msg-ids from device ids in the
 * 0x69xx range (2026+), silently dropping that node's packets as "seen".
 * Track TimeSync separately: only a strictly newer UTC propagates, which also
 * drops late echoes of older TimeSyncs. */
static uint32_t   u32LastTimeSyncUtc  = 0;
static bool       bTimeSyncUtcValid   = false;

/* ---- Wakeup interval ---- */
static WakeupInterval tCurrentWakeupInterval = WAKEUP_INTERVAL_15_MIN;
static const uint8_t u8CurrentWakeupIntervalMin[] = {
    [WAKEUP_INTERVAL_15_MIN]  = 15,
    [WAKEUP_INTERVAL_30_MIN]  = 30,
    [WAKEUP_INTERVAL_60_MIN]  = 60,
    [WAKEUP_INTERVAL_120_MIN] = 120,
    [WAKEUP_INTERVAL_240_MIN] = 240
};

/* ---- Discovery mode + GPS-enable state ----
 * Safe cold-boot defaults: full mesh campaign and GPS active — matches
 * behaviour before the mode setting existed. Overwritten by the first
 * incoming TimeSync (secondary) or the first AT+SETREQ response (primary). */
static DiscoveryMode_e eCurrentDiscoveryMode = DISCOVERY_MODE_ADVANCED;
static bool            bCurrentGpsEnabled    = true;

static const char * const MeshPktTypeStr[] = {
    [MeshPktType_Reserved]   = "Reserved",
    [MeshPktType_DReq]       = "DReq",
    [MeshPktType_DBeacon]    = "DBeacon",
    [MeshPktType_DAck]       = "DAck",
    [MeshPktType_TimeSync]   = "TimeSync",
    [MeshPktType_FrKernel]   = "FrKernel",
    [MeshPktType_OtaPrep]    = "OtaPrep",
    [MeshPktType_OtaPrepAck] = "OtaPrepAck",
    [MeshPktType_OtaChunk]   = "OtaChunk",
    [MeshPktType_OtaPoll]    = "OtaPoll",
    [MeshPktType_OtaReport]  = "OtaReport",
};

/* ---- Misc state ---- */
static uint16_t u16MsgCounter        = 0;
static uint8_t  u8PrimaryDreqWaveCnt = 0;

/* RSSI of the ONE DReq that actually triggered this node's current beaconing
 * episode - the direct hearing, re-arm, or re-anchor that called
 * MESHNETWORK_vStartBeaconing - together with the device id of whoever sent
 * that specific frame, packed in ONE 32-bit word: [31:16] = sender id,
 * [15:0] = RSSI as int16.
 *
 * This used to track the BEST (strongest) RSSI seen across the whole episode,
 * updated every time a stronger copy of the wave's DReq arrived. That made the
 * reported "good path" drift as the episode went on and is also the wrong
 * question for what this field is FOR - MESHNETWORK_bStartDiscoveryRound.c's
 * primary reads it to tell operators which of ITS relays actually reached a
 * given tag, and the answer to that is the one reception that made the tag
 * answer, not whichever later reception happened to be loudest. So the value
 * is now LATCHED: set once by the trigger, and frozen - see bBestDreqLatched -
 * until the episode ends (acked, campaign end) or is re-triggered (re-arm,
 * re-anchor onto a newer dreq from the same primary), each of which is itself
 * a fresh "first hearing" and gets its own latch.
 *
 * Packed rather than kept as two statics because the pair is written from the
 * parser task (every DReq received) and read from the MeshTx task (when a
 * beacon is built), with no lock on either side — the surrounding role scalars
 * take xRoleMutex, but this sits on the DReq hot path and always has. As two
 * separate variables a beacon built between the two stores would report the
 * RSSI of one sender beside the id of another, which is worse than useless: it
 * names the wrong neighbour as the good path. A naturally-aligned 32-bit access
 * is single-copy atomic on Cortex-M, so packing removes the tear outright
 * instead of papering over it with a mutex.
 *
 * Always go through BEST_* below; nothing should touch the raw word or the
 * latch directly. */
#define BEST_DREQ_RSSI_NONE   (-256)
static volatile uint32_t u32BestDreqPacked =
    ((uint32_t)0U << 16) | (uint32_t)(uint16_t)(int16_t)BEST_DREQ_RSSI_NONE;
/* The src id's high half. The id outgrew the packed word when it became the
 * full 32-bit device id, so the pair is no longer one single-copy-atomic
 * access: BEST_* now take a critical section around the two words instead.
 * Both sides are a handful of instructions, so this costs nothing measurable
 * on the DReq hot path, and the tear the packing was there to prevent stays
 * impossible. */
static volatile uint16_t u16BestDreqSrcHi = 0U;

/* True once u32BestDreqPacked holds this episode's triggering reception.
 * BEST_vSet() is the trigger call — it always latches, unconditionally, so
 * a re-arm or re-anchor can always overwrite an older episode's value even
 * though it never explicitly unlatches first. BEST_vTryLatchFirst() is for
 * the two sites that are NOT themselves a trigger (a wave-1 relay heard before
 * this node has beaconed at all this campaign, and a duplicate/relayed copy of
 * the SAME dreq heard again while already beaconing) — both must have no
 * effect once the real trigger has already latched a value. Same volatile-bool
 * reasoning as bCampaignHeard: written on the parser task, read on the MeshTx
 * task, and a one-pass-late read costs at most one stale beacon. */
static volatile bool bBestDreqLatched = false;

/* Both halves from ONE read — the whole reason the pair is packed. Never fetch
 * the RSSI and the id in two separate accesses. */
static void BEST_vGet(int16_t *pi16Rssi, uint32_t *pu32SrcId)
{
    taskENTER_CRITICAL();
    uint32_t u32P  = u32BestDreqPacked;
    uint16_t u16Hi = u16BestDreqSrcHi;
    taskEXIT_CRITICAL();
    *pi16Rssi  = (int16_t)(uint16_t)(u32P & 0xFFFFU);
    *pu32SrcId = ((uint32_t)u16Hi << 16) | (u32P >> 16);
}
/* The authoritative "this is the trigger" call. Always overwrites and always
 * latches - see the comment on bBestDreqLatched above for why that is safe
 * even across a re-arm/re-anchor that skips an explicit unlatch. */
static void BEST_vSet(int16_t i16Rssi, uint32_t u32SrcId)
{
    taskENTER_CRITICAL();
    u32BestDreqPacked = ((u32SrcId & 0xFFFFU) << 16) |
                        (uint32_t)(uint16_t)i16Rssi;
    u16BestDreqSrcHi  = (uint16_t)(u32SrcId >> 16);
    taskEXIT_CRITICAL();
    bBestDreqLatched  = true;
}
/* For the two non-trigger sites: record ONLY if nothing has latched yet this
 * episode, so the first reception standing wins and nothing after it can move
 * the value. */
static void BEST_vTryLatchFirst(int16_t i16Rssi, uint32_t u32SrcId)
{
    if (!bBestDreqLatched) BEST_vSet(i16Rssi, u32SrcId);
}
static void BEST_vReset(void)
{
    taskENTER_CRITICAL();
    u32BestDreqPacked = ((uint32_t)0U << 16) |
                        (uint32_t)(uint16_t)(int16_t)BEST_DREQ_RSSI_NONE;
    u16BestDreqSrcHi  = 0U;
    taskEXIT_CRITICAL();
    bBestDreqLatched  = false;
}

/* Campaign-level traffic counters — a one-line DBG_LOG summary in place of
 * a DBG_LOG per packet. Reset at MESHNETWORK_vResetDreqWaveCnt() (already
 * called at every campaign start); read/logged via
 * MESHNETWORK_vLogCampaignStats() at campaign end. */
static uint16_t u16StatDReqHeard;
static uint16_t u16StatBeaconsHeard;
static uint16_t u16StatAcksHeard;
static uint16_t u16StatMsgsForwarded;

/* Field-test only - see ENABLE_MESH_DIAG_COUNTERS. DIAG_INC(Foo) touches u16DiagFoo,
 * and expands to nothing when the flag is off, so the names are never
 * referenced and cost neither RAM nor flash in a production build. */
#ifdef ENABLE_MESH_DIAG_COUNTERS
static uint16_t u16DiagFwdBeacon;
static uint16_t u16DiagFwdDreq;
static uint16_t u16DiagFwdAck;
static uint16_t u16DiagFwdTs;
static uint16_t u16DiagDedupeHit;
static uint16_t u16DiagBpSkipBeacon;
/* Empty D-Acks aired purely to hold a 2.1.3 secondary awake - see
 * MESH_KEEPALIVE_QUIET_MS. Diag-only deliberately: it measures how much quiet
 * a campaign actually contains, which is the number that says whether the
 * compat keep-alive can be dropped again, and it has no business in a
 * production line that will outlive the mixed fleet. */
static uint16_t u16DiagKeepAlive;
#define DIAG_INC(c) do { if (u16Diag##c < UINT16_MAX) u16Diag##c++; } while (0)
#define DIAG_RESET()                                                           do { u16DiagFwdBeacon = 0U; u16DiagFwdDreq = 0U; u16DiagFwdAck = 0U;            u16DiagFwdTs = 0U; u16DiagDedupeHit = 0U;                                  u16DiagBpSkipBeacon = 0U; u16DiagKeepAlive = 0U; } while (0)
#else
#define DIAG_INC(c)  do { } while (0)
#define DIAG_RESET() do { } while (0)
#endif

/* Mesh-layer packets that never made it onto the air: dropped because the
 * mesh TX queue was full, or discarded by MESHNETWORK_vFlushTxQueue(). Summed
 * with the radio layer's own tally into the campaign stats "txDrop" figure.
 * Back-pressure skips are deliberately NOT counted here — refusing to queue a
 * relay is the mechanism that PREVENTS these drops, so folding it in would
 * make the number climb precisely when things are working. */
static uint16_t u16StatTxDropped;

/* Tick of the most recent received discovery packet (any type).
 * Updated in every handler so DeviceDiscovery can detect mesh activity
 * without needing to track individual packet-type ticks. */
static uint32_t u32LastDiscoveryPktTick = 0;

/* Set the moment any DReq is heard this campaign — see
 * MESHNETWORK_bCampaignHeard() in the header for what it is for. Written from
 * the parser task, read from the AppTask; a bool write is atomic on this core
 * and a one-pass-late read only costs one more 250 ms poll. */
static volatile bool bCampaignHeard = false;

/* Open from the start of this node's wake to the end of its campaign - see
 * MESHNETWORK_vSetCampaignOpen(). Same single-writer/atomic-bool reasoning as
 * bCampaignHeard. u32CampaignClosedTick and bLateDreqLogged only exist for
 * the one log line a DReq arriving after close earns. */
static volatile bool bCampaignOpen         = false;
static uint32_t      u32CampaignClosedTick = 0U;
static bool          bLateDreqLogged       = false;

/* The primary ends a wave after MESH_DISCOVERY_IDLE_MS of beacon silence, and
 * every beacon is queued with up to MESH_TX_JITTER_MAX_MS of TX jitter. If the
 * idle ever drops to or below the jitter, a lone node in a sparse outer ring
 * could still be holding its jittered beacon when its wave is declared over —
 * losing exactly the deep tags this change exists to catch. */
#if (MESH_DISCOVERY_IDLE_MS <= MESH_TX_JITTER_MAX_MS)
#  error "MESH_DISCOVERY_IDLE_MS must exceed MESH_TX_JITTER_MAX_MS"
#endif

/* The SHORTEST beacon interval is the binding one for "a queued packet must
 * not slip past the next beacon": both the jitter window and the second-copy
 * DReq delay hold up whatever is behind them in the TX queue, and the beacon
 * behind them is the next one due. Both invariants used to be stated against a
 * single MESH_BEACON_INTERVAL_MS in comments only; with a backing-off cadence
 * they are stated against the base and actually enforced. */
#if (MESH_BEACON_BASE_MS <= MESH_TX_JITTER_MAX_MS)
#  error "MESH_BEACON_BASE_MS must exceed MESH_TX_JITTER_MAX_MS"
#endif
/* The jitter window is now dynamic, so both invariants have to hold against the
 * BUSY ceiling, not the quiet-channel value - that is the whole constraint that
 * picked 4000. Without these two, widening the window would silently let a
 * queued beacon slip past its next interval, or let a jittered beacon read as
 * wave silence. */
#if (MESH_BEACON_BASE_MS <= MESH_TX_JITTER_BUSY_MS)
#  error "MESH_BEACON_BASE_MS must exceed MESH_TX_JITTER_BUSY_MS"
#endif
#if (MESH_DISCOVERY_IDLE_MS <= MESH_TX_JITTER_BUSY_MS)
#  error "MESH_DISCOVERY_IDLE_MS must exceed MESH_TX_JITTER_BUSY_MS"
#endif
#if (MESH_TX_JITTER_BUSY_MS < MESH_TX_JITTER_MAX_MS)
#  error "MESH_TX_JITTER_BUSY_MS must be >= MESH_TX_JITTER_MAX_MS"
#endif
#if (MESH_BEACON_BASE_MS <= MESH_DREQ_FWD2_DELAY_MAX_MS)
#  error "MESH_BEACON_BASE_MS must exceed MESH_DREQ_FWD2_DELAY_MAX_MS"
#endif
/* An ack hold longer than the first beacon interval would provoke the extra
 * beacon the longer hold is supposed to be free of. */
#if (MESH_PRIMARY_ACK_INTERVAL_MS > MESH_BEACON_BASE_MS)
#  error "MESH_PRIMARY_ACK_INTERVAL_MS must not exceed MESH_BEACON_BASE_MS"
#endif
#if (MESH_BEACON_MAX_MS < MESH_BEACON_BASE_MS)
#  error "MESH_BEACON_MAX_MS must be >= MESH_BEACON_BASE_MS"
#endif
/* A wave may not end before its floor, and the un-acked hold that can outlast
 * that floor must itself be time-boxed. The floor is scaled by herd depth at
 * run time, so it is the CAP on that scaling that has to leave room for the
 * idle tail underneath the hold - otherwise the hold would expire before the
 * floor and quiet conditions it qualifies could even be evaluated, and the
 * un-acked gate would silently hold nothing. */
#if (MESH_DISCOVERY_UNACKED_HOLD_MS <= MESH_DISCOVERY_MIN_WAVE_MS)
#  error "MESH_DISCOVERY_UNACKED_HOLD_MS must exceed MESH_DISCOVERY_MIN_WAVE_MS"
#endif
#if (MESH_DISCOVERY_MIN_WAVE_CAP_MS < MESH_DISCOVERY_MIN_WAVE_MS)
#  error "MESH_DISCOVERY_MIN_WAVE_CAP_MS must be >= MESH_DISCOVERY_MIN_WAVE_MS"
#endif
#if ((MESH_DISCOVERY_MIN_WAVE_CAP_MS + MESH_DISCOVERY_IDLE_MS) > MESH_DISCOVERY_UNACKED_HOLD_MS)
#  error "Scaled wave floor + idle tail must fit inside MESH_DISCOVERY_UNACKED_HOLD_MS"
#endif
/* The compat keep-alive rides the primary ack tick, so the WORST gap it can
 * leave is one quiet threshold plus one whole tick - and that sum is what has
 * to stay under the silence window a 2.1.3 secondary ends its wake on. That
 * window is the FIELD units' 10 s, pinned here as MESH_LEGACY_SECONDARY_
 * SILENCE_MS. It used to be checked against this release's own
 * APP_SECONDARY_SILENCE_MS, which was also 10 s until it went to 20 s; the
 * 2.1.3 units in the field still end on 10 s. See MESH_KEEPALIVE_QUIET_MS. */
#define MESH_LEGACY_SECONDARY_SILENCE_MS   (10U * 1000U)
#if ((MESH_KEEPALIVE_QUIET_MS + MESH_PRIMARY_ACK_INTERVAL_MS) >= MESH_LEGACY_SECONDARY_SILENCE_MS)
#  error "Keep-alive quiet + one ack tick must stay under a 2.1.3 secondary's 10 s silence window"
#endif

/* ---- Forward declarations ---- */
static void MESHNETWORK_vTxTask(void *pvParameters);
static bool MESHNETWORK_bSendPacket(const uint8_t *pBuf, size_t u32Len);
static bool MESHNETWORK_bSendPacketDelayed(const uint8_t *pBuf, size_t u32Len,
                                           uint32_t u32DelayMs);
static void MESHNETWORK_vStartBeaconing(uint32_t u32DreqId, uint8_t u8HopCount);
static NodeRole_e MESHNETWORK_eGetRole(void);
static bool MESHNETWORK_bStopBeaconingLocked(uint32_t u32DreqId);
static void MESHNETWORK_vStopBeaconingByOrigin(uint32_t u32DreqId);

/* --------------------------------------------------------------------------
 * Endian helpers (on-wire big-endian)
 * -------------------------------------------------------------------------- */
static void write_u32_be(uint8_t *p, uint32_t v)
{
    p[0] = (v >> 24) & 0xFF; p[1] = (v >> 16) & 0xFF;
    p[2] = (v >>  8) & 0xFF; p[3] = v & 0xFF;
}
static uint32_t read_u32_be(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] <<  8) | (uint32_t)p[3];
}
static void write_u16_be(uint8_t *p, uint16_t v)
    { p[0] = (v >> 8) & 0xFF; p[1] = v & 0xFF; }
static uint16_t read_u16_be(const uint8_t *p)
    { return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]); }
static void write_s16_be(uint8_t *p, int16_t v)
    { p[0] = (uint8_t)((v >> 8) & 0xFF); p[1] = (uint8_t)(v & 0xFF); }
static int16_t read_s16_be(const uint8_t *p)
    { return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]); }

/* --------------------------------------------------------------------------
 * Forward ring
 * -------------------------------------------------------------------------- */
/* Both sides fold through MESH_FP_FOLD, so a false positive is possible and a
 * false negative is not: an id that was stored always matches itself. See
 * FORWARD_RING_SIZE for the collision budget and why it is affordable. */
static bool FORWARD_bHasSeen(uint32_t u32MsgId)
{
    bool     bFound = false;
    uint16_t u16Fp  = MESH_FP_FOLD(u32MsgId);
    if (osMutexAcquire(xForwardRingMutex, 100) == osOK)
    {
        for (uint8_t i = 0; i < tForwardRing.u8Count; i++)
        {
            uint8_t idx = (uint8_t)((tForwardRing.u8Head + FORWARD_RING_SIZE -
                           tForwardRing.u8Count + i) % FORWARD_RING_SIZE);
            if (tForwardRing.u16Ring[idx] == u16Fp) { bFound = true; break; }
        }
        osMutexRelease(xForwardRingMutex);
    }
    return bFound;
}
static void FORWARD_vAdd(uint32_t u32MsgId)
{
    if (osMutexAcquire(xForwardRingMutex, 100) == osOK)
    {
        tForwardRing.u16Ring[tForwardRing.u8Head] = MESH_FP_FOLD(u32MsgId);
        tForwardRing.u8Head = (uint8_t)((tForwardRing.u8Head + 1) % FORWARD_RING_SIZE);
        if (tForwardRing.u8Count < FORWARD_RING_SIZE) tForwardRing.u8Count++;
        osMutexRelease(xForwardRingMutex);
    }
}

/* --------------------------------------------------------------------------
 * DReq dedup — separate from the forward ring on purpose, see
 * MESH_DREQ_DEDUPE_SIZE. Shares xForwardRingMutex (same access pattern, never
 * nested, and a second mutex would buy nothing).
 * -------------------------------------------------------------------------- */
static uint32_t au32DreqSeen[MESH_DREQ_DEDUPE_SIZE];
static uint8_t  u8DreqSeenHead;
static uint8_t  u8DreqSeenCount;

/* How many times each slot's id has been forwarded, 2 bits per slot, indexed by
 * the same ring index as au32DreqSeen. A packed word rather than the obvious
 * uint8_t[MESH_DREQ_DEDUPE_SIZE] or an array-of-struct: .bss on this part has
 * 8 bytes spare in the whole image, a {uint32_t; uint8_t;} entry would be 8 B
 * after padding (+32 B here), and a parallel byte array is +8 B. Two bits hold
 * 0..3 where the cap is 2, and 2 x 8 slots is exactly one uint16_t which lands
 * in padding that already existed between these statics. */
static uint16_t u16DreqFwdCnt;

_Static_assert(MESH_DREQ_DEDUPE_SIZE * 2U <= 16U,
               "u16DreqFwdCnt holds 2 bits per dedupe slot — widen it or shrink "
               "MESH_DREQ_DEDUPE_SIZE");
_Static_assert(MESH_DREQ_MAX_FORWARDS <= 3U,
               "a 2-bit per-slot counter cannot represent this many forwards");

/* Claim the right to forward u32DreqId once, and record it. Returns true if
 * this node may transmit a relay now, false once MESH_DREQ_MAX_FORWARDS copies
 * of that id have already gone out. *pu8Ordinal receives which forward this is
 * (1-based) so the caller can space the second copy away from the first.
 *
 * Check and record happen under ONE mutex acquisition. The old
 * DREQ_bHasSeen()/DREQ_vAdd() pair took the lock twice with the encode step in
 * between, so two receptions of the same id could both pass the test and both
 * forward — which is how a "forward once" store could already emit two. Now the
 * count is the only thing that decides, and it is incremented before the lock
 * is dropped.
 *
 * A mutex timeout returns false (do not forward). The old code's timeout
 * defaulted the other way, toward re-forwarding; under the contention that
 * causes a timeout in the first place, adding more relay traffic is the wrong
 * bias. */
static bool DREQ_bClaimForward(uint32_t u32DreqId, uint8_t *pu8Ordinal)
{
    bool bAllowed = false;

    if (osMutexAcquire(xForwardRingMutex, 100) != osOK) return false;

    for (uint8_t i = 0; i < u8DreqSeenCount; i++)
    {
        uint8_t idx = (uint8_t)((u8DreqSeenHead + MESH_DREQ_DEDUPE_SIZE -
                                 u8DreqSeenCount + i) % MESH_DREQ_DEDUPE_SIZE);
        if (au32DreqSeen[idx] != u32DreqId) continue;

        uint8_t u8Done = (uint8_t)((u16DreqFwdCnt >> (idx * 2U)) & 0x3U);
        if (u8Done < MESH_DREQ_MAX_FORWARDS)
        {
            u8Done++;
            u16DreqFwdCnt = (uint16_t)((u16DreqFwdCnt & ~(0x3U << (idx * 2U))) |
                                       ((uint32_t)u8Done << (idx * 2U)));
            *pu8Ordinal = u8Done;
            bAllowed    = true;
        }
        osMutexRelease(xForwardRingMutex);
        return bAllowed;
    }

    /* Not in the store — take a slot, evicting the oldest id if full. The
     * incoming slot's count must be SET to 1, not incremented: it may still
     * carry the evicted id's count. */
    uint8_t idx = u8DreqSeenHead;
    au32DreqSeen[idx] = u32DreqId;
    u16DreqFwdCnt = (uint16_t)((u16DreqFwdCnt & ~(0x3U << (idx * 2U))) |
                               ((uint32_t)1U << (idx * 2U)));
    u8DreqSeenHead = (uint8_t)((idx + 1U) % MESH_DREQ_DEDUPE_SIZE);
    if (u8DreqSeenCount < MESH_DREQ_DEDUPE_SIZE) u8DreqSeenCount++;

    osMutexRelease(xForwardRingMutex);
    *pu8Ordinal = 1U;
    return true;
}


/* --------------------------------------------------------------------------
 * Neighbor table
 * -------------------------------------------------------------------------- */
/* What a beacon says about a tag it already has an entry for. Same-tag
 * matching is the caller's job (LORARADIO_bSameDevice).
 *
 * Takes the decoded beacon rather than a field-per-parameter list: at eleven
 * scalars the old signature was one positional mistake away from silently
 * swapping two same-typed fields. */
static void NEIGHBOR_vApplyBeacon(NeighborEntry_t *ptE, const MeshPktDBeacon_t *ptBeacon)
{
    /* Learn the high half the first time the full id is heard. */
    if ((ptE->u32DeviceId >> 16) == 0U)
        ptE->u32DeviceId = ptBeacon->u32DeviceId;
    ptE->u8HopCount       = ptBeacon->u8HopCount;
    ptE->u16BatMv         = ptBeacon->u16BatMv;
    ptE->i16Rssi          = ptBeacon->i16Rssi;
    /* Src id moves with i16Rssi and only with it: the two are one reading
     * ("this much signal, from that node"), so keeping a previous beacon's id
     * beside a new RSSI would credit the wrong neighbour. A beacon that reports
     * no id clears it rather than leaving a stale one attached to the fresh
     * RSSI. */
    ptE->u32BestRssiSrcId = ptBeacon->u32BestRssiSrcId;
    /* R7: keep the FIRST wave that discovered this node — it marks the
     * earliest (typically closest) contact; do not overwrite with later waves.
     * (dreqWaveDisc unused in the update path.) */
    ptE->u8MoveState      = ptBeacon->u8MoveState;
    ptE->u8FwPatch        = ptBeacon->u8FwPatch;
    /* Keep the last reported count if this copy arrived through an older
     * forwarder that dropped the field. */
    if (ptBeacon->bMoveCntValid)
        ptE->u16MoveCnt   = ptBeacon->u16MoveCnt;
    /* Keep the last known fix if this beacon carries none. */
    if (ptBeacon->bGpsValid)
    {
        ptE->bGpsValid  = true;
        ptE->i32LatUDeg = ptBeacon->i32LatUDeg;
        ptE->i32LonUDeg = ptBeacon->i32LonUDeg;
    }
    /* Beaconing again means it did not hear its ack: list it again. */
    ptE->bAcked = false;
}

static void NEIGHBOR_vInitFromBeacon(NeighborEntry_t *ptE, const MeshPktDBeacon_t *ptBeacon)
{
    memset(ptE, 0, sizeof(*ptE));
    ptE->u32DeviceId          = ptBeacon->u32DeviceId;
    ptE->u8HopCount           = ptBeacon->u8HopCount;
    ptE->u16BatMv             = ptBeacon->u16BatMv;
    ptE->i16Rssi              = ptBeacon->i16Rssi;
    ptE->u32BestRssiSrcId     = ptBeacon->u32BestRssiSrcId;
    ptE->u8DreqWaveDiscovered = ptBeacon->dreqWaveDisc;
    ptE->u8MoveState          = ptBeacon->u8MoveState;
    ptE->u8FwPatch            = ptBeacon->u8FwPatch;
    ptE->u16MoveCnt           = ptBeacon->bMoveCntValid ? ptBeacon->u16MoveCnt : 0U;
    ptE->bGpsValid            = ptBeacon->bGpsValid;
    ptE->i32LatUDeg           = ptBeacon->i32LatUDeg;
    ptE->i32LonUDeg           = ptBeacon->i32LonUDeg;
    ptE->bAcked               = false;
    ptE->u8AckTries           = 0U;
}

/* Move entries from the RAM table to the discovery store: every acked one,
 * or with bAll every one. Caller holds xNeighborSpillMutex.
 *
 * "Acked" is bAcked: listed in a D-Ack that was queued since the tag's last
 * beacon. That is all the table is for once it is true - the ack builder only
 * lists un-acked rows - so the slot is better spent on a tag still waiting
 * for its ack. An un-acked row never leaves mid-campaign: the ack builder
 * lists only what is in RAM, so moving it out would stop it ever being acked.
 * A tag that did not hear its ack beacons again and is taken back
 * (NEIGHBOR_vAddOrUpdate), un-acked, and listed in the next D-Ack. Each such
 * round trip spends one store record (the old one leaves the live set but
 * its slot is not reused), which is what DISCSTORE_CAPACITY is sized for.
 *
 * One entry at a time, with the table lock held only to copy it out and,
 * once the flash holds it, to drop it - never across the flash I/O, which
 * would hold up the MeshTx task's ack builder for the length of an erase and
 * a page program per entry. Nothing else can move the entry in between:
 * entries only enter or leave the table under the spill mutex, which the
 * caller holds, and the ack builder only flips flags. If the store refuses an
 * entry it stays in RAM and the pass stops - a tag is never dropped by a
 * failed spill, the table just stops shrinking. */
static void NEIGHBOR_vSpill(bool bAll)
{
    for (;;)
    {
        NeighborEntry_t tCopy;
        int32_t i32Idx = -1;

        if (osMutexAcquire(xNeighborTableMutex, 100) != osOK) return;
        for (uint16_t i = 0; i < u16NeighborCount; i++)
        {
            if (bAll || tNeighborTable[i].bAcked)
            {
                tCopy  = tNeighborTable[i];
                i32Idx = (int32_t)i;
                break;
            }
        }
        osMutexRelease(xNeighborTableMutex);

        if (i32Idx < 0) return;
        if (!DISCSTORE_bAppend(&tCopy)) return;

        /* Wait as long as it takes: the record is in the store now, and giving
         * up here would leave the tag in the union twice. Every other holder
         * of the table lock keeps it for a few instructions. */
        (void)osMutexAcquire(xNeighborTableMutex, osWaitForever);
        if (((uint16_t)i32Idx < u16NeighborCount) &&
            (tNeighborTable[i32Idx].u32DeviceId == tCopy.u32DeviceId))
        {
            /* Order carries no meaning: the ack builder takes the first
             * un-acked ids it finds, the upload reads the store. */
            u16NeighborCount--;
            tNeighborTable[i32Idx] = tNeighborTable[u16NeighborCount];
            memset(&tNeighborTable[u16NeighborCount], 0, sizeof(NeighborEntry_t));
        }
        osMutexRelease(xNeighborTableMutex);
    }
}

/* Record a beacon in the union.
 *
 * The RAM table holds MESH_MAX_NEIGHBORS tags; the union lives in RAM plus
 * the discovery store (DiscoveryStore.h). A tag already in RAM is updated in
 * place, exactly as before. Acked rows normally leave the table within one
 * AppTask poll of their D-Ack (MESHNETWORK_vSpillAckedNeighbors). A tag that
 * is not in RAM:
 *   1. If the table is full, any acked rows the poll has not moved yet go to
 *      the store first, which frees their slots.
 *   2. If the store holds the tag (it was acked, moved, and has now beaconed
 *      again because it never heard the ack), its record is taken back -
 *      first wave, last fix and full id included - and updated from this
 *      beacon, so the union never counts it twice.
 *   3. Otherwise it is a new tag.
 * Only a table full of tags that are all still waiting for their ack drops
 * the beacon, and then only for now: the tag beacons until it is acked, so it
 * gets in as soon as the next D-Ack frees a slot.
 *
 * Primary only, parser task only. */
static void NEIGHBOR_vAddOrUpdate(const MeshPktDBeacon_t *ptBeacon)
{
    bool bTableFullDrop = false;

    /* Once the union is written out for the upload, late beacons leave it
     * alone - in RAM as much as in the store. */
    if (bUnionFrozen) return;

    /* 1. In RAM: update, no flash. */
    if (osMutexAcquire(xNeighborTableMutex, 100) != osOK) return;
    for (uint16_t i = 0; i < u16NeighborCount; i++)
    {
        /* Same-tag test, not equality: a tag heard directly arrives with its
         * full 32-bit id, the same tag relayed by an older forwarder arrives
         * with only the low 16 bits (high half 0). Equality would give it
         * two rows and two places in the upload. The price is the old one:
         * two tags sharing the low 16 bits, both relayed by older
         * forwarders, still look like one tag. */
        if (LORARADIO_bSameDevice(tNeighborTable[i].u32DeviceId, ptBeacon->u32DeviceId))
        {
            NEIGHBOR_vApplyBeacon(&tNeighborTable[i], ptBeacon);
            osMutexRelease(xNeighborTableMutex);
            tLastBeaconHeardTick = osKernelGetTickCount();
            return;
        }
    }
    osMutexRelease(xNeighborTableMutex);

    /* 2. Not in RAM. Everything from here may touch the flash, and moves
     * entries in or out of the table, so it runs under the spill mutex. */
    if (osMutexAcquire(xNeighborSpillMutex, 500) != osOK) return;
    if (bUnionFrozen)
    {
        /* The campaign's union has been written out for the upload; a late
         * beacon must not start a new RAM entry nobody will read. */
        osMutexRelease(xNeighborSpillMutex);
        return;
    }

    if (u16NeighborCount >= MESH_MAX_NEIGHBORS)
        NEIGHBOR_vSpill(false);

    if (u16NeighborCount >= MESH_MAX_NEIGHBORS)
    {
        bTableFullDrop = true;
    }
    else
    {
        NeighborEntry_t tNew;
        if (DISCSTORE_bTakeBack(ptBeacon->u32DeviceId, &tNew))
        {
            NEIGHBOR_vApplyBeacon(&tNew, ptBeacon);
            u16StatTakenBack++;
        }
        else
        {
            NEIGHBOR_vInitFromBeacon(&tNew, ptBeacon);
        }

        /* Same reasoning as the spill: a taken-back record is no longer in
         * the store, so this insert must not be skipped. */
        (void)osMutexAcquire(xNeighborTableMutex, osWaitForever);
        tNeighborTable[u16NeighborCount++] = tNew;
        if (tNew.u8DreqWaveDiscovered > u8MaxWaveDiscovered)
            u8MaxWaveDiscovered = tNew.u8DreqWaveDiscovered;
        osMutexRelease(xNeighborTableMutex);
    }
    osMutexRelease(xNeighborSpillMutex);
    tLastBeaconHeardTick = osKernelGetTickCount();

    /* Logged outside the mutexes on purpose: DBG_LOG can block on the UART or
     * the flash log, and the neighbour mutex is taken on the receive path for
     * every beacon the campaign hears. A full table used to mean a tag left
     * out of the union for good; now it means every slot holds a tag that is
     * still being acked, and this one is only turned away until one frees. */
    if (bTableFullDrop)
        DBG_LOG("MeshNetwork: neighbour table FULL (%u un-acked) - node %08lX waits for a slot\r\n",
                (unsigned)MESH_MAX_NEIGHBORS,
                (unsigned long)ptBeacon->u32DeviceId);
}

static void NEIGHBOR_vClearAll(void)
{
    if (osMutexAcquire(xNeighborTableMutex, 100) == osOK)
    {
        memset(tNeighborTable, 0, sizeof(tNeighborTable));
        u16NeighborCount = 0;
        osMutexRelease(xNeighborTableMutex);
    }
}

/* --------------------------------------------------------------------------
 * Packet encoders
 * -------------------------------------------------------------------------- */
/* u32SenderId is THIS hop's own device id, not the campaign originator's —
 * every caller passes LORARADIO_u32GetDeviceId(). See MESH_DREQ_LEN_SRC_HI. */
static bool MESHNETWORK_bEncodeDReq(uint32_t u32DreqId,
                                     uint8_t u8SenderHopCount,
                                     uint8_t u8WaveCnt,
                                     uint32_t u32SenderId,
                                     uint8_t *pBuf,
                                     size_t u32BufLen,
                                     size_t *pu32Written)
{
    if (u32BufLen < MESH_DREQ_LEN_SRC_HI) return false;
    pBuf[0] = (uint8_t)MeshPktType_DReq;
    write_u32_be(&pBuf[1], u32DreqId);
    pBuf[5] = u8SenderHopCount;
    pBuf[6] = u8WaveCnt;
    write_u16_be(&pBuf[7], (uint16_t)u32SenderId);
    write_u16_be(&pBuf[9], (uint16_t)(u32SenderId >> 16));
    *pu32Written = MESH_DREQ_LEN_SRC_HI;
    return true;
}

static bool MESHNETWORK_bEncodeDBeacon(const MeshPktDBeacon_t *ptBeacon,
                                        uint8_t *pBuf,
                                        size_t u32BufLen,
                                        size_t *pu32Written)
{
    size_t u32Needed = ptBeacon->bGpsValid ? MESH_BEACON_LEN_GPS
                                            : MESH_BEACON_LEN_BASE;
    if (ptBeacon->bBestRssiSrcValid) u32Needed += 2U;
    /* Offset of the id high half: after everything else that is present. */
    const size_t   u32IdHiOff = u32Needed;
    const uint16_t u16IdHi    = (uint16_t)(ptBeacon->u32DeviceId >> 16);
    if (u16IdHi != 0U) u32Needed += 2U;
    /* Move count after the id high half, by the same append-only rule. */
    const size_t   u32MoveCntOff = u32Needed;
    if (ptBeacon->bMoveCntValid) u32Needed += 2U;
    /* Src id high half last of all. Only with the src itself, and left out
     * when 0 (a src known only as 16 bits), like the device id's. */
    const size_t   u32SrcHiOff = u32Needed;
    const uint16_t u16SrcHi    = ptBeacon->bBestRssiSrcValid
                                 ? (uint16_t)(ptBeacon->u32BestRssiSrcId >> 16) : 0U;
    if (u16SrcHi != 0U) u32Needed += 2U;
    if (u32BufLen < u32Needed) return false;

    pBuf[0] = (uint8_t)MeshPktType_DBeacon;
    write_u32_be(&pBuf[1],  ptBeacon->u32DreqId);
    write_u16_be(&pBuf[5],  ptBeacon->u16BatMv);
    pBuf[7] = ptBeacon->u8HopCount;
    write_s16_be(&pBuf[8],  ptBeacon->i16Rssi);
    write_u32_be(&pBuf[10], ptBeacon->u32BeaconMsgId);
    pBuf[14] = ptBeacon->dreqWaveDisc;

    /* Flags byte + optional GPS payload (omitted when no fix, for airtime). */
    uint8_t u8Flags = 0U;
    if (ptBeacon->u8MoveState != 0U)  u8Flags |= MESH_BEACON_FLAG_STILL;
    if (ptBeacon->bGpsValid)          u8Flags |= MESH_BEACON_FLAG_GPS_VALID;
    if (ptBeacon->bBestRssiSrcValid)  u8Flags |= MESH_BEACON_FLAG_RSSI_SRC;
    if (u16IdHi != 0U)                u8Flags |= MESH_BEACON_FLAG_ID_HI;
    if (ptBeacon->bMoveCntValid)      u8Flags |= MESH_BEACON_FLAG_MOVE_CNT;
    if (u16SrcHi != 0U)               u8Flags |= MESH_BEACON_FLAG_RSSI_SRC_HI;
    pBuf[15] = u8Flags;
    pBuf[16] = ptBeacon->u8FwPatch;

    /* Src id goes AFTER the GPS block, so its offset depends on bGpsValid.
     * Written before the GPS payload below only because the offset arithmetic
     * reads better here; the two never overlap. */
    if (ptBeacon->bBestRssiSrcValid)
        write_u16_be(&pBuf[ptBeacon->bGpsValid ? 25U : 17U],
                     (uint16_t)ptBeacon->u32BestRssiSrcId);

    if (ptBeacon->bGpsValid)
    {
        write_u32_be(&pBuf[17], (uint32_t)ptBeacon->i32LatUDeg);
        write_u32_be(&pBuf[21], (uint32_t)ptBeacon->i32LonUDeg);
    }

    /* A high half of 0 means the id is only known as 16 bits (relayed to us
     * by an older forwarder); leave the field out rather than send a zero
     * that a receiver would have to special-case anyway. */
    if (u16IdHi != 0U)
        write_u16_be(&pBuf[u32IdHiOff], u16IdHi);

    if (ptBeacon->bMoveCntValid)
        write_u16_be(&pBuf[u32MoveCntOff], ptBeacon->u16MoveCnt);

    if (u16SrcHi != 0U)
        write_u16_be(&pBuf[u32SrcHiOff], u16SrcHi);

    *pu32Written = u32Needed;
    return true;
}

static bool MESHNETWORK_bEncodeDAck(const MeshPktDAck_t *ptAck,
                                     uint8_t *pBuf,
                                     size_t u32BufLen,
                                     size_t *pu32Written)
{
    size_t u32Needed = 1 + 4 + 4 + 1 + (4 * ptAck->u8AckCount);
    if (u32BufLen < u32Needed) return false;
    pBuf[0] = (uint8_t)MeshPktType_DAck;
    write_u32_be(&pBuf[1], ptAck->u32AckMsgId);
    write_u32_be(&pBuf[5], ptAck->u32DreqId);
    pBuf[9] = ptAck->u8AckCount;
    for (uint8_t i = 0; i < ptAck->u8AckCount; i++)
        write_u32_be(&pBuf[10 + 4 * i], ptAck->u32AckedIds[i]);
    *pu32Written = u32Needed;
    return true;
}

/* TimeSync flags byte (offset 10). Old peers that emitted a 10-byte
 * TimeSync are decoded as advanced-mode + gps-enabled by the receiver
 * (see MESHNETWORK_vHandleTimeSync), which matches how they behaved
 * before the flag existed — so bumping the packet from 10 -> 11 bytes
 * is backward-compatible in both directions. */
#define MESH_TIMESYNC_FLAG_GPS_ENABLED   0x01U
/* bit1 is frtag2's BASIC_MODE. frtag3 never sends it and runs advanced when
 * it hears it. LoRaWAN mode borrowed bit1 until 2026-11-25 and now has bit2
 * of its own, which frtag2 ignores - see DiscoveryMode_e for the split. */
#define MESH_TIMESYNC_FLAG_BASIC_MODE    0x02U
#define MESH_TIMESYNC_FLAG_LORAWAN_MODE  0x04U
/* bit3 = LEDs OFF (fr9 code 61). Inverted so the bit's absence - a frtag2
 * primary, or a frtag3 primary from before 2026-12-09 - reads as "LEDs on",
 * which is what every tag did before the setting existed. frtag2 ignores it. */
#define MESH_TIMESYNC_FLAG_LEDS_OFF      0x08U
#define MESH_TIMESYNC_LEN                11U

static bool MESHNETWORK_bEncodeTimeSync(const MeshPktTimeSync_t *ptTS,
                                         uint8_t *pBuf,
                                         size_t u32BufLen,
                                         size_t *pu32Written)
{
    if (u32BufLen < MESH_TIMESYNC_LEN) return false;
    pBuf[0] = (uint8_t)MeshPktType_TimeSync;
    write_u32_be(&pBuf[1], ptTS->u32UtcTimestamp);
    pBuf[5] = (uint8_t)ptTS->tWakeupInterval;
    write_u32_be(&pBuf[6], ptTS->u32StagedFwVersion);
    uint8_t u8Flags = 0U;
    if (ptTS->bGpsEnabled)                       u8Flags |= MESH_TIMESYNC_FLAG_GPS_ENABLED;
    if (ptTS->eMode == DISCOVERY_MODE_LORAWAN)   u8Flags |= MESH_TIMESYNC_FLAG_LORAWAN_MODE;
    if (!ptTS->bLedsEnabled)                     u8Flags |= MESH_TIMESYNC_FLAG_LEDS_OFF;
    pBuf[10] = u8Flags;
    *pu32Written = MESH_TIMESYNC_LEN;
    return true;
}

/* --------------------------------------------------------------------------
 * TX helpers
 * -------------------------------------------------------------------------- */
static bool MESHNETWORK_bTxSendRaw(const uint8_t *pBuf, size_t u32Len)
{
    LoraRadio_Packet_t tTx;
    memset(&tTx, 0, sizeof(tTx));
    if (u32Len > sizeof(tTx.buffer)) return false;
    memcpy(tTx.buffer, pBuf, u32Len);
    tTx.length = (uint16_t)u32Len;
    DBG("MeshNetwork: Transmitting %s len=%u\r\n",
        MeshPktTypeStr[pBuf[0]], (unsigned)u32Len);
    return LORARADIO_bTxPacket(&tTx);
}

/* Fleet-decorrelated PRNG for TX jitter. libc rand() was never seeded, so
 * every node produced the IDENTICAL jitter sequence — the jitter meant to
 * de-correlate many nodes answering one DReq instead synchronised their
 * collisions. xorshift32 seeded per-node (radio RNG ^ unique ID) at init;
 * cheap enough for the parser/TX task paths and needs no radio access
 * (SUBGRF_GetRandom would touch radio state from a non-radio task). */
static uint32_t u32JitterRngState = 1U;

static void MESHNETWORK_vSeedJitterRng(uint32_t u32Seed)
{
    if (u32Seed == 0U) u32Seed = 0xA5A5A5A5U;   /* xorshift must not be 0 */
    u32JitterRngState = u32Seed;
}

static uint32_t MESHNETWORK_u32JitterRand(void)
{
    uint32_t x = u32JitterRngState;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    u32JitterRngState = x;
    return x;
}

uint32_t MESHNETWORK_u32Random(void)
{
    return MESHNETWORK_u32JitterRand();
}

/* The jitter CEILING for this node right now: the quiet-channel value, widened
 * towards MESH_TX_JITTER_BUSY_MS in proportion to how much DReq traffic this
 * campaign has put on the air around us. Exposed for the campaign stats line so
 * the field logs record the window that was actually in force. See
 * MESH_TX_JITTER_BUSY_MS for why the signal is DReq copies and not beacons. */
uint32_t MESHNETWORK_u32GetTxJitterCeilingMs(void)
{
    uint32_t u32Ms = MESH_TX_JITTER_MAX_MS +
                     ((uint32_t)u16StatDReqHeard * MESH_TX_JITTER_STEP_MS);
    return (u32Ms > MESH_TX_JITTER_BUSY_MS) ? MESH_TX_JITTER_BUSY_MS : u32Ms;
}

static uint32_t MESHNETWORK_u32GetTxJitterMs(void)
{
    uint32_t u32Range = MESHNETWORK_u32GetTxJitterCeilingMs() - MESH_TX_JITTER_MIN_MS;
    return MESH_TX_JITTER_MIN_MS + (MESHNETWORK_u32JitterRand() % (u32Range + 1));
}

/* interval(n) for the beacon backoff - see MESH_BEACON_BASE_MS. Pure function
 * of the count so both the arming site and any future caller agree. */
static uint32_t MESHNETWORK_u32BeaconIntervalMs(uint8_t u8Seq)
{
    uint32_t u32Ms = MESH_BEACON_BASE_MS +
                     ((uint32_t)u8Seq * MESH_BEACON_STEP_MS);
    return (u32Ms > MESH_BEACON_MAX_MS) ? MESH_BEACON_MAX_MS : u32Ms;
}

/* Arm/re-arm the beacon timer for the next interval, but ONLY while this node
 * is still beaconing, with the check and the arm inside one hold of
 * xRoleMutex.
 *
 * The lock is what makes this safe against the stop paths, and the ordering
 * argument is worth stating because it is the only reason a kernel call is
 * made under this mutex at all (everything else deliberately keeps timer calls
 * outside it). A stop clears bNodeBeaconing UNDER the lock and calls
 * osTimerStop AFTER releasing it. So either we get the lock first - we arm,
 * and the stop's osTimerStop is strictly later and wins - or the stop gets it
 * first and we see bNodeBeaconing == false and do not arm. There is no
 * interleaving that leaves the timer running with beaconing false, which
 * without the lock would leave a periodic timer waking the MCU every interval
 * for a node that has already been acked.
 *
 * A failed osTimerStart is survivable and logged rather than retried: the timer
 * is periodic and already running with the previous interval, so the only cost
 * is that this one step of the backoff does not take effect. (The exception is
 * the very first arm in MESHNETWORK_vStartBeaconing, which has nothing to fall
 * back on - see there.) */
static void MESHNETWORK_vArmBeaconTimer(void)
{
    if (xBeaconTimer == NULL) return;
    if (osMutexAcquire(xRoleMutex, 100) != osOK) return;
    if (bNodeBeaconing)
    {
        /* Consume interval(n) for the beacon just built, THEN advance n, so
         * the gaps run BASE, BASE+STEP, ... and not BASE+STEP first. Both the
         * count and the arming live in this one locked region, which is what
         * makes the count single-owner: it cannot advance for a beacon that
         * was never built (this runs after the build), and it cannot be read
         * stale by a re-anchor (which resets it under the same lock). */
        uint32_t u32Ms = MESHNETWORK_u32BeaconIntervalMs(u8NodeBeaconSeq);
        if (u8NodeBeaconSeq < UINT8_MAX) u8NodeBeaconSeq++;
        if (osTimerStart(xBeaconTimer, u32Ms) != osOK)
            DBG_LOG("MeshNetwork: beacon timer re-arm failed (keeping previous interval)\r\n");
    }
    osMutexRelease(xRoleMutex);
}

/* Send delay for airing number u8Ordinal of a packet (1-based; for DReqs it
 * comes from DREQ_bClaimForward). The first copy takes the ordinary jitter; the
 * second takes the non-overlapping later window so the two cannot land inside
 * one congestion window. See MESH_DREQ_FWD2_DELAY_MIN_MS. Also used for the two
 * airings of a TimeSync (MESH_TIMESYNC_AIRINGS), which want exactly the same
 * spacing for exactly the same reason. */
static uint32_t MESHNETWORK_u32DreqFwdDelayMs(uint8_t u8Ordinal)
{
    if (u8Ordinal < 2U) return MESHNETWORK_u32GetTxJitterMs();

    uint32_t u32Range = MESH_DREQ_FWD2_DELAY_MAX_MS - MESH_DREQ_FWD2_DELAY_MIN_MS;
    return MESH_DREQ_FWD2_DELAY_MIN_MS +
           (MESHNETWORK_u32JitterRand() % (u32Range + 1U));
}

/* --------------------------------------------------------------------------
 * Timer callbacks (CMSIS-RTOS v2 signature: void cb(void *arg))
 * -------------------------------------------------------------------------- */
/* Build this node's discovery beacon and hand it to the TX queue. Runs in the
 * MeshTx task context (NOT the timer callback) so the heavy locals and the
 * verbose DBG_LOG live on a full-size stack. */
static void MESHNETWORK_vBuildAndQueueBeacon(void)
{
    if (!MESHNETWORK_bIsBeaconing()) return;

    MeshPktDBeacon_t tBeacon;
    tBeacon.u32DreqId      = u32NodeBeaconDreqId;
    /* Low half goes out inside BeaconMsgId as always; the encoder appends the
     * high half under MESH_BEACON_FLAG_ID_HI. */
    tBeacon.u32DeviceId    = LORARADIO_u32GetDeviceId();
    tBeacon.u16BatMv       = BAT_u16GetVoltage();
    tBeacon.u8HopCount     = u8NodeHopCount;
    tBeacon.u32BeaconMsgId = MESHNETWORK_u32GenerateGlobalMsgID();
    tBeacon.dreqWaveDisc   = u8PrimaryDreqWaveCnt;
    tBeacon.u8FwPatch      = (uint8_t)VERSION_SW_PATCH;

    /* One read of the packed word, so the RSSI reported and the sender credited
     * for it are guaranteed to be the same DReq even if another arrives while
     * this beacon is being built. A src id of 0 means the DReq that set this
     * reading came from a peer too old to stamp its id, so send the RSSI alone
     * rather than crediting device 0x0000. */
    BEST_vGet(&tBeacon.i16Rssi, &tBeacon.u32BestRssiSrcId);
    tBeacon.bBestRssiSrcValid = (tBeacon.u32BestRssiSrcId != 0U);

    /* Stamp this node's own movement state and last-known GPS fix. */
    tBeacon.u8MoveState = 0U;     /* default: moving */
    tBeacon.bGpsValid   = false;
    tBeacon.i32LatUDeg  = 0;
    tBeacon.i32LonUDeg  = 0;
    uint32_t u32GpsAgeS = UINT32_MAX;   /* age of the fix we evaluated (for log) */
    tBeacon.u8MoveState = (MOVE_eGetState() == MOVE_STATE_STILL) ? 1U : 0U;
    /* Always carried by an originator, 0 included: "no triggers today" is a
     * reading, unlike a count missing because an older peer relayed it. */
    tBeacon.bMoveCntValid = true;
    tBeacon.u16MoveCnt    = MOVE_u16GetDailyTriggerCount();
    {
        gnss_coord_deg_t tLat, tLon;
        /* Only stamp a fix from the most recent pre-trigger: it must exist AND
         * be within MESH_GPS_FIX_MAX_AGE_S. An older fix is from a previous
         * cycle and no longer valid, so the beacon goes out with no GPS. */
        if (GPS_bGetLastKnownFix(&tLat, &tLon, &u32GpsAgeS) &&
            u32GpsAgeS <= MESH_GPS_FIX_MAX_AGE_S)
        {
            tBeacon.bGpsValid  = true;
            tBeacon.i32LatUDeg = tLat.i32MicroDeg;
            tBeacon.i32LonUDeg = tLon.i32MicroDeg;
        }
    }

    DBG_LOG("MeshNetwork: Sending Beacon %08X move=%u mc=%u gps=%u age=%lus\r\n",
        tBeacon.u32BeaconMsgId, tBeacon.u8MoveState, (unsigned)tBeacon.u16MoveCnt,
        tBeacon.bGpsValid, (unsigned long)u32GpsAgeS);
    EVTLOG(LOG_TX_BEACON, 1);

    uint8_t u8Buf[64];
    size_t  u32Len = 0;
    if (MESHNETWORK_bEncodeDBeacon(&tBeacon, u8Buf, sizeof(u8Buf), &u32Len))
    {
        FORWARD_vAdd(tBeacon.u32BeaconMsgId);
        MESHNETWORK_bSendPacket(u8Buf, u32Len);
    }

    /* No beacon count or duration cap here any more: a secondary keeps beaconing
     * on xBeaconTimer until a D-Ack stops it (MESHNETWORK_vStopBeaconingByOrigin)
     * or the campaign's 205 s window closes and DeviceDiscovery calls
     * MESHNETWORK_vStopBeaconingSelf. See MeshNetwork.h above
     * MESH_TX_JITTER_MIN_MS for why the old 6-beacon cap went.
     *
     * What there IS now is a decaying cadence: re-arm the timer for the next
     * interval(n). Done last, and unconditionally on the build succeeding or
     * not, so an encode failure costs one beacon rather than the whole
     * episode. */
    MESHNETWORK_vArmBeaconTimer();
}

/* Timer callback (Tmr Svc context): stay tiny — just wake the MeshTx task.
 * Reads bNodeBeaconing unlocked (atomic bool); a race at a transition only
 * costs one spurious/missed flag, and vBuildAndQueueBeacon re-checks the role
 * under xRoleMutex. Avoids taking a mutex from the timer daemon. */
static void MESHNETWORK_vBeaconTimerCallback(void *arg)
{
    (void)arg;
    if (bNodeBeaconing && xMeshTxTaskHandle != NULL)
        osThreadFlagsSet(xMeshTxTaskHandle, MESH_TX_FLAG_BEACON);
}

/* Counter half of the keep-alive's message id. One FIXED id per device for
 * every keep-alive it ever sends - not a fresh id per packet - and that is the
 * whole of what makes this packet unforwardable. The receive side dedups on
 * u32AckMsgId, so once the first keep-alive has put this id in a node's forward
 * ring, every later one is suppressed before it can be relayed.
 *
 * It survives longest on the units that matter. 2.3.x clears the beacon/ack
 * ring at every campaign start (see the reset in MESHNETWORK_vResetNodeRole),
 * so a 2.3.x node may relay the first keep-alive of each campaign - one 10-byte
 * frame per node per campaign, bounded. 2.1.3 only ever cleared that ring in
 * MESHNETWORK_vInit, so on a 2.1.3 node the id stays "seen" until ordinary
 * traffic evicts it from its 32 slots - and eviction needs traffic, which is
 * precisely what the quiet span that triggers a keep-alive does not have.
 *
 * 0xFFFF keeps the id well formed for MESH_FP_FOLD, since ids are
 * (deviceId16 << 16) | counter16 (MESHNETWORK_u32GenerateGlobalMsgID) and the
 * fold mixes both halves. u16MsgCounter is RNG-seeded per boot and can in
 * principle reach 0xFFFF and collide with a real packet of ours; the cost is
 * one suppressed relay of that one packet, at ~1/65536 per campaign, which is
 * far below the header/CRC error rate already in the field logs. */
#define MESH_KEEPALIVE_COUNTER  0xFFFFU

/* Air one empty D-Ack for the sole purpose of resetting a 2.1.3 secondary's
 * silence clock. Runs in the MeshTx task context, off the primary ack tick.
 * See MESH_KEEPALIVE_QUIET_MS for why this packet has the shape it does. */
static void MESHNETWORK_vQueueKeepAlive(void)
{
    MeshPktDAck_t tAck;
    memset(&tAck, 0, sizeof(tAck));
    tAck.u32AckMsgId = ((uint32_t)LORARADIO_u16GetShortId() << 16) |
                       MESH_KEEPALIVE_COUNTER;
    /* Names this campaign so the frame is not obviously synthetic in a sniffer
     * log; no receiver reads it on a zero-id ack (2.1.3 dedups out before the
     * ack list is consulted, and an empty list has nothing to consult). */
    tAck.u32DreqId   = u32NodeBeaconDreqId;
    tAck.u32SenderId = LORARADIO_u32GetDeviceId();
    tAck.u8AckCount  = 0U;      /* the load-bearing field: no ids, no effect */

    uint8_t u8Buf[MESH_TX_MAX_PACKET_SIZE];
    size_t  u32Len = 0;
    if (!MESHNETWORK_bEncodeDAck(&tAck, u8Buf, sizeof(u8Buf), &u32Len))
        return;

    /* Delay 0, not the ordinary jitter. The entire value of this packet is a
     * BOUNDED gap, and it is only ever sent after the primary has heard nothing
     * for MESH_KEEPALIVE_QUIET_MS - so there is no peer transmission to
     * de-correlate from, and up to MESH_TX_JITTER_BUSY_MS of jitter would eat
     * the margin the interval was chosen to leave. */
    if (!MESHNETWORK_bSendPacketDelayed(u8Buf, u32Len, 0U))
        return;

    /* Same reason a real ack does this beside its encode: if this frame comes
     * back to us via a peer, we must not re-air it ourselves. */
    FORWARD_vAdd(tAck.u32AckMsgId);
    DIAG_INC(KeepAlive);

    /* DBG, not DBG_LOG: at one per ack tick through a 27 s floor this would be
     * tens of flash-log records per campaign, and the aggregate is already
     * carried by keepAlive= on the diag line. */
    DBG("MeshNetwork: keep-alive %08X aired (quiet %lu ms)\r\n",
        (unsigned)tAck.u32AckMsgId,
        (unsigned long)(osKernelGetTickCount() - u32LastDiscoveryPktTick));
}

/* Build a primary D-Ack from the neighbor table and hand it to the TX queue.
 * Runs in the MeshTx task context (NOT the timer callback). */
static void MESHNETWORK_vBuildAndQueueAck(void)
{
    MeshPktDAck_t tAck;
    memset(&tAck, 0, sizeof(tAck));
    tAck.u32AckMsgId = MESHNETWORK_u32GenerateGlobalMsgID();
    tAck.u32DreqId   = u32NodeBeaconDreqId;
    tAck.u32SenderId = LORARADIO_u32GetDeviceId();

    if (osMutexAcquire(xNeighborTableMutex, 100) == osOK)
    {
        /* Collect un-acked ids WITHOUT marking them yet — if the encode or
         * enqueue below fails (e.g. TX queue full mid-campaign), a premature
         * bAcked would mean those nodes are never acked on-air and beacon
         * until their cap. Mark only after the packet is safely queued. */
        uint8_t u8Added = 0;
        for (uint16_t i = 0;
             i < u16NeighborCount && u8Added < MESH_MAX_ACK_IDS_PER_PACKET;
             i++)
        {
            if (!tNeighborTable[i].bAcked)
                tAck.u32AckedIds[u8Added++] = tNeighborTable[i].u32DeviceId;
        }
        tAck.u8AckCount = u8Added;
        /* Read under the lock that guards it rather than after the release, so
         * the keep-alive gate below cannot see a count a concurrent insert is
         * halfway through changing. */
        const bool bAnyKnown = (u16NeighborCount > 0U);
        osMutexRelease(xNeighborTableMutex);

        if (tAck.u8AckCount > 0)
        {
            /* Sized against the TX item, not generously: MESHNETWORK_
             * bSendPacketDelayed refuses anything over MESH_TX_MAX_PACKET_SIZE
             * and the refusal is indistinguishable from a full queue, so a
             * D-Ack that outgrew the item would fail silently on every send.
             * The assert above the neighbour-table tripwires is what keeps
             * MESH_MAX_ACK_IDS_PER_PACKET and this cap in step. */
            uint8_t u8Buf[MESH_TX_MAX_PACKET_SIZE];
            size_t  u32Len = 0;
            bool    bQueued = false;
            if (MESHNETWORK_bEncodeDAck(&tAck, u8Buf, sizeof(u8Buf), &u32Len))
            {
                FORWARD_vAdd(tAck.u32AckMsgId);
                bQueued = MESHNETWORK_bSendPacket(u8Buf, u32Len);
                if (bQueued)
                {
                    EVTLOG(LOG_TX_ACK, 1);
                    /* One line per ack, ~1 per MESH_PRIMARY_ACK_INTERVAL_MS and
                     * primary-only, so the volume is fine. remaining= is what
                     * says whether ack throughput is keeping up with the herd:
                     * it should trend to zero inside a campaign. */
                    DBG_LOG("MeshNetwork: DAck %08X ids=%u remaining=%u\r\n",
                            (unsigned)tAck.u32AckMsgId, (unsigned)tAck.u8AckCount,
                            (unsigned)MESHNETWORK_u16GetUnackedCount());
                    /* Second airing - see MESH_DACK_AIRINGS. Same non-
                     * overlapping window as a DReq's copy 2, so the pair cannot
                     * share one congestion window. Only copy 1 gates bAcked
                     * below (bQueued), so a refused copy 2 costs redundancy, not
                     * correctness. Both copies share u32AckMsgId, so this never
                     * amplifies: it just gives the first, un-relayed ack of a
                     * campaign a second chance to reach the first ring. */
                    if (MESHNETWORK_bSendPacketDelayed(u8Buf, u32Len,
                                          MESHNETWORK_u32DreqFwdDelayMs(2U)))
                        EVTLOG(LOG_TX_ACK, 3);   /* 3 = second airing */
                }
            }

            if (bQueued && osMutexAcquire(xNeighborTableMutex, 100) == osOK)
            {
                for (uint8_t a = 0; a < tAck.u8AckCount; a++)
                {
                    for (uint16_t i = 0; i < u16NeighborCount; i++)
                    {
                        if (tNeighborTable[i].u32DeviceId == tAck.u32AckedIds[a])
                        {
                            tNeighborTable[i].bAcked = true;
                            /* Saturating: a node listed more than
                             * MESH_ACK_TRIES_MAX times has had every chance the
                             * wave is willing to wait for, and the count past
                             * that carries no information. */
                            if (tNeighborTable[i].u8AckTries < MESH_ACK_TRIES_MAX)
                                tNeighborTable[i].u8AckTries++;
                            break;
                        }
                    }
                }
                osMutexRelease(xNeighborTableMutex);
            }
        }
        /* Nothing to ack. That used to end the tick silently, and under this
         * release's wave floors that silence can run past the 10 s a 2.1.3
         * secondary ends its wake on - taking with it the TimeSync that carries
         * the staged firmware version. Air an empty D-Ack instead: it resets
         * that clock and is dropped by the dedup before it can be forwarded.
         * See MESH_KEEPALIVE_QUIET_MS for the full argument.
         *
         * Gated on two things. bAnyKnown, because with an empty table there is
         * no tag known to be in earshot to hold awake, and a campaign that
         * hears nothing should stay off the air. And the quiet threshold, so a
         * tick that lands while the herd is still talking - when the secondary
         * is being kept awake by real traffic anyway - adds nothing. */
        else if (bAnyKnown &&
                 (osKernelGetTickCount() - u32LastDiscoveryPktTick) >=
                     MESH_KEEPALIVE_QUIET_MS)
        {
            MESHNETWORK_vQueueKeepAlive();
        }
    }
}

/* Timer callback (Tmr Svc context): stay tiny — just wake the MeshTx task. */
static void MESHNETWORK_vPrimaryAckTimerCallback(void *arg)
{
    (void)arg;
    if (xMeshTxTaskHandle != NULL)
        osThreadFlagsSet(xMeshTxTaskHandle, MESH_TX_FLAG_ACK);
}

/* --------------------------------------------------------------------------
 * MESHNETWORK_bTxBacklogHigh — is the TX queue too deep to take more relay
 * traffic?
 *
 * Back-pressure for FORWARDED packets only. A node that hears a lot (a
 * well-placed relay can hear 300+ beacons a campaign) will otherwise queue
 * relays faster than a congested channel drains them, fill the queue, and
 * then drop at the tail anyway — having already committed the airtime and
 * latency of everything ahead. Refusing early keeps the queue shallow, which
 * is what keeps the radio cycling back to RX promptly.
 *
 * Applied to beacon/DReq/ack relays. NOT applied to TimeSync (rare, and the
 * one packet the whole mesh depends on for time + firmware notification) or
 * to this node's own transmissions.
 * -------------------------------------------------------------------------- */
static bool MESHNETWORK_bTxBacklogHigh(void)
{
    if (xMeshTxQueue == NULL) return false;
    return (osMessageQueueGetCount(xMeshTxQueue) >= (MESH_TX_QUEUE_LEN / 2));
}

/* --------------------------------------------------------------------------
 * MESHNETWORK_bSendPacketDelayed — enqueue, holding TX for u32DelayMs
 *
 * u32DelayMs replaces the usual jitter draw rather than adding to it, so a
 * caller that has already chosen a delay window gets exactly that window.
 * MESHNETWORK_bSendPacket below is the ordinary-jitter entry point and is what
 * almost everything uses; only the second copy of a DReq needs its own delay.
 * -------------------------------------------------------------------------- */
static bool MESHNETWORK_bSendPacketDelayed(const uint8_t *pBuf, size_t u32Len,
                                            uint32_t u32DelayMs)
{
    if (pBuf == NULL || u32Len == 0 || u32Len > MESH_TX_MAX_PACKET_SIZE)
        return false;

    /* Radio-test mode owns the air for the duration. This is the single
     * chokepoint every mesh transmission passes through — own beacons, acks,
     * forwards, TimeSync and OTA responses — so one return here silences the
     * mesh without having to find and gate each caller.
     *
     * It deliberately does NOT silence the test's own beacons or FrKernel
     * replies: both build their packets and call LORARADIO_bTxPacket
     * directly, below this layer. */
    if (RADIOTESTMODE_bActive())
        return false;

    MeshTxItem_t tItem;
    memcpy(tItem.u8Buf, pBuf, u32Len);
    tItem.u16Len = (uint16_t)u32Len;

    tItem.u32ReadyTick     = osKernelGetTickCount() + u32DelayMs;

    if (osMessageQueuePut(xMeshTxQueue, &tItem, 0, 50) != osOK)
    {
        if (u16StatTxDropped < UINT16_MAX) u16StatTxDropped++;
        DBG_LOG("MeshNetwork: TX queue full, dropping packet\r\n");
        return false;
    }

    /* Wake the TX worker to drain the queue. */
    if (xMeshTxTaskHandle != NULL)
        osThreadFlagsSet(xMeshTxTaskHandle, MESH_TX_FLAG_QUEUE);

#ifdef ENABLE_MESH_VERBOSE_LOG
    DBG("MeshNetwork: Queued TX (len=%u, delay=%lu ms)\r\n",
        (unsigned)u32Len, (unsigned long)u32DelayMs);
#endif
    return true;
}

static bool MESHNETWORK_bSendPacket(const uint8_t *pBuf, size_t u32Len)
{
    return MESHNETWORK_bSendPacketDelayed(pBuf, u32Len,
                                          MESHNETWORK_u32GetTxJitterMs());
}

/* --------------------------------------------------------------------------
 * Incoming packet handlers
 * -------------------------------------------------------------------------- */
static void MESHNETWORK_vHandleDReq(const uint8_t *pBuf,
                                     size_t u32Len,
                                     int16_t s16Rssi)
{
    if (u32Len < MESH_DREQ_LEN_BASE) return;
    uint32_t u32DreqId        = read_u32_be(&pBuf[1]);
    uint32_t u32OriginId      = u32DreqId >> 16;
    uint8_t  u8SenderHopCount = pBuf[5];
    uint8_t  u8WaveCnt        = pBuf[6];

    /* Who actually transmitted the frame we just heard — a peer's relay as
     * often as the primary itself. 0 when an older peer sent it without the
     * field, which is reported as "unknown" rather than guessed at. */
    uint32_t u32ImmSenderId   = (u32Len >= MESH_DREQ_LEN_SRC)
                                    ? read_u16_be(&pBuf[7]) : 0U;
    /* High half only from a sender that sends it; otherwise 0, "16 bits
     * known", the same convention as a beacon's device id. */
    if (u32Len >= MESH_DREQ_LEN_SRC_HI)
        u32ImmSenderId |= (uint32_t)read_u16_be(&pBuf[9]) << 16;

    DBG("MeshNetwork: DReq: dreq=%08X origin=%04X hop=%u from=%08lX rssi=%d\r\n",
        u32DreqId, u32OriginId, u8SenderHopCount, (unsigned long)u32ImmSenderId, s16Rssi);

    uint32_t u32LogValue;
    FLASHLOG_vEncodeRXLogValue(&u32LogValue, (uint16_t)u32OriginId, s16Rssi, u8WaveCnt);
    EVTLOG(LOG_RX_DREQ, u32LogValue);

    /* DreqId carries the origin's 16-bit id (see MESH_DREQ_LEN_SRC), so compare
     * against ours at the same width - the 32-bit id would never match and a
     * primary would treat its own echoed DReqs as foreign.
     *
     * Primaries only: only a primary originates DReqs, so only a primary can
     * hear its own. Since the device id became the serial number, short ids
     * are no longer scattered die positions but the low half of a sequential
     * unit number, and tag N and primary N share one by construction
     * (31000001 and 31F00001 are both 0001) - usually the first units of each,
     * on the same farm. Without the role test that tag would drop every DReq
     * of that primary as its own echo and never be discovered by it. */
    if ((DEVICE_DISCOVERY_eGetDeviceRole() == DEVICE_ROLE_PRIMARY) &&
        (u32OriginId == (uint32_t)LORARADIO_u16GetShortId())) return;

    /* Density signal for MESHNETWORK_u32GetTxJitterCeilingMs(): must count only
     * foreign traffic. Counting above the self-origin guard let a primary
     * count its own DReqs, echoed back by every relaying node, into its own
     * "how busy is the air around me" signal - so the primary's jitter ceiling
     * grew off its own transmissions instead of real herd density (confirmed
     * defect, 2026-09-08 field review: primary DReq-heard routinely exceeds
     * the ceiling's saturation point of 42). On a secondary this guard never
     * fires, so the count there was already genuine foreign traffic. */
    u16StatDReqHeard++;

    /* Hop 0 is the sole marker for "heard the primary directly" (see the wave-1
     * block below), so a uint8_t that wrapped 255->0 would present a deep relay
     * as a direct hearer and pull the whole herd into wave 1. Nothing observed
     * comes near this — the longest chain is bounded by fleet size — but the
     * cost of the guarantee is one comparison, and relaying each id twice
     * doubles the number of relay laps that could get there. */
    if (u8SenderHopCount >= 0xFEU) return;

    u32LastDiscoveryPktTick = osKernelGetTickCount();

    /* Multi-primary: primaries never beacon and never forward.
     * They observe other primaries' DReqs (e.g. for RSSI tracking
     * below) but take no action on them. */
    if (DEVICE_DISCOVERY_eGetDeviceRole() != DEVICE_ROLE_PRIMARY)
    {
        /* This node's campaign is already over: take no part. A DReq that
         * lands here (between campaign end and the radio going to deep
         * sleep) used to start a beacon episode that outlived the wake - one
         * bench unit kept beaconing for 27 min into its sleep, every attempt
         * ending in a carrier-sense timeout. Usually a DReq here means this
         * node woke earlier than the primary did, so the delay since close is
         * logged once per wake: it is a direct measure of the clock offset. */
        if (!bCampaignOpen)
        {
            if (!bLateDreqLogged)
            {
                bLateDreqLogged = true;
                DBG_LOG("MeshNetwork: DReq %08X heard %lu ms after campaign end - ignored\r\n",
                        u32DreqId,
                        (unsigned long)(osKernelGetTickCount() - u32CampaignClosedTick));
            }
            return;
        }

        NodeRole_e eRole = MESHNETWORK_eGetRole();

        /* Heard a campaign, whoever relayed it and whatever wave. Keeps the
         * radio on past APP_SECONDARY_SILENCE_MS while the frontier works
         * outward — see MESHNETWORK_bCampaignHeard(). */
        bCampaignHeard = true;

        /* ---- Wave 1: flood, but only direct hearers beacon ----
         *
         * The frontier otherwise advances exactly one ring per wave: the
         * primary sends each DReq once, only FORWARDERs relay it, and a node
         * becomes a FORWARDER only once acked. So wave N reaches depth N, and
         * discoverable depth is capped at APP_PRIMARY_MAX_WAVES — a spread
         * herd loses its outermost tags off the end of that budget.
         *
         * Wave 1 is therefore relayed by EVERY node, deduped, purely as a
         * "a campaign is running, stay awake" signal. It deliberately does
         * NOT recruit beaconers: only nodes that heard the primary itself
         * (hop 0) beacon, so the per-wave roll-call keeps its existing shape
         * and the channel does not fill with the whole herd answering at
         * once. Waves 2+ fall through to the unchanged logic below.
         *
         * The relay carries hop+1 like any other, so a node that hears only
         * this flood still records a truthful hop count. That re-encode is also
         * what protects the "only direct hearers beacon" rule: a hop-0 frame
         * re-sent VERBATIM would tell every second-hop node it had heard the
         * primary itself, and the whole herd would answer on wave 1. Always
         * re-encode, never re-transmit pBuf.
         *
         * Each id may be relayed MESH_DREQ_MAX_FORWARDS times, once per
         * reception, so a collision that eats one copy need not cost the node
         * behind us its whole campaign. */
        if (u8WaveCnt <= 1U)
        {
            uint8_t u8FwdOrdinal = 0U;
            if (!MESHNETWORK_bTxBacklogHigh() &&
                DREQ_bClaimForward(u32DreqId, &u8FwdOrdinal))
            {
                uint8_t u8Out[32];
                size_t  u32OutLen = 0;
                if (MESHNETWORK_bEncodeDReq(u32DreqId,
                                            (uint8_t)(u8SenderHopCount + 1),
                                            u8WaveCnt,
                                            LORARADIO_u32GetDeviceId(),
                                            u8Out, sizeof(u8Out), &u32OutLen))
                {
                    MESHNETWORK_bSendPacketDelayed(u8Out, u32OutLen,
                        MESHNETWORK_u32DreqFwdDelayMs(u8FwdOrdinal));
                    DBG("MeshNetwork: DReq wave-1 flood relayed (hop %u, copy %u)\r\n",
                        (unsigned)(u8SenderHopCount + 1), (unsigned)u8FwdOrdinal);
                    u16StatMsgsForwarded++;
                    DIAG_INC(FwdDreq);
                    EVTLOG(LOG_TX_DREQ, 2);
                }
            }

            /* Relayed copy: stay awake, but do not join the roll-call yet —
             * this node's own wave will come. Not a trigger event (this node
             * has not started beaconing off THIS reception), so latch-if-first
             * only: a node not yet beaconing has nothing to protect and this
             * gets overwritten by the real trigger regardless; a node ALREADY
             * beaconing this wave must not have its first-heard value nudged
             * by every further relayed copy that happens to reach it too. */
            if (u8SenderHopCount != 0U)
            {
                if (u8PrimaryDreqWaveCnt == u8WaveCnt)
                    BEST_vTryLatchFirst(s16Rssi, u32ImmSenderId);
                return;
            }
            /* hop == 0: heard the primary directly — fall through and beacon. */
        }

        /* Re-arm a forwarder that was never acked, on a genuinely new wave from
         * the same primary. With the beacon cap gone this is no longer the
         * common path it was built for — a node that is not acked now simply
         * keeps beaconing, so it never becomes a FORWARDER in the first place.
         * What can still reach here is a node whose previous campaign window
         * closed (MESHNETWORK_vStopBeaconingSelf) and which then hears a fresh
         * wave before its role is reset. Kept for that case: the cost is one
         * comparison, and the failure mode without it is a node sitting mute
         * while the primary is still asking for it.
         *
         * Guards: same primary (via the id preserved at stop time), a genuinely
         * different dreq (so relayed copies of a wave we already answered don't
         * retrigger), and not already acked. Re-arming skips forwarding this
         * DReq, matching what a node beaconing from the start does. */
        if (eRole == NODE_ROLE_FORWARDER &&
            !bNodeAckedThisCampaign &&
            u32LastBeaconDreqId != 0U &&
            u32OriginId == (u32LastBeaconDreqId >> 16) &&
            u32DreqId   != u32LastBeaconDreqId)
        {
            DBG_LOG("MeshNetwork: New wave %u while unacked - re-arming beacon\r\n",
                    (unsigned)u8WaveCnt);
            u8PrimaryDreqWaveCnt = u8WaveCnt;
            BEST_vSet(s16Rssi, u32ImmSenderId);
            MESHNETWORK_vStartBeaconing(u32DreqId, (uint8_t)(u8SenderHopCount + 1));
        }
        else if (eRole == NODE_ROLE_FORWARDER)
        {
            uint8_t u8FwdOrdinal = 0U;
            if (!MESHNETWORK_bTxBacklogHigh() &&
                DREQ_bClaimForward(u32DreqId, &u8FwdOrdinal))
            {
                uint8_t u8Out[32];
                size_t  u32OutLen = 0;
                if (MESHNETWORK_bEncodeDReq(u32DreqId,
                                            (uint8_t)(u8SenderHopCount + 1),
                                            u8WaveCnt,
                                            LORARADIO_u32GetDeviceId(),
                                            u8Out, sizeof(u8Out), &u32OutLen))
                {
                    MESHNETWORK_bSendPacketDelayed(u8Out, u32OutLen,
                        MESHNETWORK_u32DreqFwdDelayMs(u8FwdOrdinal));
                    DBG("MeshNetwork: DReq forwarded (copy %u)\r\n",
                        (unsigned)u8FwdOrdinal);
                    u16StatMsgsForwarded++;
                    DIAG_INC(FwdDreq);
                    EVTLOG(LOG_TX_DREQ, 2);
                }
            }
#ifdef ENABLE_MESH_VERBOSE_LOG
            else
            {
                DBG("MeshNetwork: DReq forward budget spent\r\n");
            }
#endif
        }
        else
        {
            /* Not a forwarder: start beaconing, or re-anchor onto a newer DReq
             * from the SAME primary. Re-anchoring is essential - a node still
             * beaconing an earlier dreq (a primary's pre-reboot campaign, or an
             * earlier wave) would otherwise keep emitting that stale dreq, and
             * the current campaign's ACKs (carrying the new dreq) would never
             * match u32NodeBeaconDreqId, so it could never be acked out. The
             * same-primary guard keeps multi-primary behaviour intact.
             * vStartBeaconing re-checks the transition under xRoleMutex (R4). */
            bool bSamePrimary = (u32OriginId == (u32NodeBeaconDreqId >> 16));
            if (eRole != NODE_ROLE_BEACONING ||
                (u32DreqId != u32NodeBeaconDreqId && bSamePrimary))
            {
                /* Seed the wave count and latch THIS reception as the trigger
                 * BEFORE starting to beacon. R1 fires the first beacon
                 * immediately from the higher-priority MeshTx task, which reads
                 * the latched value into the beacon; vStartBeaconing is what
                 * sets that task running, so if the latch happened AFTER it
                 * instead (e.g. down at the catch-all) the race would be live
                 * and that first beacon could carry the -256 reset value -
                 * exactly the -256 RSSI seen at the primary. */
                u8PrimaryDreqWaveCnt = u8WaveCnt;
                BEST_vSet(s16Rssi, u32ImmSenderId);
                MESHNETWORK_vStartBeaconing(u32DreqId, (uint8_t)(u8SenderHopCount + 1));
            }
        }
    }

    /* Catch-all for receptions the branches above did not already treat as a
     * trigger: most commonly a duplicate/relayed copy of the SAME dreq this
     * node is already beaconing for, arriving via a different path. Not a new
     * trigger - latch-if-first, so the value stays pinned to whichever
     * reception actually started this episode. */
    if (u8PrimaryDreqWaveCnt == u8WaveCnt)
        BEST_vTryLatchFirst(s16Rssi, u32ImmSenderId);
}

static void MESHNETWORK_vHandleDBeacon(const uint8_t *pBuf,
                                        size_t u32Len,
                                        int16_t s16Rssi)
{
    /* 15, not 14: pBuf[14] (dreqWaveDisc) is read unconditionally below, so a
     * 14-byte frame would be a one-byte overread and a garbage wave number.
     * Nothing on this mesh has ever sent a 14-byte beacon — the shortest that
     * ever existed is the 15-byte pre-FwPatch flags-only form — so this rejects
     * nothing real. */
    if (u32Len < 15) return;

    u32LastDiscoveryPktTick = osKernelGetTickCount();

    MeshPktDBeacon_t tBeacon;
    tBeacon.u32DreqId      = read_u32_be(&pBuf[1]);
    tBeacon.u16BatMv       = read_u16_be(&pBuf[5]);
    tBeacon.u8HopCount     = pBuf[7];
    tBeacon.i16Rssi        = read_s16_be(&pBuf[8]);
    tBeacon.u32BeaconMsgId = read_u32_be(&pBuf[10]);
    /* Low half only, until the ID_HI field below supplies the rest. */
    tBeacon.u32DeviceId    = tBeacon.u32BeaconMsgId >> 16;
    tBeacon.dreqWaveDisc   = pBuf[14];

    /* Flags + FwPatch + optional GPS payload. Length-guarded per field so a
     * pre-FwPatch peer (15-byte flags-only or 16-byte flags+GPS-header) still
     * parses cleanly with FwPatch defaulted to 0. */
    tBeacon.u8MoveState = 0U;     /* default: moving */
    tBeacon.u8FwPatch   = 0U;
    tBeacon.bGpsValid   = false;
    tBeacon.i32LatUDeg  = 0;
    tBeacon.i32LonUDeg  = 0;
    tBeacon.bBestRssiSrcValid = false;
    tBeacon.u32BestRssiSrcId  = 0U;
    tBeacon.bMoveCntValid     = false;
    tBeacon.u16MoveCnt        = 0U;
    if (u32Len >= 16U)
    {
        uint8_t u8Flags = pBuf[15];
        tBeacon.u8MoveState = (u8Flags & MESH_BEACON_FLAG_STILL) ? 1U : 0U;
        if (u32Len >= MESH_BEACON_LEN_BASE)
            tBeacon.u8FwPatch = pBuf[16];
        if ((u8Flags & MESH_BEACON_FLAG_GPS_VALID) &&
            (u32Len >= MESH_BEACON_LEN_GPS))
        {
            tBeacon.bGpsValid  = true;
            tBeacon.i32LatUDeg = (int32_t)read_u32_be(&pBuf[17]);
            tBeacon.i32LonUDeg = (int32_t)read_u32_be(&pBuf[21]);
        }

        /* Best-RSSI source id, appended after the GPS block. The offset comes
         * from the GPS FLAG rather than tBeacon.bGpsValid: bGpsValid is also
         * cleared above when a frame claims GPS but is too short to carry it,
         * and reading at 17 in that case would land on the truncated lat/lon
         * instead of a src id that isn't there. */
        size_t u32SrcOff = (u8Flags & MESH_BEACON_FLAG_GPS_VALID) ? 25U : 17U;
        if ((u8Flags & MESH_BEACON_FLAG_RSSI_SRC) &&
            (u32Len >= u32SrcOff + 2U))
        {
            tBeacon.u32BestRssiSrcId  = read_u16_be(&pBuf[u32SrcOff]);
            tBeacon.bBestRssiSrcValid = true;
        }

        /* Device id high half, after the src id when the FLAG says one is
         * there (same reasoning as the src offset above). A frame too short to
         * carry it keeps the 16-bit id rather than reading a neighbour's
         * bytes as one. */
        size_t u32IdHiOff = u32SrcOff +
                            ((u8Flags & MESH_BEACON_FLAG_RSSI_SRC) ? 2U : 0U);
        if ((u8Flags & MESH_BEACON_FLAG_ID_HI) &&
            (u32Len >= u32IdHiOff + 2U))
        {
            tBeacon.u32DeviceId |= (uint32_t)read_u16_be(&pBuf[u32IdHiOff]) << 16;
        }

        /* Daily move trigger count, after the id high half when the FLAG says
         * one is there. Same length gate: a truncated frame reports no count
         * rather than a neighbour's bytes. */
        size_t u32MoveCntOff = u32IdHiOff +
                               ((u8Flags & MESH_BEACON_FLAG_ID_HI) ? 2U : 0U);
        if ((u8Flags & MESH_BEACON_FLAG_MOVE_CNT) &&
            (u32Len >= u32MoveCntOff + 2U))
        {
            tBeacon.u16MoveCnt    = read_u16_be(&pBuf[u32MoveCntOff]);
            tBeacon.bMoveCntValid = true;
        }

        /* Src id high half, last. Only meaningful beside a src low half that
         * was actually read; same length gate as every field above. */
        size_t u32SrcHiOff = u32MoveCntOff +
                             ((u8Flags & MESH_BEACON_FLAG_MOVE_CNT) ? 2U : 0U);
        if ((u8Flags & MESH_BEACON_FLAG_RSSI_SRC_HI) &&
            tBeacon.bBestRssiSrcValid &&
            (u32Len >= u32SrcHiOff + 2U))
        {
            tBeacon.u32BestRssiSrcId |= (uint32_t)read_u16_be(&pBuf[u32SrcHiOff]) << 16;
        }
    }

    DBG("MeshNetwork: Beacon: dev=%08X dreq=%08X hop=%u wave=%X bat=%u rssi=%d rsrc=%08lX move=%u mc=%u gps=%u fwp=%u\r\n",
        tBeacon.u32DeviceId, tBeacon.u32DreqId, tBeacon.u8HopCount,
        tBeacon.dreqWaveDisc, tBeacon.u16BatMv, tBeacon.i16Rssi,
        (unsigned long)tBeacon.u32BestRssiSrcId,
        tBeacon.u8MoveState, (unsigned)tBeacon.u16MoveCnt,
        tBeacon.bGpsValid, tBeacon.u8FwPatch);
    u16StatBeaconsHeard++;

    uint32_t u32LogValue;
    FLASHLOG_vEncodeRXLogValue(&u32LogValue, (uint16_t)tBeacon.u32DeviceId,
                               tBeacon.i16Rssi, 0);
    EVTLOG(LOG_RX_BEACON, u32LogValue);

    /* 1. Deduplicate */
    if (FORWARD_bHasSeen(tBeacon.u32BeaconMsgId))
    {
        DIAG_INC(DedupeHit);
#ifdef ENABLE_MESH_VERBOSE_LOG
        DBG("MeshNetwork: Beacon seen before\r\n");
#endif
        tLastBeaconHeardTick = osKernelGetTickCount();
        return;
    }

    /* 2. Mark as seen */
    FORWARD_vAdd(tBeacon.u32BeaconMsgId);

    /* 3. Primary: record neighbor */
    if (DEVICE_DISCOVERY_eGetDeviceRole() == DEVICE_ROLE_PRIMARY)
    {
        NEIGHBOR_vAddOrUpdate(&tBeacon);
        tLastBeaconHeardTick = osKernelGetTickCount();
        return;
    }

    /* 4. Secondary forwarder: relay beacon.
     * Skipped while the TX queue is already backed up — beacon relays are by
     * far the highest-volume traffic here, and queueing more of them is what
     * drives the backlog that keeps the radio in CAD instead of RX. */
    /* Role read ONCE: MESHNETWORK_eGetRole takes xRoleMutex, and this is the
     * highest-volume receive path in a campaign - the one whose cost this
     * change set is trying to bring down. */
    bool bIsForwarder = (MESHNETWORK_eGetRole() == NODE_ROLE_FORWARDER);

    if (bIsForwarder && MESHNETWORK_bTxBacklogHigh())
    {
        /* Counted only in a diag build: a rising back-pressure count is the
         * mechanism WORKING - it is what stops the queue going deep enough to
         * hold the radio in CAD - so it has no place in the production tally.
         * It is still the cleanest measure of how saturated this node is. */
        DIAG_INC(BpSkipBeacon);
    }
    else if (bIsForwarder)
    {
        tBeacon.u8HopCount++;
        uint8_t u8Buf[64];
        size_t  u32TempLen = 0;
        if (MESHNETWORK_bEncodeDBeacon(&tBeacon, u8Buf, sizeof(u8Buf), &u32TempLen))
        {
            MESHNETWORK_bSendPacket(u8Buf, u32TempLen);
            DBG("MeshNetwork: Forwarding Beacon\r\n");
            u16StatMsgsForwarded++;
            DIAG_INC(FwdBeacon);
            EVTLOG(LOG_TX_BEACON, 2);
        }
    }
}

static void MESHNETWORK_vHandleDAck(const uint8_t *pBuf,
                                     size_t u32Len,
                                     int16_t s16Rssi)
{
    if (u32Len < 10) return;

    u32LastDiscoveryPktTick = osKernelGetTickCount();

    uint32_t u32AckMsgId = read_u32_be(&pBuf[1]);
    uint32_t u32DreqId   = read_u32_be(&pBuf[5]);
    uint8_t  u8AckCount  = pBuf[9];

    /* The count byte is attacker/corruption-controlled. A conforming sender
     * never emits more than MESH_MAX_ACK_IDS_PER_PACKET ids, but the RX buffer
     * is 256 B, so a garbled frame whose count byte lands in 9..61 would still
     * satisfy the length check below and overrun u32Ids[] on the stack (the
     * weak XOR-8 packet CRC lets ~1/256 of corrupted frames through). Reject
     * any over-range count before it can smash the stack. */
    if (u8AckCount > MESH_MAX_ACK_IDS_PER_PACKET)
    {
        DBG_LOG("MeshNetwork: DAck dropped, bad count=%u\r\n", u8AckCount);
        return;
    }
    if (u32Len < (size_t)(10 + 4 * u8AckCount)) return;

    uint32_t u32Ids[MESH_MAX_ACK_IDS_PER_PACKET];
    for (uint8_t i = 0; i < u8AckCount; i++)
        u32Ids[i] = read_u32_be(&pBuf[10 + 4 * i]);

    DBG("MeshNetwork: DAck: ackId=%08X dreq=%08X count=%u\r\n",
        u32AckMsgId, u32DreqId, u8AckCount);
    u16StatAcksHeard++;

    uint32_t u32LogValue;
    FLASHLOG_vEncodeRXLogValue(&u32LogValue, (uint16_t)(u32DreqId >> 16),
                               s16Rssi, u8AckCount);
    EVTLOG(LOG_RX_ACK, u32LogValue);

    /* Own-ack handling runs BEFORE the dedupe gate (review F06, 2026-11-13).
     * The forward ring stores 16-bit folded fingerprints (MESH_FP_FOLD), so
     * an unseen ack can collide with an older id - 0x13160020 and 0xE200F136
     * both fold to 0x1336 - and the early return below used to swallow it
     * before this block ran: the tag ignored the ack that names it and kept
     * beaconing until another copy happened to get through. The ring exists
     * to stop redundant RELAYS; whether this tag has been acknowledged is a
     * separate question and must not depend on it. Stopping is idempotent,
     * so running it for every copy of the same ack is harmless.
     *
     * Multi-primary: primaries never beacon, so they never need to
     * stop-on-ACK. Guard explicitly so any future primary code path
     * cannot accidentally trip the secondary state machine.
     *
     * The relay decision below uses the role as it was BEFORE this ack:
     * a stop flips the node to NODE_ROLE_FORWARDER, and when the relay ran
     * first a tag never relayed the ack that silenced it. Snapshotting keeps
     * that relay behaviour exactly as it was. */
    const bool bWasForwarder = (MESHNETWORK_eGetRole() == NODE_ROLE_FORWARDER);
    if (DEVICE_DISCOVERY_eGetDeviceRole() != DEVICE_ROLE_PRIMARY)
    {
        /* Same-tag test rather than equality: a primary lists this tag by
         * the id it learned from our beacons, which is only the low 16 bits
         * when that primary runs older firmware or our beacons reached it
         * through an older forwarder. See LORARADIO_bSameDevice. */
        for (uint8_t i = 0; i < u8AckCount; i++)
        {
            if (LORARADIO_bIsOwnId(u32Ids[i]))
            {
                /* I1: match on the ack's origin primary, not the exact dreq —
                 * the primary issues a new dreq per wave, and an ack carrying
                 * a newer wave's dreq must still stop a wave-1 beaconer. */
                MESHNETWORK_vStopBeaconingByOrigin(u32DreqId);
                break;
            }
        }
    }

    if (FORWARD_bHasSeen(u32AckMsgId))
    {
#ifdef ENABLE_MESH_VERBOSE_LOG
        DBG("MeshNetwork: Ack seen before\r\n");
#endif
        return;
    }
    FORWARD_vAdd(u32AckMsgId);

    if (bWasForwarder && !MESHNETWORK_bTxBacklogHigh())
    {
        MESHNETWORK_bSendPacket(pBuf, u32Len);
        DBG("MeshNetwork: Ack forwarded\r\n");
        u16StatMsgsForwarded++;
        DIAG_INC(FwdAck);
        EVTLOG(LOG_TX_ACK, 2);
    }
}

static void MESHNETWORK_vHandleTimeSync(const uint8_t *pBuf,
                                         size_t u32Len,
                                         int16_t s16Rssi)
{
    if (u32Len < 10) return;

    u32LastDiscoveryPktTick = osKernelGetTickCount();

    uint32_t       u32Utc       = read_u32_be(&pBuf[1]);
    WakeupInterval tInterval    = (WakeupInterval)pBuf[5];
    uint32_t       u32StagedVer = read_u32_be(&pBuf[6]);

    /* Optional flags byte at [10] — absent from pre-mode-flag peers
     * (10-byte TimeSync). Missing flags decode as advanced + gps enabled,
     * matching the behaviour of nodes that never had this feature. */
    DiscoveryMode_e eMode       = DISCOVERY_MODE_ADVANCED;
    bool            bGpsEnabled = true;
    bool            bLedsEnabled = true;
    if (u32Len >= MESH_TIMESYNC_LEN)
    {
        uint8_t u8Flags = pBuf[10];
        bLedsEnabled = (u8Flags & MESH_TIMESYNC_FLAG_LEDS_OFF) ? false : true;
        eMode       = (u8Flags & MESH_TIMESYNC_FLAG_LORAWAN_MODE) ? DISCOVERY_MODE_LORAWAN : DISCOVERY_MODE_ADVANCED;
        bGpsEnabled = (u8Flags & MESH_TIMESYNC_FLAG_GPS_ENABLED)  ? true                   : false;
        /* A frtag2 primary in basic mode: frtag3 has no basic, so it runs
         * advanced (eMode already says so). Logged on every copy so a
         * secondary that stays silent under such a primary is explainable. */
        if ((u8Flags & MESH_TIMESYNC_FLAG_BASIC_MODE) != 0U)
            DBG_LOG("MeshNetwork: TimeSync asks for basic mode - not on frtag3, running advanced\r\n");
    }

    /* DBG -> DBG_LOG, with RSSI. Every copy that reaches this node is now
     * recorded, which is what makes a missed TimeSync diagnosable: without it
     * a secondary log cannot distinguish "no copy ever arrived" (a coverage or
     * deafness problem) from "a copy arrived and the dedupe below dropped it"
     * (working as intended). The dedupe means the interesting lines are the
     * ones with no "TimeSync applied" after them. */
    DBG_LOG("MeshNetwork: TimeSync rx utc=%u interval=%u fwVer=%lu mode=%s gps=%u leds=%u rssi=%d\r\n",
            u32Utc, tInterval, (unsigned long)u32StagedVer,
            (eMode == DISCOVERY_MODE_LORAWAN) ? "lorawan" : "advanced",
            (unsigned)bGpsEnabled, (unsigned)bLedsEnabled, (int)s16Rssi);

    uint32_t u32LogValue;
    FLASHLOG_vEncodeRXLogValue(&u32LogValue, 0, s16Rssi, 0);
    EVTLOG(LOG_RX_TS, u32LogValue);

    /* Reject an out-of-set interval before ANY of this packet takes effect -
     * clock, UTC dedupe state, firmware arming, mode, GPS and the relay
     * (review F26, 2026-11-13). The byte comes straight off the air, and the
     * setter used to accept 0: u8CurrentWakeupIntervalMin[0] is 0, and
     * DeviceDiscovery divides UTC by interval * 60 on every heartbeat. Because
     * TimeSync is relayed, one malformed copy could reach the whole herd, and
     * a tag whose schedule is broken no longer wakes to hear the valid
     * TimeSync that would repair it. A legitimate primary only ever sends a
     * value from the fixed set (DeviceDiscovery maps fr9's minutes onto it),
     * so dropping the whole packet loses nothing. */
    if (tInterval < WAKEUP_INTERVAL_15_MIN || tInterval > WAKEUP_INTERVAL_240_MIN)
    {
        DBG_LOG("MeshNetwork: TimeSync dropped - invalid interval %u\r\n", (unsigned)tInterval);
        return;
    }

    /* I2: dedicated dedup — only a strictly newer UTC propagates (also kills
     * late echoes of older TimeSyncs). Not the shared msg-id ring: raw UTC
     * values alias msg-ids of nodes with device ids in the current-epoch
     * numeric range, which would silently drop their packets. */
    if (bTimeSyncUtcValid && (int32_t)(u32Utc - u32LastTimeSyncUtc) <= 0)
    {
#ifdef ENABLE_MESH_VERBOSE_LOG
        DBG("MeshNetwork: TimeSync seen before\r\n");
#endif
        return;
    }
    u32LastTimeSyncUtc = u32Utc;
    bTimeSyncUtcValid  = true;

    /* Multi-primary: primaries have authoritative time from the logger
     * and must not accept TimeSync from a peer primary. Drop silently
     * (no RTC update, no interval change, no forward, no AppTask
     * notify — which would prematurely end this primary's campaign). */
    if (DEVICE_DISCOVERY_eGetDeviceRole() == DEVICE_ROLE_PRIMARY)
    {
        DBG("MeshNetwork: TimeSync ignored (primary)\r\n");
        return;
    }

    /* Firmware arming is evaluated on EVERY TimeSync that gets this far, not
     * only the one that sets the clock.
     *
     * A tag does not belong to a primary: both primaries wake on the same UTC
     * slot and each announces whatever image IT has staged. Only one of them
     * may be holding the new image. While this check lived inside the
     * "first TimeSync this wake" branch below, a tag that happened to hear the
     * primary WITHOUT the image first latched bTimeSyncAcceptedThisWake and
     * then never looked at the other primary's staged version at all - the
     * announcement it needed arrived and was discarded unread. Re-arming on a
     * later campaign made that self-healing rather than fatal, but it roughly
     * halved the arming chances on a two-primary herd, and a tag whose nearer
     * primary is consistently the imageless one could wait a long time.
     *
     * Placed here deliberately: below the UTC dedup (so a repeat of the same
     * TimeSync cannot re-run it) and below the primary-role guard (primaries
     * never arm), but ABOVE the once-per-wake gate, because arming is about
     * "does a newer image exist anywhere" while the clock is about "who told me
     * the time first". Those are different questions and only one of them wants
     * to be answered once.
     *
     * Idempotent and cheap: FOTA_bAcceptanceArmed() already short-circuits a
     * second call, and the strict > means an equal or older announcement does
     * nothing. Nothing here touches the clock, the interval, the mode or the
     * forward path. */
    if (u32StagedVer > VERSION_u32Get() && !FOTA_bAcceptanceArmed())
    {
        DBG_LOG("MeshNetwork: TimeSync offers newer fw v%lu (running v%lu) - auto-arming acceptance\r\n",
                (unsigned long)u32StagedVer, (unsigned long)VERSION_u32Get());
        FOTA_vArmAcceptance();
    }

    /* Secondary: accept only the first TimeSync this wake cycle.
     * Subsequent TimeSyncs are still forwarded (the mesh keeps
     * propagating during the few seconds the node stays awake) but
     * do not re-apply RTC/interval and do not re-notify AppTask. */
    if (!bTimeSyncAcceptedThisWake)
    {
        RTC_vSetUTC(u32Utc);
        bool bIntervalApplied = MESHNETWORK_bApplyRemoteWakeupInterval(tInterval);
        bool bModeApplied     = MESHNETWORK_bApplyRemoteDiscoveryMode(eMode);
        MESHNETWORK_vSetGpsEnabled(bGpsEnabled);
        MESHNETWORK_vSetLedsEnabled(bLedsEnabled);
        bTimeSyncAcceptedThisWake = true;
        DBG_LOG("MeshNetwork: TimeSync applied: %u interval=%u%s mode=%s%s gps=%u leds=%u\r\n",
                u32Utc, tInterval, bIntervalApplied ? "" : " (locked, kept)",
                (eMode == DISCOVERY_MODE_LORAWAN) ? "lorawan" : "advanced",
                bModeApplied ? "" : " (locked, kept)",
                (unsigned)bGpsEnabled, (unsigned)bLedsEnabled);

        /* Auto-arming firmware acceptance used to live here. It is now done
         * above, before the once-per-wake gate, so the OTHER primary's
         * announcement is not discarded unread on a two-primary herd - see
         * there. Each campaign still re-evaluates it, so a secondary that
         * missed a distribution wake (asleep, out of range) keeps re-arming on
         * whatever TimeSync it next hears until it catches up. */
        osThreadId_t xAppTask = DEVICE_DISCOVERY_xGetTaskHandle();
        if (xAppTask != NULL)
            osThreadFlagsSet(xAppTask, DEVICE_DISCOVERY_NOTIFY_TIMESYNC);
    }
#ifdef ENABLE_MESH_VERBOSE_LOG
    else
    {
        DBG("MeshNetwork: TimeSync seen (already accepted this wake)\r\n");
    }
#endif

    /* Relayed twice for the same reason the primary originates twice, and with
     * the same pair of windows - see MESH_TIMESYNC_AIRINGS. The dedup above has
     * already guaranteed this runs once per UTC per node, so total airings stay
     * bounded at 2 per node however many copies arrive. */
    MESHNETWORK_bSendPacket(pBuf, u32Len);
    MESHNETWORK_bSendPacketDelayed(pBuf, u32Len,
                                   MESHNETWORK_u32DreqFwdDelayMs(2U));
    DBG("MeshNetwork: TimeSync forwarded\r\n");
    u16StatMsgsForwarded++;
    DIAG_INC(FwdTs);
    EVTLOG(LOG_TX_TS, 2);
}

/* --------------------------------------------------------------------------
 * MESHNETWORK_vParserTask — receive loop
 * -------------------------------------------------------------------------- */
void MESHNETWORK_vParserTask(void *pvParameters)
{
    (void)pvParameters;
    LoraRadio_Packet_t tRx;

    for (;;)
    {
        if (!LORARADIO_bRxPacket(&tRx))
        {
            osDelay(5);
            continue;
        }

        if (tRx.length < 1) continue;

        MeshPktType_e eType = (MeshPktType_e)tRx.buffer[0];

        /* FOTA takes priority: while a distribute or receive session is
         * active, ordinary mesh traffic (beacons, DReq/DAck, TimeSync,
         * FrKernel) adds nothing but radio/CPU contention right when a
         * chunk read/write is most vulnerable to it (radio activity close
         * to a flash access has been seen to corrupt it; see the findings in
         * FOTA_bSendChunk and OTA_LORA_CHUNK_GAP_MS, mechanism untested).
         * Drop it outright rather than processing or forwarding it; the OTA
         * packet types below are never affected by this check. */
        if (eType != MeshPktType_OtaPrep && eType != MeshPktType_OtaPrepAck &&
            eType != MeshPktType_OtaChunk && eType != MeshPktType_OtaPoll &&
            eType != MeshPktType_OtaReport && FOTA_bSessionActive())
        {
            continue;
        }

        /* RSSI test (RadioTestMode). Same shape as the FOTA filter above:
         * placed after the RX read so the LoRa queue still drains, and before
         * the dispatch so a dropped packet has no side effects at all — no
         * forward-ring insert, no neighbour update, no TimeSync notify.
         *
         * A tag in the test is deliberately deaf to everything, kernel
         * included: that is what makes it a clean one-way measurement for the
         * external meter, and it is why the way out is a shake, the UART or
         * the 1 h limit. */
        if (RADIOTESTMODE_bActive())
            continue;

        /* kernelV2: while a kernel session owns this device it takes part in
         * nothing else on the air - no beacon, DReq, D-Ack or TimeSync is
         * handled (so none is relayed, and no campaign state changes under
         * the session). Only the kernel's own frames and OTA traffic pass:
         * the kernel can arm an OTA receive ("w") or start a distribute
         * ("o"), and FOTA ignores OTA packets it was not armed for. Same
         * shape as the two filters above. */
        if (FRKERNEL_bIsActive() &&
            eType != MeshPktType_FrKernel &&
            eType != MeshPktType_OtaPrep && eType != MeshPktType_OtaPrepAck &&
            eType != MeshPktType_OtaChunk && eType != MeshPktType_OtaPoll &&
            eType != MeshPktType_OtaReport)
        {
            continue;
        }

        switch (eType)
        {
            case MeshPktType_DReq:
                MESHNETWORK_vHandleDReq(tRx.buffer, tRx.length, tRx.rssi);
                break;
            case MeshPktType_DBeacon:
                MESHNETWORK_vHandleDBeacon(tRx.buffer, tRx.length, tRx.rssi);
                break;
            case MeshPktType_Reserved11:
                /* A v2.4.x basic-mode beacon from an un-upgraded tag. Nobody
                 * collects these any more; drop it without the "unknown type"
                 * log line every such tag in earshot would otherwise cost. */
                break;
            case MeshPktType_Presence:
                /* Another tag's kernel presence beacon. Only the console
                 * acts on it (weak hook); a tag drops it silently. */
                MESHNETWORK_vOnPresence(tRx.buffer, (uint8_t)tRx.length, tRx.rssi);
                break;
            case MeshPktType_DAck:
                MESHNETWORK_vHandleDAck(tRx.buffer, tRx.length, tRx.rssi);
                break;
            case MeshPktType_TimeSync:
                MESHNETWORK_vHandleTimeSync(tRx.buffer, tRx.length, tRx.rssi);
                break;
            case MeshPktType_FrKernel:
                MESHNETWORK_vOnFrKernelPacket(tRx.buffer + 1, (uint8_t)(tRx.length - 1));
                break;
            case MeshPktType_Reserved:
                /* A radio-test beacon. Only reached when this node is NOT in
                 * the test itself — the gate above intercepts these when it
                 * is — so this is a bystander hearing someone else's test.
                 *
                 * The kernel console is a passive listener on the whole mesh and is
                 * a handy second view of an RSSI test, so it decodes
                 * and prints. Every other build drops it silently: type 0 is
                 * now a type we legitimately transmit, so falling through to
                 * default's "Unknown pkt type" would have every production
                 * unit within earshot of a test log a line every 10 s about a
                 * packet that is not addressed to it and is not a fault. */
#ifdef FRKERNEL_INTERFACE_LORA_CONSOLE
                (void)RADIOTESTMODE_bLogBeacon(tRx.buffer + 1,
                                               (uint8_t)(tRx.length - 1),
                                               tRx.rssi, tRx.snr,
                                               tRx.i16NoiseFloor);
#endif
                break;
            case MeshPktType_OtaPrep:
            case MeshPktType_OtaPrepAck:
            case MeshPktType_OtaChunk:
            case MeshPktType_OtaPoll:
            case MeshPktType_OtaReport:
                /* Direct (non-mesh) OTA traffic: dispatched to the Fota
                 * worker, never entered into the forward ring, never
                 * re-forwarded. */
                FOTA_vOnLoraPacket(tRx.buffer, tRx.length);
                break;
            default:
                DBG_LOG("MeshNetwork: Unknown pkt type %u\r\n", tRx.buffer[0]);
                break;
        }
    }
}

/* --------------------------------------------------------------------------
 * MESHNETWORK_vTxTask — dequeue and transmit with jitter
 * -------------------------------------------------------------------------- */
static void MESHNETWORK_vTxTask(void *pvParameters)
{
    (void)pvParameters;
    MeshTxItem_t tItem;

    for (;;)
    {
        /* RSSI test (RadioTestMode): send this node's
         * test frame if one is due, and take its answer as how long we may
         * block. Returns osWaitForever - one volatile read - in every other
         * case, which is every case in normal operation.
         *
         * The test's beacon rides this task rather than owning one because on
         * a secondary the FreeRTOS heap has no 2 KB block left to give it, and
         * this is the right task to borrow: MESHNETWORK_bSendPacket returns
         * false for the whole duration of a test, so nothing else can reach
         * here while one runs, and the beacon it builds is no deeper on this
         * stack than MESHNETWORK_vBuildAndQueueBeacon below already is. */
        uint32_t u32Wait = RADIOTESTMODE_u32ServiceBeacon();

        /* Block until something needs doing: a periodic timer asked us to build
         * a beacon/ack, or a packet was queued for transmission. Blocking on
         * flags (not a busy poll) keeps the device asleep between events. */
        uint32_t u32Flags = osThreadFlagsWait(MESH_TX_FLAG_ANY,
                                              osFlagsWaitAny, u32Wait);
        if (u32Flags & osFlagsError) continue;   /* also the beacon timeout */

        /* Heavy packet construction runs here, on this task's full-size stack —
         * never on the tiny Tmr Svc stack the timer callbacks run in. */
        if (u32Flags & MESH_TX_FLAG_BEACON) MESHNETWORK_vBuildAndQueueBeacon();
        if (u32Flags & MESH_TX_FLAG_ACK)    MESHNETWORK_vBuildAndQueueAck();

        /* Drain everything currently queued (including anything the builders
         * above just enqueued), honouring each item's jitter delay.
         * bMeshTxHolding goes up before each dequeue and comes down only once
         * the queue is empty, so the item in hand is never invisible to
         * MESHNETWORK_bTxDrained (see there). */
        for (;;)
        {
            bMeshTxHolding = true;
            if (osMessageQueueGet(xMeshTxQueue, &tItem, NULL, 0) != osOK)
                break;

            uint32_t now = osKernelGetTickCount();
            if (tItem.u32ReadyTick > now)
                osDelay(tItem.u32ReadyTick - now);   /* wait out the TX jitter */

#ifdef ENABLE_MESH_VERBOSE_LOG
            DBG("MeshNetwork: TX (len=%u)\r\n", tItem.u16Len);
#endif
            MESHNETWORK_bTxSendRaw(tItem.u8Buf, tItem.u16Len);
        }
        bMeshTxHolding = false;
    }
}

/* --------------------------------------------------------------------------
 * MESHNETWORK_vInit
 * -------------------------------------------------------------------------- */
void MESHNETWORK_vInit(void)
{
    xForwardRingMutex   = osMutexNew(NULL);  configASSERT(xForwardRingMutex   != NULL);
    xNeighborTableMutex = osMutexNew(NULL);  configASSERT(xNeighborTableMutex != NULL);
    xNeighborSpillMutex = osMutexNew(NULL);  configASSERT(xNeighborSpillMutex != NULL);
    xRoleMutex          = osMutexNew(NULL);  configASSERT(xRoleMutex          != NULL);

    /* E11: seed the per-message counter from the RNG instead of 0, so a node
     * that reboots mid-deployment doesn't re-emit msg IDs that peers still hold
     * in their dedup rings (which would silently drop its packets). */
    u16MsgCounter = (uint16_t)LORARADIO_u32GetRandomNumber(0xFFFF);

    /* Seed the TX-jitter PRNG per node (see MESHNETWORK_u32JitterRand). */
    MESHNETWORK_vSeedJitterRng(LORARADIO_u32GetRandomNumber(0xFFFFFFFEU) ^
                               (LORARADIO_u32GetRadioId() * 2654435761U));

    memset(&tForwardRing,   0, sizeof(tForwardRing));
    memset(tNeighborTable,  0, sizeof(tNeighborTable));
    DISCSTORE_vReset();

    u16NeighborCount     = 0;
    tLastBeaconHeardTick = 0;
    bNodeBeaconing       = false;
    eNodeRole            = NODE_ROLE_UNKNOWN;

    xMeshTxQueue = osMessageQueueNew(MESH_TX_QUEUE_LEN, sizeof(MeshTxItem_t), NULL);
    configASSERT(xMeshTxQueue != NULL);

    /* Timers: period is passed to osTimerStart, not at creation */
    xBeaconTimer     = osTimerNew(MESHNETWORK_vBeaconTimerCallback,     osTimerPeriodic, NULL, NULL);
    xPrimaryAckTimer = osTimerNew(MESHNETWORK_vPrimaryAckTimerCallback, osTimerPeriodic, NULL, NULL);
    configASSERT(xBeaconTimer     != NULL);
    configASSERT(xPrimaryAckTimer != NULL);

    /* Parser: on a primary it also does the discovery store's flash work on a
     * miss - a take-back scan with a 128 B read buffer, or a spill when the
     * table is full. Deepest static path (objdump call graph + .su frames) is
     * ~1.5 KB, through a take-back whose flash timeout DBG_LOGs; newlib's
     * tzset -> sscanf branch under strftime would add ~1 KB but only runs with
     * a TZ environment variable, which nothing sets. The campaign-end
     * "union finalised" line reports the measured low-water mark. */
    static const osThreadAttr_t parser_attr = {
        .name       = "MeshParser",
        .stack_size = configMINIMAL_STACK_SIZE * 5 * sizeof(StackType_t),
        .priority   = osPriorityNormal,
    };
    static const osThreadAttr_t tx_attr = {
        .name       = "MeshTx",
        .stack_size = configMINIMAL_STACK_SIZE * 4 * sizeof(StackType_t),
        .priority   = osPriorityAboveNormal,
    };

    xParserTaskHandle = osThreadNew(MESHNETWORK_vParserTask, NULL, &parser_attr);
    xMeshTxTaskHandle = osThreadNew(MESHNETWORK_vTxTask,     NULL, &tx_attr);
    configASSERT(xParserTaskHandle != NULL);
    configASSERT(xMeshTxTaskHandle != NULL);

    DBG("MeshNetwork initialized\r\n");
}

/* --------------------------------------------------------------------------
 * Public API implementations
 * -------------------------------------------------------------------------- */
uint32_t MESHNETWORK_u32GenerateGlobalMsgID(void)
{
    u16MsgCounter++;
    /* 16-bit id on purpose: every receiver, old and new, reads a beacon's
     * sender (low half of its id) from the top of this value. */
    uint32_t u32Hi = (uint32_t)LORARADIO_u16GetShortId();
    return (u32Hi << 16) | (uint32_t)u16MsgCounter;
}

bool MESHNETWORK_bStartDiscoveryRound(uint32_t u32DreqId)
{
    u32NodeBeaconDreqId  = u32DreqId;

    uint8_t u8Out[32];
    size_t  u32Len = 0;
    /* hop 0 and our own id: for a DReq straight off the primary the immediate
     * sender IS the origin, so the two agree by construction (the DreqId's top
     * half is the low half of this full id). */
    if (!MESHNETWORK_bEncodeDReq(u32DreqId, 0, u8PrimaryDreqWaveCnt,
                                  LORARADIO_u32GetDeviceId(),
                                  u8Out, sizeof(u8Out), &u32Len))
        return false;

    if (!MESHNETWORK_bSendPacket(u8Out, u32Len))
        return false;
    EVTLOG(LOG_TX_DREQ, 1);

    /* Second airing - see MESH_DREQ_ORIGIN_AIRINGS. Same non-overlapping window
     * as a relayed DReq's copy 2, a D-Ack's and a TimeSync's, so the pair cannot
     * share one congestion window. Both copies carry the same dreq id and the
     * receive side counts FORWARDS per id rather than remembering the id, so a
     * node hearing both spends its existing two-relay budget on them instead of
     * on a primary copy plus a peer's relay - the relays it emits are unchanged
     * and the only added airtime in the mesh is this one transmission.
     *
     * Only copy 1 gates the return value and the wave clock below: a refused
     * copy 2 costs redundancy, not correctness, and must not make the caller
     * think the wave failed to start. */
    if (MESHNETWORK_bSendPacketDelayed(u8Out, u32Len,
                                       MESHNETWORK_u32DreqFwdDelayMs(2U)))
        EVTLOG(LOG_TX_DREQ, 3);   /* 3 = second airing of an origination */

    /* Stamped only now, AFTER the DReq is safely queued. It used to be the
     * first line of this function, ahead of two failure returns - so an encode
     * failure, a full TX queue or an active radio test produced a wave that
     * listened out its whole idle window with nothing ever transmitted, and
     * MESHNETWORK_vStartPrimaryAck below never ran either, so that wave sent no
     * D-Ack at all. The caller now checks the return value as well. */
    tLastBeaconHeardTick = osKernelGetTickCount();

    MESHNETWORK_vStartPrimaryAck();
    DBG_LOG("MeshNetwork: DReq %08X sent\r\n", u32DreqId);
    return true;
}

void MESHNETWORK_vSendTimeSync(uint32_t u32UtcTimestamp,
                               WakeupInterval tWakeupInterval,
                               uint32_t u32StagedFwVersion,
                               DiscoveryMode_e eMode,
                               bool bGpsEnabled,
                               bool bLedsEnabled)
{
    MeshPktTimeSync_t tTs = {
        .u32UtcTimestamp     = u32UtcTimestamp,
        .tWakeupInterval     = tWakeupInterval,
        .u32StagedFwVersion  = u32StagedFwVersion,
        .eMode               = eMode,
        .bGpsEnabled         = bGpsEnabled,
        .bLedsEnabled        = bLedsEnabled,
    };
    uint8_t u8Buf[16];
    size_t  u32Len = 0;
    if (!MESHNETWORK_bEncodeTimeSync(&tTs, u8Buf, sizeof(u8Buf), &u32Len)) return;

    /* Aired TWICE, exactly like a DReq: the ordinary jitter, then the
     * non-overlapping second-copy window, so a collision that eats copy 1
     * cannot also eat copy 2. See MESH_TIMESYNC_AIRINGS. One encode, one UTC,
     * two enqueues - nothing downstream can tell the copies apart, and the
     * receive-side dedup means a secondary still decodes and applies exactly
     * one TimeSync per campaign. */
    bool bSent = MESHNETWORK_bSendPacket(u8Buf, u32Len);
    if (bSent)
    {
        EVTLOG(LOG_TX_TS, 1);
        if (MESHNETWORK_bSendPacketDelayed(u8Buf, u32Len,
                                           MESHNETWORK_u32DreqFwdDelayMs(2U)))
            EVTLOG(LOG_TX_TS, 3);   /* 3 = second airing of an origination */
    }
    /* I2: record in the dedicated TimeSync tracker (not the msg-id ring) so
     * echoes of our own TimeSync are not re-forwarded. */
    if (bSent)
    {
        u32LastTimeSyncUtc = u32UtcTimestamp;
        bTimeSyncUtcValid  = true;
    }
    else
    {
        /* Not latched on a refusal (radio test, queue full): advancing the
         * tracker for a UTC that never aired would make the primary drop the
         * next, lower one as an old echo. */
        DBG_LOG("MeshNetwork: TimeSync %u NOT SENT (queue refused)\r\n",
                u32UtcTimestamp);
        return;
    }
    DBG_LOG("MeshNetwork: TimeSync sent %u interval=%u fwVer=%lu mode=%s gps=%u leds=%u\r\n",
        u32UtcTimestamp, tWakeupInterval, (unsigned long)u32StagedFwVersion,
        (eMode == DISCOVERY_MODE_LORAWAN) ? "lorawan" : "advanced",
        (unsigned)bGpsEnabled, (unsigned)bLedsEnabled);
}

/* Snapshot the node role under the mutex (parser task uses this instead of
 * reading eNodeRole directly). */
static NodeRole_e MESHNETWORK_eGetRole(void)
{
    NodeRole_e e = NODE_ROLE_UNKNOWN;
    if (osMutexAcquire(xRoleMutex, 100) == osOK)
    {
        e = eNodeRole;
        osMutexRelease(xRoleMutex);
    }
    return e;
}

bool MESHNETWORK_bIsBeaconing(void)
{
    bool b = false;
    if (osMutexAcquire(xRoleMutex, 100) == osOK)
    {
        b = bNodeBeaconing;
        osMutexRelease(xRoleMutex);
    }
    return b;
}

/* Core stop transition — assumes xRoleMutex is HELD. Returns true if it
 * actually stopped (caller must then osTimerStop OUTSIDE the lock). */
static bool MESHNETWORK_bStopBeaconingLocked(uint32_t u32DreqId)
{
    if (!bNodeBeaconing)                  return false;
    if (u32NodeBeaconDreqId != u32DreqId) return false;
    /* Keeps "not beaconing implies n == 0" true, so no path can arm the timer
     * off a stale backed-off count. This is the common core of both the ack
     * stop and the campaign-end stop. */
    u8NodeBeaconSeq     = 0U;
    bNodeBeaconing      = false;
    BEST_vReset();
    /* Remember who we were beaconing to before clearing the live id: a D-Ack
     * delayed past the window's end, or that primary's next wave, both still
     * need to be attributable to this primary. */
    u32LastBeaconDreqId = u32NodeBeaconDreqId;
    u32NodeBeaconDreqId = 0;
    eNodeRole           = NODE_ROLE_FORWARDER;
    return true;
}

/* One line per beaconing episode, at the moment it ends. Replaces a bare
 * "Stop beaconing (acked)" that said nothing about how much air the episode
 * cost or who ended it.
 *
 * Every value has to be CAPTURED BEFORE the stop, because
 * MESHNETWORK_bStopBeaconingLocked zeroes u8NodeBeaconSeq and calls
 * BEST_vReset() - so by the time we are outside the lock and able to log, the
 * beacon count and the trigger reading are already gone. Hence the parameter
 * list rather than reading the statics here.
 *
 * Reasons: ACKED-BY (a D-Ack listed us - u16By is the primary that sent it, and
 * on a two-primary herd that is the observable for the cross-primary ack),
 * CAMPAIGN-END (the window closed with us never acked), REANCHOR (a newer dreq
 * from the same primary replaced the episode mid-flight). */
static void MESHNETWORK_vLogBeaconEpisodeEnd(const char *pcReason, uint16_t u16By,
                                             uint32_t u32Dreq, uint8_t u8Beacons,
                                             int16_t i16TrigRssi, uint32_t u32TrigSrc)
{
    /* interval(n-1) is the gap this episode had reached; interval(0) if it only
     * ever sent the immediate first beacon. */
    uint32_t u32LastIv = MESHNETWORK_u32BeaconIntervalMs(
                             (u8Beacons > 0U) ? (uint8_t)(u8Beacons - 1U) : 0U);

    if (u16By != 0U)
        DBG_LOG("MeshNetwork: beacon episode end dreq=%08X reason=%s-%04X beacons=%u lastInterval=%lu trigRssi=%d trigSrc=%08lX\r\n",
                (unsigned)u32Dreq, pcReason, (unsigned)u16By, (unsigned)u8Beacons,
                (unsigned long)u32LastIv, (int)i16TrigRssi, (unsigned long)u32TrigSrc);
    else
        DBG_LOG("MeshNetwork: beacon episode end dreq=%08X reason=%s beacons=%u lastInterval=%lu trigRssi=%d trigSrc=%08lX\r\n",
                (unsigned)u32Dreq, pcReason, (unsigned)u8Beacons,
                (unsigned long)u32LastIv, (int)i16TrigRssi, (unsigned long)u32TrigSrc);
}

/* I1: stop on a D-Ack that lists this node, whichever primary sent it and
 * whatever wave its dreq id belongs to.
 *
 * The wave part was the original fix: the primary generates a new dreq per wave,
 * so an exact-dreq match left a wave-1 beaconer that was acked during wave 2
 * beaconing on to its cap.
 *
 * The PRIMARY part is new. This used to require (dreq >> 16), the acking
 * primary's 16-bit id, to equal the origin of the dreq this node anchored to -
 * described at the time as "multi-primary safe". It was the opposite. Both
 * primaries in a herd wake on the same UTC slot (u64Slot = u64Utc / interval),
 * so two simultaneous campaigns is the normal case, and a secondary answers
 * whichever DReq reached it first and then refuses to re-anchor to the other.
 * Meanwhile the OTHER primary hears that node's beacons and records them -
 * nothing on the beacon-to-table path is origin-gated - and then acks it under
 * its own dreq, which the node discarded. Net effect: the node kept beaconing
 * at a primary that already had it, and that primary carried a table row it
 * could never silence, for the whole campaign, every campaign.
 *
 * Since the two primaries' uploads are merged downstream, being recorded by
 * either one is the outcome we want, so the ack means what it says - "you have
 * been recorded, stop transmitting" - regardless of who sent it. A node in
 * earshot of two primaries now goes quiet on the first ack from either.
 *
 * The late-ack branch below keeps its origin comparison: that path only decides
 * whether to log and whether to suppress a re-arm for the primary this node was
 * actually talking to, and widening it would claim an ack we cannot attribute. */
static void MESHNETWORK_vStopBeaconingByOrigin(uint32_t u32DreqId)
{
    bool     bDoStop  = false;
    bool     bLateAck = false;
    uint32_t u32Dreq  = 0U;
    uint8_t  u8Beacons = 0U;
    int16_t  i16Rssi  = 0;
    uint32_t u32Src   = 0U;
    if (osMutexAcquire(xRoleMutex, 100) == osOK)
    {
        if (bNodeBeaconing)
        {
            /* Snapshot for the log line before the stop wipes them. */
            u32Dreq   = u32NodeBeaconDreqId;
            u8Beacons = u8NodeBeaconSeq;
            BEST_vGet(&i16Rssi, &u32Src);
            bNodeAckedThisCampaign = true;
            bDoStop = MESHNETWORK_bStopBeaconingLocked(u32NodeBeaconDreqId);
        }
        else if (!bNodeBeaconing && u32LastBeaconDreqId != 0U &&
                 (u32LastBeaconDreqId >> 16) == (u32DreqId >> 16))
        {
            /* Ack from the primary we beaconed to, arriving after this node
             * had already stopped (its window closed, or it re-anchored).
             * Congestion is exactly what delays acks, so this is a likely case
             * rather than a rare one — and it used to be dropped on the floor,
             * leaving the node convinced it was never heard. It WAS heard:
             * record that so the next wave doesn't re-beacon for nothing.
             * ("beacon cap" in the old wording here referred to a per-campaign
             * beacon count that no longer exists — see MeshNetwork.h.) */
            bNodeAckedThisCampaign = true;
            bLateAck               = true;
        }
        osMutexRelease(xRoleMutex);
    }
    if (bDoStop)
    {
        osTimerStop(xBeaconTimer);
        /* Which primary silenced us is the whole observable for the
         * cross-primary ack above: on a two-primary herd this shows whether a
         * node was stopped by the one it answered or by the other one. */
        MESHNETWORK_vLogBeaconEpisodeEnd("ACKED-BY", (uint16_t)(u32DreqId >> 16),
                                         u32Dreq, u8Beacons, i16Rssi, u32Src);
    }
    else if (bLateAck)
    {
        DBG_LOG("MeshNetwork: Late D-Ack from %04X - counted, no re-arm\r\n",
                (unsigned)(u32DreqId >> 16));
    }
}

/* B4: stop whatever dreq this node is currently beaconing (campaign end on a
 * secondary — the caller doesn't know the node's internal beacon dreq). */
void MESHNETWORK_vStopBeaconingSelf(void)
{
    bool     bDoStop   = false;
    uint32_t u32Dreq   = 0U;
    uint8_t  u8Beacons = 0U;
    int16_t  i16Rssi   = 0;
    uint32_t u32Src    = 0U;
    if (osMutexAcquire(xRoleMutex, 100) == osOK)
    {
        /* Snapshot before the stop clears them - see
         * MESHNETWORK_vLogBeaconEpisodeEnd. */
        u32Dreq   = u32NodeBeaconDreqId;
        u8Beacons = u8NodeBeaconSeq;
        BEST_vGet(&i16Rssi, &u32Src);
        bDoStop = MESHNETWORK_bStopBeaconingLocked(u32NodeBeaconDreqId);
        osMutexRelease(xRoleMutex);
    }
    if (bDoStop)
    {
        osTimerStop(xBeaconTimer);
        /* This is the un-acked outcome: the window closed and nobody ever
         * silenced us. beacons= is then the whole airtime this node spent
         * unheard, which is the number worth watching at herd scale. */
        MESHNETWORK_vLogBeaconEpisodeEnd("CAMPAIGN-END", 0U,
                                         u32Dreq, u8Beacons, i16Rssi, u32Src);
    }
}

static void MESHNETWORK_vStartBeaconing(uint32_t u32DreqId, uint8_t u8HopCount)
{
    bool     bDoStart      = false;
    bool     bReanchored   = false;
    uint32_t u32PrevDreq   = 0U;
    uint8_t  u8PrevBeacons = 0U;
    int16_t  i16PrevRssi   = 0;
    uint32_t u32PrevSrc    = 0U;
    if (osMutexAcquire(xRoleMutex, 100) == osOK)
    {
        if (!(bNodeBeaconing && u32NodeBeaconDreqId == u32DreqId))
        {
            /* Replacing an episode that was still running (a newer wave from
             * the same primary). That ended an episode without any stop path,
             * so it used to leave no trace at all - and it is the one case
             * where the backoff is deliberately thrown away, so it is worth
             * being able to count. */
            if (bNodeBeaconing)
            {
                bReanchored     = true;
                u32PrevDreq     = u32NodeBeaconDreqId;
                u8PrevBeacons   = u8NodeBeaconSeq;
                BEST_vGet(&i16PrevRssi, &u32PrevSrc);
            }
            bNodeBeaconing         = true;
            u32NodeBeaconDreqId    = u32DreqId;
            u8NodeHopCount         = u8HopCount;
            eNodeRole              = NODE_ROLE_BEACONING;
            /* Fresh episode: back to the fast cadence. This is what gives a
             * node re-anchoring onto a newer dreq, or re-arming on a later
             * wave, a prompt first answer instead of inheriting the decayed
             * interval of the episode it just left. Reset HERE, inside the
             * same lock that flips bNodeBeaconing, because the re-arming site
             * runs on the higher-priority MeshTx task and would otherwise be
             * able to read the old count. */
            u8NodeBeaconSeq        = 0U;
            bDoStart               = true;
        }
        osMutexRelease(xRoleMutex);
    }
    if (bReanchored)
        MESHNETWORK_vLogBeaconEpisodeEnd("REANCHOR", 0U, u32PrevDreq,
                                         u8PrevBeacons, i16PrevRssi, u32PrevSrc);

    if (bDoStart)
    {
        /* Periodic retries at interval(0); MESHNETWORK_vArmBeaconTimer takes
         * the cadence over from the second beacon on. Retried once on failure,
         * unlike those re-arms: there is no already-running timer to fall back
         * on here, so a dropped command (osTimerStart passes a block time of 0
         * to a 10-entry timer command queue) would leave the node mute for the
         * rest of the wave after its one immediate beacon, with nothing in the
         * log to say so. */
        if (osTimerStart(xBeaconTimer, MESH_BEACON_BASE_MS) != osOK &&
            osTimerStart(xBeaconTimer, MESH_BEACON_BASE_MS) != osOK)
            DBG_LOG("MeshNetwork: beacon timer start FAILED - one beacon only this wave\r\n");
        /* ...plus R1: fire the FIRST beacon immediately (built on the MeshTx
         * full stack), not after a full interval. */
        if (xMeshTxTaskHandle != NULL)
            osThreadFlagsSet(xMeshTxTaskHandle, MESH_TX_FLAG_BEACON);
        DBG_LOG("MeshNetwork: Start beaconing dreq=%08X\r\n", u32DreqId);
    }
}

static void NEIGHBOR_vToDiscovered(const NeighborEntry_t *ptE, MeshDiscoveredNeighbor_t *ptOut)
{
    memset(ptOut, 0, sizeof(*ptOut));
    ptOut->u32DeviceId      = ptE->u32DeviceId;
    ptOut->u8HopCount       = ptE->u8HopCount;
    ptOut->i16Rssi          = ptE->i16Rssi;
    ptOut->u16BatMv         = ptE->u16BatMv;
    ptOut->u8Wave           = ptE->u8DreqWaveDiscovered;
    ptOut->u8MoveState      = ptE->u8MoveState;
    ptOut->u8FwPatch        = ptE->u8FwPatch;
    ptOut->bGpsValid        = ptE->bGpsValid;
    ptOut->i32LatUDeg       = ptE->i32LatUDeg;
    ptOut->i32LonUDeg       = ptE->i32LonUDeg;
    ptOut->u32BestRssiSrcId = ptE->u32BestRssiSrcId;
    ptOut->u16MoveCnt       = ptE->u16MoveCnt;
}

void MESHNETWORK_vSpillAckedNeighbors(void)
{
    if (DEVICE_DISCOVERY_eGetDeviceRole() != DEVICE_ROLE_PRIMARY) return;

    /* Cheap no-op check first, so the 500 ms poll costs nothing on a tick
     * with no fresh ack: no spill mutex, no flash. */
    bool bAny = false;
    if (osMutexAcquire(xNeighborTableMutex, 100) != osOK) return;
    for (uint16_t i = 0; (i < u16NeighborCount) && !bAny; i++)
        bAny = tNeighborTable[i].bAcked;
    osMutexRelease(xNeighborTableMutex);
    if (!bAny) return;

    if (osMutexAcquire(xNeighborSpillMutex, 500) != osOK) return;
    if (!bUnionFrozen)
        NEIGHBOR_vSpill(false);
    osMutexRelease(xNeighborSpillMutex);
}

void MESHNETWORK_vFinalizeDiscovered(void)
{
    if (osMutexAcquire(xNeighborSpillMutex, osWaitForever) != osOK) return;
    bUnionFrozen = true;
    NEIGHBOR_vSpill(true);

    /* No tag may reach the fr9 twice (it and the server key on the id).
     * First, anything the spill could not move (store full or failing) is
     * uploaded from RAM, so any older store record of it goes. The table is
     * stable here: frozen, and only the parser inserts, which the freeze
     * stops. Then the store keeps only the newest record of each tag - which
     * only finds anything if a flash read failed during a take-back. */
    uint16_t u16Dropped = 0U;
    for (uint16_t i = 0; i < u16NeighborCount; i++)
        u16Dropped = (uint16_t)(u16Dropped + DISCSTORE_u16Exclude(tNeighborTable[i].u32DeviceId));
    u16Dropped = (uint16_t)(u16Dropped + DISCSTORE_u16Dedupe());

    const uint16_t u16Left   = u16NeighborCount;
    const uint16_t u16Stored = DISCSTORE_u16GetCount();
    osMutexRelease(xNeighborSpillMutex);

    /* The parser's stack low-water mark rides along: it is the task that
     * does the take-back scans, and this line is once per campaign. */
    DBG_LOG("MeshNetwork: union finalised: %u in store, %u left in RAM, %u taken back, %u duplicate(s) dropped%s, parser stack free %lu B\r\n",
            (unsigned)u16Stored, (unsigned)u16Left, (unsigned)u16StatTakenBack,
            (unsigned)u16Dropped,
            DISCSTORE_bWasFull() ? ", store FULL" : "",
            (unsigned long)osThreadGetStackSpace(xParserTaskHandle));
}

bool MESHNETWORK_bGetDiscoveredNeighbor(uint16_t u16Index, MeshDiscoveredNeighbor_t *ptOut)
{
    bool bOk = false;
    if (osMutexAcquire(xNeighborSpillMutex, 1000) != osOK) return false;

    const uint16_t u16Stored = DISCSTORE_u16GetCount();
    if (u16Index < u16Stored)
    {
        NeighborEntry_t tE;
        bOk = DISCSTORE_bGet(u16Index, &tE);
        if (bOk) NEIGHBOR_vToDiscovered(&tE, ptOut);
    }
    else if (osMutexAcquire(xNeighborTableMutex, 100) == osOK)
    {
        /* Whatever the final spill could not move (store full or failing). */
        const uint16_t u16Ram = (uint16_t)(u16Index - u16Stored);
        if (u16Ram < u16NeighborCount)
        {
            NEIGHBOR_vToDiscovered(&tNeighborTable[u16Ram], ptOut);
            bOk = true;
        }
        osMutexRelease(xNeighborTableMutex);
    }

    osMutexRelease(xNeighborSpillMutex);
    return bOk;
}

void MESHNETWORK_vClearDiscoveredNeighbors(void)
{
    if (osMutexAcquire(xNeighborSpillMutex, osWaitForever) != osOK) return;
    DISCSTORE_vReset();
    NEIGHBOR_vClearAll();
    u8MaxWaveDiscovered = 0U;
    u16StatTakenBack    = 0U;
    bUnionFrozen        = false;
    osMutexRelease(xNeighborSpillMutex);
}

bool MESHNETWORK_bHasUnackedNeighbors(void)
{
    bool bAny = false;
    if (osMutexAcquire(xNeighborTableMutex, 100) == osOK)
    {
        for (uint16_t i = 0; i < u16NeighborCount; i++)
        {
            /* Un-acked AND still inside its try budget. Without the second
             * test a node whose acks can never reach it holds every wave open
             * for the full MESH_DISCOVERY_UNACKED_HOLD_MS, forever - see
             * MESH_ACK_TRIES_MAX. */
            if (!tNeighborTable[i].bAcked &&
                tNeighborTable[i].u8AckTries < MESH_ACK_TRIES_MAX)
            {
                bAny = true;
                break;
            }
        }
        osMutexRelease(xNeighborTableMutex);
    }
    return bAny;
}

uint16_t MESHNETWORK_u16GetBeaconsHeard(void) { return u16StatBeaconsHeard; }

uint16_t MESHNETWORK_u16GetUnackedCount(void)
{
    uint16_t u16Count = 0U;
    if (osMutexAcquire(xNeighborTableMutex, 100) == osOK)
    {
        for (uint16_t i = 0; i < u16NeighborCount; i++)
            if (!tNeighborTable[i].bAcked) u16Count++;
        osMutexRelease(xNeighborTableMutex);
    }
    return u16Count;
}

void MESHNETWORK_vLogUnackedNeighbors(void)
{
    /* Formats into one line rather than one line per node: at 30-50 nodes a
     * line each would swamp the campaign narrative, and the interesting case
     * is a SHORT list. Truncates rather than overrunning - if the roster is
     * long enough to truncate, the count in the header is the real signal. */
    char     acLine[160];
    unsigned uLen  = 0U;
    uint16_t u16N  = 0U;
    bool     bTrunc = false;

    if (osMutexAcquire(xNeighborTableMutex, 100) != osOK) return;
    for (uint16_t i = 0; i < u16NeighborCount; i++)
    {
        if (tNeighborTable[i].bAcked) continue;
        u16N++;
        int iW = snprintf(&acLine[uLen], sizeof(acLine) - uLen, "%04X(t=%u) ",
                          (unsigned)tNeighborTable[i].u32DeviceId,
                          (unsigned)tNeighborTable[i].u8AckTries);
        if (iW <= 0 || (unsigned)iW >= (sizeof(acLine) - uLen)) { bTrunc = true; break; }
        uLen += (unsigned)iW;
    }
    osMutexRelease(xNeighborTableMutex);

    if (u16N == 0U)
    {
        DBG_LOG("MeshNetwork: unacked at end: none\r\n");
        return;
    }
    acLine[uLen] = '\0';
    DBG_LOG("MeshNetwork: unacked at end: %u of %u in RAM: %s%s\r\n",
            (unsigned)u16N, (unsigned)u16NeighborCount, acLine,
            bTrunc ? "..." : "");
}

uint16_t MESHNETWORK_u16GetNeighborCount(void)
{
    /* RAM plus store, read under the spill mutex so a tag halfway through a
     * spill (already in the store, not yet out of RAM) is not counted twice. */
    uint16_t u16Count = 0U;
    if (osMutexAcquire(xNeighborSpillMutex, 500) == osOK)
    {
        if (osMutexAcquire(xNeighborTableMutex, 100) == osOK)
        {
            u16Count = u16NeighborCount;
            osMutexRelease(xNeighborTableMutex);
        }
        u16Count = (uint16_t)(u16Count + DISCSTORE_u16GetCount());
        osMutexRelease(xNeighborSpillMutex);
    }
    return u16Count;
}

uint8_t MESHNETWORK_u8GetMaxDiscoveredWave(void)
{
    return u8MaxWaveDiscovered;
}

/* Only the five real intervals are accepted (review F26, 2026-11-13). The old
 * test was "<= WAKEUP_INTERVAL_MAX_COUNT", which let 0 through: the enum
 * starts at 1, so 0 indexes the unset slot of u8CurrentWakeupIntervalMin and
 * reads back as a 0-minute interval that DeviceDiscovery then divides by. */
void MESHNETWORK_vSetWakeupInterval(WakeupInterval tNewInterval)
{
    if (tNewInterval >= WAKEUP_INTERVAL_15_MIN && tNewInterval <= WAKEUP_INTERVAL_240_MIN)
        tCurrentWakeupInterval = tNewInterval;
}
WakeupInterval MESHNETWORK_tGetWakeupInterval(void) { return tCurrentWakeupInterval; }

/* Never returns 0. Every caller multiplies this by 60 and divides or takes a
 * modulo by the result (DeviceDiscovery's slot and flush-boundary
 * arithmetic), so a zero here is a divide by zero. The setter already keeps
 * the state valid; this is the backstop in case anything ever writes
 * tCurrentWakeupInterval another way. */
uint8_t MESHNETWORK_u8GetWakeupInterval(void)
{
    uint8_t u8Min = 0U;
    if (tCurrentWakeupInterval >= WAKEUP_INTERVAL_15_MIN &&
        tCurrentWakeupInterval <= WAKEUP_INTERVAL_240_MIN)
        u8Min = u8CurrentWakeupIntervalMin[tCurrentWakeupInterval];
    return (u8Min != 0U) ? u8Min : u8CurrentWakeupIntervalMin[WAKEUP_INTERVAL_15_MIN];
}

void MESHNETWORK_vSetDiscoveryMode(DiscoveryMode_e eMode)
{
    if (eMode == DISCOVERY_MODE_ADVANCED || eMode == DISCOVERY_MODE_LORAWAN)
        eCurrentDiscoveryMode = eMode;
}
DiscoveryMode_e MESHNETWORK_eGetDiscoveryMode(void) { return eCurrentDiscoveryMode; }

/* Setting locks - see MeshNetwork.h. Plain RAM statics, zero at every boot,
 * which is the "a reboot always unlocks" guarantee: nothing persists them.
 * Written by the kernel task, read by the AppTask and the parser task; a
 * bool store is atomic on this core, and a lock landing one TimeSync late is
 * harmless. */
static volatile bool bWakeupIntervalLocked = false;
static volatile bool bDiscoveryModeLocked  = false;

void MESHNETWORK_vLockWakeupInterval(bool bLock) { bWakeupIntervalLocked = bLock; }
bool MESHNETWORK_bWakeupIntervalLocked(void)     { return bWakeupIntervalLocked; }
void MESHNETWORK_vLockDiscoveryMode(bool bLock)  { bDiscoveryModeLocked = bLock; }
bool MESHNETWORK_bDiscoveryModeLocked(void)      { return bDiscoveryModeLocked; }

bool MESHNETWORK_bApplyRemoteWakeupInterval(WakeupInterval tNewInterval)
{
    if (bWakeupIntervalLocked) return false;
    MESHNETWORK_vSetWakeupInterval(tNewInterval);
    return true;
}

bool MESHNETWORK_bApplyRemoteDiscoveryMode(DiscoveryMode_e eMode)
{
    if (bDiscoveryModeLocked) return false;
    MESHNETWORK_vSetDiscoveryMode(eMode);
    return true;
}

void MESHNETWORK_vSetGpsEnabled(bool bEnabled) { bCurrentGpsEnabled = bEnabled; }
bool MESHNETWORK_bGetGpsEnabled(void)          { return bCurrentGpsEnabled; }

/* The LED setting lives in the HAL, which owns the LEDs (and has to read it
 * from the idle hook); this is only the system-settings face of it, next to
 * the GPS flag it travels with. Logged on a change only. */
void MESHNETWORK_vSetLedsEnabled(bool bEnabled)
{
    if (bEnabled == HAL_SYSTEM_bIndicatorLedsEnabled()) return;
    HAL_SYSTEM_vSetIndicatorLedsEnabled(bEnabled);
    DBG_LOG("MeshNetwork: LEDs %s by system setting\r\n", bEnabled ? "enabled" : "disabled");
}
bool MESHNETWORK_bGetLedsEnabled(void)         { return HAL_SYSTEM_bIndicatorLedsEnabled(); }

uint32_t MESHNETWORK_u32GetLastBeaconHeardTick(void)    { return tLastBeaconHeardTick;       }
uint32_t MESHNETWORK_u32GetLastDiscoveryPktTick(void)   { return u32LastDiscoveryPktTick;    }

void MESHNETWORK_vStartPrimaryAck(void)
{
    if (xPrimaryAckTimer != NULL)
        osTimerStart(xPrimaryAckTimer, MESH_PRIMARY_ACK_INTERVAL_MS);
}
void MESHNETWORK_vStopPrimaryAck(void)
{
    if (xPrimaryAckTimer != NULL)
        osTimerStop(xPrimaryAckTimer);
}

void MESHNETWORK_vResetTimeSyncAccepted(void)
{
    bTimeSyncAcceptedThisWake = false;
}

void MESHNETWORK_vResetNodeRole(void)
{
    if (osMutexAcquire(xRoleMutex, 100) == osOK)
    {
        bNodeBeaconing         = false;
        u32NodeBeaconDreqId    = 0;
        eNodeRole              = NODE_ROLE_UNKNOWN;
        /* Fresh campaign: forget who we beaconed to and whether we were
         * acked, so the per-wave re-arm starts from a clean slate. */
        u32LastBeaconDreqId    = 0;
        bNodeAckedThisCampaign = false;
        u8NodeBeaconSeq        = 0U;   /* and the backoff cadence with them */
        osMutexRelease(xRoleMutex);
    }

    /* Drop the stay-awake latch and the DReq dedup history together: both are
     * per-campaign. Keeping either would make the NEXT campaign either skip
     * its silence timeout with no evidence, or refuse to relay a wave-1 flood
     * whose id happened to repeat. */
    bCampaignHeard = false;
    if (osMutexAcquire(xForwardRingMutex, 100) == osOK)
    {
        u8DreqSeenHead  = 0U;
        u8DreqSeenCount = 0U;
        u16DreqFwdCnt   = 0U;   /* forward budgets are per-campaign too */
        /* And the beacon/ack ring, which until now was only ever cleared at
         * MESHNETWORK_vInit. Ids do not repeat across campaigns (the counter
         * only increments), so stale entries could not cause a false "seen" -
         * they just occupied slots that this campaign's traffic needs, which
         * is exactly the resource the fold above went to some trouble to buy. */
        tForwardRing.u8Head  = 0U;
        tForwardRing.u8Count = 0U;
        osMutexRelease(xForwardRingMutex);
    }

    /* A node that heard a campaign but never beaconed is not covered by the
     * reset in bStopBeaconingLocked, so without this it carries the previous
     * campaign's best RSSI — and now a stale sender id with it — into the next
     * one, and would report a neighbour it has not heard from this wake. */
    BEST_vReset();

    osTimerStop(xBeaconTimer);   /* outside the lock */
}

bool MESHNETWORK_bCampaignHeard(void)
{
    return bCampaignHeard;
}

void MESHNETWORK_vSetCampaignOpen(bool bOpen)
{
    if (bOpen)
    {
        bLateDreqLogged = false;
    }
    else
    {
        u32CampaignClosedTick = osKernelGetTickCount();
    }
    bCampaignOpen = bOpen;
}

/* Radio-test support. The worker exists in every build that calls
 * MESHNETWORK_vInit; the runtime test checks this before entering rather than
 * beaconing into a task that is not there. */
bool MESHNETWORK_bTxWorkerReady(void)
{
    return (xMeshTxTaskHandle != NULL);
}

/* Everything this node has queued for the air has left the radio: nothing in
 * the mesh queue, nothing held by the TX worker through its jitter, nothing in
 * the radio's own queue or in carrier sense. A packet whose sender is about to
 * reset needs all four - the queue count alone reads empty for the whole
 * jitter delay, which is how a secondary's OTA "verified" report was lost on
 * 2026-12-17 (see FOTA_vSecondaryReceive). */
bool MESHNETWORK_bTxDrained(void)
{
    if ((xMeshTxQueue != NULL) && (osMessageQueueGetCount(xMeshTxQueue) != 0U))
        return false;
    if (bMeshTxHolding)
        return false;
    return LORARADIO_bTxQuiet(0U);
}

/* Nudge the TX worker so it goes round its loop once and re-evaluates how long
 * it should block. Used on radio-test entry: by then every path that would
 * normally wake this task is gated off, so without a poke it would sit on
 * osWaitForever and the test's beacon deadline would never be picked up. */
void MESHNETWORK_vWakeTxWorker(void)
{
    if (xMeshTxTaskHandle != NULL)
        osThreadFlagsSet(xMeshTxTaskHandle, MESH_TX_FLAG_QUEUE);
}

/* R6: drop any TX still queued (e.g. a late-jittered forward from the previous
 * campaign) so it can't fire at the start of the next one. Call on wake.
 *
 * bKeepTimeSync re-queues a TimeSync frame instead of dropping it. Pass it at
 * CAMPAIGN END, never on the wake flush: this flush also runs at campaign end,
 * and on a secondary the campaign ends the instant a TimeSync is received -
 * while that node's own relay of it is still sitting out its TX jitter. So the
 * node that had just been served destroyed the copy the nodes behind it were
 * waiting for, every time, and only a node whose campaign had
 * already ended for some other reason ever relayed one. That is the shape of
 * the field data: the 1-hop secondary heard its TimeSync in 6 of 7 wakes,
 * while the 3-hop and 5-hop ones heard it in 4. Holding a relay back costs a
 * fraction of the post-campaign delay - the secondary then waits 5 s before
 * deep-sleeping the radio, which covers the second airing's window too - and
 * this is the one packet the whole mesh depends on.
 *
 * The wake flush must NOT keep it. A relay that outlived the post-campaign
 * delay (carrier sense can hold a packet ~5 s past a ~2.6 s ready tick) would
 * otherwise sit in the queue through deep sleep and go on air a whole wake
 * interval later, handing a secondary that missed the original a timestamp
 * 15 minutes in the past - the dedup on the receiver only rejects a TimeSync
 * it has ALREADY seen, so a node that missed it would apply it. */
void MESHNETWORK_vFlushTxQueue(bool bKeepTimeSync)
{
    if (xMeshTxQueue == NULL) return;
    MeshTxItem_t tItem;
    uint8_t u8Kept = 0U;
    /* Bounded by the queue length rather than draining until empty: every
     * iteration removes one item and only a TimeSync goes back, so the loop
     * cannot re-examine what it has kept. */
    for (uint8_t u8i = 0U; u8i < MESH_TX_QUEUE_LEN; u8i++)
    {
        if (osMessageQueueGet(xMeshTxQueue, &tItem, NULL, 0) != osOK) break;

        if (bKeepTimeSync && tItem.u16Len > 0U &&
            tItem.u8Buf[0] == (uint8_t)MeshPktType_TimeSync &&
            osMessageQueuePut(xMeshTxQueue, &tItem, 0, 0) == osOK)
        {
            u8Kept++;
            continue;
        }

        /* Counted, not silent: a flush that routinely discards a lot is the
         * signature of a node queueing relays faster than the channel drains
         * them - the condition that used to leave it deaf for minutes. */
        if (u16StatTxDropped < UINT16_MAX) u16StatTxDropped++;
    }

    if (u8Kept > 0U)
    {
        /* Something is still due out, so make sure the worker drains it. */
        if (xMeshTxTaskHandle != NULL)
            osThreadFlagsSet(xMeshTxTaskHandle, MESH_TX_FLAG_QUEUE);
        DBG_LOG("MeshNetwork: TX flush kept %u queued TimeSync\r\n",
                (unsigned)u8Kept);
    }
}

void MESHNETWORK_vIncrDreqWaveCnt(void) { u8PrimaryDreqWaveCnt++; }
void MESHNETWORK_vResetDreqWaveCnt(void)
{
    u8PrimaryDreqWaveCnt = 0;
    u16StatDReqHeard      = 0U;
    u16StatBeaconsHeard   = 0U;
    u16StatAcksHeard      = 0U;
    u16StatMsgsForwarded  = 0U;
    u16StatTxDropped      = 0U;
    DIAG_RESET();
}

/* One-line campaign traffic summary in place of a DBG_LOG per packet —
 * call at campaign end (or wave end, if a per-wave breakdown is wanted)
 * from DeviceDiscovery.c. Does not reset the counters itself; call
 * MESHNETWORK_vResetDreqWaveCnt() to start a fresh campaign's tally. */
void MESHNETWORK_vLogCampaignStats(const char *pcTag)
{
    /* cadTmo: CAD attempts that timed out this campaign — the congestion
     * indicator that used to be one DBG_LOG line per occurrence. Read-and-
     * clear, so each campaign reports only its own. */
    /* dreqHeard/jitterMax record the density signal and the TX jitter window it
     * produced, so the field logs show whether MESH_TX_JITTER_BUSY_MS actually
     * widened at scale instead of leaving it to be inferred. */
    DBG_LOG("MeshNetwork: %s stats - DReq heard=%u beacons heard=%u acks heard=%u forwarded=%u cadTmo=%u txDrop=%u jitterMax=%lu\r\n",
            pcTag, (unsigned)u16StatDReqHeard, (unsigned)u16StatBeaconsHeard,
            (unsigned)u16StatAcksHeard, (unsigned)u16StatMsgsForwarded,
            (unsigned)LORARADIO_u16GetAndClearCadTimeouts(),
            /* Both layers' discards in one figure: mesh-queue drops/flushes
             * plus the radio layer's aged-out and flushed packets. */
            (unsigned)(u16StatTxDropped + LORARADIO_u16GetAndClearTxStaleDrops()),
            (unsigned long)MESHNETWORK_u32GetTxJitterCeilingMs());

#ifdef ENABLE_MESH_DIAG_COUNTERS
    /* Second line rather than a longer first one: the production line is
     * already at the width a flash-log record wants to be, and these are a
     * field-test extra that a production log will never carry. */
    DBG_LOG("MeshNetwork: %s diag - fwdBeacon=%u fwdDreq=%u fwdAck=%u fwdTs=%u dedupeHit=%u bpSkipBeacon=%u keepAlive=%u\r\n",
            pcTag, (unsigned)u16DiagFwdBeacon, (unsigned)u16DiagFwdDreq,
            (unsigned)u16DiagFwdAck, (unsigned)u16DiagFwdTs,
            (unsigned)u16DiagDedupeHit, (unsigned)u16DiagBpSkipBeacon,
            (unsigned)u16DiagKeepAlive);
#endif
}

/* Small OTA responses (PrepAck/Report) ride the normal jittered mesh TX
 * queue — the jitter de-correlates many secondaries answering one OtaPrep,
 * exactly as it does for discovery beacons. */
bool MESHNETWORK_bSendOtaResponse(const uint8_t *buf, uint16_t len)
{
    return MESHNETWORK_bSendPacket(buf, len);
}

__attribute__((weak)) void MESHNETWORK_vOnFrKernelPacket(const uint8_t *buf, uint8_t len)
{
    (void)buf; (void)len;
}

__attribute__((weak)) void MESHNETWORK_vOnPresence(const uint8_t *buf, uint8_t len, int16_t i16Rssi)
{
    (void)buf; (void)len; (void)i16Rssi;
}
