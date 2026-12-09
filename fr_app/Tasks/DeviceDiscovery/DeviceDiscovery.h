/*
 * DeviceDiscovery.h
 *
 * Application task that orchestrates the LoRa mesh discovery campaign,
 * GPS fix acquisition, and data upload to the logger.
 *
 * Uses CMSIS-RTOS v2 throughout.
 * The wake-up event uses an osEventFlags object (DISCOVERY_WAKEUP_BIT).
 * Time-sync notifications from MeshNetwork arrive as thread flags
 * (DEVICE_DISCOVERY_NOTIFY_TIMESYNC) on the AppTask thread.
 */

#ifndef TASKS_DEVICEDISCOVERY_DEVICEDISCOVERY_H_
#define TASKS_DEVICEDISCOVERY_DEVICEDISCOVERY_H_

#include <stdbool.h>

#include "cmsis_os2.h"
#include "MeshNetwork.h"
#include "FrKernel_Config.h"   /* kernel connect-window lengths */

/* ---- Discovery timing ---- */
#define APP_WAKEUP_BUFFER_MS                (5  * 1000)   /* buffer after sync wake-up   */
#define APP_DISCOVERY_WINDOW_TIMEOUT_MS     (205 * 1000)  /* hard cap on a campaign      */

/* Boot window: for this long after boot the MCU is held out of STOP2 (when the
 * debug-UART kernel is built in), so a production station or a bench operator
 * can open a UART kernel session before the unit goes to sleep - STOP2 parks
 * the debug UART pins, and a sleeping unit cannot hear the first command.
 * Once a session is open the kernel holds the device on its own.
 *
 * At the end of the window - or, on a secondary, once the boot GPS fix below
 * has also ended, if that is later - a secondary that is not yet in service
 * (settings field inService) enters production sleep. 30 s covers a cold boot - the GPS
 * and flash self-tests alone take a few seconds - plus a station that starts
 * talking only once it has seen the boot banner. It costs a unit in the field
 * 30 s of being awake per reset, which is noise next to one campaign. */
#define APP_BOOT_WINDOW_MS                  (30 * 1000)

/* Boot GPS fix (secondary): every boot starts a GNSS session with this TTFF
 * timeout, and the device enters its mode - production sleep, or the
 * discovery schedule - only once that session has ended (fix, timeout, or
 * cancelled by a kernel session). The RTC is not kept across a reset, so a
 * secondary otherwise boots at 1970 and keeps the wrong time until a TimeSync
 * or the next pre-trigger fix; the session sets it from GPS (on the fix, or
 * from RMC time at the timeout). 300 s matches the production-sleep exit fix
 * and covers a cold start under a clear sky with a wide margin. Costs one
 * GNSS session per reset, about 2 mAh at worst. Added 2026-12-09 so a unit
 * powered up outdoors, away from the bench cable, takes a fix by itself. */
#define DEVICE_DISCOVERY_BOOT_GPS_TIMEOUT_S 300U

/* Secondary campaign-end (R3): once the mesh has been silent (no discovery
 * packet from any primary) for this long AND the node is not beaconing, end the
 * campaign instead of waiting out the 205 s hard cap. Polled at this cadence.
 *
 * This window is also how early a secondary can wake and still hear wave 1:
 * both roles wait APP_WAKEUP_BUFFER_MS before starting, so a node whose clock
 * runs ahead of the primary's by more than this has given up before the first
 * DReq goes out. Later waves only help nodes that wake late. 10 -> 20 s after
 * a 14 s fr9/GPS clock split (bench, 2026-09-30) took two tags out of every
 * campaign. The cost falls on out-of-range nodes, which now stay awake 10 s
 * longer on every wake. */
#define APP_SECONDARY_SILENCE_MS           (20 * 1000)   /* radio-silence end window    */
#define APP_SECONDARY_POLL_MS              250U          /* secondary wait poll cadence */

/* LoRaWAN mode, secondary: how long a wake waits for the primary's TimeSync.
 * In LoRaWAN mode the primary runs no campaign - it goes straight to its fr9
 * session (connect <= 3 s, AT+TSREQ <= 2 s, AT+SETREQ <= 10 s) and sends the
 * TimeSync, second airing up to 2.6 s after the first. From the secondary's
 * campaign start (both roles wait out APP_WAKEUP_BUFFER_MS first) that is
 * ~4 s typically and ~18 s worst case; 30 s leaves room for a relayed copy
 * to reach a tag or two hops behind it. Every LoRaWAN-mode wake that hears
 * no primary at all - the tag has wandered out of mesh range, which LoRaWAN
 * mode otherwise copes with fine - costs this much radio-on, so it is kept
 * no longer than that.
 *
 * This replaces the silence rule, which cannot work here: with no DReq and
 * no beacons there is no traffic to be "silent" relative to, so it ended the
 * wake at campaign start + APP_SECONDARY_SILENCE_MS, before the TimeSync was
 * even sent - basic mode's tags missed their TimeSync that way. A tag that
 * hears a DReq (an advanced-mode primary nearby) keeps the advanced rules. */
#define APP_LORAWAN_TIMESYNC_WAIT_MS       (30 * 1000)

/* Ceiling on DReq waves per campaign. Each wave advances the discovery frontier
 * by one ring (only acked nodes relay, so wave N reaches depth N), which makes
 * this the maximum discoverable herd depth.
 *
 * Stays at 6, now with a budget that can actually run all six. The wave-listen
 * floor scales with proven depth (MESH_DISCOVERY_WAVE_ALLOWANCE_MS: 8 s at
 * ring 1 climbing 4 s/ring to the 27 s cap by ring 5), because the round trip
 * out to the frontier and back is superlinear (measured: 2, 3, 4, 8, 21 s to
 * rings 1-5). Summing the worst-case per-wave cost (scaled floor + one idle
 * tail):
 *
 *     wave   1    2    3    4    5    6      -> cumulative
 *     ms   13k  17k  21k  25k  29k  32k        137k
 *
 * All six now fit under APP_PRIMARY_CAMPAIGN_MAX_MS (140 s) with ~3 s to spare;
 * that budget - and the secondary window it sits under - was raised so wave 6
 * is reachable for the deep herd instead of the campaign ending mid wave-5 the
 * way 110 s + an 18 s floor cap did (241F, ring 5, missed its wave by 5 s and
 * the barren wave ended the campaign). A 7-ring herd still needs more than
 * this; 6 is the ceiling the current budget honestly funds. The
 * MESH_WAVE_BUDGET_MS assert below makes any future disagreement between the
 * wave count and the budget a build error instead of a wave that silently never
 * runs. Costs little on a tight herd - the primary still ends a campaign once
 * two waves in a row turn up no new beacon (APP_PRIMARY_MIN_WAVES plus the
 * two-consecutive-barren rule in DeviceDiscovery.c), and the field herd
 * (4 rings) finishes by wave 4 in ~76 s with margin. */
#define APP_PRIMARY_MAX_WAVES              6U

/* Floor on DReq waves per campaign. A barren wave used to end the campaign
 * outright, which reads as "nobody is out there" but in the field also meant
 * "nobody answered in time": one campaign ended after ONE wave and 3 seconds
 * with 0 neighbours, while a 1-hop secondary was mid-cadence and two others
 * were relaying that very DReq (the primary's own stats line for it says
 * "DReq heard=3 beacons heard=0"). A DReq is one packet on a channel this
 * change set exists to decongest; three attempts at it cost little and remove
 * a whole-campaign failure mode.
 *
 * Scope this claim honestly: waves 2+ are relayed only by nodes that have been
 * ACKED (see MESHNETWORK_vHandleDReq), and a wave that heard no beacon
 * produced no acks and therefore no forwarders - so the forced waves are a
 * retry of the DIRECT earshot ring, not a way to reach the deep herd on a
 * silent wave 1. That is exactly what the 3 s campaign lost.
 *
 * MIN_WAVES is only the floor below which no barren wave may end the campaign;
 * above it, ending now also requires TWO barren waves in a row (see
 * DeviceDiscovery.c). A single quiet wave at the frontier - a deep node whose
 * one beacon that wave was lost to a collision - no longer ends a campaign that
 * has been steadily pushing outward.
 *
 * Field-confirmed 2026-09-09, a 9-node static test herd: three campaigns
 * (11:15, 11:45, 12:45) ended at the earliest point the wave2+wave3-both-
 * barren pair is legal, dropping 241F/221D/2D94 (2D94 alone routinely
 * first-answers wave 3-4, hops 4-7) a few seconds before they would have
 * answered. Discovery took 70-73 s those cycles (3-wave floor 12+16+20=48 s
 * + overhead) versus the usual 96-147 s - a dropped ring, not a fast
 * campaign.
 *
 * The wave2+wave3 pair is legal at any MIN_WAVES <= 3, so raising past 3 is
 * what closes that gap (pushes the earliest legal pair to wave3+wave4).
 * MIN_WAVES=2 below does NOT do that: it is unchanged from the original 3
 * for the wave2+wave3 pair, and additionally legalises wave1+wave2, which
 * is the direct-earshot pathological case ("0 neighbours, 3 s", above) this
 * floor exists to block in the first place. Set to 2 anyway, 2026-09-09, at
 * Ruan's explicit call after this tradeoff was raised - not a fix for the
 * 11:15/11:45/12:45 loss above; revisit if that pattern recurs at the
 * 30-node field mesh. */
#define APP_PRIMARY_MIN_WAVES              2U

/* Deadline for the primary's wave loop, measured from campaign start.
 *
 * The wave loop had no time bound at all - only the wave COUNT was capped, and
 * a wave ends on beacon silence, so a herd that keeps beaconing could hold the
 * primary past the point where its TimeSync is any use. It has to be a
 * deadline on the wave loop specifically, not on the whole wake, because
 * TimeSync is not sent at campaign end: the fr9 logger session runs first
 * (connect, AT+LOG with up to 3 attempts, AT+TSREQ, AT+SETREQ) and that is
 * ~55 s of blocking AT timeouts in the worst case.
 *
 * Both roles start their campaign clock after the same APP_WAKEUP_BUFFER_MS,
 * so the secondaries' windows close at campaign_start + APP_DISCOVERY_WINDOW_
 * TIMEOUT_MS (205 s). 140 s leaves ~10 s of margin on top of that worst-case
 * fr9 budget, so the TimeSync is queued while the herd is still listening even
 * on a bad wake.
 *
 * 110 -> 135 s (window 180 -> 205 s in lockstep, so the fr9/TimeSync margin is
 * unchanged): 135 s is what six waves at the deep-scaled floor now cost
 * (MESH_WAVE_BUDGET_MS = 134 s). The pair moved together on purpose - raising
 * the wave budget without moving the window would push TimeSync past the point
 * secondaries stop listening. The cost is real: an in-footprint node the
 * primary never acks stays awake up to 25 s longer per campaign (an
 * out-of-range node still bails at APP_SECONDARY_SILENCE_MS, unaffected).
 *
 * 135 -> 140 s, and this time the window did NOT move with it: the extra 5 s
 * comes out of the fr9/TimeSync margin (15 -> 10 s) instead. That is the
 * cheaper side to spend. The fr9 margin is only consumed on a wake that has
 * already hit the worst case - three failed AT+LOG attempts and a full
 * AT+SETREQ timeout - whereas raising APP_DISCOVERY_WINDOW_TIMEOUT_MS costs
 * every un-acked secondary 5 s more radio-on in EVERY campaign, on a
 * solar-charged tag. Ten seconds on top of an already-pathological 55 s fr9
 * session is enough; if it ever proves not to be, move the window rather than
 * trimming the wave budget back, because the budget is what funds wave 6.
 *
 * What bought the 5 s: MESH_DISCOVERY_MIN_WAVE_CAP_MS 24 -> 27 s, so the
 * deepest wave can still hear a ring-5 node whose only surviving copy of the
 * DReq was the second airing (MESH_DREQ_ORIGIN_AIRINGS). */
#define APP_PRIMARY_CAMPAIGN_MAX_MS        (140 * 1000)

_Static_assert(APP_PRIMARY_MIN_WAVES <= APP_PRIMARY_MAX_WAVES,
               "APP_PRIMARY_MIN_WAVES exceeds APP_PRIMARY_MAX_WAVES");
_Static_assert(APP_PRIMARY_CAMPAIGN_MAX_MS < APP_DISCOVERY_WINDOW_TIMEOUT_MS,
               "The primary must finish its waves before the secondaries' "
               "campaign window closes, with room for the fr9 session.");

/* Worst-case time to run every wave: each of APP_PRIMARY_MAX_WAVES waves can run
 * to its depth-scaled listen floor plus one idle tail before it ends, so the
 * whole loop costs SUM_{k=1..N}(floor(k) + IDLE), where
 * floor(k) = min(MIN_WAVE + (k-1)*ALLOWANCE, MIN_WAVE_CAP). The floor ramps
 * linearly until it saturates at the cap, so the sum splits into the ramp and a
 * flat tail; RAMP_STEPS is how many ALLOWANCE steps fit before the cap, so the
 * floor first reaches the cap at wave (RAMP_STEPS + 1).
 *
 * This exists so the wave count and the campaign budget cannot silently
 * disagree: raise APP_PRIMARY_MAX_WAVES past what the budget can run (or make a
 * wave more expensive) and this becomes a build error, not a wave that never
 * fires. See the table at APP_PRIMARY_MAX_WAVES.
 *
 * It models the QUIET case, which is the one the wave count depends on: a wave
 * that stops being answered costs its floor plus one idle tail. A wave still
 * being answered deliberately has no per-wave bound at all (see
 * MESH_DISCOVERY_UNACKED_HOLD_MS - cutting one off mid-answer resets the whole
 * mid-cadence herd's beacon backoff), so it can exceed its modelled cost and
 * APP_PRIMARY_CAMPAIGN_MAX_MS is what bounds it. So this assert guarantees the
 * wave COUNT is fundable on a quiet campaign, not that six waves always fit -
 * which is the right guarantee, because a campaign that runs out of budget
 * while the herd is still answering is spending it on exactly what it is
 * for. */
#define MESH_WAVE_FLOOR_RAMP_STEPS \
    ((MESH_DISCOVERY_MIN_WAVE_CAP_MS - MESH_DISCOVERY_MIN_WAVE_MS) / \
     MESH_DISCOVERY_WAVE_ALLOWANCE_MS)

#define MESH_WAVE_BUDGET_MS ( \
    ( (APP_PRIMARY_MAX_WAVES <= (MESH_WAVE_FLOOR_RAMP_STEPS + 1U)) \
      ? ( APP_PRIMARY_MAX_WAVES * MESH_DISCOVERY_MIN_WAVE_MS \
          + MESH_DISCOVERY_WAVE_ALLOWANCE_MS \
            * (APP_PRIMARY_MAX_WAVES * (APP_PRIMARY_MAX_WAVES - 1U) / 2U) ) \
      : ( (MESH_WAVE_FLOOR_RAMP_STEPS + 1U) * MESH_DISCOVERY_MIN_WAVE_MS \
          + MESH_DISCOVERY_WAVE_ALLOWANCE_MS \
            * (MESH_WAVE_FLOOR_RAMP_STEPS * (MESH_WAVE_FLOOR_RAMP_STEPS + 1U) / 2U) \
          + (APP_PRIMARY_MAX_WAVES - (MESH_WAVE_FLOOR_RAMP_STEPS + 1U)) \
            * MESH_DISCOVERY_MIN_WAVE_CAP_MS ) ) \
    + APP_PRIMARY_MAX_WAVES * MESH_DISCOVERY_IDLE_MS )

_Static_assert(MESH_WAVE_BUDGET_MS <= APP_PRIMARY_CAMPAIGN_MAX_MS,
               "APP_PRIMARY_MAX_WAVES cannot all run inside "
               "APP_PRIMARY_CAMPAIGN_MAX_MS at the depth-scaled wave floor + "
               "idle tail. Lower APP_PRIMARY_MAX_WAVES or the per-wave cost, or "
               "(last resort, costs fr9/TimeSync margin) raise the campaign "
               "budget.");

/* Secondary, flash backend only: once armed (see MESHNETWORK_vHandleTimeSync
 * auto-arm off the staged-fw version carried in TimeSync), how long to keep
 * listening for the OtaPrep the primary sends right after TimeSync in the
 * SAME wake (Fota's OTA_LORA_PREP_REPEATS * OTA_LORA_PREP_GAP_MS = 5 s of
 * repeats) before giving up and proceeding to sleep like normal. Bounded
 * deliberately short (not the whole distribute session) so an unarmed-
 * this-wake secondary never pays for it, and an armed one that doesn't hear
 * a prep this wake just tries again next wake. */
#define APP_OTA_PREP_WAIT_MS               15000U

/* GPS pre-trigger lead time: how many seconds before each scheduled wake the
 * wake-schedule task asks the GPS module for a fresh fix. The dispatcher runs
 * asynchronously; the AppTask never blocks waiting for it. */
/* 180 -> 150 s. A beacon may only carry a fix younger than
 * MESH_GPS_FIX_MAX_AGE_S (300 s), and the fix is taken by this pre-trigger, so
 * a 180 s lead left beacons GPS-valid only until about wake+120 s - the field
 * logs catch a tag flipping to gps=0 at wake+147 s mid-campaign, and its row
 * in the primary's union then carries Lat:0 Lon:0. Since this change set
 * deliberately lets a campaign run longer to find the deep tags, the fix has
 * to stay valid longer, and making it FRESHER at wake is the way to do that
 * without widening the staleness gate. 150 s still clears the 120 s TTFF
 * timeout the GPS session runs with (observed TTFF here: 8-34 s). */
#define DEVICE_DISCOVERY_GPS_PRETRIGGER_S   150U          /* 2.5 minutes            */

/* Kernel connect windows (kernelV2): how long a tag listens for a console's
 * CONNECT after the shake sequence (FRKERNEL_SHAKE_WINDOW_MS, 2 min) and at the
 * start of every discovery wake (FRKERNEL_WAKE_WINDOW_MS, 5 s) live in
 * fr_app/Worker/FrKernel/FrKernel_Config.h with the rest of the session
 * tuning. The wake window has to fit inside the quiet wake buffer: */
_Static_assert(FRKERNEL_WAKE_WINDOW_MS <= APP_WAKEUP_BUFFER_MS,
               "the discovery-wake kernel window must fit inside "
               "APP_WAKEUP_BUFFER_MS, before any campaign traffic");

/* Minimum time the fr9 attention line stays low when the primary drops the
 * logger session and reopens it (around the LoRa firmware distribute). The
 * fr9 polls the line from its main loop and debounces edges by 20 ms; a
 * shorter low could be missed and the reconnect would wait out a RDY that
 * never comes. */
#define DEVICE_DISCOVERY_LOGGER_RELINK_GAP_MS     1000U

/* Longest the end of a pass waits for the radio TX queue to empty before
 * deep-sleeping the chip. Covers one packet's worst carrier sense
 * (LORA_TX_CARRIER_WAIT_MS, 5 s) only partly on purpose: anything still
 * stuck after this is not going to get through and is dropped. */
#define DEVICE_DISCOVERY_TX_DRAIN_MAX_MS          3000U

/* osEventFlags bit — set by wakeup-schedule task to start a campaign */
#define DISCOVERY_WAKEUP_BIT                (1UL << 0)

/* osEventFlags bit — set by the shake sequence (Movement, via
 * DEVICE_DISCOVERY_vTriggerKernelWakeup) to wake the AppTask into the kernel
 * shake window instead of a campaign */
#define DISCOVERY_KERNEL_BIT                (1UL << 1)

/* osEventFlags bit — set by the wakeup-schedule task in LoRaWAN mode when a
 * report is due (see the LoRaWAN block in DEVICE_DISCOVERY_vCheckWakeup
 * ScheduleTask). The AppTask runs one LoRaWAN session (LORAWAN_bSendReport)
 * and goes straight back to sleep - no mesh campaign, no RX window. */
#define DISCOVERY_LORAWAN_UPLINK_BIT        (1UL << 2)

/* Thread flag bit — set by MeshNetwork when a TimeSync packet is received */
#define DEVICE_DISCOVERY_NOTIFY_TIMESYNC    (1UL << 0)

/* Thread flag bit — set by OtaUpdate when OTA session traffic needs the
 * AppTask (an OtaPrep announcement, or a chunk in the receive mailbox) */
#define DEVICE_DISCOVERY_NOTIFY_OTA         (1UL << 1)

/* Thread flag bit — set by FrKernel whenever a kernel session opens or closes,
 * so the AppTask reacts at once (abandon the campaign, leave the session loop)
 * rather than on its next poll */
#define DEVICE_DISCOVERY_NOTIFY_KERNEL      (1UL << 2)

/* Bit 3 of the AppTask's thread flags is LORAWAN_THREAD_FLAG (LoRaWan.h):
 * the LoRaWAN session runs on this task. */

/* ---- Logger driver macros ---- */
#define DEVICE_DISCOVERY_DRIVER_bConnectLogger()             FARMRANGER_bDeviceOn()
#define DEVICE_DISCOVERY_DRIVER_vDisconnectLogger()          FARMRANGER_vDeviceOff()
#define DEVICE_DISCOVERY_DRIVER_u64RequestTS()               FARMRANGER_u64RequestTimestamp()
#define DEVICE_DISCOVERY_DRIVER_bRequestSettings(pi, pm, pg, pl) FARMRANGER_bRequestSettings((pi), (pm), (pg), (pl))
/* AT+LOG (CSV) removed — primary speaks AT+BLOG only now.
 * Binary upload (AT+BLOG): same campaign, about half the bytes, CRC-checked -
 * and on the fr9 side it is what gets POSTed to the server, rather than only
 * scraped back out of an uploaded syslog. See the wire-format block in
 * Farmranger.h.
 * durationS: whole-discovery wall time in seconds, measured by the caller
 * (DeviceDiscovery.c's u32CampaignStartMs) — not something Farmranger.c has
 * any way to know on its own. */
#define DEVICE_DISCOVERY_bSendDiscoveryDataBin(items, size, durationS) \
    FARMRANGER_bBLogData(items, size, durationS)

/* ---- Production sleep state ---- */
typedef enum {
    PRODUCTION_READY  = 0,  /* initial state — normal operation (dev/test) */
    PRODUCTION_SLEEP  = 1,  /* super deep sleep, waiting for solar activation */
    PRODUCTION_ACTIVE = 2,  /* solar-activated, full discovery running */
} ProductionState_e;

/* ---- Public API ---- */
void               DEVICE_DISCOVERY_vInit(void);
void               DEVICE_DISCOVERY_vAppTask(void *pvParameters);
void               DEVICE_DISCOVERY_vConfigDeviceRole(void);
DeviceRole_e       DEVICE_DISCOVERY_eGetDeviceRole(void);
osThreadId_t       DEVICE_DISCOVERY_xGetTaskHandle(void);
void               DEVICE_DISCOVERY_vTriggerKernelWakeup(void);

/* FrKernel -> AppTask: a kernel session has opened (bOpened) or closed. */
void               DEVICE_DISCOVERY_vOnKernelSession(bool bOpened);

/* FrKernel -> AppTask: may the kernel send a presence beacon now? True only
 * while the device sits idle between scheduled wakes, in service and on a
 * normal battery: the AppTask is waiting for its next event (no campaign,
 * LoRaWAN report or kernel session in progress), no shake is pending, no radio
 * test runs, the boot window is over, and the unit is not in production
 * sleep. The radio layer separately refuses unless the chip is asleep. */
bool               DEVICE_DISCOVERY_bPresenceAllowed(void);

/* Super-deep sleep (secondary only): discovery, acc logging and scheduled
 * wakes all stop; the STOP2 indicator goes green. The two variants differ
 * only in what may wake the device again:
 *   bEnterProductionSleep — a rising panel level OR the shake sequence.
 *   bEnterSolarSleep      — the shake sequence ONLY, so a flat unit can take
 *                           a full charge off the panel with the whole system
 *                           disabled instead of waking as soon as the sun
 *                           hits it.
 * Both report PRODUCTION_SLEEP via eGetProductionState(). Both return false,
 * and do nothing, on a primary (no panel, no accelerometer to wake it). */
bool               DEVICE_DISCOVERY_bEnterProductionSleep(void);
bool               DEVICE_DISCOVERY_bEnterSolarSleep(void);
ProductionState_e  DEVICE_DISCOVERY_eGetProductionState(void);

#endif /* TASKS_DEVICEDISCOVERY_DEVICEDISCOVERY_H_ */
