/*
 * DeviceDiscovery.c
 *
 * Application task — orchestrates mesh discovery, GPS fix, and data upload.
 *
 * Uses CMSIS-RTOS v2 throughout:
 *   - osEventFlags for synchronized wake-up (DISCOVERY_WAKEUP_BIT)
 *   - osThreadFlags for TimeSync notifications (DEVICE_DISCOVERY_NOTIFY_TIMESYNC)
 *   - osDelay instead of vTaskDelay / pdMS_TO_TICKS
 *   - osKernelGetTickCount instead of xTaskGetTickCount
 *   - osThreadGetId instead of xTaskGetCurrentTaskHandle
 */

#include "LoraRadio.h"
#include "DeviceDiscovery.h"
#include "MeshNetwork.h"
#include "Farmranger.h"
#include "build_config.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"   /* configMINIMAL_STACK_SIZE */
#include "task.h"

#include "main.h"

#include "dbg_log.h"
#include "platform_rtc.h"
#include "hal_rtc.h"
#include "platform.h"
#include "hal_system.h"
#include "Power.h"
#include "flashLog.h"
#include "GPS.h"
#include "SolarPower.h"
#include "SolarPower_Config.h"
#include "Debug.h"
#include "FrKernel.h"
#include "RadioTestMode.h"   /* RSSI test gates */
#include "LoRaWan.h"

#include <stdlib.h>   /* srand() */

#include "Fota.h"
#include "version_config.h"
#include "settings.h"        /* inService: persisted production-sleep state */

/* ---- Private defines ---- */
/* x6 = 3 KB (was x10 = 5 KB). The x10 was sized for the campaign-end
 * neighbour array, MESH_MAX_NEIGHBORS x 28 B = 2.8 KB on this stack, which the
 * discovery store replaced with one record at a time. With it gone the deepest
 * static path (objdump call graph + .su frames: FOTA distribute through a
 * flash read whose timeout DBG_LOGs) is ~1.6 KB, and ~1.8 KB allowing for the
 * LoRaMac callbacks and the AT+BLOG record getter the call graph cannot
 * follow; newlib's tzset -> sscanf branch under strftime would add ~1 KB but
 * only runs with a TZ environment variable, which nothing sets. 3 KB leaves
 * about 1.2 KB over that. The campaign-end log line
 * reports the low-water mark (osThreadGetStackSpace) so the field can confirm
 * it; configCHECK_FOR_STACK_OVERFLOW 2 catches an overrun on the bench. */
#define APP_TASK_STACK_SIZE     (configMINIMAL_STACK_SIZE * 6)

/* ---- CMSIS-RTOS v2 objects ---- */
static osEventFlagsId_t  xDiscoveryEventFlags;
static osThreadId_t      DeviceDiscoveryAppTask_handle;
static osThreadId_t      DeviceDiscoveryWakeupTask_handle;

/* ---- Device state ---- */
DeviceRole_e              eDeviceRole;
uint32_t                  u32DreqId;
static volatile ProductionState_e eProductionState = PRODUCTION_READY;

/* SolarSleep variant of PRODUCTION_SLEEP: identical super-deep-sleep state
 * (same green STOP2 indicator, same suppressed discovery/acc logging), but
 * a rising panel voltage must NOT wake it — only the shake sequence may.
 * That lets a flat unit sit with the whole system disabled and take a full
 * charge off the panel instead of waking the moment the sun hits it.
 *
 * Only meaningful while eProductionState == PRODUCTION_SLEEP. The schedule
 * task skips its solar-activation check entirely while this is set, so the
 * two solar exit paths cannot run; the kernel (shake) wake path is the only
 * reachable exit and clears it. */
static volatile bool bSolarWakeDisabled = false;

/* Set by the shake trigger, cleared once that shake has been served - by a
 * kernel session, or by its window running out. DISCOVERY_KERNEL_BIT alone
 * cannot say this: it is also set when a bench-UART session opens (see
 * DEVICE_DISCOVERY_vOnKernelSession), and a shake that arrived mid-campaign
 * and was then used by a session would otherwise open a second, pointless
 * 2-minute window on the next pass. */
static volatile bool bShakePending = false;

/* Boot window (APP_BOOT_WINDOW_MS): start tick, whether it has run out, and
 * whether this module holds the sleep lock that keeps the debug UART alive
 * through it. Only the schedule task touches these after vInit. */
static uint32_t u32BootTick       = 0U;
static bool     bBootWindowDone   = false;
static bool     bBootWindowLocked = false;

/* Boot GPS fix (DEVICE_DISCOVERY_BOOT_GPS_TIMEOUT_S): set once the schedule
 * task has dealt with it - requested, skipped (primary, low power, or a
 * kernel session got there first) - so it is decided exactly once per boot.
 * bBootFixActive is true while the requested session runs; the boot window
 * cannot end, and no scheduled work starts, until it clears. Both are only
 * touched by the schedule task. */
static bool     bBootFixDecided   = false;
static bool     bBootFixActive    = false;

/* True from the moment the AppTask picks up an event until it is back
 * waiting for the next one. The wake-schedule task will not start a LoRaWAN
 * report while this is set: the AppTask is the one that would run it, and
 * a wake or kernel session it is still in the middle of may own the radio. */
static volatile bool bAppTaskBusy = false;

/* LoRaWAN mode: UTC second by which the pending report must have STARTED
 * (the uplink slot's boundary minus LORAWAN_UPLINK_DEADLINE_LEAD_S). Set by
 * the wake-schedule task with DISCOVERY_LORAWAN_UPLINK_BIT; the AppTask
 * drops a report it only gets to after this, since by then the mesh wake is
 * about to take the radio back. 32-bit on purpose: written by one task and
 * read by another, and a uint64_t is two separate stores on this core. UTC
 * seconds fit in 32 bits until 2106. */
static volatile uint32_t u32LoRaWanDeadlineUtc = 0U;

/* ---- Forward declarations ---- */
static bool DEVICE_DISCOVERY_bEnterSleepMode(bool bAllowSolarWake);
static void DEVICE_DISCOVERY_vSetInService(bool bInService);
static void DEVICE_DISCOVERY_vSendTS(void);
static void DEVICE_DISCOVERY_vCheckWakeupScheduleTask(void *pvParameters);
static void DEVICE_DISCOVERY_vRunKernelSession(void);

/* Seed the CALLING task's rand() (newlib keeps it per task, see
 * DEVICE_DISCOVERY_vInit). MESHNETWORK_u32Random is already per node and per
 * boot (radio RNG ^ unique id) and, unlike the radio RNG itself, is safe to
 * draw from a task other than the radio task. */
static void DEVICE_DISCOVERY_vSeedRand(void)
{
    srand((unsigned int)(MESHNETWORK_u32Random() ^ LORARADIO_u32GetRadioId()));
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_vInit
 * -------------------------------------------------------------------------- */
void DEVICE_DISCOVERY_vInit(void)
{
    xDiscoveryEventFlags = osEventFlagsNew(NULL);
    configASSERT(xDiscoveryEventFlags != NULL);

    /* rand() is NOT seeded here any more. configUSE_NEWLIB_REENTRANT gives
     * every FreeRTOS task its own newlib _reent, and rand()'s state lives in
     * it - so the srand() that used to sit here seeded only the init task,
     * which exits straight afterwards. The tasks that called rand() (the
     * schedule task for the old basic-beacon jitter, the AppTask for the
     * FOTA distribute back-off) ran on newlib's default seed, so every tag in
     * the herd drew the SAME "random" offsets and collided anyway. A task
     * that calls rand() seeds itself on entry - see DEVICE_DISCOVERY_vSeedRand;
     * with basic mode gone that is only the AppTask. */

    static const osThreadAttr_t app_attr = {
        .name       = "DevDiscoveryApp",
        .stack_size = APP_TASK_STACK_SIZE * sizeof(StackType_t),
        .priority   = osPriorityNormal,
    };
    static const osThreadAttr_t wakeup_attr = {
        .name       = "CheckWakeupSched",
        .stack_size = configMINIMAL_STACK_SIZE * 2 * sizeof(StackType_t),
        .priority   = osPriorityNormal,
    };

    /* Boot window - see APP_BOOT_WINDOW_MS. The lock is only worth holding
     * when something can use the awake UART. The pins may already have been
     * parked by a STOP2 during the init sequence's delays, so re-arm them. */
    u32BootTick = osKernelGetTickCount();
#ifdef FRKERNEL_INTERFACE_UART
    SYSTEM_vSleepLockAcquire();
    bBootWindowLocked = true;
    HAL_UART_vInit();
    DEBUG_vInit();
#endif

    DeviceDiscoveryAppTask_handle =
        osThreadNew(DEVICE_DISCOVERY_vAppTask, NULL, &app_attr);
    DeviceDiscoveryWakeupTask_handle =
        osThreadNew(DEVICE_DISCOVERY_vCheckWakeupScheduleTask, NULL, &wakeup_attr);

    configASSERT(DeviceDiscoveryAppTask_handle    != NULL);
    configASSERT(DeviceDiscoveryWakeupTask_handle != NULL);

    /* Capture the reset cause — first clue in a field post-mortem. */
    uint32_t u32ModifiedCSR = u32GetCSR() >> 5;
    DBG_LOG("DeviceDiscovery: reset cause CSR=0x%lX\r\n", u32ModifiedCSR);
    EVTLOG(LOG_RESET_CAUSE, u32ModifiedCSR);

    DBG_LOG("DeviceDiscovery: Initialized.\r\n");
    EVTLOG(LOG_DISCOVERY_INIT, eDeviceRole);

    if (eDeviceRole == DEVICE_ROLE_PRIMARY)
        DBG_LOG("DeviceDiscovery: Device Role = PRIMARY\r\n");
    else
    {
        /* Logged at every boot, whatever the mode: it is what a tag has to be
         * registered in TTN under before LoRaWAN mode can do anything. */
        uint8_t au8Eui[8];
        LORAWAN_vGetDevEui(au8Eui);
        DBG_LOG("DeviceDiscovery: Device Role = SECONDARY, LoRaWAN DevEUI=%02X%02X%02X%02X%02X%02X%02X%02X\r\n",
            au8Eui[0], au8Eui[1], au8Eui[2], au8Eui[3],
            au8Eui[4], au8Eui[5], au8Eui[6], au8Eui[7]);
    }
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_vAppTask — main discovery state machine
 * -------------------------------------------------------------------------- */
void DEVICE_DISCOVERY_vAppTask(void *pvParameters)
{
    (void)pvParameters;

    DEVICE_DISCOVERY_vSeedRand();   /* FOTA distribute back-off */

    for (;;)
    {
        /* ----------------------------------------------------------------
         * Wait for wake-up: scheduled discovery or kernel wakeup (shake)
         * ---------------------------------------------------------------- */
        bAppTaskBusy = false;
        uint32_t u32Flags = osEventFlagsWait(xDiscoveryEventFlags,
                                             DISCOVERY_WAKEUP_BIT | DISCOVERY_KERNEL_BIT | DISCOVERY_LORAWAN_UPLINK_BIT,
                                             osFlagsWaitAny,
                                             osWaitForever);
        bAppTaskBusy = true;

        /* --- LoRaWAN-mode report (SECONDARY) ---
         * One LoRaWAN session between two mesh wakes: attach the radio to the
         * LoRaWAN MAC, join or send the report, hand the radio back to the
         * mesh asleep. No campaign, no mesh RX. Handled ahead of everything
         * below because it shares nothing with a wake. Like a wake, it holds
         * its own sleep lock for exactly this pass (see the acquire further
         * down for why the trigger no longer takes it). */
        bool bLoRaWanReport = ((u32Flags & osFlagsError) == 0U) &&
                              ((u32Flags & DISCOVERY_LORAWAN_UPLINK_BIT) != 0U);
        if (bLoRaWanReport &&
            ((u32Flags & (DISCOVERY_WAKEUP_BIT | DISCOVERY_KERNEL_BIT)) == 0U))
        {
            SYSTEM_vSleepLockAcquire();
            HAL_UART_vInit();
            DEBUG_vInit();

            uint64_t u64Now      = RTC_u64GetUTC();
            uint64_t u64Deadline = (uint64_t)u32LoRaWanDeadlineUtc;
            if (u64Now > u64Deadline)
            {
                DBG_LOG("DeviceDiscovery: LoRaWAN report dropped - %lu s past its slot deadline\r\n",
                    (unsigned long)(u64Now - u64Deadline));
            }
            else if (RADIOTESTMODE_bActive() || FRKERNEL_bIsActive())
            {
                DBG_LOG("DeviceDiscovery: LoRaWAN report skipped - radio in use\r\n");
            }
            else
            {
                /* Everything up to 5 s before the mesh wake is ours; the
                 * session caps itself at LORAWAN_SESSION_MAX_MS anyway. */
                uint32_t u32BudgetMs =
                    (uint32_t)(u64Deadline - u64Now) * 1000U +
                    (LORAWAN_UPLINK_DEADLINE_LEAD_S - 5U) * 1000U;
                (void)LORAWAN_bSendReport(u32BudgetMs);
            }

            SYSTEM_vSleepLockRelease();
            continue;
        }
        if (bLoRaWanReport)
        {
            /* The same wait also returned a wake or kernel event - one
             * osEventFlagsWait consumes every flag it reports. The wake owns
             * the radio from here, so the report is dropped. */
            DBG_LOG("DeviceDiscovery: LoRaWAN report dropped - coincided with a wake\r\n");
        }

        /* The AppTask owns its own sleep lock: taken here, once per pass,
         * released once at the end of the pass. The wake sources used to take
         * it (schedule fire, shake, solar activation, basic beacon) while this
         * loop released one per pass - but event flags coalesce, so two wakes
         * landing in one pass (a scheduled slot during a long kernel session,
         * a shake during a campaign) were two acquires against one release,
         * and the leaked count kept the MCU out of STOP2 until the next
         * reset. Nothing can sleep between a trigger setting its bit and this
         * line: the bit makes this task ready, and STOP2 is only entered from
         * the idle task. */
        SYSTEM_vSleepLockAcquire();

        /* Multi-primary: arm the "first TimeSync only" gate for this
         * wake cycle. Subsequent TimeSyncs from other primaries during
         * this campaign will be forwarded but not re-applied. */
        MESHNETWORK_vResetTimeSyncAccepted();

        bool bKernelWakeup = ((u32Flags & osFlagsError) == 0U) &&
                             ((u32Flags & DISCOVERY_KERNEL_BIT) != 0U);

        /* The RSSI test owns the radio for its whole duration, so a campaign
         * started now can only do harm: its DReq will not transmit
         * (MESHNETWORK_bSendPacket refuses while a test runs), so every wave
         * times out hearing nothing. (The old tag-to-tag range test also owned
         * the Farmranger link, and a campaign's logger round-trip fighting it
         * for the PA0 attention line is what produced bursts of rx=0B sessions
         * on the fr9.)
         *
         * The scheduler is already gated, so this only catches a wake whose
         * flag was set just before the test was entered.
         *
         * Never a kernel wake: that is how a test ENDS on a primary - "Q"
         * over the UART opens a session, which raises the kernel bit, and the
         * line is then dispatched. Skipped here, the pass released its lock
         * with the session still open; "Q" then released the test's own lock,
         * the count reached zero and the MCU went into STOP2 mid-line with the
         * session open and the debug UART parked - deaf to the operator until
         * the next scheduled wake. Seen on the first V3 RevA primary
         * (2026-12-10). The kernel branch below holds this pass's lock for the
         * whole session instead, and a session's radio work is safe while the
         * test runs: the test's keep-awake keeps the session tail from deep-
         * sleeping the radio under it. */
        if (!bKernelWakeup && RADIOTESTMODE_bActive())
        {
            DBG_LOG("DeviceDiscovery: radio test active - skipping campaign\r\n");
            SYSTEM_vSleepLockRelease();
            continue;
        }

        if (!bKernelWakeup)
        {

        /* GPS is NOT acquired here — the wake-schedule task pre-triggers it
         * 3 minutes before this wake. Consumers (MeshNetwork payload,
         * logger metadata, etc.) read the last known fix on demand via
         * GPS_bGetLastKnownFix() and use its age to decide. The AppTask
         * never blocks on a GPS fix. */

        /* ---- Prepare for new campaign ---- */
        MESHNETWORK_vClearDiscoveredNeighbors();
        MESHNETWORK_vResetDreqWaveCnt();
        /* Opened before the wake buffer below, so a DReq from a primary that
         * woke a little ahead of us is still answered. */
        MESHNETWORK_vSetCampaignOpen(true);
        /* R6: drop any TX left over from the previous campaign (e.g. a
         * late-jittered forward) so it can't fire at the start of this one. */
        MESHNETWORK_vFlushTxQueue(false);
        /* Likewise drop an OtaPrep latched last campaign but never serviced —
         * left set, it makes the session-id latch reject this campaign's Prep
         * and the unit stops accepting firmware entirely. */
        FOTA_vDropStalePrep();

        DBG_LOG("DeviceDiscovery %X: Woke up for discovery.\r\n",
            LORARADIO_u32GetDeviceId());

        /* Wake buffer + kernel connect window (kernelV2). The buffer is the
         * quiet part of every wake - no DReq goes out until it has passed on
         * the primary - so it is where a console's CONNECT can be heard
         * without competing with campaign traffic, and listening for it costs
         * nothing: the radio is in RX for this time anyway. A connect here
         * takes this device out of this campaign entirely; it does not take
         * part in discovery while the kernel has it. */
        {
            const uint32_t u32BufStart = osKernelGetTickCount();
            (void)osThreadFlagsClear(DEVICE_DISCOVERY_NOTIFY_KERNEL);
            FRKERNEL_vOpenWindow(FRKERNEL_WINDOW_WAKE, FRKERNEL_WAKE_WINDOW_MS);

            uint32_t u32Elapsed = 0U;
            while (!FRKERNEL_bIsActive() && (u32Elapsed < APP_WAKEUP_BUFFER_MS))
            {
                (void)osThreadFlagsWait(DEVICE_DISCOVERY_NOTIFY_KERNEL, osFlagsWaitAny,
                                        APP_WAKEUP_BUFFER_MS - u32Elapsed);
                u32Elapsed = osKernelGetTickCount() - u32BufStart;
            }
            /* The WAKE window expires on its own after FRKERNEL_WAKE_WINDOW_MS.
             * It is not closed here: a shake window opened just before this
             * wake shares the same slot and must keep running. */

            if (FRKERNEL_bIsActive())
            {
                DBG_LOG("DeviceDiscovery %X: kernel connected in wake window - skipping this campaign\r\n",
                    LORARADIO_u32GetDeviceId());
                goto kernel_session;
            }
        }
        EVTLOG(LOG_DISCOVERY_START, eDeviceRole);

        /* The mode this wake runs under. Read once: the primary's own
         * AT+SETREQ below can change it mid-wake, and a secondary's TimeSync
         * can too, but what this wake does - campaign or not, upload or not -
         * follows the mode it woke into. */
        const DiscoveryMode_e eWakeMode = MESHNETWORK_eGetDiscoveryMode();

        /* Wall time for the whole discovery, wake to "complete" below — not to
         * be confused with either role branch's own internal u32CampaignStart
         * (those exist purely to enforce that branch's own deadline). This one
         * spans everything: wave loop or TimeSync wait, whichever role
         * runs. Read again once we reach "Discovery complete" and handed to
         * the fr9 in the AT+BLOG header, so the server finally knows how long
         * a round actually took instead of estimating it from log arrival
         * times. */
        uint32_t u32CampaignStartMs = osKernelGetTickCount();

        /* The primary's discovery campaign always runs — a staged image
         * pending distribution used to skip it entirely (an "OTA distribution
         * slot" that sent OtaPrep where the DReq would have gone), which
         * meant TimeSync (and the staged-fw-version it now carries — see
         * MESHNETWORK_vHandleTimeSync auto-arm) never went out on any wake
         * where a distribution was pending. Since that's every wake from the
         * moment this node finishes its own self-update until distribution
         * succeeds, it permanently starved secondaries of the one signal
         * that arms them, and every distribute attempt found "no targets
         * joined" forever. The campaign now always runs first; distribution
         * (if pending) is attempted right after this wake's own TimeSync,
         * so freshly-armed secondaries are still awake for it — see the
         * "wait for OtaPrep" window on the secondary side below. */
        if (eDeviceRole == DEVICE_ROLE_PRIMARY &&
            eWakeMode == DISCOVERY_MODE_LORAWAN)
        {
            /* LoRaWAN-mode primary: no campaign. The tags report straight to
             * TTN; this wake exists only for the fr9 round trip below (time,
             * settings) and the TimeSync + firmware distribution that follow
             * it, so go straight there. */
            DBG_LOG("DeviceDiscovery: Primary LoRaWAN mode - no campaign, TimeSync only\r\n");
        }
        else if (eDeviceRole == DEVICE_ROLE_PRIMARY)
        {
            bool     bDiscoveryFinished = false;
            uint8_t  u8WaveCount        = 0;
            bool     bDeadlineHit       = false;
            /* Two barren waves in a row end the campaign; one does not — a lone
             * quiet wave at the frontier is as often a late/collided deep answer
             * as an empty ring. See the wave-end branch below. */
            bool     bPrevWaveBarren    = false;
            uint32_t u32CampaignStart   = osKernelGetTickCount();
            DBG_LOG("DeviceDiscovery: Primary starting discovery campaign\r\n");
            /* The constants that shaped this campaign, recorded once so a
             * downloaded log can be tied to the build that produced it. Every
             * number below has been retuned at least once during this work;
             * without them a campaign's timings cannot be checked against the
             * rules that were meant to be in force. */
            DBG_LOG("DeviceDiscovery: campaign cfg v%u.%u.%u waves=%u..%u floor=%u+%u/ring cap=%u idle=%u hold=%u deadline=%u ack=%u/%u jitter=%u..%u\r\n",
                (unsigned)VERSION_SW_MAJOR, (unsigned)VERSION_SW_MINOR,
                (unsigned)VERSION_SW_PATCH,
                (unsigned)APP_PRIMARY_MIN_WAVES, (unsigned)APP_PRIMARY_MAX_WAVES,
                (unsigned)MESH_DISCOVERY_MIN_WAVE_MS,
                (unsigned)MESH_DISCOVERY_WAVE_ALLOWANCE_MS,
                (unsigned)MESH_DISCOVERY_MIN_WAVE_CAP_MS,
                (unsigned)MESH_DISCOVERY_IDLE_MS,
                (unsigned)MESH_DISCOVERY_UNACKED_HOLD_MS,
                (unsigned)APP_PRIMARY_CAMPAIGN_MAX_MS,
                (unsigned)MESH_PRIMARY_ACK_INTERVAL_MS,
                (unsigned)MESH_MAX_ACK_IDS_PER_PACKET,
                (unsigned)MESH_TX_JITTER_MAX_MS, (unsigned)MESH_TX_JITTER_BUSY_MS);

            while (!bDiscoveryFinished)
            {
                u32DreqId = MESHNETWORK_u32GenerateGlobalMsgID();
                bool bBeaconSeenThisWave = false;

                MESHNETWORK_vIncrDreqWaveCnt();
                /* Return value now checked. A DReq that never reached the
                 * queue (encode failure, queue full, radio test) used to leave
                 * the primary listening out a whole idle window for a wave it
                 * had not actually asked for - and MESHNETWORK_vStartPrimaryAck
                 * lives past those failure returns, so that wave sent no D-Ack
                 * either. txDrop is non-zero in the field, so this is not
                 * hypothetical. One retry, then give up on the campaign rather
                 * than burn the rest of the waves silently. */
                if (!MESHNETWORK_bStartDiscoveryRound(u32DreqId))
                {
                    DBG_LOG("DeviceDiscovery: Primary DReq %08X not queued - retrying\r\n",
                        (unsigned)u32DreqId);
                    osDelay(500);
                    u32DreqId = MESHNETWORK_u32GenerateGlobalMsgID();
                    if (!MESHNETWORK_bStartDiscoveryRound(u32DreqId))
                    {
                        DBG_LOG("DeviceDiscovery: Primary cannot send DReq - ending campaign\r\n");
                        MESHNETWORK_vStopPrimaryAck();
                        break;
                    }
                }
                u8WaveCount++;

                uint32_t tLastBeaconTick = MESHNETWORK_u32GetLastBeaconHeardTick();
                uint32_t u32WaveStart    = osKernelGetTickCount();
                /* "Is this wave still finding anyone?" - the signal the
                 * wave-end test below needs, and the one beacon silence stops
                 * being a proxy for as the herd grows. Tracked on the stack, so
                 * no new statics. */
                uint16_t u16PrevCount    = MESHNETWORK_u16GetNeighborCount();
                uint32_t u32LastNewTick  = u32WaveStart;
                /* Wave-start baselines for the per-wave log line below. */
                uint16_t u16WaveUnion0   = u16PrevCount;
                uint16_t u16WaveBeacons0 = MESHNETWORK_u16GetBeaconsHeard();
                /* Which rule ended this wave. Recorded at the break rather than
                 * inferred afterwards - telling QUIET from STALE, or either
                 * from the hold expiring, is not recoverable from timestamps,
                 * and it was the thing most missing when reviewing the last
                 * set of field logs. */
                const char *pcWaveEnd    = "?";
                uint32_t u32WaveFloorAtEnd = 0U;

                for (;;)
                {
                    osDelay(500);

                    /* Acked tags leave the RAM table for the discovery store
                     * here, within one poll of their D-Ack, so its 24 slots
                     * stay free for tags still waiting to be acked. On this
                     * task, not the MeshTx task that acks them, because the
                     * flash work would otherwise land in the TX schedule. */
                    MESHNETWORK_vSpillAckedNeighbors();

                    uint32_t tNow           = osKernelGetTickCount();
                    uint32_t tMeshLastBeacon = MESHNETWORK_u32GetLastBeaconHeardTick();

                    if (tMeshLastBeacon != tLastBeaconTick)
                    {
                        bBeaconSeenThisWave  = true;
                        tLastBeaconTick      = tMeshLastBeacon;
                    }

                    uint32_t u32WaveMs = tNow - u32WaveStart;

                    uint16_t u16NowCount = MESHNETWORK_u16GetNeighborCount();
                    if (u16NowCount != u16PrevCount)
                    {
                        u16PrevCount   = u16NowCount;
                        u32LastNewTick = tNow;
                    }

                    /* The campaign deadline is the ONE hard stop, and it is
                     * checked here rather than only between waves because a
                     * wave can legitimately outlast any per-wave bound while
                     * the herd is still answering it. Every exit from this loop
                     * has to leave the ack timer stopped - it is periodic, and
                     * one left running keeps queueing D-Acks through the fr9
                     * session and into the FOTA chunk stream.
                     *
                     * There used to be a flat per-wave ceiling here too, which
                     * broke out without consulting tLastBeaconTick at all - so
                     * a wave still being answered was cut off and the next DReq
                     * went out over the top of it. See
                     * MESH_DISCOVERY_UNACKED_HOLD_MS for why that was worse than
                     * one lost beacon: it re-anchors every mid-cadence node and
                     * resets the whole herd's beacon backoff at once. */
                    if ((tNow - u32CampaignStart) >= APP_PRIMARY_CAMPAIGN_MAX_MS)
                    {
                        bDeadlineHit = true;
                        pcWaveEnd    = "DEADLINE";
                        break;
                    }

                    /* Listen floor for THIS wave: the flat base plus an
                     * allowance for every ring of depth the herd has already
                     * proven. A wave is looking for the ring one deeper than
                     * the deepest answer so far, and the round trip out and
                     * back grows with that depth - 2 s to the first ring and
                     * 8 s to the fourth in one measured campaign - so a flat
                     * floor is always too short for exactly the outermost
                     * tags, which are the ones the extra waves exist to reach.
                     * See MESH_DISCOVERY_WAVE_ALLOWANCE_MS.
                     *
                     * Recomputed every poll rather than fixed at wave start: a
                     * beacon from a deeper ring arriving mid-wave is itself the
                     * evidence that the ring behind IT will need longer, and in
                     * a herd still being mapped that is the common case. */
                    uint32_t u32WaveFloorMs =
                        MESH_DISCOVERY_MIN_WAVE_MS +
                        ((uint32_t)MESHNETWORK_u8GetMaxDiscoveredWave() *
                         MESH_DISCOVERY_WAVE_ALLOWANCE_MS);
                    if (u32WaveFloorMs > MESH_DISCOVERY_MIN_WAVE_CAP_MS)
                        u32WaveFloorMs = MESH_DISCOVERY_MIN_WAVE_CAP_MS;

                    /* Silence only means "the herd has finished answering"
                     * once two other things are true.
                     *
                     * MIN_WAVE: the wave clock starts when the DReq is
                     * ENQUEUED, and between enqueue and air a packet waits out
                     * its jitter, whatever is queued ahead of it, and the radio
                     * layer's carrier sense. Without a floor the idle window
                     * could expire before the DReq had even been transmitted,
                     * which is the 3 s / 0 neighbour campaign in the logs.
                     *
                     * UN-ACKED: a node the primary has heard but not yet put
                     * in a D-Ack has no reason to stop beaconing, so ending
                     * its wave is the one thing guaranteed to be wrong. This
                     * is the direct form of what the idle window used to have
                     * to infer from timing and could not - and it is what lets
                     * the beacon cadence back off (MESH_BEACON_BASE_MS) past
                     * any idle value we could afford.
                     *
                     * Of the three, the un-acked hold is time-boxed by
                     * MESH_DISCOVERY_UNACKED_HOLD_MS and per-node by
                     * MESH_ACK_TRIES_MAX, because bAcked is cleared on every
                     * re-beacon and a node whose acks never reach it would
                     * otherwise re-arm the condition indefinitely.
                     *
                     * STALE is the other half, and it is what makes "do not cut
                     * off a wave that is still being answered" hold at herd
                     * scale. Beacon silence is a fine proxy for "the herd has
                     * finished" at nine nodes; at thirty to fifty it is not,
                     * because re-beacons from nodes already in the table arrive
                     * indefinitely and the air never goes quiet for a full
                     * MESH_DISCOVERY_IDLE_MS. On silence alone a single wave
                     * would then run to the campaign deadline and starve every
                     * later wave, so the frontier would never advance - worse
                     * than the flat ceiling this replaced.
                     *
                     * So the wave ends on whichever comes first: the air going
                     * quiet, or the wave going a whole listen floor without
                     * turning up a node the table did not already have. The
                     * floor is the right span to wait because it is already the
                     * measured round trip to the next ring out - if nothing new
                     * has answered in that long, the ring behind the last find
                     * is not answering either. A late deep beacon resets the
                     * clock and the wave carries on, which is the case that
                     * matters; noise from known nodes does not. */
                    bool bQuiet    = (tNow - tLastBeaconTick) > MESH_DISCOVERY_IDLE_MS;
                    bool bStale    = (tNow - u32LastNewTick)  >= u32WaveFloorMs;
                    bool bUnacked     = MESHNETWORK_bHasUnackedNeighbors();
                    bool bUnackedHold = bUnacked &&
                                        (u32WaveMs < MESH_DISCOVERY_UNACKED_HOLD_MS);

                    if (u32WaveMs >= u32WaveFloorMs && !bUnackedHold &&
                        (bQuiet || bStale))
                    {
                        /* QUIET: the air actually went silent. STALE: still
                         * busy, but a whole floor passed with nothing the table
                         * did not already have. At herd scale expect STALE to
                         * dominate; at nine nodes it should almost never
                         * appear, and if it does, something regressed. */
                        /* Still un-acked rows here means the only reason we
                         * got past the gate is that the hold timed out - which
                         * is a different story from the herd having finished,
                         * so it gets its own name. */
                        pcWaveEnd = bUnacked ? "HOLD-EXPIRED"
                                             : (bQuiet ? "QUIET" : "STALE");
                        u32WaveFloorAtEnd = u32WaveFloorMs;
                        break;
                    }

                    /* Radio test entered mid-campaign. Bail out rather than
                     * run the waves out: MESHNETWORK_bSendPacket returns false
                     * for the duration of a test, so the DReq never actually
                     * goes out, no beacon can be heard in reply, and every wave
                     * would sit out its full listen floor - six of them,
                     * followed by a logger session that fights the test for the
                     * same Farmranger link and PA0 line. */
                    if (RADIOTESTMODE_bActive())
                    {
                        pcWaveEnd = "RADIOTEST";
                        break;
                    }

                    /* A kernel session opened mid-campaign (only possible from
                     * the bench UART - LoRa connects are confined to the wake
                     * window) owns the device from here: abandon the waves. */
                    if (FRKERNEL_bIsActive())
                    {
                        pcWaveEnd = "KERNEL";
                        break;
                    }
                }

                const uint16_t u16UnionNow = MESHNETWORK_u16GetNeighborCount();

                /* "Barren" now means this wave added no node the table did not
                 * already have — not "no beacon was heard".
                 *
                 * bBeaconSeenThisWave keys off MESHNETWORK_u32GetLastBeaconHeard
                 * Tick, and that tick is stamped on a beacon that DEDUPES OUT
                 * (MeshNetwork.c, inside the FORWARD_bHasSeen early return) as
                 * well as on a real table insert. So a duplicate relayed copy of
                 * an already-counted beacon — the exact traffic the beacon-relay
                 * bound exists to limit, and which rises with herd size — used to
                 * reset the barren run and keep the campaign extending.
                 *
                 * Note what is NOT wrong with the old signal: hearing a beacon
                 * that another primary's DReq solicited. A tag does not answer a
                 * specific primary — any primary's DReq starts it beaconing, any
                 * primary records and acks whatever it hears, and the per-primary
                 * unions are merged server-side. So a beacon this primary had not
                 * yet recorded is a real find no matter who asked for it, and the
                 * union count treats it as one. It is only the DUPLICATE that was
                 * being miscounted. The union count is also per-primary by
                 * construction, since it is this primary's own table.
                 *
                 * The union count is the honest signal and costs nothing: it is
                 * only ever incremented on a real insert, under the same mutex
                 * that stamps the tick, so a wave that added no row genuinely
                 * discovered nobody. Un-acked nodes are NOT affected by this —
                 * they hold the WAVE open via bUnackedHold above, which runs
                 * before any of this, so a node still awaiting its ack cannot be
                 * cut short by a barren campaign end. */
                const bool bNoNewThisWave = (u16UnionNow == u16WaveUnion0);

                /* One line per wave. end= is the rule that fired; new= is how
                 * many nodes this wave actually added, which is the only
                 * measure of whether a wave earned its airtime. barren= is the
                 * campaign-end predicate itself, and beacons= is kept beside it
                 * because the two disagreeing is precisely the dedupe traffic
                 * described above. WAVECAP and BARREN are deliberately absent
                 * from end=: those end the CAMPAIGN, not the wave, and are
                 * logged by the branches below. */
                DBG_LOG("DeviceDiscovery: wave %u/%u dreq=%08X floor=%lu dur=%lu end=%s beacons=%u new=%u union=%u unacked=%u barren=%u prevBarren=%u beaconSeen=%u\r\n",
                    (unsigned)u8WaveCount, (unsigned)APP_PRIMARY_MAX_WAVES,
                    (unsigned)u32DreqId,
                    (unsigned long)u32WaveFloorAtEnd,
                    (unsigned long)(osKernelGetTickCount() - u32WaveStart),
                    pcWaveEnd,
                    (unsigned)(MESHNETWORK_u16GetBeaconsHeard() - u16WaveBeacons0),
                    (unsigned)(u16UnionNow - u16WaveUnion0),
                    (unsigned)u16UnionNow,
                    (unsigned)MESHNETWORK_u16GetUnackedCount(),
                    (unsigned)bNoNewThisWave,
                    (unsigned)bPrevWaveBarren,
                    (unsigned)bBeaconSeenThisWave);

                if (RADIOTESTMODE_bActive() || FRKERNEL_bIsActive())
                {
                    bDiscoveryFinished = true;
                    MESHNETWORK_vStopPrimaryAck();
                }
                else if (bDeadlineHit)
                {
                    DBG_LOG("DeviceDiscovery: Primary campaign deadline (%u ms) reached after %u waves\r\n",
                        (unsigned)APP_PRIMARY_CAMPAIGN_MAX_MS, (unsigned)u8WaveCount);
                    bDiscoveryFinished = true;
                    MESHNETWORK_vStopPrimaryAck();
                }
                /* A single barren wave no longer ends the campaign: the frontier
                 * advances one ring per wave, deep answers can arrive late (past
                 * that wave's floor), and one wave's lone beacon can be lost to a
                 * collision — so "this wave found nobody new" has meant "nobody
                 * answered in time" as often as "nobody is there". End only on
                 * TWO barren waves in a row (past APP_PRIMARY_MIN_WAVES), or the
                 * wave cap. A tight herd still ends promptly: each productive
                 * wave resets the run, and once the herd is truly mapped two
                 * barren waves follow.
                 *
                 * The two rules do not stack below the floor: because the AND
                 * already requires u8WaveCount >= MIN_WAVES (3), the earliest
                 * barren end is still wave 3 and it needs waves 2 AND 3 both
                 * barren — identical to the old single-barren rule for that
                 * case. The rule only buys a retry from wave 4 onward; it does
                 * not protect the direct-earshot rings.
                 *
                 * "Barren" is bNoNewThisWave (no new union row), NOT "no beacon
                 * heard" — see where it is derived above for why the beacon tick
                 * was the wrong signal. */
                else if ((bNoNewThisWave && bPrevWaveBarren &&
                          u8WaveCount >= APP_PRIMARY_MIN_WAVES) ||
                         u8WaveCount >= APP_PRIMARY_MAX_WAVES)
                {
                    if (u8WaveCount >= APP_PRIMARY_MAX_WAVES)
                        DBG_LOG("DeviceDiscovery: Primary wave cap (%u) reached barren=%u prevBarren=%u\r\n",
                            APP_PRIMARY_MAX_WAVES,
                            (unsigned)bNoNewThisWave, (unsigned)bPrevWaveBarren);
                    else
                        DBG_LOG("DeviceDiscovery: Primary ending - two barren waves after %u waves\r\n",
                            (unsigned)u8WaveCount);
                    bDiscoveryFinished = true;
                    MESHNETWORK_vStopPrimaryAck();
                }
                else
                {
                    DBG_LOG("DeviceDiscovery: Primary extending discovery with new DReq wave\r\n");
                }

                bPrevWaveBarren = bNoNewThisWave;
            }
        }
        else
        {
            /* In LoRaWAN mode this wake is only here to catch the primary's
             * TimeSync (RTC + any mode/interval/gps change + staged firmware)
             * - the report itself went out over LoRaWAN before the wake. */
            DBG_LOG("DeviceDiscovery %X: Secondary waiting for timesync (%s).\r\n",
                LORARADIO_u32GetDeviceId(),
                (eWakeMode == DISCOVERY_MODE_LORAWAN) ? "lorawan" : "advanced");

            osThreadFlagsClear(DEVICE_DISCOVERY_NOTIFY_TIMESYNC |
                               DEVICE_DISCOVERY_NOTIFY_OTA);

            /* R3: end the campaign on the FIRST of:
             *   - TimeSync received (clean end),
             *   - APP_SECONDARY_SILENCE_MS of mesh radio silence while NOT
             *     beaconing (UNKNOWN that heard nothing, or FORWARDER once the
             *     mesh goes quiet),
             *   - the 205 s hard cap.
             * While beaconing the silence rule is suppressed, and since the
             * beacon count cap was removed a node that is never acked keeps
             * beaconing to the end of the window — so for that node this 205 s
             * cap is the terminator, and MESHNETWORK_vStopBeaconingSelf() below
             * is what stops it. u32SilenceRef starts at the campaign start (fair
             * first window) and advances to the latest discovery packet from ANY
             * primary (multi-primary safe). */
            uint32_t u32CampaignStart = osKernelGetTickCount();
            uint32_t u32SilenceRef    = u32CampaignStart;
            bool     bTimeSync        = false;

            for (;;)
            {
                uint32_t r = osThreadFlagsWait(DEVICE_DISCOVERY_NOTIFY_TIMESYNC |
                                               DEVICE_DISCOVERY_NOTIFY_OTA |
                                               DEVICE_DISCOVERY_NOTIFY_KERNEL,
                                               osFlagsWaitAny,
                                               APP_SECONDARY_POLL_MS);

                /* A kernel session owns the device from the moment it opens
                 * (a shake window that was already open when this campaign
                 * started, or the bench UART): abandon the campaign now. */
                if (FRKERNEL_bIsActive())
                    break;

                if (!(r & osFlagsError))
                {
                    /* OTA prep announced instead of a DReq: this wake slot
                     * becomes a firmware-receive session. On a complete +
                     * verified image the call resets into the bootloader;
                     * otherwise fall through to the normal sleep path. */
                    if ((r & DEVICE_DISCOVERY_NOTIFY_OTA) && FOTA_bPrepPending())
                    {
                        FOTA_vSecondaryReceive();
                        break;
                    }
                    if (r & DEVICE_DISCOVERY_NOTIFY_TIMESYNC)
                    {
                        bTimeSync = true;
                        break;
                    }
                    continue;   /* stray OTA flag without a pending prep */
                }

                uint32_t u32Now = osKernelGetTickCount();

                /* advance the silence reference to the newest discovery packet */
                uint32_t u32LastPkt = MESHNETWORK_u32GetLastDiscoveryPktTick();
                if ((int32_t)(u32LastPkt - u32SilenceRef) > 0)
                    u32SilenceRef = u32LastPkt;

                /* prodsleep/solarsleep commanded mid-campaign: abandon it and
                 * head for sleep instead of running out the window. */
                if (eProductionState == PRODUCTION_SLEEP)
                    break;

                /* Radio test entered mid-campaign: same treatment. The test
                 * owns the radio from here, so this window can only run out
                 * its clock hearing nothing. */
                if (RADIOTESTMODE_bActive())
                    break;

                if ((uint32_t)(u32Now - u32CampaignStart) >= APP_DISCOVERY_WINDOW_TIMEOUT_MS)
                    break;   /* hard cap */

                /* Silence only ends the campaign for a node that has heard
                 * NOTHING. Once a DReq has been heard — the wave-1 flood
                 * reaches the whole mesh for this purpose — we know a campaign
                 * is running and that we are inside its footprint, so quiet air
                 * means "the frontier has not reached my ring yet", not
                 * "nothing is out there". Bailing there is what lost the deep
                 * tags: u32SilenceRef starts at campaign start, so a node
                 * awaiting its wave was already 10 s into its own death clock
                 * at wake-up. Such a node now holds until TimeSync or the
                 * 205 s hard cap above.
                 *
                 * A node that truly hears nothing keeps the old behaviour
                 * unchanged, so out-of-range units cost no extra power — which
                 * is why the flood is worth its airtime.
                 *
                 * LoRaWAN mode sends nothing for silence to be measured
                 * against - no DReq, no beacons, only the TimeSync this wait
                 * is for - so a fixed wait replaces the silence rule there.
                 * See APP_LORAWAN_TIMESYNC_WAIT_MS. A DReq heard anyway (an
                 * advanced-mode primary in range) falls back to the advanced
                 * rules above: stay for its campaign. */
                if (eWakeMode == DISCOVERY_MODE_LORAWAN)
                {
                    if (!MESHNETWORK_bCampaignHeard() &&
                        (uint32_t)(u32Now - u32CampaignStart) >= APP_LORAWAN_TIMESYNC_WAIT_MS)
                        break;   /* no TimeSync in the LoRaWAN wait window */
                }
                else if (!MESHNETWORK_bIsBeaconing() &&
                         !MESHNETWORK_bCampaignHeard() &&
                         (uint32_t)(u32Now - u32SilenceRef) >= APP_SECONDARY_SILENCE_MS)
                    break;   /* radio silence, nothing heard, not beaconing */
            }

            if (bTimeSync)
            {
                DBG_LOG("DeviceDiscovery: Secondary %04X: TimeSync received\r\n",
                    LORARADIO_u32GetDeviceId());

                /* If armed (this wake's TimeSync auto-arm, or a still-armed
                 * leftover from a prior wake), the primary may follow this
                 * very TimeSync with a distribute session in the SAME wake
                 * (see the primary path above) — stay awake for a bounded
                 * window to catch that OtaPrep instead of immediately
                 * falling through to sleep, which is what silently starved
                 * every distribute attempt of any targets before. */
                if (FOTA_bAcceptanceArmed())
                {
                    DBG_LOG("DeviceDiscovery: Secondary %04X: armed - waiting up to %u ms for OtaPrep\r\n",
                        LORARADIO_u32GetDeviceId(), APP_OTA_PREP_WAIT_MS);

                    uint32_t u32WaitStart = osKernelGetTickCount();
                    while (((osKernelGetTickCount() - u32WaitStart) < APP_OTA_PREP_WAIT_MS) &&
                           !FRKERNEL_bIsActive())
                    {
                        uint32_t r2 = osThreadFlagsWait(DEVICE_DISCOVERY_NOTIFY_OTA,
                                                        osFlagsWaitAny, APP_SECONDARY_POLL_MS);
                        if (!(r2 & osFlagsError) && FOTA_bPrepPending())
                        {
                            FOTA_vSecondaryReceive();
                            break;
                        }
                    }
                }
            }
            else
                DBG_LOG("DeviceDiscovery: Secondary %04X: campaign end (silence/cap)\r\n",
                    LORARADIO_u32GetDeviceId());

            /* Closed BEFORE the stop below, so a DReq that arrives in between
             * cannot start a fresh episode behind it. From here until the next
             * wake a DReq is ignored (see MESHNETWORK_vSetCampaignOpen). */
            MESHNETWORK_vSetCampaignOpen(false);

            /* B4: stop OUR beacon dreq. The global u32DreqId is only ever
             * written on the primary — on a secondary it is stale/zero, so the
             * old exact-dreq stop was a silent no-op and the node kept
             * beaconing into the post-campaign delay (until the beacon cap). */
            MESHNETWORK_vStopBeaconingSelf();
        }

        /* A kernel session that opened during the campaign owns the device:
         * no stats, no fr9 logger session, and above all not the campaign-end
         * radio TX flush below, which would throw the kernel's own replies
         * away. The session loop does the teardown that matters. */
        if (FRKERNEL_bIsActive())
            goto kernel_session;

        /* ----------------------------------------------------------------
         * Discovery complete — log and upload (primary only)
         * ---------------------------------------------------------------- */
        DBG_LOG("DeviceDiscovery %X: Discovery complete.\r\n",
            LORARADIO_u32GetDeviceId());

        /* Whole-discovery duration, wake to here — see u32CampaignStartMs
         * above. Passed to the fr9 in the AT+BLOG header. */
        uint32_t u32CampaignDurationS =
            (osKernelGetTickCount() - u32CampaignStartMs) / 1000U;

        /* Drop whatever mesh traffic is still queued for TX. The campaign it
         * belonged to is over, so sending it is pointless — and on a
         * heavy-forwarding node the radio task would otherwise spend minutes
         * carrier-sensing through that backlog, deaf the whole time (carrier
         * sense runs the chip in CAD, not RX). That deafness is what made one
         * unit miss the primary's post-campaign TimeSync in 39 of 47
         * campaigns and so never arm FOTA acceptance at all. Flushed here,
         * before the stats line, so the drop shows up in this campaign's
         * tally. */
        /* true: keep a pending TimeSync relay. On a secondary this flush runs
         * the instant a TimeSync ends its campaign, which is exactly while its
         * own relay of that TimeSync is still waiting out its TX jitter -
         * dropping it is what left the nodes behind it unsynced. */
        MESHNETWORK_vFlushTxQueue(true);
        LORARADIO_vFlushTxQueue();

        MESHNETWORK_vLogCampaignStats("campaign");
        /* Primary only: who this campaign heard but never managed to silence,
         * with each one's ack-try count. A short or empty roster is the goal;
         * a long one with tries=MESH_ACK_TRIES_MAX says the acks are not
         * reaching those nodes, and a long one with tries=0 says ack
         * throughput ran out before the campaign did. */
        if (eDeviceRole == DEVICE_ROLE_PRIMARY)
            MESHNETWORK_vLogUnackedNeighbors();
        EVTLOG(LOG_DISCOVERY_CMPLT, eDeviceRole);

        if (eDeviceRole == DEVICE_ROLE_PRIMARY)
        {
            /* LoRaWAN mode ran no campaign and has nothing to upload - the
             * tags' reports went to TTN. The rest of the fr9 session (time,
             * settings, TimeSync, firmware) runs the same in both modes. */
            const bool bUpload = (eWakeMode == DISCOVERY_MODE_ADVANCED);

            uint16_t u16NeighborCount = 0;

            if (!bUpload)
            {
                /* nothing to report */
            }
            else
            {
                /* Write what is still in the RAM table to the discovery store
                 * and freeze the union: from here on it is read back from the
                 * NOR one record at a time, here for the log and twice per
                 * AT+BLOG attempt, so no step needs it all in RAM. */
                MESHNETWORK_vFinalizeDiscovered();
                u16NeighborCount = MESHNETWORK_u16GetNeighborCount();

                DBG_LOG("DeviceDiscovery %X: Final UNION: %u neighbors, AppTask stack free %lu B.\r\n",
                    LORARADIO_u32GetDeviceId(), u16NeighborCount,
                    (unsigned long)osThreadGetStackSpace(osThreadGetId()));
                EVTLOG(LOG_DISCOVERY_COUNT, u16NeighborCount);
                for (uint16_t i = 0; i < u16NeighborCount; i++)
                {
                    MeshDiscoveredNeighbor_t tN;
                    if (!MESHNETWORK_bGetDiscoveredNeighbor(i, &tN))
                    {
                        DBG_LOG("DeviceDiscovery %X: neighbour %u of %u unreadable.\r\n",
                            LORARADIO_u32GetDeviceId(), (unsigned)i, (unsigned)u16NeighborCount);
                        break;
                    }
                    /* RssiSrc: the node whose DReq gave this neighbour its
                     * reported RSSI — 0 if that neighbour's firmware predates
                     * the field. Together with RSSI it says where the tag's
                     * good path actually is, which hop count alone does not. */
                    DBG_LOG("  ID:%X  Hops:%X  Wave:%d  RSSI:%d  RssiSrc:%08lX  Bat:%d  Move:%u  MoveCnt:%u  Lat:%ld  Lon:%ld  FwPatch:%u\r\n",
                        tN.u32DeviceId,
                        tN.u8HopCount,
                        tN.u8Wave,
                        tN.i16Rssi,
                        (unsigned long)tN.u32BestRssiSrcId,
                        tN.u16BatMv,
                        (unsigned)tN.u8MoveState,
                        (unsigned)tN.u16MoveCnt,
                        tN.bGpsValid ? (long)tN.i32LatUDeg : 0L,
                        tN.bGpsValid ? (long)tN.i32LonUDeg : 0L,
                        tN.u8FwPatch);
                }
            }

            /* ---- Logger session (fr9 Farmranger board) ----
             *
             * Skipped entirely if a radio test was entered mid-campaign. The
             * test drives the same Farmranger link and the same PA0 attention
             * line, one beacon at a time; running this round-trip alongside it
             * means two owners raising and dropping that line, and two
             * producers on a 4-deep AT queue whose put timeout is 100 ms. The
             * fr9 sees the result as a burst of sessions that carry no bytes,
             * each cancelled by the other side, plus the odd stray character
             * from a transfer cut off when the other DeviceOff de-inits the
             * UART pins mid-send.
             *
             * The neighbour table is not lost by skipping - it stays in the
             * mesh store and goes up on the next campaign after the test. */
            if (RADIOTESTMODE_bActive())
            {
                DBG_LOG("DeviceDiscovery: radio test active - skipping logger session\r\n");
            }
            else if (FRKERNEL_bIsActive())
            {
                DBG_LOG("DeviceDiscovery: kernel session active - skipping logger session\r\n");
            }
            else
            {
                /* ---- Logger connection + upload (fr9 Farmranger board) ----
                 *
                 * The connect result is now checked. It used to be discarded,
                 * and that was worth fixing while touching this: without "RDY"
                 * the fr9 is not in a session at all, and the whole campaign
                 * was streamed into a dead link before anything noticed - only
                 * the upload's own timeouts eventually said so. The binary
                 * path makes the check unavoidable anyway, because it needs
                 * the CONTENT of the ready line, not just its arrival.
                 *
                 * Only the upload is skipped on failure. The requests below
                 * are left to fail on their own timeouts exactly as they do
                 * today; turning a dead link into an early exit from the whole
                 * session is a bigger behavioural change than belongs here. */
                bool bLoggerUp = DEVICE_DISCOVERY_DRIVER_bConnectLogger();
                bool bLogOk    = false;

                if (!bLoggerUp)
                {
                    DBG_LOG("DeviceDiscovery %X: Logger connect FAILED (no RDY) - upload skipped.\r\n",
                        LORARADIO_u32GetDeviceId());
                }
                else if (bUpload)
                {
                    DBG_LOG("DeviceDiscovery %X: Logger connected (binary upload).\r\n",
                        LORARADIO_u32GetDeviceId());

                    bLogOk = DEVICE_DISCOVERY_bSendDiscoveryDataBin(MESHNETWORK_bGetDiscoveredNeighbor,
                        u16NeighborCount, u32CampaignDurationS);
                }
                else
                {
                    DBG_LOG("DeviceDiscovery %X: Logger connected (LoRaWAN mode - no upload).\r\n",
                        LORARADIO_u32GetDeviceId());
                }

                if (!bUpload)
                {
                    /* no upload attempted */
                }
                else if (bLogOk)
                    DBG_LOG("DeviceDiscovery %X: Log SUCCESS.\r\n", LORARADIO_u32GetDeviceId());
                else
                {
                    DBG_LOG("DeviceDiscovery %X: Log FAILED.\r\n", LORARADIO_u32GetDeviceId());
                    osDelay(2000);
                }

                /* ---- Timestamp sync ---- */
                uint64_t now = DEVICE_DISCOVERY_DRIVER_u64RequestTS();
                if (now > 0)
                    RTC_vSetUTC(now);
                else
                    DBG_LOG("DeviceDiscovery: Failed to get timestamp\r\n");

                /* ---- Settings update (interval + discovery mode + gps + LEDs) ----
                 * Single AT+SETREQ round trip returns all four; the local
                 * defaults (whatever was last applied — cold boot: ADVANCED
                 * + gps on + LEDs on) stay in force on any parse failure. Only wake
                 * intervals in the small fixed set map to enum values; other
                 * values leave the interval untouched. */
                uint8_t u8WakeInterval = 0U;
                bool    bLoRaWanMode  = false;
                bool    bGpsEnabled   = true;
                bool    bLedsEnabled  = true;
                if (DEVICE_DISCOVERY_DRIVER_bRequestSettings(&u8WakeInterval,
                                                            &bLoRaWanMode,
                                                            &bGpsEnabled,
                                                            &bLedsEnabled))
                {
                    /* A kernel lock (MESHNETWORK_vLock*) keeps the local
                     * value: the _bApplyRemote* calls refuse while locked. */
                    bool bIntervalApplied = true;
                    if      (u8WakeInterval == 15)  bIntervalApplied = MESHNETWORK_bApplyRemoteWakeupInterval(WAKEUP_INTERVAL_15_MIN);
                    else if (u8WakeInterval == 30)  bIntervalApplied = MESHNETWORK_bApplyRemoteWakeupInterval(WAKEUP_INTERVAL_30_MIN);
                    else if (u8WakeInterval == 60)  bIntervalApplied = MESHNETWORK_bApplyRemoteWakeupInterval(WAKEUP_INTERVAL_60_MIN);
                    else if (u8WakeInterval == 120) bIntervalApplied = MESHNETWORK_bApplyRemoteWakeupInterval(WAKEUP_INTERVAL_120_MIN);
                    else if (u8WakeInterval == 240) bIntervalApplied = MESHNETWORK_bApplyRemoteWakeupInterval(WAKEUP_INTERVAL_240_MIN);

                    bool bModeApplied = MESHNETWORK_bApplyRemoteDiscoveryMode(
                                            bLoRaWanMode ? DISCOVERY_MODE_LORAWAN
                                                         : DISCOVERY_MODE_ADVANCED);
                    MESHNETWORK_vSetGpsEnabled(bGpsEnabled);
                    MESHNETWORK_vSetLedsEnabled(bLedsEnabled);

                    DBG_LOG("DeviceDiscovery: settings applied - interval=%u min%s, mode=%s%s, gps=%u, leds=%u\r\n",
                            (unsigned)u8WakeInterval,
                            bIntervalApplied ? "" : " (locked, kept)",
                            bLoRaWanMode ? "lorawan" : "advanced",
                            bModeApplied ? "" : " (locked, kept)",
                            (unsigned)bGpsEnabled, (unsigned)bLedsEnabled);
                }
                else
                {
                    DBG_LOG("DeviceDiscovery: AT+SETREQ failed - keeping previous settings\r\n");
                }

                /* ---- Send TimeSync to secondaries ---- *
                 * Sent BEFORE the OTA check so secondaries end their campaign
                 * here rather than waiting out the primary's fr9 round-trip
                 * (which, with the AT+FWCHECK GitHub Pages check, can now run
                 * to OTA_FWREQ_WAIT_MAX_MS). Only the primary talks to fr9 at
                 * all — secondaries have no Farmranger UART link. */
                DEVICE_DISCOVERY_vSendTS();

                /* ---- LoRa distribution to secondaries (if a staged image is
                 * ready) ----
                 * Right after TimeSync, before the fr9 UART check: secondaries
                 * that just auto-armed off this wake's TimeSync are still awake
                 * for a bounded window waiting for exactly this OtaPrep (see
                 * APP_OTA_PREP_WAIT_MS on the secondary side) — putting the fr9
                 * round trip (up to OTA_FWREQ_WAIT_MAX_MS) first would burn
                 * through that window for nothing. */
                if (FOTA_bDistributePending())
                {
                    /* Release the fr9 for the distribute - it runs up to
                     * OTA_LORA_SESSION_MAX_MS, past the fr9's own 10 min
                     * session cap, and nothing on the link is needed until
                     * the FW check below. Reconnect after: FWCHECK is
                     * answered from the fr9's cached manifest, so the second
                     * session costs no modem power-up. The low hold gives the
                     * fr9 time to see the line drop and end its session
                     * before the next rising edge; distribute can return in
                     * milliseconds (deferral, nothing staged). */
                    DEVICE_DISCOVERY_DRIVER_vDisconnectLogger();
                    FOTA_vDistribute();
                    osDelay(DEVICE_DISCOVERY_LOGGER_RELINK_GAP_MS);
                    if (!DEVICE_DISCOVERY_DRIVER_bConnectLogger())
                    {
                        DBG_LOG("DeviceDiscovery: post-distribute reconnect FAILED (no RDY)\r\n");
                    }
                }
                else
                {
                    /* Silent skip here used to be indistinguishable in the log
                     * from "distribute never even got checked" — log exactly
                     * why nothing happened instead of just falling through to
                     * the fr9 check with no trace. Only two reasons left to
                     * skip: FOTA_bDistributePending() no longer treats "every
                     * target from a past session confirmed" as a permanent
                     * stop, since that has no way to know about a secondary
                     * that wasn't listening then — see there for why. */
                    FotaMeta_t tFotaMeta;
                    if (!FOTA_bGetMeta(&tFotaMeta))
                        DBG_LOG("Fota: distribute check - no valid image staged\r\n");
                    else if (tFotaMeta.u32Version != VERSION_u32Get())
                        DBG_LOG("Fota: distribute check - staged v%lu != running v%lu, skip\r\n",
                                (unsigned long)tFotaMeta.u32Version, (unsigned long)VERSION_u32Get());
                }

                /* ---- OTA firmware pull (logger session still up) ----
                 * Ask fr9 to check GitHub Pages for a newer image, then poll
                 * AT+FWREQ (which answers FW,WAIT while fr9's check/download is
                 * in flight). If the logger offers a newer tag firmware, acquire
                 * it into the ext-flash scratchpad. On success this arms the
                 * bootloader and RESETS — nothing after it runs this wake. */
                FOTA_bUartAcquire();

                DEVICE_DISCOVERY_DRIVER_vDisconnectLogger();
            }

            osDelay(5000);
        }
        else
        {
            osDelay(5000);
        }

        } /* end if (!bKernelWakeup) */
        else
        {
            /* Shake wake (kernelV2): listen for a console's CONNECT for
             * FRKERNEL_SHAKE_WINDOW_MS, then go back to the schedule if none
             * came. The shake itself already opened the window, so a connect
             * could land even while a campaign was still running; it is
             * re-opened here so the operator gets the full window from the
             * moment this device is actually idle and listening.
             *
             * The radio is woken HERE, on the task that sequences its power,
             * not only by the trigger: a shake that arrived during a campaign
             * used to be followed by that campaign's tail deep-sleeping the
             * radio, and the 3-minute window that came after it was deaf. The
             * solar-activation path had the same hole and never woke the radio
             * at all. */
            HAL_UART_vInit();
            DEBUG_vInit();
            /* Not when the radio is already awake: a session opened from a
             * presence beacon's listen window arrives here with the radio
             * handed over awake in RX (LORARADIO_bKeepAwakeAfterWindow), and
             * re-initialising it now would cut off the tag's "connected"
             * reply, which the kernel is sending at this very moment. */
            if (LORARADIO_bIsAsleep())
                LORARADIO_vWakeUp();

            if (!FRKERNEL_bIsActive() && bShakePending)
            {
                FRKERNEL_vOpenWindow(FRKERNEL_WINDOW_SHAKE, FRKERNEL_SHAKE_WINDOW_MS);
                DBG_LOG("DeviceDiscovery: shake - kernel listening up to %u s for a connect\r\n",
                    (unsigned)(FRKERNEL_SHAKE_WINDOW_MS / 1000U));

                /* Drop any leftover discovery TimeSync auto-arm: this wake is
                 * for kernel commands, not OTA. Left armed, a stray OtaPrep
                 * here would latch and sit un-consumed, then reject the next
                 * campaign's real OtaPrep as a different-sid session, wedging
                 * this secondary out of OTA. The next discovery TimeSync
                 * re-arms it anyway; an explicit "w" re-arms via the kernel. */
                if (!FOTA_bAcceptanceArmedViaKernel())
                    FOTA_vDisarmAcceptance();

                while (FRKERNEL_bWindowOpen() && !FRKERNEL_bIsActive())
                    (void)osThreadFlagsWait(DEVICE_DISCOVERY_NOTIFY_KERNEL, osFlagsWaitAny, 500U);

                if (!FRKERNEL_bIsActive())
                    DBG_LOG("DeviceDiscovery: shake window expired, no connect - back to schedule\r\n");
            }
            bShakePending = false;
        }

kernel_session:
        /* ---- Kernel session ----
         * While a session is active the kernel owns this device: no campaign,
         * no scheduled wake (the schedule task stands down, see
         * FRKERNEL_bHoldsDevice), no GPS, no mesh traffic (MeshNetwork drops
         * it). Only "x", 5 min without a command, or a terminal command
         * (sleep, radio test) gives the device back. */
        if (FRKERNEL_bIsActive())
            DEVICE_DISCOVERY_vRunKernelSession();

        /* ---- Deep sleep ---- */
        MESHNETWORK_vResetNodeRole();

        EVTLOG(LOG_DEVICE_ENTERING_SLEEP, eDeviceRole);

        DBG_LOG("DeviceDiscovery: Waiting for synchronized wake-up...\r\n");

        /* Let anything still queued for the radio actually leave - the final
         * reply of a kernel session, say - before the chip goes into cold
         * sleep. Sleeping it with a packet in carrier sense lost that packet,
         * and the radio task then drove a chip whose registers had been
         * reset. Bounded, then whatever is left is dropped. */
        {
            const uint32_t u32DrainStart = osKernelGetTickCount();
            while (!LORARADIO_bTxQuiet(0U) &&
                   ((osKernelGetTickCount() - u32DrainStart) < DEVICE_DISCOVERY_TX_DRAIN_MAX_MS))
                osDelay(20);
            LORARADIO_vFlushTxQueue();
        }
        osDelay(100);
        LORARADIO_vEnterDeepSleep();

        /* End of pass - release the sleep lock this pass took at its top. */
        SYSTEM_vSleepLockRelease();
    }
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_vRunKernelSession
 *
 * The AppTask's half of a kernel session: stop everything else, then serve
 * the OTA rendezvous until the session ends.
 * -------------------------------------------------------------------------- */
static void DEVICE_DISCOVERY_vRunKernelSession(void)
{
    DBG_LOG("DeviceDiscovery: kernel session - all other activity stopped\r\n");

    /* Cancel whatever the wake was doing. Each of these is a no-op when the
     * thing it stops is not running. */
    MESHNETWORK_vSetCampaignOpen(false);       /* no DReq starts an episode   */
    MESHNETWORK_vStopBeaconingSelf();
    if (eDeviceRole == DEVICE_ROLE_PRIMARY)
        MESHNETWORK_vStopPrimaryAck();
    MESHNETWORK_vFlushTxQueue(false);          /* pending relays/beacons; the
                                                * radio queue is left alone so
                                                * the kernel's own replies go */
    GPS_vShutdown();                           /* pre-trigger / sleep-exit fix */
    if (!FOTA_bAcceptanceArmedViaKernel())
        FOTA_vDisarmAcceptance();
    bShakePending = false;                     /* a pending shake is served   */
    /* Any DISCOVERY_KERNEL_BIT still set now belongs to this session - its
     * own open (DEVICE_DISCOVERY_vOnKernelSession) or the shake it serves -
     * and would only cost an empty extra pass afterwards. A new shake during
     * the session is ignored by the trigger, so nothing real is lost. */
    (void)osEventFlagsClear(xDiscoveryEventFlags, DISCOVERY_KERNEL_BIT);

    /* The radio is NOT re-initialised here: every path into a session already
     * has it awake (campaign, shake branch, or the kernel branch a bench-UART
     * session wakes), and LORARADIO_vWakeUp re-runs the radio init from this
     * task - right while the tag's "connected" reply may be on the air. */

    /* The OTA-over-kernel rendezvous:
     *   - a secondary armed with "w" runs the receive in-place when the
     *     primary's OtaPrep arrives (a verified image resets into the
     *     bootloader; a failure returns here and the session carries on);
     *   - a primary asked with "o" distributes the staged image here.
     * Only an EXPLICIT kernel arm counts: a leftover discovery TimeSync
     * auto-arm consumed here would start a receive that no primary is feeding
     * (the "receiving v... 0/N chunks - abort" seen in field logs). */
    while (FRKERNEL_bIsActive())
    {
        if ((eDeviceRole == DEVICE_ROLE_SECONDARY) &&
            FOTA_bAcceptanceArmedViaKernel() && FOTA_bPrepPending())
        {
            FOTA_vSecondaryReceive();
        }
        else if ((eDeviceRole == DEVICE_ROLE_PRIMARY) && FOTA_bDistributeRequested())
        {
            FOTA_vClearDistributeRequest();
            FOTA_vDistribute();
        }

        (void)osThreadFlagsWait(DEVICE_DISCOVERY_NOTIFY_KERNEL | DEVICE_DISCOVERY_NOTIFY_OTA,
                                osFlagsWaitAny, 500U);
    }

    DBG_LOG("DeviceDiscovery: kernel session over - device back on its schedule\r\n");
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_vCheckWakeupScheduleTask
 *
 * Subscribes to the 1-second platform heartbeat.  Each tick it checks
 * whether the current UTC timestamp aligns with the configured wake interval;
 * if so (and power class permits) it wakes the discovery campaign.
 * -------------------------------------------------------------------------- */
static void DEVICE_DISCOVERY_vCheckWakeupScheduleTask(void *pvParameters)
{
    (void)pvParameters;

    /* B6: slot latches. The old exact `phase == 0` compare missed a wake
     * whenever the RTC was stepped FORWARD across a boundary (TimeSync /
     * logger sync) and double-fired when stepped BACKWARD across one.
     * Fire once per interval slot (utc / interval), strictly increasing:
     *   - slot > lastFired          -> fire and latch (catches forward jumps
     *                                  and ordinary boundaries, even if the
     *                                  exact boundary second was missed)
     *   - slot == lastFired         -> already ran this slot (backward step
     *                                  re-entering the previous slot: no
     *                                  double campaign)
     *   - slot << lastFired (> 1)   -> large backward correction / interval
     *                                  change: resync the latch, no fire
     * Armed (not fired) on the first heartbeat so boot behaviour matches the
     * old code: first campaign at the next boundary. */
    static uint64_t u64LastFiredSlot = 0;
    static bool     bSlotValid       = false;
    static uint64_t u64LastGpsSlot   = 0;
    static bool     bGpsSlotValid    = false;

    PLATFORM_bSubscribeToHeartbeat(osThreadGetId(), HB_ALLOW_IN_RECOVERY);

    for (;;)
    {
        /* Block until the platform heartbeat fires (any flag) */
        osThreadFlagsWait(0x7FFFFFFFU, osFlagsWaitAny, osWaitForever);

        uint64_t u64Utc       = RTC_u64GetUTC();
        uint32_t u32IntervalS = (uint32_t)MESHNETWORK_u8GetWakeupInterval() * 60U;

        /* Both roles wake on WakeupInterval in both modes. In LoRaWAN mode
         * the reports run on their own 15 min schedule below, independent of
         * this one. */
        uint64_t u64Slot      = u64Utc / (uint64_t)u32IntervalS;

        /* ---- RSSI test: participate in nothing ----
         * Same shape as the ProductionSleep gate below: one continue skips
         * the scheduled discovery wake, the LoRaWAN report window and the
         * GPS pre-trigger. Unlike ProductionSleep this does not sleep — the
         * mode holds its own sleep lock — it simply stops the schedule from
         * starting campaigns underneath a test that owns the radio. */
        if (RADIOTESTMODE_bActive())
            continue;

        /* ---- Kernel holds the device: participate in nothing ----
         * A kernel session (or a shake window still waiting for a connect)
         * owns this device. No discovery wake, LoRaWAN report or GPS
         * pre-trigger may start underneath it. Before kernelV2 this task never
         * looked: each slot boundary during a session re-initialised the UART,
         * reset the mesh node role and re-ran the radio's init from this task
         * - mid kernel reply or log stream - and then left a stale campaign to
         * run minutes late once the session ended.
         *
         * The slot latches are moved on, not left behind, so the slots that
         * pass during the session are skipped rather than fired late the
         * moment it ends; the next campaign is the next real boundary. */
        if (FRKERNEL_bHoldsDevice())
        {
            if (bSlotValid)
                u64LastFiredSlot = u64Slot;
            if (bGpsSlotValid && (u32IntervalS > DEVICE_DISCOVERY_GPS_PRETRIGGER_S))
                u64LastGpsSlot = (u64Utc + DEVICE_DISCOVERY_GPS_PRETRIGGER_S) / (uint64_t)u32IntervalS;
            /* A session that opens before the boot fix was requested (a
             * station talking in the first second) means the operator owns
             * this boot: no boot fix after it. One that opens later has
             * already cancelled the running fix (vRunKernelSession). */
            bBootFixDecided = true;
            continue;
        }

        /* ---- Boot GPS fix (secondary) ----
         * Requested on the first heartbeat, held until its session ends; see
         * DEVICE_DISCOVERY_BOOT_GPS_TIMEOUT_S. Only from PRODUCTION_READY, the
         * state every boot starts in. bForce: the RTC is at 1970 after a reset,
         * so this fix runs even when routine GPS is disabled by the fr9 setting,
         * the same as the production-sleep exit fix. A power class below
         * NORMAL would make GPS_vRequestFix refuse, so skip it with a log
         * line instead and go straight on to the mode. */
        if (!bBootFixDecided)
        {
            bBootFixDecided = true;
            if ((eDeviceRole == DEVICE_ROLE_SECONDARY) &&
                (eProductionState == PRODUCTION_READY))
            {
                if (POWER_tGetState() & POWER_CLASS_NORMAL)
                {
                    DBG_LOG("DeviceDiscovery: boot GPS fix (%u s timeout) before entering %s\r\n",
                            (unsigned)DEVICE_DISCOVERY_BOOT_GPS_TIMEOUT_S,
                            SETTINGS_bGetBool(inService) ? "service" : "production sleep");
                    GPS_vRequestFix(true, DEVICE_DISCOVERY_BOOT_GPS_TIMEOUT_S, true);
                    bBootFixActive = true;
                }
                else
                {
                    DBG_LOG("DeviceDiscovery: boot GPS fix skipped - power class not NORMAL\r\n");
                }
            }
        }

        /* GPS_vRequestFix flips the GPS to ACQUIRING synchronously, so this
         * reads true from the request on, until the session has powered off. */
        if (bBootFixActive && !GPS_bIsActive())
        {
            bBootFixActive = false;
            DBG_LOG("DeviceDiscovery: boot GPS fix done\r\n");
        }

        /* ---- Boot window end ----
         * Placed after the kernel-holds check on purpose: while a session is
         * open (a production station running its tests) this does not run, so
         * production sleep is never entered underneath it. It runs on the first
         * heartbeat after the session ends instead.
         *
         * A secondary that is not in service goes back to production sleep
         * here. That is what makes a freshly programmed unit come up asleep -
         * inService defaults to false - and what keeps a unit in its box asleep
         * through a reset or brown-out after it was put to sleep with 'P'.
         *
         * The window also stays open while the boot GPS fix runs, so the mode
         * (production sleep or the schedule) starts only after that session. */
        if (!bBootWindowDone && !bBootFixActive &&
            ((osKernelGetTickCount() - u32BootTick) >= APP_BOOT_WINDOW_MS))
        {
            bBootWindowDone = true;

            bool bToSleep = (eDeviceRole == DEVICE_ROLE_SECONDARY) &&
                            (eProductionState == PRODUCTION_READY) &&
                            !SETTINGS_bGetBool(inService);
            if (bToSleep)
            {
                DBG_LOG("DeviceDiscovery: not in service yet - entering ProductionSleep\r\n");
                (void)DEVICE_DISCOVERY_bEnterProductionSleep();
            }

            /* Put the radio to sleep. The radio task starts the chip in RX at
             * boot, and only the tail of an AppTask pass deep-sleeps it - so a
             * boot that went from here straight into production sleep, or on
             * to wait for its first scheduled wake, left the radio receiving:
             * 5.3 mA in production sleep on the first V3 RevA secondary at the
             * production station (2026-12-09), against ~20 uA expected. Not
             * while an AppTask pass runs (a shake or kernel pass owns the
             * radio and sleeps it at its own tail); the kernel holding the
             * device never gets here. Queued TX leaves first, as at the tail. */
            if (!bAppTaskBusy)
            {
                const uint32_t u32DrainStart = osKernelGetTickCount();
                while (!LORARADIO_bTxQuiet(0U) &&
                       ((osKernelGetTickCount() - u32DrainStart) < DEVICE_DISCOVERY_TX_DRAIN_MAX_MS))
                    osDelay(20);
                if (!bAppTaskBusy)
                {
                    LORARADIO_vFlushTxQueue();
                    LORARADIO_vEnterDeepSleep();
                    DBG_LOG("DeviceDiscovery: boot window over - radio asleep\r\n");
                }
            }

            /* Release the boot lock only after the lines above had time to
             * leave the debug UART. Released first, the MCU went into STOP2
             * with them still queued and they never came out (bench,
             * 2026-12-09: the flash log had "entering ProductionSleep", the
             * UART did not) - and the production station waits for exactly
             * that line before it measures the sleep current. */
            if (bBootWindowLocked)
            {
                osDelay(100U);
                bBootWindowLocked = false;
                SYSTEM_vSleepLockRelease();
            }

            if (bToSleep)
                continue;
        }

        /* ---- Boot GPS fix still running: no mode yet ----
         * No discovery wake, LoRaWAN report or GPS pre-trigger while the boot
         * fix runs. Slot latches move on as for a kernel session, so the slots
         * that pass are skipped rather than fired late; when the fix sets the
         * RTC, the jump is a big forward step, which only resyncs the latch. */
        if (bBootFixActive)
        {
            if (bSlotValid)
                u64LastFiredSlot = u64Slot;
            if (bGpsSlotValid && (u32IntervalS > DEVICE_DISCOVERY_GPS_PRETRIGGER_S))
                u64LastGpsSlot = (u64Utc + DEVICE_DISCOVERY_GPS_PRETRIGGER_S) / (uint64_t)u32IntervalS;
            continue;
        }

        /* ---- ProductionSleep: secondary only — primary has no solar panel ---- */
        if (eDeviceRole == DEVICE_ROLE_SECONDARY && eProductionState == PRODUCTION_SLEEP)
        {
            /* SolarSleep (kernel 'S'): shake-to-wake only. Skip the
             * solar-activation check below entirely — the whole point is to
             * stay disabled while the panel charges the battery, so a rising
             * Vsolar must not pull us out. The continue still applies,
             * so no scheduled discovery wake fires either. Exit is via the
             * shake sequence -> DEVICE_DISCOVERY_vTriggerKernelWakeup(). */
            if (bSolarWakeDisabled)
                continue;

            /* ProductionSleep exit is gated on panel VOLTAGE — this board
             * measures Vsolar only, no panel current. */
            if (SOLAR_u16GetVSolarMV() >= SOLAR_ACTIVATION_VSOLAR_MV)
            {
                eProductionState = PRODUCTION_ACTIVE;
                DEVICE_DISCOVERY_vSetInService(true);
                /* Swap the STOP2-indicator LED back to red now that we're
                 * no longer in ProductionSleep — see the setter's docs. */
                HAL_SYSTEM_vSetSleepIndicatorLed(HAL_SYSTEM_SLEEP_LED_RED);

                /* Re-arm the debug UART BEFORE logging so the activation is
                 * observable live — STOP2 parked its pins analog and this
                 * branch is otherwise the only wake path that forgets to
                 * restore them.
                 *
                 * No kernel window and no sleep lock any more (kernelV2): the
                 * kernel opens only on the shake sequence and in the first
                 * seconds of a discovery wake. This path used to set
                 * DISCOVERY_KERNEL_BIT for a 3-minute window that it never
                 * woke the radio for, so it held the MCU out of STOP2 for three
                 * minutes listening with a sleeping receiver. The device simply
                 * resumes its schedule; its first campaign is the next slot. */
                HAL_UART_vInit();
                DEBUG_vInit();

                DBG_LOG("DeviceDiscovery: Solar activation (%u mV) - exiting ProductionSleep\r\n",
                    SOLAR_u16GetVSolarMV());

                /* Fire a GPS fix immediately on takeoff, not just at the next
                 * scheduled 3-min pre-trigger: a device that just spent an
                 * unbounded stretch in ProductionSleep (no RTC-correcting
                 * TimeSync while asleep) is exactly the case most likely to
                 * have a drifted RTC, so get it corrected as early as possible.
                 * GPS_vRequestFix() owns its own deep-sleep lock. */
                if (POWER_tGetState() & POWER_CLASS_NORMAL)
                {
                    DBG_LOG("DeviceDiscovery: GPS acquire on ProductionSleep wake (5 min timeout)\r\n");
                    /* bForce=true: RTC correction after unbounded
                     * ProductionSleep must run even if the user disabled
                     * routine GPS via fr9. */
                    GPS_vRequestFix(true, 300, true);
                }
            }
            continue;
        }

        /* --- Discovery wake trigger: once per interval slot (B6) --- */
        bool bFireDiscovery = false;
        if (!bSlotValid)
        {
            u64LastFiredSlot = u64Slot;          /* boot: arm, don't fire */
            bSlotValid       = true;
        }
        else if (u64Slot > u64LastFiredSlot + 1ULL)
        {
            /* Big forward jump. In practice this is a clock resync -- typically
             * the AT+TSREQ that ended the first campaign after a boot with no
             * RTC backup (fake epoch small u64Utc -> real ~1.7e9). Without
             * this, the wake immediately after the sync would fire a whole
             * second campaign against a fr9 that JUST finished processing
             * the first one, so we'd get two "Total devices discovered" log
             * entries a few seconds apart even though the interval is minutes.
             * Just resync the latch and skip the fire -- the next real slot
             * boundary is the one worth waking for. */
            u64LastFiredSlot = u64Slot;
        }
        else if (u64Slot > u64LastFiredSlot)
        {
            u64LastFiredSlot = u64Slot;
            bFireDiscovery   = true;
        }
        else if ((u64LastFiredSlot - u64Slot) > 1ULL)
        {
            u64LastFiredSlot = u64Slot;          /* big backward correction: resync */
        }

        if (bFireDiscovery)
        {
            /* Scheduled wakes still fire in LOW; only RECOVERY suppresses them.
             * GPS gates strictly on NORMAL itself, so a LOW wake just produces
             * a discovery campaign without a fresh fix attempt. */
            if (POWER_tGetState() & (POWER_CLASS_NORMAL | POWER_CLASS_LOW))
            {
                /* A sleep lock held for exactly this preparation, released
                 * once the wake has been handed to the AppTask below. The
                 * AppTask still takes its own lock for the campaign (see the
                 * top of DEVICE_DISCOVERY_vAppTask); this one only covers the
                 * gap before it does.
                 *
                 * Without it the debug UART was dead for every scheduled
                 * campaign. LORARADIO_vWakeUp() below ends in
                 * LORARADIO_DRIVER_vEnterRxMode(), which does osDelay(5); with
                 * the AppTask still blocked on its event flags nothing else is
                 * ready, the idle task enters STOP2 (it has no minimum-idle
                 * floor), and that STOP2 parks PA2/PA3 analog and wipes USART2
                 * - straight after HAL_UART_vInit()/DEBUG_vInit() had restored
                 * them. The AppTask then holds its lock for the whole campaign,
                 * so nothing re-armed the UART until the next boot. Found on
                 * the first V3 RevA primary (2026-12-10) with the fr9 simulated
                 * on the debug UART (FR9_LINK_ON_DEBUG_UART): every campaign
                 * after the boot one logged "RDY not received", and SWD reads
                 * mid-campaign showed USART2 CR1 = BRR = 0 and PA2/PA3 in
                 * analog mode. The real fr9 link (USART1) was unaffected, as
                 * its session reconfigures it under the AppTask's lock.
                 *
                 * Acquired and released in the same pass, so it cannot leak a
                 * count the way the old trigger-side locks did. Releasing
                 * before the AppTask acquires leaves no STOP2 window either:
                 * the flag set below has already made the AppTask ready, and
                 * STOP2 is only entered from the idle task. */
                SYSTEM_vSleepLockAcquire();

                if (eDeviceRole == DEVICE_ROLE_PRIMARY)
                    FARMRANGER_vUartOnWake();

                HAL_UART_vInit();
                DEBUG_vInit();

                /* Clear any node role left over from off-schedule mesh activity
                 * (e.g. a DReq from a primary's catch-up campaign that started
                 * this node beaconing between scheduled wakes). Done before the
                 * radio comes up so this campaign begins from a clean UNKNOWN
                 * role and beacons the current dreq rather than a stale one. */
                MESHNETWORK_vResetNodeRole();

                LORARADIO_vWakeUp();

                DBG_LOG("\r\n--- WAKEUP ---\r\n");

                /* One solar reading per production wake instead of every 10 s
                 * (see ENABLE_SOLAR_PERIODIC_LOG in build_config.h). Primary has
                 * no solar panel. */
                if (eDeviceRole == DEVICE_ROLE_SECONDARY)
                {
                    DBG_LOG("solar: Vsolar=%u mV\r\n", SOLAR_u16GetVSolarMV());
                }

                osEventFlagsSet(xDiscoveryEventFlags, DISCOVERY_WAKEUP_BIT);

                SYSTEM_vSleepLockRelease();
            }
        }

        /* --- LoRaWAN-mode reports (SECONDARY only) ---
         * One report per LORAWAN_UPLINK_PERIOD_S, in the window that closes
         * just before each 15 min UTC boundary B (LoRaWan.h has the timeline):
         *
         *   B - LORAWAN_GPS_LEAD_S              request a GPS fix
         *   first second the GPS is idle again  start the report (fix or not)
         *   B - LORAWAN_UPLINK_DEADLINE_LEAD_S  start it now regardless
         *
         * Wake boundaries are multiples of 15 min too, so the window always
         * closes before any mesh wake can open. The mesh wake is untouched by
         * this and still runs on WakeupInterval, for the TimeSync.
         *
         * A report is only started while the AppTask is idle - it is the task
         * that will run it, and if it is still inside a wake or a kernel
         * session that session may own the radio. It retries every second
         * until the deadline, then gives the slot up. */
        static uint64_t u64LastReportSlot = 0ULL;
        static uint64_t u64LastGpsReqSlot = 0ULL;
        if (eDeviceRole == DEVICE_ROLE_SECONDARY &&
            MESHNETWORK_eGetDiscoveryMode() == DISCOVERY_MODE_LORAWAN)
        {
            uint64_t u64UpSlot = (u64Utc / (uint64_t)LORAWAN_UPLINK_PERIOD_S) + 1ULL;
            uint64_t u64BoundaryUtc = u64UpSlot * (uint64_t)LORAWAN_UPLINK_PERIOD_S;
            uint32_t u32ToBoundaryS = (uint32_t)(u64BoundaryUtc - u64Utc);   /* 1..period */

            bool bInWindow = (u32ToBoundaryS <= LORAWAN_GPS_LEAD_S) &&
                             (u32ToBoundaryS >= LORAWAN_UPLINK_DEADLINE_LEAD_S);

            if (bInWindow && u64UpSlot != u64LastReportSlot)
            {
                if (u64UpSlot != u64LastGpsReqSlot)
                {
                    /* Window entry: ask for the fix. GPS_vRequestFix applies
                     * the fr9 GPS-disable flag and the power class itself, and
                     * owns its own sleep lock. Its TTFF timeout ends the
                     * session by the deadline, which is what the "GPS idle"
                     * trigger below keys on. */
                    u64LastGpsReqSlot = u64UpSlot;
                    if (MESHNETWORK_bGetGpsEnabled() && (POWER_tGetState() & POWER_CLASS_NORMAL))
                    {
                        HAL_UART_vInit();
                        DEBUG_vInit();
                        DBG("DeviceDiscovery: LoRaWAN report GPS pre-trigger\r\n");
                        GPS_vRequestFix(true, LORAWAN_GPS_TTFF_TIMEOUT_S, false);
                    }
                }
                else if (!GPS_bIsActive() ||
                         u32ToBoundaryS <= LORAWAN_UPLINK_DEADLINE_LEAD_S)
                {
                    if (!bAppTaskBusy && !RADIOTESTMODE_bActive() && !FRKERNEL_bIsActive() &&
                        (POWER_tGetState() & (POWER_CLASS_NORMAL | POWER_CLASS_LOW)))
                    {
                        u64LastReportSlot     = u64UpSlot;
                        u32LoRaWanDeadlineUtc = (uint32_t)(u64BoundaryUtc - LORAWAN_UPLINK_DEADLINE_LEAD_S);
                        /* No sleep lock: the AppTask takes its own. */
                        osEventFlagsSet(xDiscoveryEventFlags, DISCOVERY_LORAWAN_UPLINK_BIT);
                    }
                    else if (u32ToBoundaryS <= LORAWAN_UPLINK_DEADLINE_LEAD_S)
                    {
                        u64LastReportSlot = u64UpSlot;
                        DBG_LOG("DeviceDiscovery: LoRaWAN report slot missed - device busy\r\n");
                    }
                }
            }
        }

        /* --- GPS pre-trigger (SECONDARY only) ---
         * GPS is not fitted on PRIMARY boards. Fire-and-forget 3 minutes
         * before each scheduled wake so a fresh fix is cached by the time
         * the AppTask runs. The AppTask never blocks on a GPS result.
         *
         * B6: slot-latched like the discovery trigger — the old exact
         * `phase == interval - 180` compare skipped the pre-trigger whenever
         * that one heartbeat second was missed. Fire once inside the last
         * PRETRIGGER window of each interval; the slot being pre-triggered is
         * the UPCOMING one ((utc + lead) / interval). */
        bool bFireGps = false;
        /* Not in LoRaWAN mode: its wakes carry no position (no beacons), and
         * the reports trigger their own fix above. The latch is left alone
         * while skipped; its forward-jump resync re-arms it on the way back
         * to advanced mode. */
        if (eDeviceRole == DEVICE_ROLE_SECONDARY &&
            MESHNETWORK_eGetDiscoveryMode() != DISCOVERY_MODE_LORAWAN &&
            u32IntervalS > DEVICE_DISCOVERY_GPS_PRETRIGGER_S)
        {
            uint32_t u32Phase   = (uint32_t)(u64Utc % (uint64_t)u32IntervalS);
            uint64_t u64GpsSlot = (u64Utc + DEVICE_DISCOVERY_GPS_PRETRIGGER_S)
                                  / (uint64_t)u32IntervalS;
            if (!bGpsSlotValid)
            {
                u64LastGpsSlot = u64GpsSlot;     /* boot: arm, don't fire */
                bGpsSlotValid  = true;
            }
            else if (u64GpsSlot > u64LastGpsSlot + 1ULL)
            {
                /* Big forward jump -- clock resync; see the discovery slot
                 * latch above for full reasoning. Just resync, don't fire. */
                u64LastGpsSlot = u64GpsSlot;
            }
            else if (u32Phase >= (u32IntervalS - DEVICE_DISCOVERY_GPS_PRETRIGGER_S) &&
                     u64GpsSlot > u64LastGpsSlot)
            {
                u64LastGpsSlot = u64GpsSlot;
                bFireGps       = true;
            }
            else if (u64LastGpsSlot > u64GpsSlot + 1ULL)
            {
                u64LastGpsSlot = u64GpsSlot;     /* big backward correction: resync */
            }
        }

        if (bFireGps && (POWER_tGetState() & POWER_CLASS_NORMAL))
        {
            /* GPS_vRequestFix() owns its deep-sleep lock now (taken on the
             * cold-start transition, released in GPS_vPowerOff()), so no
             * lock is taken here and an overlap with an in-flight GPS
             * session — a still-running ProductionSleep-exit fix, say —
             * simply attaches instead of leaking a second lock. The
             * POWER_CLASS_NORMAL guard is kept as an optimisation: it
             * skips the UART/DEBUG re-arm when GPS_vRequestFix() would
             * refuse for want of power anyway. */
            HAL_UART_vInit();
            DEBUG_vInit();

            DBG("DeviceDiscovery: GPS pre-trigger\r\n");
            /* auto-shutdown on completion, bounded to GPS_PRETRIGGER_S so it
             * can never run forever. bForce=false: respects the user's
             * fr9-side GPS-disable setting (unlike the ProductionSleep-exit
             * paths, which need RTC correction regardless). */
            GPS_vRequestFix(true, 120, false);
        }
    }
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_vSendTS
 * -------------------------------------------------------------------------- */
/* Both call sites used to EVTLOG(LOG_TX_TS, 1) themselves. The event now
 * comes from MESHNETWORK_vSendTimeSync, which is the only place that knows
 * whether the packet actually reached the TX queue and which of its two
 * airings went out. */
static void DEVICE_DISCOVERY_vSendTS(void)
{
    DBG_LOG("\r\n--- START TIMESYNC ---\r\n");

    /* Advertise whatever image is currently staged in ext flash (0 if none
     * valid) so every secondary that hears this campaign's TimeSync learns
     * an update exists and can auto-arm itself — see
     * MESHNETWORK_vHandleTimeSync. This is the same image
     * FOTA_vDistribute() will later broadcast on its own dedicated wake
     * slot; announcing it here costs 4 bytes and one flash-metadata read,
     * no dedicated round trip. */
    uint32_t u32StagedVer = 0U;
    FotaMeta_t tMeta;
    if (FOTA_bGetMeta(&tMeta) && tMeta.bValid)
    {
        /* Only advertise what we can actually deliver. bValid alone says the
         * metadata is intact, not that the image still verifies — a primary
         * whose PRE-SEND check keeps failing would otherwise keep telling the
         * whole fleet "newer fw available", arming every secondary for an
         * update it can never send. Suppress the advertisement until a good
         * verify clears the suspicion; the image itself is kept. */
        if (FOTA_bStagedImageTrusted())
        {
            u32StagedVer = tMeta.u32Version;
        }
        else
        {
            DBG_LOG("Fota: staged v%lu not advertised - last PRE-SEND verify failed\r\n",
                    (unsigned long)tMeta.u32Version);
        }
    }

    MESHNETWORK_vSendTimeSync(RTC_u64GetUTC(), MESHNETWORK_tGetWakeupInterval(),
                               u32StagedVer,
                               MESHNETWORK_eGetDiscoveryMode(),
                               MESHNETWORK_bGetGpsEnabled(),
                               MESHNETWORK_bGetLedsEnabled());
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_vTriggerKernelWakeup
 * -------------------------------------------------------------------------- */
void DEVICE_DISCOVERY_vTriggerKernelWakeup(void)
{
    /* Already in a session: the operator is connected and nothing may
     * interrupt the kernel - a second shake changes nothing. */
    if (FRKERNEL_bIsActive())
    {
        DBG_LOG("DeviceDiscovery: shake ignored - kernel session already active\r\n");
        return;
    }

    /* Shake is the documented — and, on a beaconing secondary, the only —
     * way out of the R&D radio-test mode: once beaconing it drops every
     * inbound packet, so no over-the-air command can reach it.
     *
     * Left first, before any of the normal wakeup work below, so what follows
     * is exactly the kernel window a shake would have produced had the mode
     * never been entered. This function is only ever reached from the
     * secondary-only shake sequence in Movement.c, so a listening primary is
     * unaffected — it exits on "Q" instead. */
    if (RADIOTESTMODE_bActive())
        RADIOTESTMODE_vExit("shake");

    /* Re-arm the debug UART so the wake is observable. The radio is NOT woken
     * here and no sleep lock is taken: the AppTask does both when it picks up
     * DISCOVERY_KERNEL_BIT (see the top of DEVICE_DISCOVERY_vAppTask and its
     * shake branch). If the AppTask is mid-campaign the radio is awake anyway,
     * and the window opened below already lets a connect land there. */
    HAL_UART_vInit();
    DEBUG_vInit();
    DBG("\r\n--- KERNEL WAKEUP ---\r\n");

    /* This is the single entry point for shake-triggered wakeups (only ever
     * called from the secondary-only shake-sequence in Movement.c, same
     * role restriction as ProductionSleep — no role guard needed here). A
     * shake opens a kernel window regardless of eProductionState, but
     * without this it never leaves ProductionSleep: once the window or
     * session ends the device would fall back to waiting for Vsolar instead
     * of resuming normal scheduled discovery. Mirrors the solar wake path. */
    if (eProductionState == PRODUCTION_SLEEP)
    {
        bool bWasSolarSleep = bSolarWakeDisabled;

        eProductionState   = PRODUCTION_ACTIVE;
        DEVICE_DISCOVERY_vSetInService(true);
        /* Shake is the ONLY exit from SolarSleep — clear the flag here or the
         * next ordinary production sleep would inherit it and ignore solar. */
        bSolarWakeDisabled = false;
        /* Swap the STOP2-indicator LED back to red now that we're no
         * longer in ProductionSleep — see HAL_SYSTEM_vSetSleepIndicatorLed. */
        HAL_SYSTEM_vSetSleepIndicatorLed(HAL_SYSTEM_SLEEP_LED_RED);
        DBG_LOG("DeviceDiscovery: Kernel wakeup - exiting %s\r\n",
                bWasSolarSleep ? "SolarSleep" : "ProductionSleep");

        /* Same rationale as the solar wake path: get the RTC corrected as
         * early as possible after an unbounded ProductionSleep stretch,
         * not just at the next scheduled pre-trigger. GPS_vRequestFix()
         * owns its own sleep lock (released inside GPS_vPowerOff()). If the
         * operator connects, the kernel session cancels it. */
        if (POWER_tGetState() & POWER_CLASS_NORMAL)
        {
            DBG_LOG("DeviceDiscovery: GPS acquire on ProductionSleep wake (5 min timeout)\r\n");
            /* bForce=true: same rationale as the solar wake path -
             * RTC correction after unbounded ProductionSleep. */
            GPS_vRequestFix(true, 300, true);
        }
    }
    else if ((eProductionState == PRODUCTION_READY) && !bBootWindowDone &&
             !SETTINGS_bGetBool(inService))
    {
        /* Shake while a not-in-service unit is still booting - in practice
         * during the boot GPS fix, which keeps the boot window open for up to
         * DEVICE_DISCOVERY_BOOT_GPS_TIMEOUT_S. Without this the unit would go
         * into production sleep the moment the fix ends, and the shake meant
         * to activate it would have been lost. Mark it in service now; the
         * boot fix already running stands in for the sleep-exit fix. */
        DEVICE_DISCOVERY_vSetInService(true);
        DBG_LOG("DeviceDiscovery: shake during boot - in service, no production sleep\r\n");
    }

    /* Listen for a connect from now on, even if the AppTask is still busy
     * with a campaign; the AppTask re-opens the full window once it is idle. */
    bShakePending = true;
    FRKERNEL_vOpenWindow(FRKERNEL_WINDOW_SHAKE, FRKERNEL_SHAKE_WINDOW_MS);
    osEventFlagsSet(xDiscoveryEventFlags, DISCOVERY_KERNEL_BIT);
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_vOnKernelSession
 *
 * Called by FrKernel when a session opens or closes. The thread flag wakes an
 * AppTask that is already busy (campaign loop, wake buffer, session loop). On
 * open, DISCOVERY_KERNEL_BIT also wakes an AppTask that is idle between wakes:
 * a bench-UART session can open then, and without a pass of its own nothing
 * would hold the sleep lock or run the session loop. That pass goes through
 * the kernel branch, which skips the shake window because a session is
 * already active (or nothing is pending) and falls into the session.
 * -------------------------------------------------------------------------- */
bool DEVICE_DISCOVERY_bPresenceAllowed(void)
{
    /* Production sleep is the shelf / shipping state: a unit in a box must not
     * spend ~20 uA announcing itself. A low or recovering battery likewise
     * keeps it for the schedule. A primary has no power-class manager and
     * reports whatever POWER_vInit left, which is NORMAL. */
    return !bAppTaskBusy &&
           bBootWindowDone &&
           !bShakePending &&
           (eProductionState != PRODUCTION_SLEEP) &&
           !RADIOTESTMODE_bActive() &&
           ((POWER_tGetState() & POWER_CLASS_NORMAL) != 0U);
}

void DEVICE_DISCOVERY_vOnKernelSession(bool bOpened)
{
    if (DeviceDiscoveryAppTask_handle != NULL)
        osThreadFlagsSet(DeviceDiscoveryAppTask_handle, DEVICE_DISCOVERY_NOTIFY_KERNEL);
    if (bOpened && (xDiscoveryEventFlags != NULL))
        osEventFlagsSet(xDiscoveryEventFlags, DISCOVERY_KERNEL_BIT);
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_vConfigDeviceRole
 * -------------------------------------------------------------------------- */
void DEVICE_DISCOVERY_vConfigDeviceRole(void)
{
    /* The role strap (PB12) has a 10k external pull-down that defines LOW, and
     * a PRIMARY straps it HIGH, so it is read as a plain input with NO internal
     * pull - an internal pull could only fight the strap.
     *
     * HAL_GPIO_vInit() already configured it that way in main(), but the input
     * is re-asserted here, immediately before the read, so this function does
     * not depend on what any earlier code left on the pin. No settle wait is
     * needed: the pad already sits at the level the board drives.
     *
     * Read it exactly once. The role is fixed for the life of the device, so
     * the pin is then parked analog with its pull cleared
     * (HAL_GPIO_vInitAnalogNoPull clears PUPDR, which the vendor HAL leaves
     * alone in analog mode) and is never read again. */
    HAL_GPIO_vInitInput(BSP_ROLE_BIT0_PORT, BSP_ROLE_BIT0_PIN, GPIO_NOPULL);
    eDeviceRole = HAL_GPIO_ReadPin(BSP_ROLE_BIT0_PORT, BSP_ROLE_BIT0_PIN)
                  ? DEVICE_ROLE_PRIMARY
                  : DEVICE_ROLE_SECONDARY;
    HAL_GPIO_vInitAnalogNoPull(BSP_ROLE_BIT0_PORT, BSP_ROLE_BIT0_PIN);
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_eGetDeviceRole
 * -------------------------------------------------------------------------- */
DeviceRole_e DEVICE_DISCOVERY_eGetDeviceRole(void)
{
    return eDeviceRole;
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_xGetTaskHandle
 * -------------------------------------------------------------------------- */
osThreadId_t DEVICE_DISCOVERY_xGetTaskHandle(void)
{
    return DeviceDiscoveryAppTask_handle;
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_bEnterSleepMode — shared body for the two super-deep-sleep
 * commands. Identical in every respect (state, indicator LED, suppressed
 * discovery/acc logging) except whether a solar-level rise may wake us:
 *   bAllowSolarWake == true  -> kernel 'P'  (solar OR shake)
 *   bAllowSolarWake == false -> kernel 'S' (shake only; the panel gets
 *                               to charge the battery undisturbed)
 * -------------------------------------------------------------------------- */
static bool DEVICE_DISCOVERY_bEnterSleepMode(bool bAllowSolarWake)
{
    const char *pacName = bAllowSolarWake ? "ProductionSleep" : "SolarSleep";

    /* Returns false, having done nothing, on a primary - so the kernel can
     * say so instead of acknowledging a sleep that never happened. */
    if (eDeviceRole != DEVICE_ROLE_SECONDARY)
    {
        DBG_LOG("DeviceDiscovery: %s not applicable on primary device\r\n", pacName);
        return false;
    }

    bSolarWakeDisabled = !bAllowSolarWake;
    /* Set the state FIRST: the schedule task gates on it, so from here on it
     * starts nothing new (no scheduled wake, no GPS pre-trigger) while we
     * tear down what is already running. */
    eProductionState   = PRODUCTION_SLEEP;

    /* Kill anything still running so the device goes down clean instead of
     * sitting awake for minutes after being told to sleep.
     *
     * GPS is the one that both holds a sleep lock AND leaves a device
     * powered: the solar/kernel wake paths kick off a 5-minute
     * GPS_vRequestFix(), so without this the module would keep running (and
     * blocking STOP2) long after the command. GPS_vShutdown() powers the
     * receiver down and releases that lock through the normal
     * GPS_vPowerOff() path, so the accounting stays exact — no leak, and no
     * double release (it no-ops when already idle).
     *
     * The other in-flight work needs no forced teardown, it just has to be
     * allowed to fall through its own exit: the AppTask's campaign / kernel
     * windows now break out on PRODUCTION_SLEEP and release their sleep lock
     * at the loop tail as always, and the FrKernel handler closes the
     * session right after acking. A FOTA receive is deliberately left alone
     * — it owns flash state mid-write and unwinds safely on its own silence
     * timeout; forcing it here would risk a worse mess than the short wait. */
    GPS_vShutdown();

    /* Swap the STOP2-indicator LED to green so the bench can tell
     * "asleep in ProductionSleep/SolarSleep, waiting for solar/shake" apart
     * from the normal red "asleep between scheduled wakes" at a glance. Any
     * exit path (solar activation or Kernel wakeup) swaps it back to red. */
    HAL_SYSTEM_vSetSleepIndicatorLed(HAL_SYSTEM_SLEEP_LED_GREEN);
    DBG_LOG("DeviceDiscovery: Entering %s\r\n", pacName);
    return true;
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_bEnterProductionSleep
 * -------------------------------------------------------------------------- */
bool DEVICE_DISCOVERY_bEnterProductionSleep(void)
{
    if (!DEVICE_DISCOVERY_bEnterSleepMode(true))
        return false;
    /* Persisted, unlike SolarSleep: a unit put back into production sleep must
     * stay there through a reset until solar or a shake brings it out. */
    DEVICE_DISCOVERY_vSetInService(false);
    return true;
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_vSetInService — persist the production-sleep state.
 * SETTINGS_bCommit() writes nothing when the value is already stored, so the
 * boot-time re-entry of an unchanged state costs no flash wear.
 * -------------------------------------------------------------------------- */
static void DEVICE_DISCOVERY_vSetInService(bool bInService)
{
    SETTINGS_vSetBool(inService, bInService);
    SETTINGS_vSetBool(has_inService, true);
    if (!SETTINGS_bCommit())
        DBG_LOG("DeviceDiscovery: could not persist inService=%u\r\n", (unsigned)bInService);
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_bEnterSolarSleep
 * -------------------------------------------------------------------------- */
bool DEVICE_DISCOVERY_bEnterSolarSleep(void)
{
    return DEVICE_DISCOVERY_bEnterSleepMode(false);
}

/* --------------------------------------------------------------------------
 * DEVICE_DISCOVERY_eGetProductionState
 * -------------------------------------------------------------------------- */
ProductionState_e DEVICE_DISCOVERY_eGetProductionState(void)
{
    return eProductionState;
}

