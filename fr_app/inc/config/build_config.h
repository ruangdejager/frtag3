/*
 * build_config.h
 *
 * Single place to select this build's compile-time feature set. Every
 * option below used to be a project preprocessor symbol (STM32CubeIDE:
 * Project > Properties > C/C++ Build > Settings > Preprocessor), toggled by
 * hand per flash. That made "what did I actually just flash" hard to
 * recover once the device was on the bench, and easy to lose track of
 * between primary / secondary / console builds. Now: comment the options you
 * want in below and rebuild — INIT_vInitialization() also logs the active
 * set over DBG_LOG at boot (see init.c), so it's recoverable from the
 * terminal or the persisted flash log after the fact too.
 *
 * DEBUG, and the toolchain-required CORE_CM4 / USE_HAL_DRIVER / STM32WLE5xx /
 * USE_FULL_LL_DRIVER, remain project preprocessor symbols — they're IDE/
 * toolchain plumbing (ST-generated), not application features, and some are
 * needed by CMSIS/HAL source files compiled before any of our own headers
 * would be visible.
 */

#ifndef CONFIG_BUILD_CONFIG_H_
#define CONFIG_BUILD_CONFIG_H_

/* --------------------------------------------------------------------------
 * FrKernel command interface (kernelV2) — either or both of UART/LORA for a
 * tag, OR LORA_CONSOLE alone for the operator console rig.
 *
 *   FRKERNEL_INTERFACE_UART     tag: single-letter commands on the debug UART
 *                               (bench). Any command opens a session.
 *   FRKERNEL_INTERFACE_LORA     tag: v2 frames over LoRa from a console. A
 *                               session opens only inside a connect window
 *                               (2 min after shake, first 5 s of a discovery
 *                               wake). Both may be defined; they share one
 *                               session.
 *   FRKERNEL_INTERFACE_LORA_CONSOLE
 *                               the console: this image's only job is "c <id>"
 *                               / "c bulk" and sending the letters typed on its
 *                               debug UART. Skips DeviceDiscovery, Farmranger,
 *                               GPS and Movement (init.c). Replaces the v1
 *                               FRKERNEL_INTERFACE_LORA_BRIDGE raw relay.
 *
 * See fr_app/Worker/FrKernel/FrKernel.h for the session model and
 * FrKernel_Commands.c for the command letters.
 *
 * Release images carry UART as well as LORA: the production station
 * (production/provision_tag.ps1) tests and serialises every unit through the
 * debug UART on the ST-LINK's virtual COM port. Without UART the station cannot
 * talk to the tag, and DeviceDiscovery does not hold the MCU awake in the boot
 * window (APP_BOOT_WINDOW_MS) because nothing could use it.
 * -------------------------------------------------------------------------- */
#define FRKERNEL_INTERFACE_UART           /* tag: debug UART (bench + production station) */
 #define FRKERNEL_INTERFACE_LORA           /* tag: LoRa (deployed tag)    */
// #define FRKERNEL_INTERFACE_LORA_CONSOLE   /* operator console rig        */

/* Kernel presence beacon (needs FRKERNEL_INTERFACE_LORA). Between scheduled
 * wakes the tag beacons its id every 20-40 s and listens ~30 ms after each, so
 * a console can list it ("scan") and connect to it ("c <n>", "scan bulk")
 * within one beacon period, without a shake or a scheduled wake. Costs on the
 * order of 20 uA averaged at the default period - see FRKERNEL_PRESENCE_MIN_MS
 * in fr_app/Worker/FrKernel/FrKernel_Config.h, which is the knob. Off: the tag
 * never beacons and connects only in the shake and wake windows; the console
 * side is always built. Consumed by FrKernel.c (tag) and LoraRadio.c. */
#define ENABLE_KERNEL_PRESENCE_BEACON

/* --------------------------------------------------------------------------
 * Debug transport — select at most one. Neither defined compiles Debug.c to
 * stubs (no output produced). See fr_app/Services/Debug/Debug.h.
 * -------------------------------------------------------------------------- */
#define DEBUG_OUTPUT_UART
// #define DEBUG_OUTPUT_USB               /* not yet implemented -- stub bodies only */

/* --------------------------------------------------------------------------
 * fr9 link on the debug UART (dev images only)
 *
 * A primary's link to the fr9 is USART1 on J5 plus the PA0 wake line. With
 * this option the primary also carries that link over the debug UART, so a PC
 * on the ST-LINK's virtual COM port can stand in for the fr9 and the whole
 * primary flow - RDY, AT+TSREQ, AT+SETREQ, the AT+BLOG upload, the firmware
 * check - runs before a daughter board ever sees an fr9. Made for the first
 * V3 RevA primary (2026-12-09), which had no fr9 to plug into.
 * build_scripts/fr9_sim.ps1 is the PC side.
 *
 * Framing, so the fr9 traffic and the debug log can share one wire:
 *   tag -> PC  every byte the tag sends the fr9 also goes out as a debug line:
 *              "@FR>" + an AT command, "@FR#" + hex for the binary upload,
 *              "@FR+" when PA0 rises (the fr9's cue to answer RDY) and "@FR-"
 *              when it falls.
 *   PC -> tag  a line starting with '@' is fr9 traffic, never a kernel
 *              command: "@<text>" reaches the Farmranger driver as "<text>\r\n",
 *              "@#<hex>" as the raw bytes (OTA block pull). Lines are capped by
 *              FRKERNEL_LINE_BUF_LEN, so hex comes in short lines.
 * USART1 and PA0 keep doing what they always do, so a real fr9 on J5 would
 * still see the tag; do not connect one to an image with this option, or the
 * tag hears two loggers answer.
 *
 * An image built with it is a dev image: never published to staging or
 * production. Off by default since 2026-12-11: left on, it put dev images into
 * every OTA host repo (all three published 3.1.1 images had it). Turn it on
 * only for an fr9_sim.ps1 session, and off again after.
 * build_scripts/create_release_hex_files.ps1 refuses to publish an image built
 * with it (it spots the "@FR>" prefix in the bin).
 * Consumed by fr_app/Device/Farmranger/Farmranger.c (both directions) and
 * fr_app/Worker/FrKernel/FrKernel.c (the '@' routing). */
// #define FR9_LINK_ON_DEBUG_UART

/* --------------------------------------------------------------------------
 * Feature toggles
 *
 * Movement (shake-to-wake / movement sequencing) and GPS are always built
 * in -- not configurable here, no ENABLE_MOVE / ENABLE_GPS guards remain in
 * the code. Neither is the RSSI test: it is entered at run time
 * with kernel command 'B' (fr_app/Tasks/RadioTest/RadioTestMode).
 *
 * Keep notes above a define, not trailing it: a trailing block comment
 * spanning several lines stops being a comment the moment the define is
 * commented out with //, and the rest of it lands in the translation unit.
 * -------------------------------------------------------------------------- */
/* Drive the status LEDs. Comment out to TERMINATE them: both pins are left in
 * their analog reset state (Hi-Z, undriven, zero current) and every BSP_LED_*
 * call becomes a no-op. Use the terminated build for production / low-power
 * current measurement. See Hal/hal_bsp.h. */
#define ENABLE_LEDS

/* Persistent flash event logger: 8-byte records (timestamp + event + value)
 * written to internal flash 0x08020000-0x0803FFE0 by a low-priority background
 * task. Off compiles the whole logger away — no task, no flash region, every
 * EVTLOG() / FLASHLOG_v* call becomes nothing. See fr_app/inc/flashLog.h. */
// #define ENABLE_FLASH_LOG

/* Expose MOVE_i8SensorDataX/Y/Z() — accessors returning the last accelerometer
 * sample (as Movement scales it), for bench telemetry. See
 * fr_app/Worker/Movement. The RSSI test beacon (kernel B,
 * Tasks/RadioTest/RadioTestMode.c) reads them for the frame's orientation
 * bytes; without this option it sends those as "not available". Code only,
 * no RAM. */
#define ENABLE_MOVEMENT_SENSOR_DATA_API

/* Movement trigger LED, for testing the high-activity triggers on the bench:
 * LED_AUX (blue on a secondary, which nothing routine drives) lights for 2 s
 * (MOVE_TRIGGER_LED_ON_S, Movement_Config.h) each time the trigger fires,
 * held back or counted. It works in STOP2: the FIFO is drained at every 1 Hz
 * wake, so the light comes up to a second after the movement. Like the fr9's
 * LEDs it obeys the fr9 LED setting (code 61 keeps it dark); a radio test
 * (kernel B / C) has the LED while it runs. Secondary only (Movement does not
 * run on a primary). Needs ENABLE_LEDS.
 *
 * Off in every release image. Consumed by
 * fr_app/Worker/Movement/Movement.c. */
// #define ENABLE_MOVE_TRIGGER_LED

/* STOP2 wake statistics, for finding out what ends each deep sleep. Every
 * HAL_SYSTEM_vEnterStop2() call is classified on the way out, before
 * interrupts are unmasked: a real STOP2 (PWR C1STOP2F set) or a fall-through
 * (WFI returned at once because an interrupt was already pending), and for
 * each the pending NVIC sources are tallied (RTC wakeup, TIM16 HAL tick, TIM2,
 * radio, SysTick, other). The heartbeat logs the per-minute deltas with
 * DBG_LOG, so they reach the ext-flash log of a sleeping tag (dump with
 * kernel 'a'). Added 2026-12-14: an idle primary flashed its sleep LED every
 * 5 s instead of 10 s, i.e. about two STOP2 entries per heartbeat. The 3.1.5
 * counts disproved that (one entry per heartbeat, 6-7 pulses a minute), so
 * since 3.1.11 it also counts the light-path heartbeat flashes, with what kept
 * the MCU out of STOP2 each time, and how long a fallback pulse stays lit.
 *
 * The 3.1.11 staging image (2026-12-21) settled it: an idle primary made no
 * light-path flashes and 6-7 fallback pulses a minute, mostly lit under 4 ms,
 * so the 5 s red flash was not this firmware's.
 *
 * Off in every production image. Consumed by Hal/src/hal_system.c and
 * Platform/src/platform.c. */
// #define ENABLE_STOP2_WAKE_STATS

/* --------------------------------------------------------------------------
 * External flash bring-up and diagnostics
 *
 * See fr_app/Device/Flash/Flash_SelfTest.c for all three.
 * -------------------------------------------------------------------------- */
/* Destructive half of the boot flash self-test: erase, program and byte-compare
 * a 256-byte pattern on the reserved sector at FLASH_SELFTEST_ADDR (0x7F000 -
 * the log's top sector, which is not shared with anything). The read-only half
 * - JEDEC ID and status register - always runs, with or without this.
 *
 * Off in production. It costs one 4 KB erase per boot against a 10,000-cycle
 * endurance rating (so the wear is negligible) plus ~50 ms of boot time, but a
 * production image has nothing to do with the answer: the write path is
 * exercised continuously by the log anyway. This is a bring-up and returns
 * tool. */
// #define ENABLE_FLASH_SELFTEST_DESTRUCTIVE

/* Verify every buffer FLASH_vRead returns by reading it a second time and
 * comparing, retrying up to FLASH_READ_CRC_MAX_RETRIES before giving up, and
 * counting both outcomes. Turns silent read corruption from something only
 * visible as a downstream checksum failure into a counted, loggable event with
 * an address attached - readable at any time with kernel command 'k'.
 *
 * Costs one extra read per FLASH_vRead (~1900 on each whole-image OTA verify
 * pass). OFF: it was frtag2's guard against flash reads that came back wrong
 * soon after a radio TX, and V3 RevA was measured free of that on 2026-12-14
 * (see OTA_LORA_CHUNK_GAP_MS in Fota_Config.h). Kept as an option for
 * diagnosing a board that shows read faults again; leave it off for a 'z'
 * stress run, so a bad read shows up as "bad" instead of being retried away. */
// #define ENABLE_FLASH_READ_CRC

/* Console flash stress test: kernel command 'z [tx|park|otx] <N>' ('p', the
 * read-only self-test, is always built). The stress loop is the harness for the
 * post-TX read corruption - it takes a callback so the disturbance under
 * investigation is injectable rather than hard-wired, which is what lets a TX,
 * a power-down cycle and a quiet baseline be compared against each other.
 *
 * Off in production images: a dev tool ('z otx' keys the PA for minutes), and
 * a returned unit gets a dev image on the bench anyway. */
// #define ENABLE_FLASH_STRESS_TEST

/* --------------------------------------------------------------------------
 * Mesh
 * -------------------------------------------------------------------------- */
/*
 * Extra per-campaign diagnostic counters for a field-test build. These are not
 * verbose (one aggregate line per campaign, nothing per-packet); they cost
 * ~8 B of RAM. They used to be paid for by halving MESH_MAX_NEIGHBORS, which
 * capped a diag build's herd at 64; since the union moved to the discovery
 * store (Worker/MeshNetwork/DiscoveryStore.c) the table is 24 either way and
 * this is a logging option only.
 *
 * What they exist to answer, none of which the production stats line can:
 *   - fwdBeacon vs fwdDreq/fwdAck/fwdTs: "forwarded=" is one lumped number, so
 *     beacon relay amplification - the term that should stop scaling with herd
 *     size now the dedupe ring holds 48 - cannot be separated from the rest.
 *   - dedupeHit: beacons correctly suppressed as already-seen. The direct read
 *     on whether the 16-bit fold bought real history.
 *   - bpSkipBeacon: beacon relays refused because the TX queue was already
 *     deep. The cleanest single measure of node saturation, and deliberately
 *     NOT in the production tally (see u16StatTxDropped, where counting
 *     back-pressure would make the number climb when things are working).
 *
 * Off in production images; turn on for a field-test build.
 */
// #define ENABLE_MESH_DIAG_COUNTERS

/*
 * Per-packet mesh logging: TX queued, TX sent, and "... seen before" dedup
 * hits — these multiply O(N) across the fleet and are the dominant flash-log /
 * ring-buffer noise. Off by default: the event narrative (received/forwarded/
 * sent, beacon start/stop, timesync applied) and a single "Transmitting <type>
 * len=" per TX are still logged. Define for bench debugging of the TX queue or
 * dedup behaviour.
 */
// #define ENABLE_MESH_VERBOSE_LOG

/*
 * Per-packet radio trace on the debug UART: "TX done", "CAD busy/clear" and
 * every CAD back-off, i.e. one or two lines for every transmission. Off by
 * default - during a kernel log stream these alone overran the DbgLog ring and
 * displaced real events, and on the kernel console they scrolled a line per
 * CONNECT beacon. Define for bench debugging of the radio task. See
 * fr_app/Device/LoraRadio/LoraRadio.c (RADIO_VDBG).
 */
// #define ENABLE_RADIO_VERBOSE_LOG

/* --------------------------------------------------------------------------
 * Periodic telemetry logging — both off in production, where the per-session
 * outcome lines already capture what matters and these only add noise.
 * -------------------------------------------------------------------------- */
/* A "solar: Vsolar=... Vdda=..." line on every 10 s ADC sample instead of one
 * reading per production wake. On a primary these land mid-campaign. */
// #define ENABLE_SOLAR_PERIODIC_LOG

/* One GNSS telemetry CSV line per second of every fix session (ttff, sv, snr,
 * fix count, position error, lat/long delta), plus a header line. Suppressed
 * anyway in an ENABLE_GNSS_LOGGER_BUILD. */
// #define ENABLE_GPS_PERIODIC_LOG

/* --------------------------------------------------------------------------
 * GNSS build variant
 * -------------------------------------------------------------------------- */
/* Dedicated GNSS-logger build: turns on GGA/altitude NMEA parsing and
 * suppresses the periodic GPS CSV above. */
// #define ENABLE_GNSS_LOGGER_BUILD

/* Parse GGA (altitude) sentences in the NMEA dispatcher. Implied by
 * ENABLE_GNSS_LOGGER_BUILD; define on its own to add altitude to a normal
 * build. */
// #define ENABLE_GNSS_NMEA_GGA

/* --------------------------------------------------------------------------
 * Default timezone
 *
 * Sets TIME_TZ_GMT_ADJ_DEF, which drives the tag's whole day/night schedule.
 * Undefined = South Africa (UTC+02); defined = Brisbane, Australia (UTC+10).
 * See fr_app/inc/config/time_config.h.
 * -------------------------------------------------------------------------- */
// #define TIME_TZ_DEFAULT_BRISBANE

/* --------------------------------------------------------------------------
 * Compile-time guards
 * -------------------------------------------------------------------------- */
#if defined(FRKERNEL_INTERFACE_LORA_BRIDGE)
#  error "build_config.h: FRKERNEL_INTERFACE_LORA_BRIDGE was replaced by FRKERNEL_INTERFACE_LORA_CONSOLE (kernelV2)"
#endif
#if defined(FRKERNEL_INTERFACE_LORA_CONSOLE) && \
    (defined(FRKERNEL_INTERFACE_UART) || defined(FRKERNEL_INTERFACE_LORA))
#  error "build_config.h: FRKERNEL_INTERFACE_LORA_CONSOLE is exclusive of FRKERNEL_INTERFACE_UART/_LORA"
#endif
#if !defined(FRKERNEL_INTERFACE_LORA_CONSOLE) && \
    !defined(FRKERNEL_INTERFACE_UART) && !defined(FRKERNEL_INTERFACE_LORA)
#  error "build_config.h: define FRKERNEL_INTERFACE_LORA_CONSOLE, or at least one of FRKERNEL_INTERFACE_UART/_LORA"
#endif
/* The console prints everything through DbgLog's UART path. */
#if defined(FRKERNEL_INTERFACE_LORA_CONSOLE) && !defined(DEBUG_OUTPUT_UART)
#  error "build_config.h: FRKERNEL_INTERFACE_LORA_CONSOLE needs DEBUG_OUTPUT_UART"
#endif
/* The presence beacon is a LoRa connect path; a UART-only tag has nothing to
 * connect it to. (On the console the option is ignored: the console's side of
 * it is always built.) */
#if defined(ENABLE_KERNEL_PRESENCE_BEACON) && \
    !defined(FRKERNEL_INTERFACE_LORA) && !defined(FRKERNEL_INTERFACE_LORA_CONSOLE)
#  error "build_config.h: ENABLE_KERNEL_PRESENCE_BEACON needs FRKERNEL_INTERFACE_LORA"
#endif
/* Tag UART commands arrive on the debug UART. */
#if defined(FRKERNEL_INTERFACE_UART) && !defined(DEBUG_OUTPUT_UART)
#  error "build_config.h: FRKERNEL_INTERFACE_UART needs DEBUG_OUTPUT_UART"
#endif
/* The PC's half of the simulated fr9 link arrives through the kernel's UART
 * line reader (FrKernel.c), which only exists with FRKERNEL_INTERFACE_UART. */
#if defined(FR9_LINK_ON_DEBUG_UART) && !defined(FRKERNEL_INTERFACE_UART)
#  error "build_config.h: FR9_LINK_ON_DEBUG_UART needs FRKERNEL_INTERFACE_UART"
#endif
/* The level LED is an LED: with ENABLE_LEDS off every BSP_LED_* call is a
 * no-op and the option would silently show nothing. */
#if defined(ENABLE_MOVE_TRIGGER_LED) && !defined(ENABLE_LEDS)
#  error "build_config.h: ENABLE_MOVE_TRIGGER_LED needs ENABLE_LEDS"
#endif

#endif /* CONFIG_BUILD_CONFIG_H_ */
