/*
 * Fota_Config.h
 *
 * PARTLY SHARED with frtag3_bootloader/fr_bootloader/inc/Fota_Config.h.
 * The flash layout and the application/bootloader handoff contract live in
 * both copies and MUST stay identical in both: the internal flash split,
 * the scratchpad and metadata addresses, the metadata record offsets, magic
 * and markers, OTA_BOOT_MAGIC and the backup-register usage, OTA_FW_INFO_ADDR,
 * OTA_FW_INFO_OFFSET and FwVersion_t. Any change to one of those has to be
 * made in both files together, because the bootloader is frozen in the field
 * and reads them from its own copy. The two files are, however, no longer
 * byte-identical: this copy carries application-only blocks (the
 * install-failure counter, the pending-Prep expiry, the pre-send erase
 * threshold, multi-primary coexistence, the verify quiet window and the
 * OTA report drain/listen times), rewrites
 * several comments, and describes the AT25EU0041A flash part and the self-test
 * sector, none of which the bootloader reads. Do not try to re-sync the files
 * byte for byte; keep the contract constants equal.
 *
 * The OTA file is the raw application binary — the very same bytes that
 * get programmed into internal flash at OTA_APP_BASE_ADDR — hosted
 * publicly on GitHub Pages under
 *   https://ruangdejager.github.io/frtag-firmware-dev/frtag3-firmware/
 * (production; a staging fr9 reads frtag3-firmware-staging beside it) as
 * frtag3_<M>_<m>_<p>.bin, named by the "file" field of a sibling
 * version.json (there is no latest.bin; see
 * build_scripts/create_release_hex_files.ps1, which publishes to production
 * by default and to staging with -Staging). The fr9 fetches version.json,
 * decides based on the tag's own current version, then downloads the .bin
 * that the manifest names to the modem filesystem and streams it
 * byte-for-byte to the primary over UART. On the primary each block is
 * written straight into the external scratchpad at the same offset (file
 * offset N -> scratch offset N); no encoding, no address remap. Validation
 * is an 8-bit XOR over the full image; a metadata record plus a
 * backup-register boot flag hand the image to the bootloader, which
 * programs internal flash and jumps to the application.
 *
 * ---- Internal flash map (STM32WLE5CC, 256 KB, 2 KB pages) ----
 *
 *   0x08000000 - 0x08004FFF   bootloader (20 KB, frtag3_bootloader project)
 *   0x08005000 - 0x0803FFFF   application (236 KB)
 *
 * ---- External NOR map (AT25EU0041A, 512 KB, 4 KB sectors) ----
 *
 *   0x00000 - 0x3AFFF   OTA image scratchpad (sectors 0-58, 236 KB;
 *                       scratch offset N maps to OTA_APP_BASE_ADDR + N)
 *   0x3B000 - 0x3BFFF   OTA metadata (sector 59)
 *   0x3C000 - 0x3FFFF   unit identity + settings (sectors 60-63; see
 *                       settings/SettingsStore_Config.h)
 *   0x40000 - 0x74FFF   text log (sectors 64-116; see Services/Log/Log.h)
 *   0x75000 - 0x7CFFF   primary discovery store (sectors 117-124; see
 *                       Worker/MeshNetwork/DiscoveryStore.c)
 *   0x7D000 - 0x7EFFF   LoRaWAN DevNonce journal (sectors 125-126;
 *                       LORAWAN_NVM_SECTOR0/1_ADDR in Log.h, written by
 *                       Worker/LoRaWan/LoRaWan.c)
 *   0x7F000 - 0x7FFFF   flash self-test scratch (sector 127; see
 *                       Device/Flash/Flash_Config.h). Not part of the
 *                       app/bootloader contract - the bootloader never
 *                       reads above the metadata sector.
 *
 * ---- Metadata record (at OTA_META_ADDR) ----
 *
 *   +0x00  u32  magic "FROT" (little-endian in flash)
 *   +0x04  u32  fwVersion (MMmmpp)
 *   +0x08  u32  imageStopAddr (last written STM32 address, incl. base)
 *   +0x0C  u32  imageSizeBytes (= stopAddr - base + 1)
 *   +0x10  u8   xor8 (XOR over scratch bytes 0..size-1)
 *   +0x11  u8   VALID marker 0xA5 — written LAST by the application
 *               after its own verify pass
 *   +0x12  u8   DISTRIBUTED marker 0xA5 — written by the primary once
 *               the LoRa distribution session for this image has run
 *
 * ---- Bootloader contract ----
 *
 *   The application arms the handoff with:
 *     TAMP->BKP0R = OTA_BOOT_MAGIC, TAMP->BKP1R = fwVersion,
 *     then NVIC_SystemReset().
 *   The bootloader compares meta.fwVersion against the CURRENTLY INSTALLED
 *   app's own version, read directly out of internal flash at
 *   OTA_FW_INFO_ADDR (a FwVersion_t compiled into the app image at a fixed
 *   linker address — see below). If strictly newer, it recomputes the
 *   XOR-8 over scratch 0..size-1 and — on a match — programs
 *   0x08005000..stopAddr from the scratchpad (which, being a raw byte
 *   copy, carries the new image's own .fw_info along with it — no special
 *   handling needed), then clears BKP0R and jumps to the app. On any
 *   mismatch or same-or-older version it clears BKP0R and jumps to the
 *   existing application unchanged.
 *
 *   This deliberately does NOT use a backup register for the installed
 *   version (an earlier revision did, via TAMP->BKP3R written by the app
 *   on every boot): writing TAMP registers requires the RTC backup-domain
 *   clock to be enabled first, and the app's boot sequence calls
 *   FOTA_vInit() before HAL_RTC_vInit() — the write silently no-op'd,
 *   always reading back 0. Reading a fixed flash address has no such
 *   ordering dependency.
 */

#ifndef WORKER_FOTA_FOTA_CONFIG_H_
#define WORKER_FOTA_FOTA_CONFIG_H_

#include <stdint.h>

/* ---- Internal flash split ---- */
#define OTA_BOOTLOADER_SIZE      0x5000UL                   /* 20 KB          */
#define OTA_APP_BASE_ADDR        0x08005000UL               /* == fr9's base  */
#define OTA_APP_MAX_SIZE         0x3B000UL                  /* 236 KB         */

/* ---- External NOR partitions ---- */
#define OTA_SCRATCH_START_ADDR   0x000000UL
#define OTA_SCRATCH_SIZE         OTA_APP_MAX_SIZE           /* byte-mapped    */
#define OTA_META_ADDR            (OTA_SCRATCH_START_ADDR + OTA_SCRATCH_SIZE)
#define OTA_META_SECTOR_ADDR     OTA_META_ADDR              /* sector-aligned */

/* ---- Metadata field offsets (relative to OTA_META_ADDR) ---- */
#define OTA_META_OFF_MAGIC       0x00U
#define OTA_META_OFF_VERSION     0x04U
#define OTA_META_OFF_STOP_ADDR   0x08U
#define OTA_META_OFF_SIZE        0x0CU
#define OTA_META_OFF_XOR8        0x10U
#define OTA_META_OFF_VALID       0x11U
#define OTA_META_OFF_DISTRIBUTED 0x12U
#define OTA_META_RECORD_LEN      0x13U

#define OTA_META_MAGIC           0x46524F54UL               /* "FROT"         */
#define OTA_META_MARKER          0xA5U

/* ---- Application/bootloader boot flag (TAMP backup registers) ----
 *   BKP0R = OTA_BOOT_MAGIC when app wants bootloader attention
 *   BKP1R = staged image version (informational, set alongside magic)
 *   BKP2R = bootloader's own version (written by bootloader on every boot) */
#define OTA_BOOT_MAGIC           0x4F544152UL               /* "OTAR"         */

/* ---- Embedded firmware-version header ----
 * The app's own version is compiled directly into its image at this fixed
 * address (fr_app's linker script places a KEEP'd ".fw_info" section
 * here — see STM32WLE5CCUX_FLASH.ld) so the bootloader can read "what's
 * currently installed" straight out of internal flash with a plain
 * pointer dereference. Offset 0x200 sits comfortably past the vector
 * table (83 entries * 4 B = 332 B on this build) with margin for growth.
 * An erased app region reads back {0xFFFF,0xFFFF,0xFFFF} — the bootloader
 * treats that as "no app installed" (version 0), not as a huge version. */
#define OTA_FW_INFO_ADDR         (OTA_APP_BASE_ADDR + 0x200UL)

/* Same record's offset WITHIN an image, i.e. into the OTA scratch copy. The
 * scratch is byte-mapped onto the app region (scratch 0 == OTA_APP_BASE_ADDR),
 * so a staged image carries its own version at this offset and can be asked
 * what it actually is - as opposed to what a manifest, an fr9 or a LoRa Prep
 * packet CLAIMS it is. Those are the only sources of version identity the tag
 * had until now, and on 2026-09-01 they were all wrong together: fr9 adopted a
 * byte-identical 2.1.8 file as v20109 (its staleness check is size+xor8, and
 * 2.1.7/2.1.8/2.1.9 all built to 109068 B with xor8 0xC5), served it under the
 * new version number, and every layer downstream agreed because every layer
 * was checking integrity, not identity. The image itself was the one witness
 * that could not be fooled. */
#define OTA_FW_INFO_OFFSET       0x200UL

/* An image whose fw_info does not match the version it is being staged,
 * distributed or installed under is REJECTED. Fail-closed is safe here: every
 * published artifact from 2.0.1 onward carries a correct fw_info record (the
 * linker KEEPs the .fw_info section), so a mismatch means the bytes are not
 * the firmware they are labelled as - which is exactly the condition that
 * cost a fleet-wide FOTA window. */

/* Consecutive boots where the bootloader was handed a newer staged image and
 * did NOT install it, before the app erases that image and re-acquires.
 *
 * This exists because the bootloader is frozen in the field and re-evaluates
 * the metadata record on EVERY boot: while meta.version > installed version it
 * will keep trying, so an image it cannot or will not install loops forever
 * with no backoff, burning battery and every FOTA window. The app is the only
 * layer left that can break that loop, and it can only do so by invalidating
 * the record the bootloader keeps acting on. 3 gives a genuine transient (one
 * bad SPI read during the bootloader's verify pass) room to recover on its
 * own before the image is thrown away. */
#define OTA_INSTALL_FAIL_MAX     3U

/* Backup register holding that counter across the resets it is counting.
 * BKP0R/1R = app->bootloader handoff, BKP2R = bootloader version,
 * BKP4R = flash health word. BKP5R is free. Magic in the top bits so an
 * uninitialised or unrelated value is not read as a count. */
#define OTA_INSTALL_FAIL_BKP_MAGIC      0xF0A70000UL
#define OTA_INSTALL_FAIL_BKP_MASK       0xFFFF0000UL
#define OTA_INSTALL_FAIL_COUNT_MASK     0x000000FFUL

typedef struct
{
    uint16_t major;
    uint16_t minor;
    uint16_t patch;
} FwVersion_t;

/* ---- Verify pass ---- */
#define OTA_XOR_BUF_LEN          64U    /* streamed checksum read chunk       */

/* ---- UART acquire (fr9 -> primary) ---- */
#define OTA_UART_BLOCK_LEN        1024U   /* raw file bytes per AT+FWGET pull  */
#define OTA_UART_BLOCK_RETRIES    3U      /* attempts per block                */
#define OTA_UART_RETRY_DELAY_MS   250U    /* settle time between attempts      */
#define OTA_FWREQ_WAIT_POLL_MS    2000U   /* re-poll period on FW,WAIT         */
#define OTA_FWREQ_WAIT_MAX_MS     90000U  /* covers fr9's own AT+FWCHECK round
                                             trip (modem wake + PSD activate +
                                             two HTTPS GETs)                  */
#define OTA_FWCHECK_ATSEND_TIMEOUT_MS 2000U

/* ---- LoRa distribution (primary -> secondaries) ---- */
#define OTA_LORA_CHUNK_LEN        224U    /* image payload bytes per OtaChunk  */
#define OTA_LORA_WINDOW_CHUNKS    64U     /* chunks per blast/repair window    */
#define OTA_LORA_MAX_TARGETS      8U      /* secondaries served per session    */
#define OTA_LORA_PREP_REPEATS     5U      /* OtaPrep announcements, 1 s apart  */
#define OTA_LORA_PREP_GAP_MS      1000U

/* Air gap between consecutive OtaChunks: FOTA_bSendChunk waits until a chunk
 * has actually gone out (OTA_LORA_CHUNK_SENT_MAX_MS) and then pauses this
 * long before reading and queueing the next one.
 *
 * Today this is receiver pacing and nothing else. It keeps the on-air spacing
 * every secondary has been receiving since frtag2: ~185 ms of chunk airtime
 * (OTA_PKT_CHUNK_HDR_LEN + OTA_LORA_CHUNK_LEN at SF7/BW250), then ~100 ms of
 * silence in which the receiver writes and verifies the chunk and re-arms RX.
 * Shortening it would speed up a distribution pass, but it changes what every
 * secondary sees on the air and has to be proven with an end-to-end OTA first.
 *
 * ---- History: the TX-correlated flash read problem (frtag2, V2 board) ----
 *
 * This constant used to be the canonical write-up of a hardware fault. On the
 * V2 board, a flash read issued soon after a TX came back corrupted while the
 * stored bytes were fine. In an isolated single-TX bench test the read right
 * after the TX was wrong, a second back-to-back re-read was ALSO wrong and
 * different again, and a third read ~65 ms after the TX matched the known-good
 * value. In the field (2026-08-31) two pre-send whole-image verify passes came
 * back wrong with every chunk read reporting success (readOk=1 rdFails=0
 * hal=0, so corrupted bytes rather than a transport failure) and the PA firing
 * inside the pass; and even a 3-consecutive-match/40 ms re-read check in
 * FOTA_bSendChunk let about one chunk in 600 through with a stable but wrong
 * value. The mechanism was never established: the "PA current spike sags the
 * shared rail" story was never tested, and noise coupling onto the very long
 * MISO/MOSI lines over a non-continuous ground plane was the likelier cause.
 *
 * frtag2 worked around it in software: a five-agreeing-reads loop per chunk,
 * a radio-quiet wait before every whole-image verify, eight verify attempts, a
 * settle delay before the secondary's write-verify, and a driver-level
 * read-twice-and-compare on every flash read (ENABLE_FLASH_READ_CRC).
 *
 * V3 RevA (frtag3) is a new layout with the fault fixed in hardware, and it was
 * characterised on 2026-12-14 with the kernel stress modes (Flash_SelfTest.c,
 * FrKernel.c: 'z', 'z park', 'z tx', 'z otx'), raw reads with the driver
 * read-verify off, on one primary (VDD 3.0 V) and one secondary (VDD 1.8 V).
 * 'z otx' sends OtaChunk-sized frames and reads the reference page about once
 * a millisecond while the PA is keyed and for 100 ms after. Per board: 1,000
 * TX, ~185,000 reads during the PA burst, ~98,000 in the 100 ms after it,
 * 22,000 quiet/park/post-TX reads - zero wrong bytes, zero read failures on
 * either board. So the workarounds were removed; what remains (the verify
 * retry, FOTA_bVerifyImageXorRetry's FAILPASS forensics, the PRE-SEND
 * failure streak) is failure-path only and costs nothing on a good image.
 * Not covered by that test: a primary seated on an fr9 rather than on the
 * bench, and the old V2 failure itself - the harness did not exist on frtag2,
 * so it was never shown to catch the fault it was built to look for. If the
 * FAILPASS line ever reports readOk=1 with txIntoPass inside the pass, rerun
 * 'z otx' on that board before suspecting anything else.
 *
 * The value is part of the copy of this file in ../frtag3_bootloader too (it
 * does not use it); keep the two in step if it changes. */
#define OTA_LORA_CHUNK_GAP_MS     100U
/* Longest FOTA_bSendChunk waits for its chunk to leave the radio: carrier
 * sense may hold a dequeued packet for up to LORA_TX_CARRIER_WAIT_MS (5 s,
 * LoraRadio.c) before the ~185 ms of airtime. Past it the session goes on
 * anyway; a chunk that was never sent is picked up by the repair pass. */
#define OTA_LORA_CHUNK_SENT_MAX_MS 6000U
#define OTA_LORA_POLL_TIMEOUT_MS  6000U   /* wait for one OtaReport. Needs to
                                             cover the primary's own poll TX
                                             sitting behind remaining chunks
                                             in the radio TX queue (up to
                                             ~1 s under a 64-chunk blast),
                                             plus secondary CAD + reply
                                             airtime + primary RX. 2500 ms
                                             was the boundary and every
                                             post-mid-session window was
                                             timing out just as the reply
                                             arrived on the air.            */
#define OTA_LORA_REPAIR_ROUNDS    3U      /* repair passes per window          */
#define OTA_LORA_RX_IDLE_MS       20000U  /* secondary: session silence abort  */

/* The OTA "verified" report: how long a secondary waits for it to leave the
 * radio before resetting into the bootloader, and how long the primary
 * listens for the reports after its last poll.
 *
 * 2026-12-17, 3.1.6 -> 3.1.7 over LoRa to two secondaries: both installed,
 * both rebooted on 3.1.7, and the primary logged both INCOMPLETE. The
 * secondary queued its report, waited a fixed 2 s and reset. But the report
 * rides the jittered mesh TX queue right behind the last poll reply: up to
 * MESH_TX_JITTER_BUSY_MS (4 s) of jitter each, plus up to 5 s of carrier sense
 * (LORA_TX_CARRIER_WAIT_MS) - so it was still queued when the chip reset.
 *
 * DRAIN_MAX: the secondary now waits until MESHNETWORK_bTxDrained says the
 * report is out, bounded by this. 12 s covers 4 s jitter + 5 s carrier sense +
 * airtime with room; the install goes ahead regardless once it is up, the
 * report is bookkeeping and the image is already committed.
 *
 * FINAL_WAIT: the primary's listen after the last window. A report is now
 * recorded straight into the target table whenever it arrives (it can land
 * while another target is being polled), and this wait ends early once every
 * target has reported, so the larger value costs nothing in the good case. It
 * has to cover the LAST target polled: verify (~1 s) plus the same 4 s jitter
 * and 5 s carrier sense - the old 10 s was right at that edge.
 *
 * Application-only: the bootloader copy of this file does not carry these. */
#define OTA_LORA_REPORT_DRAIN_MAX_MS   12000U
#define OTA_LORA_FINAL_REPORT_WAIT_MS  15000U

/* How long a latched-but-unserviced OtaPrep stays valid on a secondary.
 *
 * bPrepPending is set by the mesh-parser task and consumed by the AppTask.
 * If the AppTask has already left its campaign loop when the Prep lands (a
 * congested campaign can push the primary's TimeSync/OtaPrep phase out past
 * the secondary's silence timeout), nothing ever consumes it — and the
 * first-primary-wins latch then rejects EVERY later OtaPrep because its
 * session id differs. Field case: one unit sat locked to a dead session id
 * for ~18 h, refusing an update all 37 of its peers took, and only recovered
 * when a shake-wake happened to disarm acceptance.
 *
 * So a pending Prep expires: past this age with no receive started, a
 * different-session OtaPrep is allowed to take over. Sized off
 * OTA_LORA_RX_IDLE_MS — the same "this session is dead" scale used for an
 * in-progress transfer. */
#define OTA_PREP_PENDING_MAX_MS   OTA_LORA_RX_IDLE_MS

/* Consecutive PRE-SEND verify failures (each in a separate campaign) before
 * the primary gives up on its staged image and erases it to re-acquire.
 *
 * Deliberately not 1. On frtag2 a TX-correlated read disturbance (see
 * OTA_LORA_CHUNK_GAP_MS) could spoil every attempt of one verify while the
 * stored bytes were fine, and a field primary looped on it - verify-fail,
 * erase, re-acquire, repeat every few minutes, never distributing once. V3
 * RevA has been measured free of that fault, but the streak is kept: it costs
 * only a delayed re-acquire when an image really is bad, and it is what stops
 * an erase loop if a read problem ever comes back. */
#define OTA_PRESEND_FAIL_ERASE_THRESHOLD  3U
#define OTA_LORA_SESSION_MAX_MS   (12UL * 60UL * 1000UL)

/* ---- Multi-primary coexistence (listen-before-distribute) ----
 * Two primaries driven by the same fr9 schedule wake, TimeSync and start
 * distributing in the same second, so their OtaPrep/chunk/ack exchanges
 * collide and secondaries between them join neither. Before broadcasting
 * its first OtaPrep a primary waits a random backoff and listens; if it
 * hears another primary's live OTA session (any Ota* packet whose session
 * id isn't ours) it defers this campaign and lets the other finish. The
 * random backoff breaks the phase symmetry so one primary always Preps
 * first; per-campaign randomness keeps it fair and self-healing. */
#define OTA_DISTRIBUTE_BACKOFF_SPREAD_MS  5000U   /* random pre-Prep backoff; kept
                                                     well under APP_OTA_PREP_WAIT_MS
                                                     (15 s) so the winner's Prep
                                                     still lands in the secondary's
                                                     arm window                    */
#define OTA_FOREIGN_ACTIVE_MS             6000U   /* foreign OTA counts as "another
                                                     primary active" if heard this
                                                     recently (~one PREP burst:
                                                     REPEATS 5 * GAP 1000 ms)       */

#endif /* WORKER_FOTA_FOTA_CONFIG_H_ */
