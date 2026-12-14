/*
 * Farmranger.h
 *
 * Farmranger device layer — UART-based AT command interface to the
 * companion logger board.
 *
 * Uses CMSIS-RTOS v2 throughout.  The data-send path (AT+BLOG) paces the
 * upload one chunk at a time: the header, then up to FR_BLOG_RECS_PER_CHUNK
 * records per chunk, each copied into the interrupt-driven TX ring; the sender
 * polls HAL_UART_bTxIdle() until that chunk has fully left the wire and pauses
 * FR_LOG_ROW_GAP_MS before the next, so at most one chunk is ever in flight
 * and the fr9's RX ring cannot overflow (see FR_LOG_ROW_GAP_MS in
 * Farmranger.c).
 *
 * Hardware (frtag3, Tagskaap V3 RevA, PRIMARY role only): the fr9 link is
 * USART1 on PB6 (TX) / PB7 (RX) with the standard mapping, no TX/RX swap, and
 * the fr9 wake line is PA0 (BSP_FR_WAKE, the same pin a secondary uses as
 * GNSS_ON). No GNSS is fitted on a primary.
 */

#ifndef DEVICE_FARMRANGER_FARMRANGER_H_
#define DEVICE_FARMRANGER_FARMRANGER_H_

#include <stdbool.h>
#include "build_config.h"     /* FR9_LINK_ON_DEBUG_UART */
#include "hal_uart.h"
#include "hal_gpio.h"
#include "hal_bsp.h"
#include "MeshNetwork.h"

/* ---- Driver macros ---- */
#define FR_DRIVER_vInitFRDevice(drv)        HAL_UART_vSetup(drv, GPS_UART, FLOWCONTROL_NONE)
#define FR_DRIVER_vEnableUart(drv)          HAL_UART_vEnable(drv)
#define FR_DRIVER_vDisableUart(drv)         HAL_UART_vDisable(drv)
#define FR_DRIVER_vUartPutByte(drv, byte)   HAL_UART_vTxPutByte(drv, byte)
/* PA0 rising edge = fr9 session request (an output; shares the pin with GNSS_ON, see hal_bsp.h). */
#define FR_DRIVER_vIntEnable()              HAL_GPIO_WritePin(BSP_FR_WAKE_PORT, BSP_FR_WAKE_PIN, GPIO_PIN_SET)
#define FR_DRIVER_vIntDisable()             HAL_GPIO_WritePin(BSP_FR_WAKE_PORT, BSP_FR_WAKE_PIN, GPIO_PIN_RESET)

/* ---- Public API ---- */
void     FARMRANGER_vInit(void);
void     FARMRANGER_vUartOnWake(void);
void     FARMRANGER_vRxTask(void *parameters);
void     FARMRANGER_vNotifyOnRX(void);         /* Called from UART ISR — do not call directly */
bool     FARMRANGER_bDeviceOn(void);
void     FARMRANGER_vDeviceOff(void);
uint64_t FARMRANGER_u64RequestTimestamp(void);
/* Fetch the primary's per-system settings from the logger in one AT round
 * trip: wake interval (min), discovery mode (false=advanced, true=LoRaWAN; basic reads as advanced),
 * GPS enable (false=disabled/battery-save, true=normal), LED setting
 * (false=routine indicator LEDs dark, true=normal). Returns true on
 * a fully-parsed response; on false the caller keeps its previous
 * defaults. Wire format is documented in FARMRANGER_bRequestSettings's
 * definition and the fr9-side FRTAG_vSetReqHandler. */
bool     FARMRANGER_bRequestSettings(uint8_t *pu8Interval,
                                     bool    *pbLoRaWanMode,
                                     bool    *pbGpsEnabled,
                                     bool    *pbLedsEnabled);
/* AT+LOG (CSV) upload removed — primary speaks AT+BLOG only now. */

/* ---- Binary discovery upload (AT+BLOG) ----------------------------------
 *
 * The only upload path. Roughly half the bytes of the old CSV framing, and
 * a CRC-16 so a corrupted transfer is detected rather than logged.
 *
 * The fr9 no longer merely counts records and streams the bytes into its log:
 * it decodes them, keeps them, and POSTs the campaign to the server as CBOR.
 * That is what makes this worth changing - discovery data used to reach the
 * server only by being scraped back out of an uploaded syslog.
 *
 * Wire format, and it is a CONTRACT - the fr9's tag_disc.h documents the same
 * layout and has to be changed in step:
 *
 *     tag: AT+BLOG=<payload_len>,<primaryVerMMmmpp>,<crc16hex>\r\n
 *     fr9: Logger ready\r\n
 *     tag: <payload_len> raw bytes
 *     fr9: OK\r\n on a length and CRC match, ERR\r\n otherwise
 *
 * Payload header, FR_BLOG_HDR_BYTES bytes, little-endian, then <count> records:
 *
 *     u8   format version    (FR_BLOG_FORMAT_VER)
 *     u8   record type       (FR_BLOG_TYPE_ADVANCED; 1 was basic, retired)
 *     u16  record count
 *     u32  this primary's own device id (LORARADIO_u32GetDeviceId())
 *     u32  discovery duration, seconds — wall time from this wake's first
 *          DBG_LOG to "Discovery complete" (see DeviceDiscovery.c's
 *          u32CampaignStartMs).
 *
 * v1 (FR_BLOG_FORMAT_VER before this change) had no duration field and a
 * 8-byte header; v2 appends it rather than inserting it, so v1's first 8
 * bytes are unchanged. There is no fr9 firmware in the field that spoke v1,
 * so no decode branch on the version byte was added for it — the fr9 simply
 * rejects anything that isn't exactly the version it expects (see
 * TAGDISC_bAcceptPayload), same as it always has. The two sides are paired
 * hardware and must be flashed together regardless.
 *
 * v3 appends u16 moveCnt (MeshDiscoveredNeighbor_t u16MoveCnt: the tag's
 * high-activity trigger count since its local midnight) at bytes 22..23,
 * making a record 24 bytes; the first 22 bytes are v2's unchanged. Unlike
 * v1 -> v2, the fr9 decodes BOTH v2 and v3 (frtag_disc.c picks the record
 * size from the version byte), because frtag2 primaries still send v2 to the
 * same fr9 firmware. An fr9 older than that change rejects v3 outright, so a
 * frtag3 primary needs it.
 *
 * v4 appends u16 rssiSrcHi, the high half of the RSSI source id, at bytes
 * 24..25, making a record 26 bytes; the first 24 bytes are v3's unchanged and
 * [16..17] still holds the low half. The source id became the full 32-bit
 * device id when the device id became the serial number, whose low half alone
 * cannot tell primary N from tag N (31000001 and 31F00001). The fr9 rebuilds
 * the 32-bit id as lo | hi << 16; a high half of 0 means only the low 16 bits
 * reached the primary (an older peer on the path). Same rule as v3: an fr9
 * that does not know v4 rejects it, so a frtag3 primary on this firmware needs
 * an fr9 that decodes v4.
 *
 * Records are FR_BLOG_RECORD_BYTES; the type selects the decode. Type 1
 * (basic mode) is retired with basic mode itself: LoRaWAN mode, which took
 * over its setting value, uploads nothing through the primary, so no v2.5+
 * primary sends it. Fields are written one at a time, little-endian, and NOT
 * memcpy'd out of MeshDiscoveredNeighbor_t. That layout is a hand-packed RAM
 * optimisation with a _Static_assert on its size (see
 * MeshNetwork.h); it must not quietly become a wire format that the next
 * change to the RAM budget then breaks on both boards at once.
 *
 * Flags byte: bit0 = MoveState, bit1 = GpsValid.
 * ------------------------------------------------------------------------- */
#define FR_BLOG_FORMAT_VER      4U
#define FR_BLOG_TYPE_ADVANCED   0U
#define FR_BLOG_HDR_BYTES       12U
#define FR_BLOG_RECORD_BYTES    26U

/* Most records one upload carries. The fr9 refuses a campaign claiming more
 * than its FRTAGDISC_MAX_RECORDS (frtag_disc.h in fr9_application) outright,
 * so a primary that counted more uploads the first FR_BLOG_MAX_RECORDS and
 * says so in the log, rather than losing the whole campaign. 512 matches the
 * fr9 from the release that raised its cap from 64; an fr9 older than that
 * still refuses anything over 64. The discovery store can hold more
 * (DISCSTORE_CAPACITY), but D-Ack airtime (12 tags per 4 s) puts the herd one
 * campaign can ack well below 512 anyway. */
#define FR_BLOG_MAX_RECORDS     512U

/* True when the fr9's ready line advertised binary-upload support ("RDY,B").
 * Meaningful only after a successful FARMRANGER_bDeviceOn(); false before
 * that, and false against any fr9 on firmware older than 9.12.13. */
bool     FARMRANGER_bLoggerSupportsBinary(void);

/* Sole discovery upload path. Same retry policy, same pacing, same verdict
 * handling the old CSV path used. Returns false when all FR_LOG_ATTEMPTS
 * failed — there is no CSV fallback, so that campaign is lost.
 *
 * u32DurationS: whole-discovery wall time in seconds, the caller's own
 * measurement (Farmranger.c has no notion of when a campaign started).
 *
 * pfGet supplies record 0..count-1, read in order, twice per attempt (once to
 * fold the CRC, once to send). The union no longer fits in RAM - it is read
 * back from the discovery store on the NOR one record at a time
 * (MESHNETWORK_bGetDiscoveredNeighbor) - so this never holds more than one
 * chunk. A record that cannot be read fails the attempt rather than sending a
 * payload whose CRC was folded over different bytes. */
bool     FARMRANGER_bBLogData(MeshNeighborGet_t pfGet, uint16_t count,
                              uint32_t u32DurationS);

/* ---- Firmware-file pull (OTA acquire, see Worker/OtaUpdate) ----
 * Protocol (tag is master): AT+FWREQ queries what the logger holds, answered
 * with "FW,<verMMmmpp>,<fileBytes>,<xor8hex>" — the xor8 is the logger's own
 * manifest-verified whole-image XOR-8 (see tag_fota.h on the fr9 side),
 * independent of the per-block trailer below; the tag compares its own
 * final stored-image XOR-8 against it once the whole file has arrived, one
 * more link in the chain (build -> fr9 download -> tag storage -> bootloader
 * flash) that catches corruption the per-block check alone would miss.
 * AT+FWGET=<offset>,<len> pulls one block — the logger answers with exactly
 * <len> raw file bytes followed by a "FB,<offset>,<xor8hex>" trailer line;
 * AT+FWDONE=OK/ERR reports the outcome. Raw block bytes are captured into a
 * caller buffer via the block-capture hook in the RX task (bypassing the
 * 48-byte line path). */

/* FW query outcome. */
typedef enum {
    FARMRANGER_FW_NONE = 0,     /* logger holds no tag firmware            */
    FARMRANGER_FW_WAIT,         /* logger is warming its modem — poll again */
    FARMRANGER_FW_AVAILABLE     /* version + file size returned            */
} FarmrangerFw_e;

/* Ask the logger to check its GitHub Pages OTA host for a newer image
 * (AT+FWCHECK=<currentVerMMmmpp>,<hasStaged>). Returns true once fr9 acks
 * the request (+FWCHECK: OK) — the actual manifest+download work then runs
 * on fr9's own side, asynchronously; poll FARMRANGER_eFwQuery() afterward
 * the same as always (it answers FW,WAIT while fr9's check is in flight).
 * Returns false on no response, or if fr9 reports +FWCHECK: BUSY (a check
 * from a previous wake is still running) — the caller can still poll FWREQ
 * regardless.
 *
 * bHasStaged tells fr9 whether we already hold a valid staged copy of our
 * own running version or newer in ext-flash scratch. When false, fr9 will
 * also offer the CURRENT version's binary (not just strictly newer), so we
 * can refill an empty/erased scratchpad after a PRE-SEND xor mismatch —
 * without this the primary would be running vN with no staged copy of vN
 * and no way to distribute it to secondaries. */
bool FARMRANGER_bFwCheckRequest(uint32_t u32CurrentVer, bool bHasStaged);

FarmrangerFw_e FARMRANGER_eFwQuery(uint32_t *pu32Version, uint32_t *pu32FileBytes,
                                   uint8_t *pu8ExpectedXor);

/* Pull one raw file block into pu8Buf. Returns true when exactly u16Len
 * bytes arrived AND the trailer's offset and XOR-8 match the captured data. */
bool FARMRANGER_bFwGetBlock(uint32_t u32Offset, uint16_t u16Len, uint8_t *pu8Buf);

/* Report the transfer outcome to the logger. */
bool FARMRANGER_bFwReportDone(bool bOk);

#ifdef FR9_LINK_ON_DEBUG_UART
/* One line of simulated fr9 traffic from the debug UART, with its leading '@'
 * already removed (see FR9_LINK_ON_DEBUG_UART in build_config.h): "<text>"
 * arrives as "<text>\r\n", "#<hex>" as the decoded bytes. Ignored while no
 * session is open (PA0 low), as a real fr9 only talks once woken. Called from
 * the FrKernel task; the Farmranger RX task consumes it. */
void FARMRANGER_vSimRxLine(const char *pcLine);
#endif

#endif /* DEVICE_FARMRANGER_FARMRANGER_H_ */
