/*
 * DiscoveryStore.c
 *
 * The primary's discovery union on the external NOR - see DiscoveryStore.h for
 * why it exists and DiscoveryStore_Config.h for the record layout.
 *
 * Shape of a campaign:
 *
 *   DISCSTORE_vReset            campaign start; RAM state only
 *   DISCSTORE_bAppend  ...      acked tags, as they are acked
 *   DISCSTORE_bTakeBack ...     a moved tag beaconed again
 *   DISCSTORE_bAppend  ...      campaign end: the rest of the table
 *   DISCSTORE_u16Exclude        campaign end: tags the final spill left in RAM
 *   DISCSTORE_u16Dedupe         campaign end: the no-duplicates guarantee
 *   DISCSTORE_bGet(0..n-1)      the log lines, then twice per AT+BLOG attempt
 *
 * Records go in strictly in order from the start of the region, so a sector is
 * erased exactly when the first record of this campaign is about to land in it
 * and nothing past the last record written is ever read. That is what lets a
 * reset be free of flash traffic, and what makes old content in the region - a
 * previous campaign's records, or log text on a unit that ran firmware from
 * before the region was carved off the log - harmless: it is either erased
 * before use or never looked at.
 *
 * WHICH RECORDS COUNT is decided in RAM, not on the flash: s_au8Live has one
 * bit per record position, set by a verified append and cleared by a take-back
 * or by the end-of-campaign dedupe. Nothing on the flash is ever rewritten to
 * retire a record. An earlier draft marked a taken-back record superseded by
 * programming its state byte, and counted live records by reading those bytes
 * back - which made every failed 1-byte program a tag uploaded twice, and threw
 * the live count out of step with the records the upload walked, so the last
 * tag fell off the end. The bitmap cannot disagree with itself, costs 128 B,
 * and spares a flash write per take-back. The store is scratch for one wake,
 * so nothing needs the retirement to survive a reboot.
 *
 * A failed append spends its slot (the bit is never set, so whatever the flash
 * holds there is never read), the write position moves on, and the caller is
 * told so it keeps the tag in RAM.
 *
 * NO DUPLICATES. The fr9 and the server key everything on the tag id, so the
 * union this module hands out must hold each tag once. A take-back clears the
 * old record's bit, so the normal round trip of a lost ack never duplicates.
 * What could: a flash read failing during a take-back scan (the tag is then
 * not found and comes back into RAM as new while its old record is still
 * live), or a tag the final spill could not move while an older record of it
 * is live. DISCSTORE_u16Exclude and DISCSTORE_u16Dedupe close both at campaign
 * end, whatever caused them, so the guarantee does not rest on every flash
 * access during the campaign having worked.
 */

#include "DiscoveryStore.h"
#include "DiscoveryStore_Config.h"
#include "DiscoveryStore_Driver.h"
#include "DbgLog.h"

#include <stddef.h>
#include <string.h>

_Static_assert(DISCSTORE_ENTRY_OFS + sizeof(NeighborEntry_t) <= DISCSTORE_RECORD_BYTES,
               "NeighborEntry_t no longer fits a discovery store record");
_Static_assert((FLASH_PAGE_SIZE_BYTES % DISCSTORE_RECORD_BYTES) == 0U,
               "a discovery store record must not straddle a program page");
_Static_assert(((DISCSTORE_SCAN_RECORDS * DISCSTORE_RECORD_BYTES) <= FLASH_PAGE_SIZE_BYTES) &&
               ((FLASH_PAGE_SIZE_BYTES % (DISCSTORE_SCAN_RECORDS * DISCSTORE_RECORD_BYTES)) == 0U),
               "a scan read must not straddle a page");
_Static_assert(offsetof(NeighborEntry_t, u32DeviceId) == 0U,
               "the scans read the id from the record's first entry word");

static uint16_t s_u16Written;           /* record positions used this campaign */
static uint16_t s_u16Live;              /* bits set in s_au8Live               */
static bool     s_bFull;
static uint8_t  s_au8Live[(DISCSTORE_CAPACITY + 7U) / 8U];
/* Superset of the ids of the live records (see DISCSTORE_BLOOM_BITS). */
static uint8_t  s_au8Bloom[DISCSTORE_BLOOM_BYTES];

/* Sequential-read cursor for DISCSTORE_bGet: the live index the next call is
 * expected to ask for, and the record position to resume scanning from. Any
 * change to the live set invalidates it. */
static bool     s_bCursorValid;
static uint16_t s_u16CursorIndex;
static uint16_t s_u16CursorPos;

static uint32_t DISCSTORE_u32Addr(uint16_t u16Pos)
{
    return DISCOVERY_STORE_START_ADDR + (uint32_t)u16Pos * DISCSTORE_RECORD_BYTES;
}

static bool DISCSTORE_bIsLive(uint16_t u16Pos)
{
    return (s_au8Live[u16Pos >> 3] & (uint8_t)(1U << (u16Pos & 7U))) != 0U;
}

static void DISCSTORE_vSetLive(uint16_t u16Pos)
{
    s_au8Live[u16Pos >> 3] |= (uint8_t)(1U << (u16Pos & 7U));
    s_u16Live++;
    s_bCursorValid = false;
}

static void DISCSTORE_vClearLive(uint16_t u16Pos)
{
    s_au8Live[u16Pos >> 3] &= (uint8_t)~(1U << (u16Pos & 7U));
    s_u16Live--;
    s_bCursorValid = false;
}

/* Two multiplicative hashes of the low half, top 11 bits each. */
static void DISCSTORE_vBloomBits(uint32_t u32Id, uint16_t *pu16A, uint16_t *pu16B)
{
    const uint32_t u32Lo = u32Id & 0xFFFFU;
    *pu16A = (uint16_t)((u32Lo * 2654435761UL) >> 21);
    *pu16B = (uint16_t)(((u32Lo ^ 0x5555UL) * 2246822519UL) >> 21);
}

static void DISCSTORE_vBloomAdd(uint32_t u32Id)
{
    uint16_t a, b;
    DISCSTORE_vBloomBits(u32Id, &a, &b);
    s_au8Bloom[a >> 3] |= (uint8_t)(1U << (a & 7U));
    s_au8Bloom[b >> 3] |= (uint8_t)(1U << (b & 7U));
}

static bool DISCSTORE_bBloomMaybe(uint32_t u32Id)
{
    uint16_t a, b;
    DISCSTORE_vBloomBits(u32Id, &a, &b);
    return ((s_au8Bloom[a >> 3] & (uint8_t)(1U << (a & 7U))) != 0U) &&
           ((s_au8Bloom[b >> 3] & (uint8_t)(1U << (b & 7U))) != 0U);
}

/* Find a live record of the same tag (LORARADIO_bSameDevice) among positions
 * [0, u16End). Reads DISCSTORE_SCAN_RECORDS at a time: with up to
 * DISCSTORE_CAPACITY records a read per record would spend most of the scan on
 * command and mutex overhead. *pbReadFail is set if any chunk could not be
 * read, so a caller that needs a definite "not there" can tell. Returns the
 * position, or -1. */
static int32_t DISCSTORE_i32Find(uint32_t u32DeviceId, uint16_t u16End,
                                 NeighborEntry_t *ptEntry, bool *pbReadFail)
{
    uint8_t au8Buf[DISCSTORE_SCAN_RECORDS * DISCSTORE_RECORD_BYTES];

    for (uint16_t u16Base = 0U; u16Base < u16End; u16Base += DISCSTORE_SCAN_RECORDS)
    {
        uint16_t u16N = (uint16_t)(u16End - u16Base);
        if (u16N > DISCSTORE_SCAN_RECORDS) u16N = DISCSTORE_SCAN_RECORDS;

        /* Skip the read when nothing in this chunk is live. */
        bool bAnyLive = false;
        for (uint16_t k = 0U; (k < u16N) && !bAnyLive; k++)
            bAnyLive = DISCSTORE_bIsLive((uint16_t)(u16Base + k));
        if (!bAnyLive) continue;

        if (!DISCSTORE_DRIVER_bRead(DISCSTORE_u32Addr(u16Base), au8Buf,
                                    (uint16_t)(u16N * DISCSTORE_RECORD_BYTES)))
        {
            if (pbReadFail != NULL) *pbReadFail = true;
            continue;
        }

        for (uint16_t k = 0U; k < u16N; k++)
        {
            if (!DISCSTORE_bIsLive((uint16_t)(u16Base + k)))
                continue;

            const uint8_t *pu8Rec = &au8Buf[k * DISCSTORE_RECORD_BYTES];
            uint32_t u32Stored;
            memcpy(&u32Stored, &pu8Rec[DISCSTORE_ENTRY_OFS], sizeof(u32Stored));
            if (!DISCSTORE_DRIVER_bSameDevice(u32Stored, u32DeviceId))
                continue;

            if (ptEntry != NULL)
                memcpy(ptEntry, &pu8Rec[DISCSTORE_ENTRY_OFS], sizeof(*ptEntry));
            return (int32_t)(u16Base + k);
        }
    }
    return -1;
}

/* -------------------------------------------------------------------------- */

void DISCSTORE_vReset(void)
{
    s_u16Written   = 0U;
    s_u16Live      = 0U;
    s_bFull        = false;
    s_bCursorValid = false;
    memset(s_au8Live,  0, sizeof(s_au8Live));
    memset(s_au8Bloom, 0, sizeof(s_au8Bloom));
}

bool DISCSTORE_bAppend(const NeighborEntry_t *ptEntry)
{
    if (s_u16Written >= DISCSTORE_CAPACITY)
    {
        if (!s_bFull)
            DBG_LOG("DiscoveryStore: FULL (%u records) - further tags stay in RAM or are dropped\r\n",
                    (unsigned)DISCSTORE_CAPACITY);
        s_bFull = true;
        return false;
    }

    const uint16_t u16Pos  = s_u16Written;
    const uint32_t u32Addr = DISCSTORE_u32Addr(u16Pos);

    /* First record of this campaign in this sector: erase it now. */
    if ((u32Addr % FLASH_SECTOR_SIZE_BYTES) == 0U)
    {
        if (!DISCSTORE_DRIVER_bEraseSector(u32Addr))
        {
            /* Nothing written and the sector's state is unknown; leave the
             * position where it is so the next append erases again. */
            DBG_LOG("DiscoveryStore: erase of %05lX FAILED\r\n", (unsigned long)u32Addr);
            return false;
        }
    }

    uint8_t au8Rec[DISCSTORE_RECORD_BYTES];
    memset(au8Rec, 0xFF, sizeof(au8Rec));
    au8Rec[0] = DISCSTORE_STATE_VALID;
    au8Rec[1] = DISCSTORE_FORMAT;
    memcpy(&au8Rec[DISCSTORE_ENTRY_OFS], ptEntry, sizeof(*ptEntry));

    /* Judge by what the flash now holds, not by the program status alone. */
    uint8_t au8Back[DISCSTORE_RECORD_BYTES];
    const bool bOk = DISCSTORE_DRIVER_bWrite(u32Addr, au8Rec, sizeof(au8Rec)) &&
                     DISCSTORE_DRIVER_bRead(u32Addr, au8Back, sizeof(au8Back)) &&
                     (memcmp(au8Rec, au8Back, sizeof(au8Rec)) == 0);

    /* The slot is spent either way; a failed one simply never goes live. */
    s_u16Written++;

    if (!bOk)
    {
        DBG_LOG("DiscoveryStore: write of record %u FAILED - tag %08lX kept in RAM\r\n",
                (unsigned)u16Pos, (unsigned long)ptEntry->u32DeviceId);
        return false;
    }

    DISCSTORE_vBloomAdd(ptEntry->u32DeviceId);
    DISCSTORE_vSetLive(u16Pos);
    return true;
}

bool DISCSTORE_bTakeBack(uint32_t u32DeviceId, NeighborEntry_t *ptEntry)
{
    if ((s_u16Live == 0U) || !DISCSTORE_bBloomMaybe(u32DeviceId))
        return false;

    /* A read failure here means the tag comes back into RAM as new while an
     * old record of it may still be live; DISCSTORE_u16Exclude and
     * DISCSTORE_u16Dedupe settle that at campaign end. */
    const int32_t i32Pos = DISCSTORE_i32Find(u32DeviceId, s_u16Written, ptEntry, NULL);
    if (i32Pos < 0)
        return false;

    DISCSTORE_vClearLive((uint16_t)i32Pos);
    return true;
}

uint16_t DISCSTORE_u16Exclude(uint32_t u32DeviceId)
{
    uint16_t u16Excluded = 0U;

    if (!DISCSTORE_bBloomMaybe(u32DeviceId))
        return 0U;

    /* Every live record of the tag, not just the first. */
    for (;;)
    {
        bool bReadFail = false;
        const int32_t i32Pos = DISCSTORE_i32Find(u32DeviceId, s_u16Written, NULL, &bReadFail);
        if (bReadFail)
            DBG_LOG("DiscoveryStore: read failed excluding %08lX - it may upload twice\r\n",
                    (unsigned long)u32DeviceId);
        if (i32Pos < 0)
            break;
        DISCSTORE_vClearLive((uint16_t)i32Pos);
        u16Excluded++;
    }
    return u16Excluded;
}

uint16_t DISCSTORE_u16Dedupe(void)
{
    uint16_t u16Dropped  = 0U;
    uint16_t u16ReadFail = 0U;
    uint8_t  au8Buf[DISCSTORE_SCAN_RECORDS * DISCSTORE_RECORD_BYTES];

    /* The bloom filter is rebuilt as "ids seen so far" while walking the
     * records in write order. A record whose id may have been seen sends the
     * scan back over the earlier positions; a match there is an older record
     * of the same tag, and the older one is dropped so the upload carries the
     * newest reading. Earlier duplicates have already been dropped by the time
     * a later one is reached, so at most one match can remain.
     *
     * Once the walk is done the filter holds exactly the live ids again, which
     * is all a later DISCSTORE_bTakeBack would need from it. */
    memset(s_au8Bloom, 0, sizeof(s_au8Bloom));

    for (uint16_t u16Base = 0U; u16Base < s_u16Written; u16Base += DISCSTORE_SCAN_RECORDS)
    {
        uint16_t u16N = (uint16_t)(s_u16Written - u16Base);
        if (u16N > DISCSTORE_SCAN_RECORDS) u16N = DISCSTORE_SCAN_RECORDS;

        if (!DISCSTORE_DRIVER_bRead(DISCSTORE_u32Addr(u16Base), au8Buf,
                                    (uint16_t)(u16N * DISCSTORE_RECORD_BYTES)))
        {
            /* An unreadable record fails the upload's own read of it as well,
             * so the fr9 is never handed a campaign built around it. */
            u16ReadFail++;
            continue;
        }

        for (uint16_t k = 0U; k < u16N; k++)
        {
            const uint16_t u16Pos = (uint16_t)(u16Base + k);
            if (!DISCSTORE_bIsLive(u16Pos))
                continue;

            uint32_t u32Id;
            memcpy(&u32Id, &au8Buf[k * DISCSTORE_RECORD_BYTES + DISCSTORE_ENTRY_OFS], sizeof(u32Id));

            if (DISCSTORE_bBloomMaybe(u32Id))
            {
                bool bReadFail = false;
                const int32_t i32Older = DISCSTORE_i32Find(u32Id, u16Pos, NULL, &bReadFail);
                if (bReadFail)
                    u16ReadFail++;
                if (i32Older >= 0)
                {
                    DISCSTORE_vClearLive((uint16_t)i32Older);
                    u16Dropped++;
                }
            }
            DISCSTORE_vBloomAdd(u32Id);
        }
    }

    if ((u16Dropped != 0U) || (u16ReadFail != 0U))
        DBG_LOG("DiscoveryStore: dedupe dropped %u older duplicate(s), %u read failure(s)\r\n",
                (unsigned)u16Dropped, (unsigned)u16ReadFail);
    return u16Dropped;
}

uint16_t DISCSTORE_u16GetCount(void)
{
    return s_u16Live;
}

bool DISCSTORE_bWasFull(void)
{
    return s_bFull;
}

bool DISCSTORE_bGet(uint16_t u16Index, NeighborEntry_t *ptEntry)
{
    if (u16Index >= s_u16Live)
        return false;

    uint16_t u16Live = 0U;
    uint16_t u16Pos  = 0U;
    if (s_bCursorValid && (u16Index >= s_u16CursorIndex))
    {
        u16Live = s_u16CursorIndex;
        u16Pos  = s_u16CursorPos;
    }

    for (; u16Pos < s_u16Written; u16Pos++)
    {
        if (!DISCSTORE_bIsLive(u16Pos))
            continue;

        if (u16Live == u16Index)
        {
            uint8_t au8Rec[DISCSTORE_RECORD_BYTES];
            /* The state and format bytes were verified when the record went
             * live; checking them again catches a read that came back as
             * something else (bus fault, part swapped out mid-wake). */
            if (!DISCSTORE_DRIVER_bRead(DISCSTORE_u32Addr(u16Pos), au8Rec, sizeof(au8Rec)) ||
                (au8Rec[0] != DISCSTORE_STATE_VALID) || (au8Rec[1] != DISCSTORE_FORMAT))
            {
                s_bCursorValid = false;
                return false;
            }
            memcpy(ptEntry, &au8Rec[DISCSTORE_ENTRY_OFS], sizeof(*ptEntry));
            s_bCursorValid   = true;
            s_u16CursorIndex = (uint16_t)(u16Index + 1U);
            s_u16CursorPos   = (uint16_t)(u16Pos + 1U);
            return true;
        }
        u16Live++;
    }

    s_bCursorValid = false;
    return false;
}
