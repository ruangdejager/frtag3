/*
 * DiscoveryStore_Config.h
 *
 * Record layout and sizing for the primary's discovery store
 * (DiscoveryStore.c). The region itself is placed in the NOR map in
 * Services/Log/Log.h (DISCOVERY_STORE_START/END_ADDR).
 */

#ifndef WORKER_MESHNETWORK_DISCOVERYSTORE_CONFIG_H_
#define WORKER_MESHNETWORK_DISCOVERYSTORE_CONFIG_H_

#include "Log.h"            /* DISCOVERY_STORE_START_ADDR / END_ADDR */
#include "Flash_Config.h"   /* FLASH_SECTOR_SIZE_BYTES, FLASH_PAGE_SIZE_BYTES */

/* One record:
 *   [0]      state     DISCSTORE_STATE_*
 *   [1]      format    DISCSTORE_FORMAT
 *   [2..3]   0xFF
 *   [4..31]  NeighborEntry_t, raw bytes (28 B)
 *
 * 32 B, a power of two, so a record never straddles a 256 B program page or a
 * 4 KB sector and one page program writes it whole. */
#define DISCSTORE_RECORD_BYTES      32U
#define DISCSTORE_ENTRY_OFS         4U

/* Records read per flash access when DISCSTORE_bTakeBack scans for a tag. */
#define DISCSTORE_SCAN_RECORDS      4U

/* State byte, written VALID with every record. Which records count is kept
 * in RAM (DiscoveryStore.c, s_au8Live), never by rewriting this byte; it is
 * only a check that a record read back is one this firmware wrote. */
#define DISCSTORE_STATE_VALID       0x5AU

/* Bumped if the record layout changes. Only ever read back by the image that
 * wrote it, so this is a sanity check, not a compatibility switch. */
#define DISCSTORE_FORMAT            0x01U

#define DISCSTORE_REGION_BYTES      (DISCOVERY_STORE_END_ADDR - DISCOVERY_STORE_START_ADDR)
#define DISCSTORE_CAPACITY          ((uint16_t)(DISCSTORE_REGION_BYTES / DISCSTORE_RECORD_BYTES))

/* Bloom filter over the low 16 bits of every id appended, two hashes. Keyed on
 * the low half because LORARADIO_bSameDevice treats two ids with the same low
 * half as the same tag when either high half is 0, and a filter keyed on the
 * full id would then answer "never stored" for a tag that is. The filter is
 * keyed per tag, not per record, so a tag stored several times (lost acks)
 * sets the same bits. 2048 bits gives roughly a 15 % false-positive rate at
 * 500 distinct tags and well under 1 % at a typical 50-tag herd; a false
 * positive costs one scan of the records written so far, never a wrong
 * answer. */
#define DISCSTORE_BLOOM_BITS        2048U
#define DISCSTORE_BLOOM_BYTES       (DISCSTORE_BLOOM_BITS / 8U)

#if (DISCOVERY_STORE_START_ADDR % FLASH_SECTOR_SIZE_BYTES) != 0 || \
    (DISCOVERY_STORE_END_ADDR   % FLASH_SECTOR_SIZE_BYTES) != 0
#  error "Discovery store must be whole 4 KB sectors"
#endif

#endif /* WORKER_MESHNETWORK_DISCOVERYSTORE_CONFIG_H_ */
