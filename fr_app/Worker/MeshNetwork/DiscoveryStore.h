/*
 * DiscoveryStore.h
 *
 * The primary's discovery union on the external NOR.
 *
 * A primary used to hold every tag a campaign heard in the RAM neighbour table,
 * so the herd it could count was whatever RAM allowed - 120 tags at 24 B each,
 * and the part had no RAM left to grow it. The table now holds only
 * MESH_MAX_NEIGHBORS (24) tags: the ones still waiting for their ack. As soon
 * as a tag has been listed in a D-Ack, MeshNetwork moves it here; at the end
 * of the campaign it moves the rest. The log line per tag and the
 * AT+BLOG upload then read the union back from here, one record at a time, so
 * neither needs a RAM copy of the whole herd either. What bounds the herd now
 * is the NOR region (DISCOVERY_STORE_START/END_ADDR in Log.h): 32 KB, 1024
 * records. A tag whose ack is lost costs one more record each time it comes
 * back (see DISCSTORE_bTakeBack), so the herd that fits is somewhat less.
 *
 * The union handed out holds each tag once - the fr9 and the server key on
 * the tag id. See "NO DUPLICATES" in DiscoveryStore.c for how that holds even
 * when a flash access fails mid-campaign.
 *
 * A tag that is moved here and then beacons again (its ack was lost) is TAKEN
 * BACK into the table: DISCSTORE_bTakeBack finds its record, hands back what was
 * known about it - first wave, last fix, high half of its id - and drops the
 * record from the live set (a RAM bitmap; the flash is not rewritten). Finding it
 * costs a scan of the region, so a small RAM bloom filter over the low 16 bits
 * of every id written answers "never stored" for the common case, a tag heard
 * for the first time, without touching the flash.
 *
 * Scratch for one campaign: DISCSTORE_vReset forgets everything, and nothing is
 * read back after a reboot. Records are this firmware's own NeighborEntry_t
 * bytes, written and read by the same image within one wake, so the record is
 * not a wire format and may change with the struct.
 *
 * Not thread-safe on its own: every call must hold MeshNetwork's spill mutex
 * (xNeighborSpillMutex), which is what serialises the parser task's spills and
 * take-backs against the AppTask's reset, final spill and upload.
 */

#ifndef WORKER_MESHNETWORK_DISCOVERYSTORE_H_
#define WORKER_MESHNETWORK_DISCOVERYSTORE_H_

#include <stdint.h>
#include <stdbool.h>
#include "MeshNetwork.h"

/* Forget the previous campaign. No flash access: each sector is erased as the
 * first record of this campaign lands in it. */
void     DISCSTORE_vReset(void);

/* Append one finished tag. False when the region is full or the flash refused
 * the write; the caller then keeps the tag in RAM, so nothing is lost by a
 * failed append - the table just stops shrinking. */
bool     DISCSTORE_bAppend(const NeighborEntry_t *ptEntry);

/* If a live record names the same tag (LORARADIO_bSameDevice, the same test the
 * RAM table uses), copy it to *ptEntry, drop it from the live set and return
 * true. */
bool     DISCSTORE_bTakeBack(uint32_t u32DeviceId, NeighborEntry_t *ptEntry);

/* Campaign end, for a tag the final spill had to leave in RAM: drop every live
 * record of it, so the RAM copy (the newest) is the only one uploaded.
 * Returns how many were dropped. */
uint16_t DISCSTORE_u16Exclude(uint32_t u32DeviceId);

/* Campaign end, once the union is frozen and the final spill is done: keep
 * only the newest live record of each tag (LORARADIO_bSameDevice). Returns how
 * many older records were dropped - 0 unless a flash access failed during the
 * campaign. */
uint16_t DISCSTORE_u16Dedupe(void);

/* Tags held here (live records). */
uint16_t DISCSTORE_u16GetCount(void);

/* The u16Index-th live record, in the order written. Sequential reads (0, 1,
 * 2, ...) cost one record read each; any other order rescans from the start.
 * False past the end or on a flash read failure. */
bool     DISCSTORE_bGet(uint16_t u16Index, NeighborEntry_t *ptEntry);

/* True once an append was refused because the region was full this campaign. */
bool     DISCSTORE_bWasFull(void);

#endif /* WORKER_MESHNETWORK_DISCOVERYSTORE_H_ */
