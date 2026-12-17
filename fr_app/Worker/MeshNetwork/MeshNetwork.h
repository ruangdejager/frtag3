/*
 * MeshNetwork.h
 *
 * LoRa mesh network layer — types, packet definitions and public API.
 *
 * Uses CMSIS-RTOS v2 throughout.
 * All TickType_t references replaced with uint32_t (1 tick == 1 ms).
 */

#ifndef WORKER_MESHNETWORK_MESHNETWORK_H_
#define WORKER_MESHNETWORK_MESHNETWORK_H_

#include "cmsis_os2.h"
#include <stdint.h>
#include <stdbool.h>

/* ENABLE_MESH_DIAG_COUNTERS and ENABLE_MESH_VERBOSE_LOG live in build_config.h.
 * This include MUST come before anything that tests them: a test that runs
 * before the flag is visible silently takes the production branch. (The diag
 * flag used to select a smaller MESH_MAX_NEIGHBORS too, back when the table
 * held the whole union and a diag build linked on the last 8 bytes of RAM.) */
#include "build_config.h"

/* ---- Timing constants ---- */
/* Beacon retry cadence while awaiting a D-Ack. Was one fixed 3500 ms period.
 *
 * A fixed period made an UNACKED node the loudest thing on the mesh for the
 * whole 205 s window: field logs show one hop-3 tag emitting 48 beacons in
 * 171 s, and the forwarder in front of it relaying 89 packets in the same
 * campaign. Every one of those transmissions costs the relay up to
 * MESH_TX_JITTER_MAX_MS of queue jitter plus up to LORA_TX_CARRIER_WAIT_MS of
 * carrier sense, and carrier sense runs the chip in CAD, not RX - so the relay
 * was deaf for the majority of the window and dropped both the D-Ack meant for
 * the node behind it and its own TimeSync. That is congestion collapse, and
 * the node beaconing hardest is what drives it.
 *
 * The cadence now backs off within one beaconing episode:
 *   interval(n) = min(BASE + n * STEP, MAX),  n = beacons already sent
 * so the first answers to a DReq are still prompt (that is when the primary is
 * listening and an ack is most likely) and the tail of an unheard node decays
 * to MAX instead of hammering. Same 171 s window: ~20 beacons instead of 48.
 * n resets to 0 every time beaconing (re-)starts - a new wave, a re-anchor
 * onto a newer dreq, or a re-arm - so each wave gets a fast first beacon; see
 * MESHNETWORK_vStartBeaconing.
 *
 * BASE is deliberately above both MESH_TX_JITTER_MAX_MS and
 * MESH_DREQ_FWD2_DELAY_MAX_MS (asserted in MeshNetwork.c) so a queued packet
 * still cannot slip past the NEXT beacon - the invariant the old single
 * constant carried. MAX is NOT bounded by MESH_DISCOVERY_IDLE_MS and cannot
 * be: the gap the primary observes is the period plus both ends' jitter and
 * carrier sense, up to ~6.5 s more, so no affordable idle window covers a 9 s
 * cadence. Wave end therefore no longer relies on beacon silence alone - see
 * MESH_DISCOVERY_IDLE_MS below. */
#define MESH_BEACON_BASE_MS           5000U
#define MESH_BEACON_STEP_MS           1000U
#define MESH_BEACON_MAX_MS            9000U

/* Primary D-Ack cadence. 2000 -> 4000: every tick emits one D-Ack carrying up
 * to MESH_MAX_ACK_IDS_PER_PACKET ids, but the sniffer logs show the packet was
 * never the constraint - across five campaigns not one D-Ack carried more than
 * 2 ids (81 with one id, 35 with two), because at 2 s the tick keeps outrunning
 * the arrival rate. Each of those near-empty acks is then re-flooded ~3x by the
 * forwarders. Holding twice as long roughly halves the ack packet count and
 * doubles the ids per packet for the same information.
 *
 * The extra hold is free only because MESH_BEACON_BASE_MS (5000) now exceeds
 * it: a node waiting one more ack period was going to be silent for that
 * period anyway, so no additional beacon is provoked. Do not raise this above
 * MESH_BEACON_BASE_MS - asserted in MeshNetwork.c. */
#define MESH_PRIMARY_ACK_INTERVAL_MS  4000U

/* Beacon silence that ends one DReq wave on the primary. 7000 -> 3000 -> 5000:
 * the history matters, because both previous values were wrong for the same
 * reason - beacon silence was the ONLY wave-end signal, so this one constant
 * had to serve as both "the herd has finished answering" and "nobody is still
 * mid-cadence", and no value does both.
 *
 * 7000 made 7 s of dead air the bulk of a ~100 s campaign. 3000 was below the
 * old 3500 ms beacon period, so a lone node's own inter-beacon gap
 * (3500 +/- jitter = 2.0..5.0 s) routinely read as silence and its wave was
 * declared over while it was still beaconing - visible in the sniffer logs as
 * 4 of 8 waves starting while beacons for the previous dreq were still
 * arriving, and at its worst as a campaign that ended after ONE wave and 3 s
 * with 0 neighbours while a 1-hop secondary was mid-cadence.
 *
 * Three changes remove the overload, and only then is a value pickable:
 *   - a wave cannot end before MESH_DISCOVERY_MIN_WAVE_MS (the DReq has to
 *     reach the air and a reply has to get back before silence means
 *     anything);
 *   - a wave does not end while the primary still has un-acked neighbours
 *     (MESHNETWORK_bHasUnackedNeighbors) - those are by definition nodes that
 *     are still beaconing, which is the condition this constant used to have
 *     to infer from timing and could not;
 *   - APP_PRIMARY_MIN_WAVES keeps the campaign alive through a barren wave.
 * So this is now only the tail timer: how long to keep a wave open after the
 * answers stop and everyone heard has been acked. 5000 covers one relay hop's
 * jitter at each end with margin.
 *
 * Must stay above MESH_TX_JITTER_MAX_MS (a beacon is queued with up to that
 * much jitter) - asserted in MeshNetwork.c. It deliberately does NOT try to
 * cover MESH_BEACON_MAX_MS; see there. */
#define MESH_DISCOVERY_IDLE_MS        5000U

/* Floor on one DReq wave. The wave clock starts when the DReq is ENQUEUED, and
 * between enqueue and air a packet waits out its own jitter (up to
 * MESH_TX_JITTER_MAX_MS), anything already queued ahead of it, and the radio
 * layer's carrier sense (up to LORA_TX_CARRIER_WAIT_MS, 5 s). The reply then
 * pays the same on the way back. With no floor, MESH_DISCOVERY_IDLE_MS could
 * elapse before the DReq had even been transmitted - which is exactly the 3 s
 * / 0 neighbour campaign in the field logs. 8000 covers both ends' jitter plus
 * a realistic carrier-sense wait; the absolute worst case is not covered by
 * any affordable floor, which is what the un-acked and min-wave rules above
 * are for. */
#define MESH_DISCOVERY_MIN_WAVE_MS    8000U

/* Added to the floor above for every ring of herd depth the primary has ALREADY
 * proven this campaign (MESHNETWORK_u8GetMaxDiscoveredWave).
 *
 * A flat floor is wrong because what it has to cover is not fixed: it is the
 * round trip out to the frontier and back, and that grows - superlinearly -
 * with depth. Measured at a sniffer beside the primary, across two campaigns:
 *
 *     ring   round trip (DReq sent -> first beacon back)
 *     1      2 s
 *     2      3 s
 *     3      4 s
 *     4      8 s     (2D94, hop 8)
 *     5      21 s    (241F, hop 9)
 *
 * Ring 5 is the datapoint that set these numbers. 241F's wave-5 beacon arrived
 * 21 s after the DReq - 5 s after a 16 s floor (8000 + 4*2000) had already
 * expired, the wave had been declared barren, and the campaign had moved on to
 * TimeSync. That tag, and the ring behind it, is exactly what the deep waves
 * exist to reach, so the floor has to cover the deep round trip or the wave
 * that finds the frontier ends while the frontier is still answering.
 *
 * Scaling means the wave looking for ring N+1 waits in proportion to how far
 * out ring N already is: with ring 4 on the table before wave 5 the floor is
 * 8000 + 4*4000 = 24000 ms (the cap below), and 241F's 21 s beacon lands with
 * 3 s to spare.
 *
 * 4000 (was 2000): the 2000 step covered the 2/3/4/8 s inner rings but left the
 * wave-5 floor at 16 s against a 21 s round trip. 4000 puts the floor ahead of
 * the measured edge and saturates at the cap by ring 4.
 *
 * A tight herd still pays little - one ring proven leaves the floor at
 * 12000 ms - which is the whole point of scaling it rather than raising the
 * flat value: the campaigns that would need a 24 s floor are exactly the ones
 * that never see it. APP_PRIMARY_CAMPAIGN_MAX_MS bounds the total either way. */
#define MESH_DISCOVERY_WAVE_ALLOWANCE_MS 4000U

/* Cap on the scaled floor, so no ring count can push the floor past
 * MESH_DISCOVERY_UNACKED_HOLD_MS and leave no room for the idle tail
 * underneath it. Asserted against both in MeshNetwork.c.
 *
 * 18000 -> 24000: the ring-5 round trip measured at 21 s (see the ALLOWANCE
 * comment above), so an 18 s cap left the deepest wave 3 s short of the very
 * tag it existed to hear. 24000 clears it; the ceiling and campaign budget
 * both moved to keep the idle tail fitting underneath.
 *
 * 24000 -> 27000: MESH_DREQ_ORIGIN_AIRINGS now airs the primary's DReq twice,
 * and a node rescued by copy 2 answers up to MESH_DREQ_FWD2_DELAY_MAX_MS
 * (2600 ms) later than one that heard copy 1. Everywhere but the deepest wave
 * the floor has seconds of slack to absorb that; at the cap it had 3 s, so
 * copy 2 would have left a ring-5 rescue 0.4 s of margin - which is the same
 * coin flip the flat floor used to lose, just one packet further along. 27000
 * puts the deep round trip AND its copy-2 rescue (21 + 2.6 = 23.6 s) back at
 * ~3.4 s, i.e. restores the margin the cap was chosen to give.
 *
 * Only the ring-5+ floor moves (24 -> 27 s); rings 1-4 ramp below the cap and
 * are untouched, so this is paid by the deepest wave of the deepest herds and
 * by nothing else. It does cost 3 s of MESH_WAVE_BUDGET_MS, which is why
 * APP_PRIMARY_CAMPAIGN_MAX_MS moved 135 -> 140 s with it. */
#define MESH_DISCOVERY_MIN_WAVE_CAP_MS  27000U

/* How long the UN-ACKED hold alone may keep a wave open. Formerly
 * MESH_DISCOVERY_WAVE_MAX_MS, a flat ceiling on the whole wave, which was
 * wrong in a way worth recording.
 *
 * Of the three reasons a wave stays open, only one can run forever. The listen
 * floor is bounded (MESH_DISCOVERY_MIN_WAVE_CAP_MS). Ongoing beacons are
 * self-limiting - the herd stops when it is acked. But "un-acked neighbours
 * exist" can stay true indefinitely: NEIGHBOR_vAddOrUpdate clears bAcked on
 * every re-beacon, so a node the primary can hear but whose acks never reach it
 * re-arms that condition forever. So THAT is what needs the time box, and it is
 * the only thing this bounds.
 *
 * As a ceiling on the whole wave it also cut off waves that were still being
 * answered, and the cost was not the one lost beacon. Every node mid-cadence
 * hears the next wave's DReq, takes the re-anchor branch in
 * MESHNETWORK_vHandleDReq, and MESHNETWORK_vStartBeaconing resets its
 * u8NodeBeaconSeq to 0 - so the entire mid-cadence herd's backoff collapses
 * back to MESH_BEACON_BASE_MS at once. That is precisely the congestion the
 * backoff exists to prevent, and the ceiling only ever fired when the un-acked
 * hold had kept the wave open, i.e. exactly in the congested case. A wave now
 * ends only once the air has actually gone quiet for MESH_DISCOVERY_IDLE_MS;
 * APP_PRIMARY_CAMPAIGN_MAX_MS is the single hard stop.
 *
 * Must exceed the scaled floor plus one idle tail, or the hold would expire
 * before the floor and quiet conditions it qualifies are even evaluable and the
 * un-acked gate would hold nothing at all: 27000 + 5000 = 32000, so 33000
 * keeps a ~1 s cushion. Asserted in MeshNetwork.c. */
#define MESH_DISCOVERY_UNACKED_HOLD_MS 33000U
/* Dedup window for BEACON and ACK message ids, and the bound on how many times
 * one beacon can be relayed across the herd. 24 -> 48 slots, at the same 96
 * bytes, by storing a 16-bit fingerprint per slot instead of the full 32-bit
 * id (see MESH_FP_FOLD below and ForwardRing_t).
 *
 * Why it had to grow. A beacon relay is gated by role, back-pressure, and this
 * ring - and unlike every other packet class it has no explicit airing cap
 * (contrast MESH_DREQ_MAX_FORWARDS, MESH_TIMESYNC_AIRINGS, MESH_DACK_AIRINGS).
 * The ring IS the cap: "relay each beacon once per node". That only holds while
 * the id is still in the ring when the next copy arrives.
 *
 * At 24 slots it stops holding at herd scale, and the arithmetic is not close.
 * The slots are shared between received beacon ids, received ack ids, and this
 * node's own beacon and ack ids. A 40-node herd pushes 80-120 beacon ids plus
 * the acks through a campaign, and the comment on MESH_DREQ_DEDUPE_SIZE already
 * records the consequence measured at 28 nodes: an id "is evicted within a
 * fraction of a second of busy traffic". That is why DReq ids were moved to
 * their own store; beacon and ack ids never got the same treatment. An evicted
 * beacon id is re-relayed by the same node when the next copy arrives, so the
 * per-node bound silently becomes per-node-per-lap.
 *
 * That matters more than it looks, because the forwarder population only ever
 * GROWS during a campaign: MESHNETWORK_bStopBeaconingLocked is the sole path
 * into NODE_ROLE_FORWARDER and nothing leaves it before vResetNodeRole. So
 * acking a node does not only silence a beaconer, it promotes a relay. Total
 * beacon airtime is roughly originations x (1 + forwarders): originations fall
 * as acks land while forwarders rise, so the product peaks mid-campaign rather
 * than decaying. At nine nodes one unit already relayed 89 packets and spent
 * ~70% of the window deaf in CAD, missing its own TimeSync. The ring is the
 * only thing standing between that and a multiplier that grows with the herd.
 *
 * 48 slots is ~3-5 s of history in the busy phase against ~1-2 s at 24, which
 * is what a relay needs to cover the spread of copies of one beacon (TX jitter
 * plus carrier sense at each hop).
 *
 * R5 (meshOptimise) wanted 64 slots at 32 bits, i.e. +128 B, which never fit
 * the RAM budget. Folding gets most of that for free instead. */
#define FORWARD_RING_SIZE             48U

/* 32-bit message id -> 16-bit ring fingerprint.
 *
 * Ids are (deviceId16 << 16) | counter16 (MESHNETWORK_u32GenerateGlobalMsgID),
 * so XOR-ing the halves mixes the device id INTO the stored value. Keeping the
 * low half alone would have been cheaper to read but collides systematically:
 * u16MsgCounter is seeded from the RNG per boot, so two devices can sit on
 * neighbouring counters for a whole deployment and shadow each other's every
 * packet. Folding makes a collision depend on both halves, i.e. random.
 *
 * A collision means a node treats an unseen message as seen: one relay not
 * made, or on the primary one beacon not recorded. The odds are ~48/65536 (~1
 * in 1400) for an arrival against a full ring, the node re-beacons regardless
 * so it is self-healing, and that rate sits far below the CRC and header error
 * rate already present in the field logs. Halving the stored width to double
 * the history is a good trade at 1-in-1400; it would not be at 1-in-20. */
#define MESH_FP_FOLD(id) ((uint16_t)(((uint32_t)(id) >> 16) ^ ((uint32_t)(id) & 0xFFFFU)))

/* DReq ids get their own dedup store rather than sharing the ring above. The
 * ring carries beacon and ack ids too, and one campaign pushes far more of
 * those through it than it has slots (28 nodes x up to 6 beacons per wave),
 * so a DReq id is evicted within a fraction of a second of busy traffic. That
 * is survivable while only forwarders relay DReqs, but the wave-1 flood has
 * every node relaying — an evicted id would let the same DReq be re-forwarded
 * on each lap around the mesh. 8 entries covers APP_PRIMARY_MAX_WAVES with
 * margin and cannot be displaced by beacon/ack churn. */
#define MESH_DREQ_DEDUPE_SIZE         8U

/* Forwards permitted per DReq id. A DReq is the one packet the whole campaign
 * hangs on: lose it and a node never learns a campaign is running, never
 * beacons, and is not counted for the rest of the window. One relay per node
 * gave that packet a single chance to survive a collision, so each id now gets
 * two — the dedupe store counts forwards instead of just remembering the id.
 *
 * The two copies are driven by two separate RECEPTIONS of the same id (a flood
 * arrives from several neighbours), so the spacing is whatever the mesh gives,
 * plus MESH_DREQ_FWD2_EXTRA_*_MS below to keep the pair off one another. A node
 * that only ever hears an id once still forwards once, exactly as before.
 *
 * This applies to both relay paths — the wave-1 flood and the forwarder relay
 * of waves 2+. What stays unchanged is WHO relays: wave 1 by every node, waves
 * 2+ only by forwarders. */
#define MESH_DREQ_MAX_FORWARDS        2U

/* Airings of the primary's OWN DReq, per wave. The constant above governs
 * RELAYS; this one governs the origination, and until now the two disagreed:
 * every node was allowed two copies of a DReq it passed on, while the primary
 * that started the wave sent exactly one. So the single most consequential
 * transmission of a wave was the only one in the protocol with no redundancy
 * left, and the TimeSync and D-Ack comments below, which both describe
 * themselves as using "the same two-copy scheme as a DReq origination", were
 * describing something that did not exist. They do now.
 *
 * What the lone copy costs when it is lost is the whole wave, not one node's
 * reception: the primary's transmission is the root of the flood, so nothing
 * downstream has anything to relay. On wave 1 that is the entire campaign's
 * "a campaign is running, stay awake" signal to the whole herd; on waves 2+ it
 * is the only thing that moves the frontier one ring further out. Every other
 * packet in a campaign now gets two chances - the beacon (cadence), the D-Ack
 * (MESH_DACK_AIRINGS), the TimeSync (MESH_TIMESYNC_AIRINGS), a relayed DReq
 * (MESH_DREQ_MAX_FORWARDS). This closes the last single-copy path.
 *
 * Mechanism is identical to those: one encode, two enqueues - ordinary jitter
 * for copy 1, MESH_DREQ_FWD2_DELAY_[MIN,MAX] for copy 2, so the pair cannot
 * share one congestion window or one fade.
 *
 * NO AMPLIFICATION, and this is the part worth being sure of. Both copies
 * carry the same dreq id, and the receive side is governed by a per-id FORWARD
 * COUNT (DREQ_bClaimForward), not by "have I seen this". So a node that hears
 * both copies spends its existing two-relay budget on them instead of on one
 * primary copy plus one peer's relay: the number of relays it emits is
 * unchanged. The only added airtime in the whole mesh is the primary's own
 * extra ~10-byte transmission, once per wave. Nor can copy 2 disturb a node
 * that already answered copy 1 - MESHNETWORK_vStartBeaconing refuses a restart
 * for the dreq id it is already beaconing, so the backoff cadence and the
 * latched trigger RSSI both survive it untouched.
 *
 * The one place this needed paying for: a node that hears ONLY copy 2 answers
 * up to MESH_DREQ_FWD2_DELAY_MAX_MS (2600 ms) later than one that heard copy 1,
 * and the wave-listen floor has to cover that. Everywhere but the deepest wave
 * it has seconds of slack; at MESH_DISCOVERY_MIN_WAVE_CAP_MS it had 3 s, so a
 * ring-5 rescue would have landed 0.4 s inside the floor - a coin flip, and
 * the deeper the ring the likelier it is to be lost, since the round trip grows
 * superlinearly while the cap does not. The cap was therefore raised 24 -> 27 s
 * (and the campaign budget 135 -> 140 s) so the deep rescue keeps the same ~3 s
 * margin the direct reception has. Raising the cap is the correct knob and the
 * only one: the base and the per-ring allowance already have slack at every
 * ring that is not at the cap. */
#define MESH_DREQ_ORIGIN_AIRINGS      2U

/* The primary's RAM neighbour table: the tags it is still hearing and acking,
 * not the whole union. It used to be the union, so it had to be as large as
 * the largest herd - 128, then 120, then 100 entries - and it was the single
 * biggest RAM user on a part with none to spare, while still capping the herd
 * a campaign could count.
 *
 * Now a tag moves to the discovery store on the external NOR as soon as it
 * has been listed in a D-Ack (MESHNETWORK_vSpillAckedNeighbors, from the
 * AppTask's 500 ms wave poll), and the rest follow at campaign end; the upload
 * reads the union back from there (DiscoveryStore.h). The herd a campaign can
 * count is bounded by that NOR region (DISCSTORE_CAPACITY records, less one
 * per lost ack) and, long before that, by ack airtime: D-Acks carry
 * MESH_MAX_ACK_IDS_PER_PACKET ids per MESH_PRIMARY_ACK_INTERVAL_MS (12 per
 * 4 s), so 120 nodes already need ~40 s of a 205 s window.
 *
 * So the table only ever holds tags waiting for their ack, and 24 is two full
 * D-Acks' worth: a new tag that finds all 24 waiting is turned away only
 * until the next D-Ack frees a slot - it keeps beaconing until it is acked.
 * 24 x 28 B = 672 B, where 100 entries took 2800 B of .bss and the same again
 * of DeviceDiscovery's stack. */
#define MESH_MAX_NEIGHBORS            24

/* A beaconing node used to stop (become forwarder) after MESH_MAX_BEACONS_PER_
 * CAMPAIGN (6) beacons, on the theory that it bounded airtime when a D-Ack was
 * silently lost. What it actually bounded was the node's chance of being found:
 * six beacons is ~17.5 s of a 205 s window, after which a node the primary was
 * still hunting for went mute and was not counted. A per-wave re-arm was bolted
 * on to claw some of that back, which only made the giving-up harder to follow.
 *
 * A secondary now beacons until it is ACKED, or until the campaign's 205 s hard
 * cap (APP_DISCOVERY_WINDOW_TIMEOUT_MS in DeviceDiscovery.h) ends the window —
 * that cap was always the real bound and is now the only one. The ack path
 * (MESHNETWORK_vStopBeaconingByOrigin) is unchanged, so a node that IS heard
 * still stops on the first ack and costs no more airtime than before.
 *
 * (A parallel 30 s duration cap once sat alongside the count; at the 3.5 s
 * beacon interval 6 beacons take ~21 s, so the count always won and the timer
 * never once decided anything. It was already removed.)
 *
 * What DID need bounding was the RATE, not the count - see the backoff at
 * MESH_BEACON_BASE_MS above. An unheard node still beacons to the end of the
 * window, but at a decaying cadence, so it keeps its chance of being found
 * without deafening the relay in front of it. */

/* TX jitter window - wide enough to de-correlate many nodes answering one DReq.
 * Max stays well under MESH_BEACON_BASE_MS (the SHORTEST beacon interval, and
 * therefore the binding one) so a jittered beacon never slips past the next
 * interval. Asserted in MeshNetwork.c. */
#define MESH_TX_JITTER_MIN_MS         20U
#define MESH_TX_JITTER_MAX_MS         1500U

/* Ceiling the jitter window GROWS to when the node finds itself in a crowd,
 * and the step it grows by per DReq copy heard. See
 * MESHNETWORK_u32GetTxJitterMs.
 *
 * A fixed 1500 ms window is sized for a handful of answerers and collapses at
 * herd scale. 40 nodes answering one DReq is 40 x ~33 ms = ~1.3 s of
 * transmission offered into a 1.5 s window - ~88% load, and collision
 * probability climbs roughly with the square of that. Carrier sense keeps it
 * CORRECT, but it does so by serialising the contention, and carrier sense runs
 * the chip in CAD rather than RX (LORA_CAD_ONLY, no IRQ_RX_DONE mapped). So the
 * cost of a too-narrow window is not lost packets, it is DEAFNESS - the
 * documented cause of one unit missing the primary's TimeSync in 39 of 47
 * campaigns. Widening the window attacks that directly: fewer nodes attempt at
 * once, so fewer sit in CAD.
 *
 * 4000 is chosen as the largest value that needs no other constant to move.
 * Both existing invariants still hold with 1000 ms of margin each:
 *   MESH_BEACON_BASE_MS (5000)   > 4000  - a queued packet cannot slip past
 *                                         the next beacon
 *   MESH_DISCOVERY_IDLE_MS (5000) > 4000 - a jittered beacon cannot be
 *                                         mistaken for silence
 * Both are asserted in MeshNetwork.c. At 40 nodes this is ~1.3 s into a 4 s
 * window, ~33% offered load instead of ~88%.
 *
 * The density signal is u16StatDReqHeard, not beacons heard, and the choice
 * matters: on wave 1 every node relays the DReq twice, so a node in a dense
 * herd hears many copies within the first seconds - BEFORE it answers. A beacon
 * count only rises after the burst it is supposed to spread. STEP 60 reaches
 * the ceiling at ~42 DReq copies heard, which is the right order for a 40-node
 * herd; a lone node stays at 1500 and loses nothing.
 *
 * Known limit: the FIRST beacon of an episode is fired immediately on the
 * trigger, when the local count may still be low, so it is the one transmission
 * this cannot spread. Beacons 2..n get the full window. Fixing that needs the
 * primary to advertise herd size in a DReq hint byte - there is room and the
 * length-gated field pattern is established - but that is a wire change and is
 * deliberately not done here. */
#define MESH_TX_JITTER_BUSY_MS        4000U
#define MESH_TX_JITTER_STEP_MS        60U

/* Send delay for the SECOND forward of a DReq id. REPLACES the normal jitter
 * window above for that one packet (it is not added to it), so the two copies
 * cannot land inside one congestion window — a collision that killed copy 1 is
 * then unlikely to kill copy 2, which is the entire point of sending two.
 *
 * The window deliberately does not overlap [MIN, MAX] above, so the pair is
 * always separated by at least (1600 - 1500) = 100 ms and typically ~1 s. The
 * ceiling matters: the mesh TX queue is drained in order and each item blocks
 * on its own ready-tick, so a deferred forward holds up whatever is queued
 * behind it. 2600 ms worst case stays under MESH_BEACON_BASE_MS, keeping the
 * existing guarantee that a queued beacon never slips past its next interval.
 * Asserted in MeshNetwork.c. */
#define MESH_DREQ_FWD2_DELAY_MIN_MS   1600U
#define MESH_DREQ_FWD2_DELAY_MAX_MS   2600U

/* TimeSync is aired TWICE per node - once by the primary that originates it and
 * once by every node that relays it - using the same two-copy scheme as a DReq:
 * the ordinary jitter for copy 1 and the non-overlapping window above for
 * copy 2. Same reasoning, and a stronger case for it: TimeSync is the one
 * packet that ends a secondary's campaign, sets its clock and tells it a
 * firmware image is waiting, and it goes out exactly once per campaign, at the
 * moment the mesh is at its noisiest. Field logs: 5 of 21 device-wakes never
 * saw it, and in the worst campaign none of the three secondaries did.
 *
 * The receive-side dedup is untouched - it is keyed on the UTC value, so a node
 * decodes one TimeSync per campaign no matter how many copies reach it, and
 * still relays exactly two. No fabricated timestamp, no second origination
 * path, no extra state: total airings are bounded at 2 per node per UTC, the
 * same budget MESH_DREQ_MAX_FORWARDS already grants a DReq. */
#define MESH_TIMESYNC_AIRINGS         2U

/* A primary D-Ack is aired TWICE, the same two-copy scheme as a DReq/TimeSync
 * origination: the ordinary jitter places copy 1, MESH_DREQ_FWD2_DELAY_[MIN,MAX]
 * places the non-overlapping copy 2, so a collision that eats one copy is
 * unlikely to eat the other.
 *
 * The case is strongest for the FIRST ack of a campaign, which is uniquely
 * unprotected. A D-Ack is relayed only by nodes already in NODE_ROLE_FORWARDER,
 * and a node becomes a forwarder only once it has itself been acked - so at the
 * instant the first ack goes out no forwarders exist yet, and it gets a single,
 * unrelayed airing. That lone packet is the one that silences the whole first
 * ring; a field log showed it lost, and the first ring re-beaconed until the
 * second ack (which by then had relays behind it) finally landed.
 *
 * No amplification: both copies carry the same u32AckMsgId, which the receive-
 * side dedup (MESHNETWORK_vHandleDAck) and the primary's own FORWARD_vAdd key
 * on, so every node applies one ack and relays a given id once regardless of how
 * many copies reach it. The extra airing only ever reaches the primary's direct
 * earshot - exactly the ring that has no relay support - and costs one extra
 * primary transmission (~30 ms) per ack. Total airings stay bounded at 2. */
#define MESH_DACK_AIRINGS             2U

/* Quiet air, measured at the primary, that arms the 2.1.3 compatibility
 * keep-alive. TEMPORARY - see the removal note at the end.
 *
 * Why it is needed. A 2.1.3 secondary ends its wake on 10 s of radio silence
 * whenever it is not beaconing (its APP_SECONDARY_SILENCE_MS, applied without the
 * MESHNETWORK_bCampaignHeard() hold that only exists from 2.3.x). Nothing in
 * 2.1.3 covers a wave-listen floor, because 2.1.3 had no floor: it ended a
 * wave on a 7 s idle window and never sat quiet for longer than that. Under
 * this release a wave that turns up nobody new AND has nothing un-acked
 * transmits nothing at all for its whole floor - MESH_DISCOVERY_MIN_WAVE_MS
 * plus MESH_DISCOVERY_WAVE_ALLOWANCE_MS per proven ring, so >= 12 s from the
 * moment ring 1 is on the table and up to MESH_DISCOVERY_MIN_WAVE_CAP_MS.
 *
 * What makes that expensive rather than merely wasteful is WHERE the silence
 * falls. A campaign ends on two consecutive barren waves, and barren means "no
 * new rows", so the quiet stretch sits immediately before the TimeSync - the
 * one packet carrying the clock and the staged firmware version a secondary
 * needs to auto-arm (see MESHNETWORK_vHandleTimeSync). The tags most likely to
 * sleep through that advertisement are therefore in the primary's own direct
 * earshot, which is exactly the population an OTA distribute session can
 * serve, since OtaPrep/OtaChunk are direct and never mesh-forwarded.
 *
 * Why the keep-alive is an EMPTY D-ACK, and not a new packet type. A new type
 * would not work at all: 2.1.3 stamps u32LastDiscoveryPktTick inside the
 * individual handlers and never in the RX loop, so an unrecognised first byte
 * reaches `default:`, logs "Unknown pkt type" and keeps nothing awake. A
 * 10-byte D-Ack is the one frame whose 2.1.3 handler does exactly what is
 * wanted, in this order: stamps the tick (the tag stays awake), then dedups on
 * u32AckMsgId and returns - so it is never forwarded - and with u8AckCount == 0
 * the "am I in this ack" loop body cannot execute even on a node meeting the
 * id for the first time. Nothing else in the packet is read.
 *
 * Why 3000 against a 4000 ms MESH_PRIMARY_ACK_INTERVAL_MS: the keep-alive rides
 * the ack tick, so the first one lands at most QUIET + INTERVAL = 7 s after the
 * last packet the herd could have heard, and every 4 s after that (the
 * primary's own transmissions do not stamp its RX tick, so every subsequent
 * tick re-qualifies). Both are under 2.1.3's 10 s with margin for the radio
 * layer's carrier sense, which only backs off on a busy channel - and a busy
 * channel is one the secondary is hearing anyway. The invariant is asserted in
 * MeshNetwork.c against MESH_LEGACY_SECONDARY_SILENCE_MS.
 *
 * REMOVE THIS, its assert, MESHNETWORK_vQueueKeepAlive and the else branch in
 * MESHNETWORK_vBuildAndQueueAck once no 2.1.3 unit is left in the field. It
 * buys a 2.3.x secondary nothing - that one holds to TimeSync or the 205 s
 * APP_DISCOVERY_WINDOW_TIMEOUT_MS on its own - and it spends airtime in the
 * quiet spans the deep-wave floors exist to provide. */
#define MESH_KEEPALIVE_QUIET_MS       3000U

/* ---- Packet types (wire, first byte) ---- */
typedef enum {
    MeshPktType_Reserved  = 0,
    MeshPktType_DReq      = 1,
    MeshPktType_DBeacon   = 2,
    MeshPktType_DAck      = 3,
    MeshPktType_TimeSync  = 4,
    MeshPktType_FrKernel  = 5,   /* FrKernel command / response */
    /* OTA firmware distribution (DIRECT LoRa, never mesh-forwarded) —
     * formats and state machines in fr_app/Worker/OtaUpdate. */
    MeshPktType_OtaPrep    = 6,  /* primary bcast: session announcement    */
    MeshPktType_OtaPrepAck = 7,  /* secondary: joins the session           */
    MeshPktType_OtaChunk   = 8,  /* primary bcast: one image chunk         */
    MeshPktType_OtaPoll    = 9,  /* primary: request one target's report   */
    MeshPktType_OtaReport  = 10, /* secondary: missing bitmap / verdict    */

    /* 11 was MeshPktType_BasicBeacon (basic mode, removed in v2.5.0). Kept
     * reserved rather than reused: a v2.4.x tag in a mixed fleet can still
     * air one, and it must keep landing in the RX dispatcher's default case
     * instead of being decoded as something else. */
    MeshPktType_Reserved11 = 11,

    /* Kernel presence beacon: a sleeping tag's "I am here, listening for a
     * few ms" - layout FRK_PRESENCE_* in FrKernel_Protocol.h. Never forwarded.
     * Tags drop it; the kernel console lists it and may answer with a
     * CONNECT inside the listen window. */
    MeshPktType_Presence   = 12
} MeshPktType_e;

/* ---- Wake-up interval enum ---- */
typedef enum {
    WAKEUP_INTERVAL_15_MIN  = 1,
    WAKEUP_INTERVAL_30_MIN  = 2,
    WAKEUP_INTERVAL_60_MIN  = 3,
    WAKEUP_INTERVAL_120_MIN = 4,
    WAKEUP_INTERVAL_240_MIN = 5,
    WAKEUP_INTERVAL_MAX_COUNT = 5
} WakeupInterval;

/* ---- Discovery mode enum ----
 *   ADVANCED: full mesh campaign — DReq waves, per-node beacon-on-DReq,
 *             forwarding. Original behavior.
 *   LORAWAN : no mesh campaign. Every secondary sends its own position/
 *             battery report straight to TTN as a LoRaWAN uplink every
 *             LORAWAN_UPLINK_PERIOD_S (see LoRaWan.h), outside the mesh wake
 *             window. The mesh wake itself is kept, on WakeupInterval, but
 *             only so the primary can hand out TimeSync (clock, interval,
 *             mode, GPS flag, staged firmware) and run firmware
 *             distribution; the primary uploads no discovery data.
 *
 * frtag3 has no BASIC mode (passive beacon collection); frtag2 still does,
 * and the two generations share fr9s, systems and the backend. LoRaWAN mode
 * briefly reused basic's wire values (fr9 codes 62/63, AT+SETREQ mode 1,
 * TimeSync flag bit1). That made a system set to "basic" for its frtag2
 * tags put every frtag3 tag in it on LoRaWAN, so on 2026-11-25 the two were
 * split, and basic keeps everything it had:
 *
 *   fr9 code (movementAlarm.morningZoneLevels.minWindow)
 *     60/61  advanced, GPS on/off
 *     62/63  basic,    GPS on/off     frtag3 runs these as ADVANCED
 *     64/65  LoRaWAN,  GPS on/off     new; frtag2 runs these as advanced
 *   AT+SETREQ  "<interval>,<basic>,<gps>[,<lorawan>]" - the 4th field is
 *              new; frtag2 ignores it, and an fr9 that does not send it
 *              reads as "not LoRaWAN".
 *   TimeSync   flag bit1 = basic (frtag3 never sends it, and runs advanced
 *              when it hears it), flag bit2 = LoRaWAN (frtag2 ignores it).
 *
 * Basic falls back to ADVANCED, not to LoRaWAN, because advanced is the mode
 * every generation understands: a frtag3 primary in a basic system runs a
 * full campaign and tells frtag2 secondaries "advanced", which they obey.
 * The cost, accepted when the split was agreed: frtag3 secondaries under a
 * frtag2 primary in basic mode are not collected, and frtag2 secondaries
 * under a frtag3 primary in LoRaWAN mode are not collected. A LoRaWAN system
 * is meant to be frtag3-only.
 *
 * The mode is a system-wide setting owned by fr9, fetched by the primary via
 * AT+SETREQ, and distributed to secondaries in every TimeSync — a
 * secondary applies the received mode before its next scheduled wake.
 * Cold-boot default on every node is ADVANCED (safe fallback with full
 * mesh info) until the first TimeSync flips it. The kernel can set and lock
 * it locally (see MESHNETWORK_vLockDiscoveryMode). */
typedef enum {
    DISCOVERY_MODE_ADVANCED = 0,
    DISCOVERY_MODE_LORAWAN  = 1
} DiscoveryMode_e;

/* ---- On-wire packet structs ---- */
typedef struct {
    uint32_t u32DreqId;
    uint32_t u32DeviceId;
    uint16_t u16BatMv;
    uint8_t  u8HopCount;
    int16_t  i16Rssi;
    uint32_t u32BeaconMsgId;
    uint8_t  dreqWaveDisc;
    uint8_t  u8MoveState;    /* 0 = moving, 1 = still */
    uint8_t  u8FwPatch;      /* sender's VERSION_SW_PATCH — logged per-neighbor
                              * so "did unit X pick up the latest OTA" is
                              * answerable from the fr9 flash log without
                              * touching each device with the kernel 'i' command. */
    /* Which node's DReq produced i16Rssi above. i16Rssi is the reading of the
     * ONE DReq that triggered this beaconing episode - not the strongest heard
     * during it (that used to drift as later, unrelated receptions came in;
     * it is now latched at the trigger and frozen — see bBestDreqLatched in
     * MeshNetwork.c) - and the DReq that gave it may have come from the
     * primary directly or from any relaying peer, so the reading alone does
     * not say where this node's good path actually is. Carried as the 32-bit
     * device id of the immediate sender of that DReq (see MESH_DREQ_LEN_SRC_HI);
     * a high half of 0 means only its low 16 bits reached us (an older sender
     * or forwarder on the way).
     *
     * bValid is a separate flag rather than "id != 0" because a beacon relayed
     * by an older forwarder arrives with the field genuinely absent — which
     * must not be reported as a real id of zero. */
    bool     bBestRssiSrcValid;
    uint32_t u32BestRssiSrcId;
    bool     bGpsValid;      /* true if i32Lat/Lon hold a real fix */
    int32_t  i32LatUDeg;     /* latitude  in microdegrees (10^-6 deg) */
    int32_t  i32LonUDeg;     /* longitude in microdegrees (10^-6 deg) */
    /* Originator's high-activity trigger count since its local midnight
     * (MOVE_u16GetDailyTriggerCount). bMoveCntValid false = the frame did not
     * carry the field (older peer, or relayed by one); a forwarder then leaves
     * it out again rather than inventing a 0. */
    bool     bMoveCntValid;
    uint16_t u16MoveCnt;
} MeshPktDBeacon_t;

/* 8 -> 12. At 8 ids per MESH_PRIMARY_ACK_INTERVAL_MS the primary can silence
 * only 2 nodes/s, so a 40-50 node herd needs 20-25 s of ack passes before the
 * last ring is even addressed - and every node still un-acked is still
 * beaconing over the top of the ones that are. 12 ids puts a full D-Ack at
 * 10 + 4*12 = 58 B, still inside MESH_TX_MAX_PACKET_SIZE (64) with the
 * _Static_assert in MeshNetwork.c holding the line, and cuts the passes by a
 * third for 16 bytes of wire on a packet that is mostly header anyway. */
#define MESH_MAX_ACK_IDS_PER_PACKET 12
typedef struct {
    uint32_t u32AckMsgId;
    uint32_t u32DreqId;
    /* NOT on the wire. MESHNETWORK_bEncodeDAck never writes it, and the
     * receiver never looks for it: the acking primary is identified by the top
     * half of u32DreqId instead. Populated on the send path out of habit. Kept
     * only so the struct layout is not disturbed; do not start trusting it
     * without adding it to the encoder AND a length gate on the decoder. */
    uint32_t u32SenderId;
    uint8_t  u8AckCount;
    uint32_t u32AckedIds[MESH_MAX_ACK_IDS_PER_PACKET];
} MeshPktDAck_t;

typedef struct {
    uint32_t     u32UtcTimestamp;
    WakeupInterval tWakeupInterval;
    uint32_t     u32StagedFwVersion;  /* MMmmpp of the image in the primary's
                                        * ext-flash scratchpad, 0 if none
                                        * valid — see FOTA_bGetMeta(). Lets
                                        * every secondary that hears the
                                        * end-of-campaign TimeSync learn
                                        * whether an update is available
                                        * without a dedicated OtaPrep round
                                        * trip. */
    DiscoveryMode_e eMode;            /* system-wide discovery mode — see
                                        * DiscoveryMode_e above */
    bool         bGpsEnabled;         /* system-wide GPS-active flag. false
                                        * turns every GPS_vRequestFix() into
                                        * a no-op (cached last-known fix
                                        * keeps aging). */
    bool         bLedsEnabled;        /* system-wide LED setting (fr9 code
                                        * 60/61 in middayZoneLevels.minWindow).
                                        * Aired inverted, as flag bit3 = LEDs
                                        * off, so an older primary that never
                                        * sets it reads as "on". */
} MeshPktTimeSync_t;

/* ---- Forward ring ---- */
/* Slots hold a 16-bit FINGERPRINT of the message id, not the id, which is what
 * buys 48 slots out of the same 96 bytes the old 24 x uint32 occupied - see
 * FORWARD_RING_SIZE and MESH_FP_FOLD. */
typedef struct {
    uint16_t u16Ring[FORWARD_RING_SIZE];
    uint8_t  u8Head;
    uint8_t  u8Count;
} ForwardRing_t;

/* ---- Neighbor entry (internal) ----
 * Field order is load-bearing; sizeof is held at 28 by the static assert in
 * MeshNetwork.c. It is also the discovery store's record body, raw
 * (DiscoveryStore_Config.h: 4 header bytes + 28 = one 32 B record), so growing
 * it past 28 halves nothing but does need a bigger record. It was 24 until the
 * RSSI source id became the full 32-bit device id. The id sits with the other
 * words so nothing pads; u16MoveCnt has 26..27.
 *
 * The flags byte has 3 bits left. There are no spare bytes left in the
 * struct. */
typedef struct {
    uint32_t u32DeviceId;
    int32_t  i32LatUDeg;     /* latitude  in microdegrees */
    int32_t  i32LonUDeg;     /* longitude in microdegrees */
    uint32_t u32BestRssiSrcId; /* node whose DReq gave i16Rssi; 0 = not reported
                                * (older peer, or relayed via an older node);
                                * high half 0 = only the low 16 bits known */
    int16_t  i16Rssi;
    uint16_t u16BatMv;
    uint8_t  u8HopCount;
    uint8_t  u8DreqWaveDiscovered;
    uint8_t  u8FwPatch;        /* sender's VERSION_SW_PATCH from beacon */
    uint8_t  u8MoveState : 1;  /* 0 = moving, 1 = still */
    uint8_t  bGpsValid   : 1;  /* 1 = i32Lat/LonUDeg hold a fix */
    /* D-Acks this campaign that have LISTED this node, saturating at 3. Free:
     * it takes two of the six bits left over in the byte the two flags above
     * already occupy, so it costs no bytes of its own. See MESH_ACK_TRIES_MAX for what it is for. */
    uint8_t  u8AckTries  : 2;
    uint8_t  bAcked      : 1;  /* listed in a D-Ack since its last beacon */
    uint16_t u16MoveCnt;       /* daily high-activity trigger count; 0 also
                                * when the beacon did not carry one */
} NeighborEntry_t;

/* ---- Node role ---- */
typedef enum {
    NODE_ROLE_UNKNOWN   = 0,
    NODE_ROLE_BEACONING = 1,
    NODE_ROLE_FORWARDER = 2
} NodeRole_e;

/* ---- Device role ---- */
typedef enum {
    DEVICE_ROLE_UNKNOWN   = 0,
    DEVICE_ROLE_PRIMARY   = 1,
    DEVICE_ROLE_SECONDARY = 2
} DeviceRole_e;

/* ---- Discovered neighbor (application interface) ----
 * One node of the campaign's union as the upload sees it, read one at a time
 * with MESHNETWORK_bGetDiscoveredNeighbor. 28 B (24 before the RSSI source id
 * went to 32 bits); the u16 fields are grouped to need no padding, and
 * u8MoveState / bGpsValid share one byte as bits; 2 bytes of tail padding are
 * left. */
typedef struct {
    uint32_t u32DeviceId;
    uint32_t u32BestRssiSrcId; /* node whose DReq gave i16Rssi; 0 = not reported */
    int16_t  i16Rssi;
    uint16_t u16BatMv;
    uint16_t u16MoveCnt;     /* daily high-activity trigger count */
    uint8_t  u8HopCount;
    uint8_t  u8Wave;
    uint8_t  u8FwPatch;      /* neighbor's VERSION_SW_PATCH from beacon */
    uint8_t  u8MoveState : 1;  /* 0 = moving, 1 = still */
    uint8_t  bGpsValid   : 1;
    int32_t  i32LatUDeg;     /* latitude  in microdegrees */
    int32_t  i32LonUDeg;     /* longitude in microdegrees */
} MeshDiscoveredNeighbor_t;

/* ---- Public API ---- */
void MESHNETWORK_vInit(void);
void MESHNETWORK_vParserTask(void *pvParameters);

bool MESHNETWORK_bStartDiscoveryRound(uint32_t u32DreqId);
void MESHNETWORK_vSendTimeSync(uint32_t u32UtcTimestamp,
                               WakeupInterval tWakeupInterval,
                               uint32_t u32StagedFwVersion,
                               DiscoveryMode_e eMode,
                               bool bGpsEnabled,
                               bool bLedsEnabled);

/* Discovery-mode + GPS-enable state. Set by the primary from the fr9's
 * AT+SETREQ response and by every secondary from the last received
 * TimeSync. Getters return the currently-applied value; cold-boot default
 * is ADVANCED + GPS enabled. */
void            MESHNETWORK_vSetDiscoveryMode(DiscoveryMode_e eMode);
DiscoveryMode_e MESHNETWORK_eGetDiscoveryMode(void);

/* Setting locks (kernel "d <min> lock", "m <mode> lock").
 *
 * The wake interval and the discovery mode normally follow whatever the
 * system says: the fr9 (AT+SETREQ) on a primary, the TimeSync on a
 * secondary. A lock pins the local value so neither of those can change it,
 * for bench work and field trials of one tag without reconfiguring the whole
 * system. The kernel setters above still work while locked.
 *
 * Locks live in RAM only and every boot starts unlocked, so a forgotten lock
 * cannot strand a tag: a reboot hands it back to the system's settings.
 *
 * The _bApplyRemote* calls are the only way the fr9 or a TimeSync change
 * these two settings; each returns false, and changes nothing, while the
 * setting is locked. A locked primary still hands its locked value out in
 * its TimeSync - that is the value it is running. */
void MESHNETWORK_vLockWakeupInterval(bool bLock);
bool MESHNETWORK_bWakeupIntervalLocked(void);
void MESHNETWORK_vLockDiscoveryMode(bool bLock);
bool MESHNETWORK_bDiscoveryModeLocked(void);
bool MESHNETWORK_bApplyRemoteWakeupInterval(WakeupInterval tNewInterval);
bool MESHNETWORK_bApplyRemoteDiscoveryMode(DiscoveryMode_e eMode);
void            MESHNETWORK_vSetGpsEnabled(bool bEnabled);
bool            MESHNETWORK_bGetGpsEnabled(void);
/* System LED setting, set like the GPS flag (AT+SETREQ on a primary, TimeSync
 * on a secondary) and forwarded to HAL_SYSTEM_vSetIndicatorLedsEnabled, which
 * says what it covers. Not lockable; RAM only, on at every boot. */
void            MESHNETWORK_vSetLedsEnabled(bool bEnabled);
bool            MESHNETWORK_bGetLedsEnabled(void);

/* Stop whatever dreq this node is currently beaconing (secondary campaign end —
 * the caller doesn't know the node's internal beacon dreq id). */
void MESHNETWORK_vStopBeaconingSelf(void);
bool MESHNETWORK_bIsBeaconing(void);     /* true while this node is beaconing */

/* True once this node has heard a DReq this campaign — directly or relayed,
 * any wave. Positive proof that a campaign is running and that this node is
 * inside its footprint, which is what the wave-1 flood exists to deliver to
 * nodes the frontier has not reached yet. DeviceDiscovery uses it to keep the
 * radio on instead of timing out on APP_SECONDARY_SILENCE_MS while it waits
 * for its ring's turn. A node that has heard nothing keeps the old behaviour
 * exactly, so out-of-range units cost no extra power. Cleared by
 * MESHNETWORK_vResetNodeRole() at campaign end. */
bool MESHNETWORK_bCampaignHeard(void);

/* Bracket this node's own campaign: true at wake (before the wake buffer, so
 * a DReq from a primary that woke first still counts), false when the
 * campaign ends. While closed a secondary ignores DReqs completely - no
 * beacon, no relay - so nothing it hears on the way to sleep can start a
 * beacon episode that runs on past the wake. TimeSync handling is not
 * affected. Starts closed at boot. */
void MESHNETWORK_vSetCampaignOpen(bool bOpen);

/* Drop pending TX. Called on campaign wake and again at campaign end.
 * bKeepTimeSync re-queues a pending TimeSync instead of dropping it: pass true
 * at campaign end (a secondary's campaign ENDS on the TimeSync it must still
 * relay), false on the wake flush (a relay that survived deep sleep would air
 * a 15-minute-old timestamp). See the implementation. */
void MESHNETWORK_vFlushTxQueue(bool bKeepTimeSync);

/* Primary: does the neighbour table hold anyone this campaign has not put in a
 * D-Ack yet? True means at least one node is still beaconing at us and has no
 * reason to stop, so the wave it answered must not be declared over - that is
 * the direct signal MESH_DISCOVERY_IDLE_MS used to have to guess at from
 * timing. NEIGHBOR_vAddOrUpdate clears bAcked on every re-beacon, so this also
 * goes true again for a node whose acks are not reaching it. */
/* How many D-Acks may list a node before the wave-listen loop stops treating
 * it as a reason to hold the wave open. Bounded by the 2-bit field, so 3 max.
 *
 * NEIGHBOR_vAddOrUpdate clears bAcked on every re-beacon - correctly, because a
 * node that is still beaconing is asking to be acked again. But nothing bounded
 * that: a node the primary can hear whose acks never reach it, or one beaconing
 * for a DIFFERENT primary (both primaries in a herd wake on the same UTC slot,
 * so this is the normal case, not an edge one), re-arms the condition forever.
 * MESHNETWORK_bHasUnackedNeighbors() was then permanently true and every wave
 * burned its full MESH_DISCOVERY_UNACKED_HOLD_MS waiting for an ack that cannot
 * land, which at 30-50 nodes is every wave of every campaign.
 *
 * Three tries, then the wave stops waiting for that node. The primary keeps
 * LISTING it in later acks while it is in RAM - that costs 4 bytes in a packet
 * that is already going out, and one ack that finally lands still silences 20+
 * beacons. What the counter bounds is only how long the wave defers to it.
 * Each listing also moves the node to the discovery store, and each beacon
 * after that takes it back, so the count survives the round trips (it is
 * stored with the row). */
#define MESH_ACK_TRIES_MAX            3U

bool MESHNETWORK_bHasUnackedNeighbors(void);

/* Primary: how many unique nodes the campaign's union holds right now - the
 * RAM table plus the discovery store. Cheap enough to poll (two counters),
 * which is what the wave loop needs to tell "this wave is still discovering
 * nodes" from "this wave is hearing the same nodes re-beacon". */
uint16_t MESHNETWORK_u16GetNeighborCount(void);

/* Beacons heard so far this campaign (packets, duplicates and relays included -
 * it is incremented ahead of the dedupe). Snapshotting it at each wave boundary
 * is how the per-wave log line reports beacons-per-wave accurately, rather than
 * counting the 500 ms polls that noticed a change and undercounting bursts. */
uint16_t MESHNETWORK_u16GetBeaconsHeard(void);

/* Primary: how many RAM table rows are still un-acked (a row in the discovery
 * store is finished by definition). The bool sibling above
 * short-circuits and is what the poll loop uses; this one is for the per-wave
 * log line. */
uint16_t MESHNETWORK_u16GetUnackedCount(void);

/* Primary: one line naming every row this campaign never managed to ack, with
 * its ack-try count. Directly measures whether MESH_ACK_TRIES_MAX and the
 * cross-primary ack are doing their job; call at campaign end. */
void MESHNETWORK_vLogUnackedNeighbors(void);

/* The TX jitter ceiling currently in force on this node - grows with local DReq
 * density, see MESH_TX_JITTER_BUSY_MS. Logged in the campaign stats line so the
 * field logs record the window that produced them. */
uint32_t MESHNETWORK_u32GetTxJitterCeilingMs(void);

/* One draw from the node's TX-jitter PRNG (xorshift32, seeded per node from
 * the radio RNG and the unique id at MESHNETWORK_vInit). For callers on other
 * tasks that need a per-node random number: SUBGRF_GetRandom touches radio
 * state and must stay on the radio task, and newlib rand() is per FreeRTOS
 * task and unseeded unless that task seeds it. Not for anything secret. */
uint32_t MESHNETWORK_u32Random(void);

/* Primary: the highest wave number that has discovered anything this campaign,
 * i.e. how many rings deep the herd has PROVEN to be; 0 before anything
 * answers. The wave loop scales its listen floor by this - see
 * MESH_DISCOVERY_WAVE_ALLOWANCE_MS.
 *
 * Tracks u8DreqWaveDiscovered as nodes enter the union (the store is not
 * scanned for it), which the table keeps at the FIRST wave that found each
 * node, so this is a true ring count. Deliberately NOT the hop
 * count: a beacon's hop field is the depth of whichever relayed COPY arrived
 * last, which routinely overshoots the ring - a 1-ring node's beacon reaches
 * the primary at hop 2, a 4-ring node's at hop 6-8 - and scaling a timer by an
 * inflated number would make every tight herd pay for a spread one. */
uint8_t MESHNETWORK_u8GetMaxDiscoveredWave(void);

/* TX-worker hooks for the runtime RSSI test (RadioTestMode.c), whose
 * beacon has no task of its own and runs on the TX worker.
 * bTxWorkerReady lets it refuse to enter where there is no worker to run on;
 * vWakeTxWorker breaks
 * the worker out of the indefinite wait it is in by the time the test's own
 * gates have silenced every other path to it. */
bool MESHNETWORK_bTxWorkerReady(void);
void MESHNETWORK_vWakeTxWorker(void);
/* Primary, every AppTask poll during a campaign: move every row that has been
 * listed in a D-Ack to the discovery store, so the RAM table holds only tags
 * still waiting for their ack. Does nothing (and touches no flash) when no row
 * is acked. Runs the flash work on the caller's task, which is why the AppTask
 * calls it rather than the MeshTx task that sets bAcked: an erase plus a dozen
 * page programs would otherwise land in the middle of the TX schedule. */
void MESHNETWORK_vSpillAckedNeighbors(void);

/* Primary, campaign end: write every node still in the RAM table to the
 * discovery store and freeze the union, so late beacons cannot change it while
 * it is being logged and uploaded. MESHNETWORK_u16GetNeighborCount then gives
 * the union's size and MESHNETWORK_bGetDiscoveredNeighbor reads it. */
void MESHNETWORK_vFinalizeDiscovered(void);

/* The u16Index-th node of the union: the discovery store first, in the order
 * written, then anything the final spill could not move (store full or
 * failing). Read them in order 0, 1, 2, ... - each is then one flash record
 * read; any other order rescans the store. Matches the
 * MeshNeighborGet_t signature (Farmranger.h's AT+BLOG source). */
bool MESHNETWORK_bGetDiscoveredNeighbor(uint16_t u16Index, MeshDiscoveredNeighbor_t *ptOut);

/* A source of union records by index, so a consumer (Farmranger's AT+BLOG)
 * can stream the union without a RAM copy of it. */
typedef bool (*MeshNeighborGet_t)(uint16_t u16Index, MeshDiscoveredNeighbor_t *ptOut);

/* Campaign start: forget the union, RAM table and store alike, and unfreeze. */
void MESHNETWORK_vClearDiscoveredNeighbors(void);

uint32_t MESHNETWORK_u32GenerateGlobalMsgID(void);

void          MESHNETWORK_vSetWakeupInterval(WakeupInterval tNewInterval);
WakeupInterval MESHNETWORK_tGetWakeupInterval(void);
uint8_t       MESHNETWORK_u8GetWakeupInterval(void);

/* Called by the parser when a FrKernel packet arrives.
 * Override in FrKernel.c when FRKERNEL_INTERFACE_LORA is defined. */
void MESHNETWORK_vOnFrKernelPacket(const uint8_t *buf, uint8_t len);

/* Called by the parser when a kernel presence beacon arrives; buf is the whole
 * packet including the type byte. Weak no-op: only the kernel console
 * (FrKernelConsole.c) does anything with one. */
void MESHNETWORK_vOnPresence(const uint8_t *buf, uint8_t len, int16_t i16Rssi);

/* Enqueue a small OTA response (PrepAck/Report, <= the mesh TX item size)
 * through the jittered mesh TX queue. Parser-context safe — used by the
 * OtaUpdate packet handlers to answer the primary without a new TX path. */
bool MESHNETWORK_bSendOtaResponse(const uint8_t *buf, uint16_t len);

/* True once everything queued for the air has actually been transmitted (mesh
 * queue, the item the TX worker holds through its jitter, the radio queue and
 * carrier sense). For a caller that must not reset over a queued packet. */
bool MESHNETWORK_bTxDrained(void);

uint32_t MESHNETWORK_u32GetLastBeaconHeardTick(void);
uint32_t MESHNETWORK_u32GetLastDiscoveryPktTick(void);  /* any DReq/DBeacon/DAck/TimeSync */

void MESHNETWORK_vStartPrimaryAck(void);
void MESHNETWORK_vStopPrimaryAck(void);

/* Reset per-wake "first TimeSync only" gate.
 * Call at the top of each wake cycle from DeviceDiscovery. */
void MESHNETWORK_vResetTimeSyncAccepted(void);

void MESHNETWORK_vResetNodeRole(void);
void MESHNETWORK_vIncrDreqWaveCnt(void);
void MESHNETWORK_vResetDreqWaveCnt(void);

/* One-line traffic summary (DReq/beacons/acks heard, messages forwarded)
 * since the last MESHNETWORK_vResetDreqWaveCnt() — call at campaign end. */
void MESHNETWORK_vLogCampaignStats(const char *pcTag);

#endif /* WORKER_MESHNETWORK_MESHNETWORK_H_ */
