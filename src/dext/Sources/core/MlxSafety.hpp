#ifndef MLX_SAFETY_HPP
#define MLX_SAFETY_HPP
#include <stdint.h>

/* PCI Command bits, not PCI Status. Keep MSE unchanged when fencing DMA. */
static inline uint16_t mlxFencedPciCommand(uint16_t command)
{ return command & (uint16_t)~0x4u; }
static inline bool mlxPciFenceVerified(uint16_t before, uint16_t after)
{ return before != 0xffffu && after != 0xffffu && !(after & 4u) &&
         (before & 2u) == (after & 2u); }

/* Overflow-safe byte quotas: reserve before preparing any DMA mapping. */
static inline bool mlxBytesCanReserve(uint64_t used, uint64_t bytes, uint64_t limit)
{ return bytes && used <= limit && bytes <= limit - used; }

/* Conservative page footprint, including a possibly unaligned first page.
 * No VA-only accounting: a one-byte MR may pin a full host page. */
static inline uint64_t mlxPinnedCharge(uint64_t bytes, uint64_t page)
{
    if (!bytes || !page || (page & (page - 1)) || page > UINT64_MAX / 2 ||
        bytes > UINT64_MAX - 2 * (page - 1)) return 0;
    return (bytes + 2 * (page - 1)) & ~(page - 1);
}

template <class Segment>
static inline bool mlxDmaSegmentsCover(const Segment *segments, uint32_t count,
                                       uint64_t length)
{
    if (!segments || !count || count > 32 || !length) return false;
    uint64_t total = 0;
    for (uint32_t i = 0; i < count; ++i) {
        if (!segments[i].length || segments[i].address > UINT64_MAX - segments[i].length ||
            total > length || segments[i].length > length - total) return false;
        total += segments[i].length;
    }
    return total == length;
}

/* Preserve logical-page order across fragmented IOVAs. Adjacent segments
 * may split a page only if they continue the very same physical page.
 * `shift` is the MTT page size; 12 is the 4 KiB case every caller had before
 * large pages were used for fragmented mappings too. */
template <class Segment>
static inline bool mlxBuildSegmentPasShift(const Segment *segments, uint32_t count,
    uint64_t va, uint64_t length, uint32_t shift, uint64_t *pas, uint32_t capacity,
    uint32_t *produced)
{
    if (!pas || !produced || shift < 12 || shift > 30 || va > UINT64_MAX - length ||
        !mlxDmaSegmentsCover(segments, count, length)) return false;
    const uint64_t pageSize = 1ULL << shift;
    const uint64_t pageMask = pageSize - 1;
    uint32_t n = 0;
    uint64_t logical = va;
    for (uint32_t i = 0; i < count; ++i) {
        uint64_t dma = segments[i].address, left = segments[i].length;
        if ((dma & pageMask) != (logical & pageMask)) return false;
        while (left) {
            uint64_t base = dma & ~pageMask;
            if (!n || !(logical & pageMask)) {
                if (n == capacity) return false;
                pas[n++] = base;
            } else if (pas[n - 1] != base) return false;
            uint64_t step = pageSize - (logical & pageMask);
            if (step > left) step = left;
            logical += step; dma += step; left -= step;
        }
    }
    *produced = n;
    return true;
}

template <class Segment>
static inline bool mlxBuildSegmentPas(const Segment *segments, uint32_t count,
    uint64_t va, uint64_t length, uint64_t *pas, uint32_t capacity, uint32_t *produced)
{
    return mlxBuildSegmentPasShift(segments, count, va, length, 12, pas, capacity, produced);
}

/* The largest MTT page a fragmented mapping can be described with.
 *
 * A page may only be described by one address, so it must lie inside one
 * segment — unless the next segment continues the very same page, which is
 * the contiguous case. So a shift works when every segment carries the same
 * page offset as the client address it maps (the congruence the firmware
 * needs for entry 0, checked per segment here), and when every segment but
 * the last ends on a page boundary. 4 KiB always works, because that is what
 * the mapping was split into; above it this is what turns a 2 GiB buffer from
 * 524,288 entries — far past what one CREATE_MKEY can carry — into 1,024. */
template <class Segment>
static inline uint32_t mlxPickSegmentMttPageShift(const Segment *segments, uint32_t count,
    uint64_t va, uint64_t length, uint32_t maxShift)
{
    if (maxShift < 12) maxShift = 12;
    if (maxShift > 30) maxShift = 30;
    if (!mlxDmaSegmentsCover(segments, count, length)) return 0;
    for (uint32_t shift = maxShift; shift >= 12; shift--) {
        const uint64_t pageMask = (1ULL << shift) - 1;
        uint64_t logical = va;
        bool ok = true;
        for (uint32_t i = 0; i < count && ok; ++i) {
            if ((segments[i].address & pageMask) != (logical & pageMask)) ok = false;
            logical += segments[i].length;
            if (i + 1 < count && (logical & pageMask)) ok = false;
        }
        if (ok) return shift;
    }
    return 12;
}

/* Proof is per completion vector and reset epoch, never "any IRQ ever". */
/* EQ timer period. On this machine MSI-X delivery is platform-broken (see
 * msix-delivery-apple-silicon-2026-09.md): IOPCIFamily enables MSI-X but never
 * programs the table, so completionIrqProven never becomes true and the timer
 * IS the delivery mechanism, not a fallback. The old 1 ms "unproven" tier was
 * a temporary aggressive mode while the vector was expected to come up; now
 * that it never will, 10 ms is the permanent floor for the blocking
 * consumer (busy-poll direct-CQ is unaffected and stays at ~8.7 us). */
static inline uint32_t mlxEqPollPeriodMs(bool liveCq, bool completionIrqProven)
{ return !liveCq ? 100u : completionIrqProven ? 50u : 10u; }
#endif
