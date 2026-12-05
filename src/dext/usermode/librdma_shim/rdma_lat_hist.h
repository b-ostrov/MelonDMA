/*
 * rdma_lat_hist.h — fixed-size log-linear latency histogram.
 *
 * Eight sub-buckets per power of two, so any recorded value is reported to
 * within 12.5% of itself, from 1 ns up to 2^40 ns (about 18 minutes) in 312
 * counters. That is HdrHistogram's idea at the precision a completion
 * latency needs, with nothing to allocate and nothing to resize on the poll
 * path.
 *
 * Recording is one relaxed atomic add per counter, because a queue pair's
 * send and receive completions may be polled from two threads through two
 * CQs. Reading is not synchronised against recording: a summary taken while
 * traffic runs is a snapshot that may be a few completions short, never a
 * torn value.
 *
 * Header-only and free of shim types so the host tests exercise exactly the
 * code the shim runs.
 */
#ifndef RDMA_LAT_HIST_H
#define RDMA_LAT_HIST_H

#include <stdint.h>
#include <string.h>

#define RDMA_LAT_SUB_BITS   3u
#define RDMA_LAT_SUB        (1u << RDMA_LAT_SUB_BITS)
#define RDMA_LAT_MAX_LOG2   40u
#define RDMA_LAT_BUCKETS    ((RDMA_LAT_MAX_LOG2 - RDMA_LAT_SUB_BITS + 2u) * RDMA_LAT_SUB)

struct rdma_lat_hist {
    uint64_t count;
    uint64_t sum_ns;
    uint64_t min_ns;      /* UINT64_MAX until the first record */
    uint64_t max_ns;
    uint64_t bucket[RDMA_LAT_BUCKETS];
};

static inline void rdma_lat_hist_init(struct rdma_lat_hist *h)
{
    memset(h, 0, sizeof(*h));
    h->min_ns = UINT64_MAX;
}

/* Values below RDMA_LAT_SUB map to themselves; above it the index is the
 * octave and the three bits under the leading one. */
static inline uint32_t rdma_lat_bucket_of(uint64_t ns)
{
    if (ns < RDMA_LAT_SUB) return (uint32_t)ns;
    uint32_t e = 63u - (uint32_t)__builtin_clzll(ns);
    if (e > RDMA_LAT_MAX_LOG2) return RDMA_LAT_BUCKETS - 1u;
    uint32_t sub = (uint32_t)(ns >> (e - RDMA_LAT_SUB_BITS)) & (RDMA_LAT_SUB - 1u);
    return (e - RDMA_LAT_SUB_BITS + 1u) * RDMA_LAT_SUB + sub;
}

/* Smallest value that lands in `index`. */
static inline uint64_t rdma_lat_bucket_floor(uint32_t index)
{
    if (index < RDMA_LAT_SUB) return index;
    uint32_t e = index / RDMA_LAT_SUB + RDMA_LAT_SUB_BITS - 1u;
    uint64_t sub = index & (RDMA_LAT_SUB - 1u);
    return (1ull << e) | (sub << (e - RDMA_LAT_SUB_BITS));
}

static inline void rdma_lat_hist_record(struct rdma_lat_hist *h, uint64_t ns)
{
    __atomic_fetch_add(&h->bucket[rdma_lat_bucket_of(ns)], 1, __ATOMIC_RELAXED);
    __atomic_fetch_add(&h->count, 1, __ATOMIC_RELAXED);
    __atomic_fetch_add(&h->sum_ns, ns, __ATOMIC_RELAXED);
    uint64_t cur = __atomic_load_n(&h->min_ns, __ATOMIC_RELAXED);
    while (ns < cur &&
           !__atomic_compare_exchange_n(&h->min_ns, &cur, ns, 1,
                                        __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
    cur = __atomic_load_n(&h->max_ns, __ATOMIC_RELAXED);
    while (ns > cur &&
           !__atomic_compare_exchange_n(&h->max_ns, &cur, ns, 1,
                                        __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
}

/* The value at quantile q (0..1), reported as the floor of its bucket and
 * clamped to the recorded extremes, so p0 is the minimum and p100 the
 * maximum exactly rather than a bucket edge. */
static inline uint64_t rdma_lat_hist_quantile(const struct rdma_lat_hist *h,
                                              double q)
{
    uint64_t n = __atomic_load_n(&h->count, __ATOMIC_RELAXED);
    if (!n) return 0;
    if (q <= 0.0) return h->min_ns;
    if (q >= 1.0) return h->max_ns;
    uint64_t rank = (uint64_t)(q * (double)n);
    if (rank >= n) rank = n - 1;
    uint64_t seen = 0;
    for (uint32_t i = 0; i < RDMA_LAT_BUCKETS; i++) {
        seen += __atomic_load_n(&h->bucket[i], __ATOMIC_RELAXED);
        if (seen > rank) {
            uint64_t v = rdma_lat_bucket_floor(i);
            if (v < h->min_ns) v = h->min_ns;
            if (v > h->max_ns) v = h->max_ns;
            return v;
        }
    }
    return h->max_ns;
}

#endif /* RDMA_LAT_HIST_H */
