/*
 * melondma_chunked.h — a large RDMA WRITE as chunks that can resume.
 *
 * Header-only C11 with no verbs dependency: it produces chunk descriptors and
 * consumes completion outcomes; the caller turns descriptors into WRs and
 * posts them with whatever verbs it links (this project's or rdma-core's).
 *
 * Why: an RC QP that fails one packet of a long transfer fails the WR, and a
 * single 62 MiB WRITE is then 62 MiB to send again (SDR-RDMA, arXiv
 * 2505.05366, §1; MRC, 2606.18170: RC is go-back-N). SDR answers with a
 * receive bitmap over UC, which needs firmware support this card lacks. Here
 * the transfer is already chunked by the caller, one WR per chunk, so the
 * sender's own completions say what landed and no receiver state is needed.
 *
 * What a completion proves on one RC QP, and therefore what this marks done:
 *   success on chunk at posting position p  -> positions 0..p landed;
 *   a real error (not a flush) at p         -> positions 0..p-1 landed, p did not;
 *   a flush                                 -> nothing new.
 * Requester completions on RC are in order and acknowledgements cumulative,
 * so an error reported against the oldest unacknowledged WR means everything
 * before it was acknowledged. A flush carries no such information (a QP moved
 * to error by software flushes WRs whose data may or may not have landed), so
 * those chunks are simply sent again; an RDMA WRITE of the same bytes to the
 * same place is idempotent. Striping one transfer over several QPs breaks the
 * ordering argument; use one state per QP.
 *
 * After an error the caller recovers the QP (RESET -> INIT -> RTR -> RTS on
 * both ends; the peer's expected PSN must match the new send PSN), calls
 * mdma_chunked_rearm, and posts again: only the missing chunks come back out.
 */
#ifndef MELONDMA_CHUNKED_H
#define MELONDMA_CHUNKED_H

#include <errno.h>
#include <stddef.h>
#include <stdint.h>

enum mdma_wc { MDMA_WC_OK = 0, MDMA_WC_FLUSH = 1, MDMA_WC_ERROR = 2 };

/* wr_id layout: tag in the high 32 bits, chunk index in the low 32. */
#define MDMA_CHUNK_WRID(tag, index) (((uint64_t)(tag) << 32) | (uint32_t)(index))

struct mdma_chunk_wr {
    uint64_t wr_id;
    uint64_t local_addr;
    uint64_t remote_addr;
    uint32_t length;
    uint32_t signaled;
};

struct mdma_chunked {
    uint64_t local_addr, remote_addr, total;
    uint32_t lkey, rkey;
    uint32_t chunk, nchunks, signal_every, tag;
    uint64_t *done;        /* bitmap, mdma_chunked_words(nchunks) words */
    uint32_t *order;       /* chunk index by posting position, nchunks entries */
    uint32_t posted;       /* positions committed this round */
    uint32_t staged;       /* positions handed out by next(), not committed */
    uint32_t acked;        /* positions known done this round */
    uint32_t cursor;       /* next chunk index to consider */
    uint32_t done_count;
    uint32_t round;
    int      failed;       /* this round saw an error or flush */
    uint64_t chunks_posted;   /* every commit, all rounds */
    uint64_t chunks_resent;   /* commits in rounds after the first */
};

static inline size_t mdma_chunked_words(uint32_t nchunks)
{
    return ((size_t)nchunks + 63u) / 64u;
}

static inline uint32_t mdma_chunked_count(uint64_t total, uint32_t chunk)
{
    return chunk ? (uint32_t)((total + chunk - 1u) / chunk) : 0u;
}

static inline int mdma_chunk_is_done(const struct mdma_chunked *c, uint32_t i)
{
    return (int)((c->done[i / 64u] >> (i % 64u)) & 1u);
}

static inline void mdma_chunk_mark_done(struct mdma_chunked *c, uint32_t i)
{
    if (mdma_chunk_is_done(c, i)) return;
    c->done[i / 64u] |= 1ull << (i % 64u);
    c->done_count++;
}

/* done must hold mdma_chunked_words(n) words and order n entries, where n is
 * mdma_chunked_count(total, chunk). signal_every must not exceed the send
 * queue depth, or the queue fills with WRs nothing will reclaim. */
static inline int mdma_chunked_init(struct mdma_chunked *c,
                                    uint64_t local_addr, uint32_t lkey,
                                    uint64_t remote_addr, uint32_t rkey,
                                    uint64_t total, uint32_t chunk,
                                    uint32_t signal_every, uint32_t tag,
                                    uint64_t *done, uint32_t *order)
{
    if (!c || !total || !chunk || !signal_every || !done || !order)
        return -EINVAL;
    uint64_t n = (total + chunk - 1u) / chunk;
    if (n > UINT32_MAX) return -EINVAL;
    *c = (struct mdma_chunked){ .local_addr = local_addr,
        .remote_addr = remote_addr, .total = total, .lkey = lkey, .rkey = rkey,
        .chunk = chunk, .nchunks = (uint32_t)n, .signal_every = signal_every,
        .tag = tag, .done = done, .order = order };
    for (size_t w = 0; w < mdma_chunked_words(c->nchunks); w++) done[w] = 0;
    return 0;
}

static inline int mdma_chunked_complete(const struct mdma_chunked *c)
{
    return c->done_count == c->nchunks;
}

/* Hand out up to max chunks not yet done and not yet posted this round.
 * Nothing is committed: post them, then mdma_chunked_commit with how many
 * actually went out. A chunk is signaled every signal_every positions and
 * when it is the last one left this round, so the round always ends on a
 * completion. */
static inline uint32_t mdma_chunked_next(struct mdma_chunked *c,
                                         struct mdma_chunk_wr *out, uint32_t max)
{
    uint32_t n = 0, idx = c->cursor;
    if (c->failed) return 0;
    while (n < max && idx < c->nchunks) {
        if (mdma_chunk_is_done(c, idx)) { idx++; continue; }
        uint32_t pos = c->posted + n;
        c->order[pos] = idx;
        uint64_t off = (uint64_t)idx * c->chunk;
        uint64_t len = c->total - off < c->chunk ? c->total - off : c->chunk;
        out[n] = (struct mdma_chunk_wr){ .wr_id = MDMA_CHUNK_WRID(c->tag, idx),
            .local_addr = c->local_addr + off, .remote_addr = c->remote_addr + off,
            .length = (uint32_t)len,
            .signaled = (pos + 1u) % c->signal_every == 0u };
        n++;
        idx++;
    }
    /* Last chunk of the round: nothing undone remains past idx. */
    if (n) {
        uint32_t rest = idx;
        while (rest < c->nchunks && mdma_chunk_is_done(c, rest)) rest++;
        if (rest >= c->nchunks) out[n - 1].signaled = 1;
    }
    c->staged = n;
    return n;
}

static inline void mdma_chunked_commit(struct mdma_chunked *c, uint32_t n)
{
    if (n > c->staged) n = c->staged;
    if (n) {
        c->cursor = c->order[c->posted + n - 1u] + 1u;
        c->posted += n;
        c->chunks_posted += n;
        if (c->round) c->chunks_resent += n;
    }
    c->staged = 0;
}

/* Feed one completion. Returns 1 if it belonged to this transfer, 0 if the
 * wr_id carries another tag, -EINVAL if it names a chunk not posted this
 * round. Positions are searched forward from the last acknowledged one, which
 * is where an in-order completion always lands. */
static inline int mdma_chunked_on_wc(struct mdma_chunked *c, uint64_t wr_id,
                                     enum mdma_wc status)
{
    if ((uint32_t)(wr_id >> 32) != c->tag) return 0;
    uint32_t idx = (uint32_t)wr_id;
    uint32_t p = c->acked;
    while (p < c->posted && c->order[p] != idx) p++;
    if (p >= c->posted) {
        if (status == MDMA_WC_OK) return -EINVAL;
        c->failed = 1;
        return 1;
    }
    if (status == MDMA_WC_OK) {
        for (uint32_t q = c->acked; q <= p; q++) mdma_chunk_mark_done(c, c->order[q]);
        c->acked = p + 1u;
    } else {
        if (status == MDMA_WC_ERROR) {
            for (uint32_t q = c->acked; q < p; q++)
                mdma_chunk_mark_done(c, c->order[q]);
            c->acked = p;
        }
        c->failed = 1;
    }
    return 1;
}

/* Start the next round after the QP has been recovered. Every WR of the
 * failed round must have completed or been flushed by the reset. */
static inline void mdma_chunked_rearm(struct mdma_chunked *c)
{
    c->posted = c->staged = c->acked = c->cursor = 0;
    c->failed = 0;
    c->round++;
}

#endif /* MELONDMA_CHUNKED_H */
