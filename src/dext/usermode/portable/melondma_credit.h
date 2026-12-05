/*
 * melondma_credit.h — credit-based flow control for one RDMA channel.
 *
 * Header-only C11 with no verbs dependency, so the same file builds against
 * this project's libibverbs on the Mac and against rdma-core on the Linux
 * peer. It decides when to post; posting stays with the caller.
 *
 * The invariant is dmaplane's (arXiv 2603.10030, §6.1):
 *
 *     in_flight <= max_credits <= CQ depth
 *
 * which makes CQ overflow impossible by construction rather than unlikely.
 * Init refuses a window larger than the CQ it completes into.
 *
 * Credits come back one of two ways:
 *
 *  - Local: the sender's own completions. Enough when the scarce resource is
 *    the sender's SQ/CQ, e.g. RDMA WRITE without immediate.
 *  - Remote: the receiver publishes a running count of messages it has
 *    consumed into an 8-byte word in the sender's memory with an RDMA WRITE.
 *    Needed when each message consumes a receive WQE on the far side — SEND
 *    and WRITE_WITH_IMM do — because the sender's CQE says the message
 *    arrived, not that the receiver has reposted the buffer. dmaplane calls
 *    the pre-posted receive window "a second credit type"; this is that type.
 *
 * The published word carries a 16-bit epoch over a 48-bit count, so a word
 * left over from before a reconnect cannot hand out credits that belong to a
 * dead connection. An aligned 8-byte RDMA WRITE lands as one PCIe write and is
 * read here with one load, so the two halves cannot tear.
 *
 * Pausing uses watermarks with hysteresis, as dmaplane does: stop at
 * high_watermark in flight, resume only at or below low_watermark, so a
 * sender at the limit does not toggle on every credit.
 */
#ifndef MELONDMA_CREDIT_H
#define MELONDMA_CREDIT_H

#include <errno.h>
#include <stdint.h>

#define MDMA_CREDIT_COUNT_BITS 48u
#define MDMA_CREDIT_COUNT_MASK ((1ull << MDMA_CREDIT_COUNT_BITS) - 1ull)

struct mdma_credit {
    uint32_t max_credits;
    uint32_t high_watermark;   /* pause when in_flight reaches this */
    uint32_t low_watermark;    /* resume when in_flight falls to this */
    uint16_t epoch;            /* remote words from another epoch are ignored */
    uint8_t  paused;
    uint8_t  rsvd;
    uint64_t sent;             /* credits consumed, monotonic */
    uint64_t returned;         /* credits given back, monotonic */
    uint64_t stalls;           /* can_send answered no */
    uint64_t pauses, resumes;
    uint64_t stale_words;      /* remote words rejected for epoch or regression */
};

/* Validation follows dmaplane_flow_configure, with the CQ depth as the bound
 * instead of its fixed 128. */
static inline int mdma_credit_init(struct mdma_credit *c, uint32_t max_credits,
                                   uint32_t high, uint32_t low,
                                   uint32_t cq_depth, uint16_t epoch)
{
    if (!c || !max_credits || max_credits > cq_depth || high > max_credits ||
        !low || low >= high)
        return -EINVAL;
    *c = (struct mdma_credit){ .max_credits = max_credits,
        .high_watermark = high, .low_watermark = low, .epoch = epoch };
    return 0;
}

/* dmaplane's sustained_auto_configure: twice the queue depth, capped by the
 * CQ, high at 3/4 and low at 1/4. */
static inline int mdma_credit_init_auto(struct mdma_credit *c,
                                        uint32_t queue_depth,
                                        uint32_t cq_depth, uint16_t epoch)
{
    uint32_t max = queue_depth * 2u;
    if (max > cq_depth) max = cq_depth;
    if (max < 2u) max = 2u;
    uint32_t high = max * 3u / 4u, low = max / 4u;
    if (high < 2u) high = 2u;
    if (high > max) high = max;
    if (!low) low = 1u;
    if (low >= high) low = high - 1u;
    return mdma_credit_init(c, max, high, low, cq_depth, epoch);
}

static inline uint32_t mdma_credit_in_flight(const struct mdma_credit *c)
{
    return (uint32_t)(c->sent - c->returned);
}

static inline uint32_t mdma_credit_available(const struct mdma_credit *c)
{
    uint32_t used = mdma_credit_in_flight(c);
    return used >= c->max_credits ? 0u : c->max_credits - used;
}

/* May the caller post n more? Applies the hysteresis; a no is counted. */
static inline int mdma_credit_can_send(struct mdma_credit *c, uint32_t n)
{
    uint32_t used = mdma_credit_in_flight(c);
    if (c->paused) {
        if (used > c->low_watermark) { c->stalls++; return 0; }
        c->paused = 0;
        c->resumes++;
    } else if (used >= c->high_watermark) {
        c->paused = 1;
        c->pauses++;
        c->stalls++;
        return 0;
    }
    if (n > mdma_credit_available(c)) { c->stalls++; return 0; }
    return 1;
}

static inline void mdma_credit_on_send(struct mdma_credit *c, uint32_t n)
{
    c->sent += n;
}

/* Local return: one call per completion (or per batch reclaimed by one). */
static inline void mdma_credit_on_complete(struct mdma_credit *c, uint32_t n)
{
    c->returned += n;
    if (c->returned > c->sent) c->returned = c->sent;
}

static inline uint64_t mdma_credit_word(uint16_t epoch, uint64_t consumed)
{
    return ((uint64_t)epoch << MDMA_CREDIT_COUNT_BITS) |
           (consumed & MDMA_CREDIT_COUNT_MASK);
}

/* Remote return: `word` is the 8 bytes the receiver last wrote. The count is
 * absolute, so a lost or coalesced publication costs nothing: the next one
 * carries everything. Returns the credits this word gave back. */
static inline uint32_t mdma_credit_on_remote(struct mdma_credit *c, uint64_t word)
{
    if ((uint16_t)(word >> MDMA_CREDIT_COUNT_BITS) != c->epoch) {
        c->stale_words++;
        return 0;
    }
    /* Widen the 48-bit count against what was already returned. */
    uint64_t consumed = (c->returned & ~MDMA_CREDIT_COUNT_MASK) |
                        (word & MDMA_CREDIT_COUNT_MASK);
    if (consumed < c->returned) consumed += 1ull << MDMA_CREDIT_COUNT_BITS;
    if (consumed > c->sent) { c->stale_words++; return 0; }
    uint32_t gained = (uint32_t)(consumed - c->returned);
    c->returned = consumed;
    return gained;
}

/* Receiver side: counts consumed messages and says when the count is worth
 * publishing. Publishing every message costs a WRITE per message; publishing
 * every quarter of the window keeps the sender under its high watermark
 * without that. */
struct mdma_credit_rx {
    uint64_t consumed;
    uint64_t published;
    uint32_t publish_every;
    uint16_t epoch;
};

static inline void mdma_credit_rx_init(struct mdma_credit_rx *rx,
                                       uint32_t publish_every, uint16_t epoch)
{
    *rx = (struct mdma_credit_rx){ .publish_every = publish_every ? publish_every : 1u,
                                   .epoch = epoch };
}

/* Count n consumed (and reposted) receives; non-zero means publish now. */
static inline int mdma_credit_rx_consume(struct mdma_credit_rx *rx, uint32_t n)
{
    rx->consumed += n;
    return rx->consumed - rx->published >= rx->publish_every;
}

/* The word to WRITE into the sender's credit slot; marks it published. */
static inline uint64_t mdma_credit_rx_word(struct mdma_credit_rx *rx)
{
    rx->published = rx->consumed;
    return mdma_credit_word(rx->epoch, rx->consumed);
}

#endif /* MELONDMA_CREDIT_H */
