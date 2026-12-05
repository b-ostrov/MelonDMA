/* Per-card RoCE addresses when more than one card is attached.
 *
 * MELONDMA_RAILS lists "card-mac=local-ip@peer-mac" entries separated by ','
 * or ';', for example
 *   98:03:9b:80:6a:94=192.168.200.1@4c:bb:47:7d:a1:a5,<mac2>=192.168.201.1@4c:bb:47:7d:a1:a4
 * Each opened device picks the entry whose card MAC equals its own, taken
 * from the node GUID, so the order in which IOKit enumerates the cards does
 * not matter. Pure string handling, no shim calls, so the host tests can
 * exercise it without hardware. */
#ifndef MELONDMA_RAIL_CONFIG_H
#define MELONDMA_RAIL_CONFIG_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* ConnectX derives the node GUID from the port MAC by inserting 03:00 in the
 * middle: 98:03:9b:80:6a:94 -> 0x98039b0300806a94. */
static inline void rail_mac_from_guid(uint64_t guid, uint8_t mac[6])
{
    mac[0] = (uint8_t)(guid >> 56);
    mac[1] = (uint8_t)(guid >> 48);
    mac[2] = (uint8_t)(guid >> 40);
    mac[3] = (uint8_t)(guid >> 16);
    mac[4] = (uint8_t)(guid >> 8);
    mac[5] = (uint8_t)guid;
}

static inline int rail_parse_mac(const char *text, uint8_t mac[6])
{
    unsigned int v[6];
    char tail;
    if (!text || sscanf(text, "%x:%x:%x:%x:%x:%x%c", &v[0], &v[1], &v[2],
                        &v[3], &v[4], &v[5], &tail) != 6)
        return -1;
    for (unsigned int i = 0; i < 6; i++) {
        if (v[i] > 255) return -1;
        mac[i] = (uint8_t)v[i];
    }
    return 0;
}

static inline void rail_trim(char **start, char *end)
{
    while (**start == ' ' || **start == '\t') (*start)++;
    while (end > *start && (end[-1] == ' ' || end[-1] == '\t')) *--end = '\0';
}

/* Copies the local IP and peer MAC text of card_mac's entry. Returns 0 on a
 * match, -1 when there is none, the list is too long, or the matching entry
 * is malformed. Malformed entries for other cards are skipped. */
static inline int rail_lookup(const char *rails, const uint8_t card_mac[6],
                              char *ip, size_t ip_len,
                              char *peer, size_t peer_len)
{
    char buf[1024];
    if (!rails || !card_mac || !ip || !peer || !ip_len || !peer_len) return -1;
    size_t n = strlen(rails);
    if (n >= sizeof(buf)) return -1;
    memcpy(buf, rails, n + 1);

    for (char *entry = buf; entry && *entry;) {
        char *next = strpbrk(entry, ",;");
        if (next) *next++ = '\0';
        char *eq = strchr(entry, '=');
        char *at = eq ? strchr(eq + 1, '@') : NULL;
        if (eq && at) {
            *eq = '\0';
            *at = '\0';
            char *mac_text = entry, *ip_text = eq + 1, *peer_text = at + 1;
            rail_trim(&mac_text, eq);
            rail_trim(&ip_text, at);
            rail_trim(&peer_text, peer_text + strlen(peer_text));
            uint8_t mac[6];
            if (rail_parse_mac(mac_text, mac) == 0 && memcmp(mac, card_mac, 6) == 0) {
                uint8_t peer_mac[6];
                if (!*ip_text || strlen(ip_text) >= ip_len ||
                    strlen(peer_text) >= peer_len ||
                    rail_parse_mac(peer_text, peer_mac) != 0)
                    return -1;
                memcpy(ip, ip_text, strlen(ip_text) + 1);
                memcpy(peer, peer_text, strlen(peer_text) + 1);
                return 0;
            }
        }
        entry = next;
    }
    return -1;
}

#endif
