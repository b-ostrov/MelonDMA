/* mlx_limits — print the effective per-client ceilings (front C, task 2).
 *
 * The same limits the DEXT enforces, as read through QueryLimits. Signed with
 * the default entitlement this shows the policy ceilings (maxMr=128 etc.);
 * signed with com.melondma.rdma.entitlement (tools/entitled.entitlements) the
 * firmware-backed ceilings rise to the card's capability, which is the proof
 * that quotas are policy, not constants.
 */
#include <errno.h>
#include <string.h>
#include <unistd.h>
#include "librdma_shim.h"
#include "MlxHealthSyndrome.hpp"

#include <stdio.h>

int main(void)
{
    rdma_device *dev = rdma_open_device();
    if (!dev) { fprintf(stderr, "no MlxRDMA device\n"); return 1; }

    struct rdma_limits l = {};
    if (rdma_query_limits(dev, &l)) {
        fprintf(stderr, "QueryLimits failed\n");
        rdma_close_device(dev);
        return 2;
    }

    printf("pd=%u qp=%u cq=%u mr=%u mw=%u ah=%u gid=%u db=%u\n",
           l.max_pd, l.max_qp, l.max_cq, l.max_mr, l.max_mw, l.max_ah,
           l.max_gid, l.max_db_records);
    printf("sq_depth=%u rq_depth=%u sge=%u inline=%u bf=%u regs_per_uar=%u\n",
           l.max_sq_depth, l.max_rq_depth, l.max_sge, l.max_inline_data,
           l.bf_supported, l.bf_regs_per_uar);
    /* Firmware readback, not what the driver asked for. */
    printf("uar_page=%u log_uar_page_sz=%u cache_line_128=%u board_id=%s\n",
           l.uar_page_size, l.log_uar_page_sz, l.cache_line_128,
           l.board_id[0] ? l.board_id : "(none)");

    struct rdma_device_attr dev_attr = {};
    if (rdma_query_device(dev, &dev_attr) == 0)
        printf("node_guid=0x%016llx port_guid=0x%016llx sys_image_guid=0x%016llx\n",
               (unsigned long long)dev_attr.node_guid,
               (unsigned long long)dev_attr.port_guid,
               (unsigned long long)dev_attr.sys_image_guid);

    /* Per-vport queue counters. out_of_buffer is the one that names a starved
     * receiver; on a healthy link every one of these reads zero. */
    struct rdma_q_counters qc = {};
    int qrc = rdma_query_q_counters(dev, 0, 0, &qc);
    if (qrc == 0) {
        printf("qcounters set 0: rx_write=%u rx_read=%u rx_atomic=%u\n",
               qc.rx_write_requests, qc.rx_read_requests, qc.rx_atomic_requests);
        printf("  out_of_buffer=%u out_of_sequence=%u dup_request=%u "
               "rnr_nak_retry=%u pkt_seq_err=%u\n",
               qc.out_of_buffer, qc.out_of_sequence, qc.duplicate_request,
               qc.rnr_nak_retry_err, qc.packet_seq_err);
        printf("  implied_nak=%u local_ack_timeout=%u rnr_retries_exceeded=%u "
               "cqe_err resp/req=%u/%u\n",
               qc.implied_nak_seq_err, qc.local_ack_timeout_err,
               qc.req_rnr_retries_exceeded, qc.resp_cqe_error, qc.req_cqe_error);
    } else if (qrc == -ENOTSUP) {
        printf("qcounters: no counter set — firmware refused ALLOC_Q_COUNTER, "
               "or this DEXT predates the selector\n");
    } else {
        printf("qcounters: failed (%s)\n", strerror(-qrc));
    }

    /* HCA internal timer. Two reads a known host interval apart give the
     * measured tick rate, which is checked against the rate firmware claims.
     * A print of one raw tick count would prove nothing; a rate that agrees
     * with the reported frequency proves the register is the clock the CQE
     * timestamps are counted in. */
    struct rdma_hca_clock c0 = {}, c1 = {};
    int crc = rdma_query_hca_clock(dev, &c0);
    if (crc == 0) {
        usleep(200000);
        if (rdma_query_hca_clock(dev, &c1) == 0 &&
            c1.host_uptime_ns > c0.host_uptime_ns && c1.ticks > c0.ticks) {
            double host_s = (double)(c1.host_uptime_ns - c0.host_uptime_ns) / 1e9;
            double measured_khz = (double)(c1.ticks - c0.ticks) / host_s / 1000.0;
            printf("hca_clock ticks=%llu fw_khz=%u measured_khz=%.0f\n",
                   (unsigned long long)c1.ticks, c0.frequency_khz, measured_khz);
            if (c0.frequency_khz) {
                double err = (measured_khz - (double)c0.frequency_khz) /
                             (double)c0.frequency_khz * 100.0;
                printf("  clock agrees with firmware to %.2f%%\n",
                       err < 0 ? -err : err);
            }
        } else {
            printf("hca_clock ticks=%llu fw_khz=%u (second read unusable)\n",
                   (unsigned long long)c0.ticks, c0.frequency_khz);
        }
    } else if (crc == -ENOTSUP) {
        printf("hca_clock: selector absent — this DEXT predates it\n");
    } else {
        printf("hca_clock: failed (%s)\n", strerror(-crc));
    }

    /* Port MTU as RoCE sees it. active comes from PMTU oper_mtu; a QP whose
     * path MTU is above it is refused at INIT->RTR. 0 = DEXT predates it. */
    struct rdma_port_attr pattr = {0};
    if (rdma_query_port(dev, &pattr) == 0)
        printf("port mtu: max=%u active=%u bytes (enum %u/%u)\n",
               pattr.max_mtu >= 1 && pattr.max_mtu <= 5 ? 128u << pattr.max_mtu : 0u,
               pattr.active_mtu >= 1 && pattr.active_mtu <= 5 ? 128u << pattr.active_mtu : 0u,
               pattr.max_mtu, pattr.active_mtu);

    /* ASIC temperature. The peak is since the driver enabled max tracking at
     * bring-up; a warning count above zero means firmware crossed its own
     * high threshold at least once. */
    struct rdma_temperature temp = {0};
    int trc = rdma_query_temperature(dev, &temp);
    if (trc == 0) {
        printf("temperature: ASIC %.1f C (peak %.1f C), firmware warns at %.1f C, "
               "re-arms below %.1f C; %u sensor(s), max tracking %s, TEMP_WARN %s, "
               "warnings %llu\n",
               temp.temp_milli_c / 1000.0, temp.max_milli_c / 1000.0,
               temp.threshold_hi_milli_c / 1000.0, temp.threshold_lo_milli_c / 1000.0,
               temp.sensor_count,
               (temp.flags & RDMA_TEMP_MAX_TRACKING) ? "on" : "off",
               (temp.flags & RDMA_TEMP_EVENT_SUBSCRIBED) ?
                   ((temp.flags & RDMA_TEMP_EVENTS_ON) ? "subscribed" : "subscribed, not enabled") :
                   "not subscribed",
               (unsigned long long)temp.warn_events);
    } else if (trc == -ENOTSUP) {
        printf("temperature: selector absent — this DEXT predates it\n");
    } else {
        printf("temperature: failed (%s)\n", strerror(-trc));
    }

    /* Link history from port-change events. UNKNOWN only means no event has
     * arrived since the driver started; QUERY_PORT above has the live state. */
    struct rdma_link_state link = {0};
    int lrc = rdma_query_link_state(dev, &link);
    if (lrc == 0) {
        static const char *const names[] = { "unknown", "up", "IN-DOUBT" };
        printf("link port=%u state=%s down_events=%llu up_events=%llu "
               "last_outage_ms=%.1f longest_outage_ms=%.1f\n", link.port,
               link.state < 3 ? names[link.state] : "?",
               (unsigned long long)link.down_events,
               (unsigned long long)link.up_events,
               link.last_outage_ns / 1e6, link.longest_outage_ns / 1e6);
    } else if (lrc == -ENOTSUP) {
        printf("link: selector absent — this DEXT predates it\n");
    } else {
        printf("link: failed (%s)\n", strerror(-lrc));
    }

    /* Health readback. The assert words stay zero until firmware asserts,
     * but fw_ver and hw_id are populated all the time, so the detail block
     * prints on a healthy card too. It is unreadable once the card is reset,
     * which is exactly when it would be wanted. */
    struct rdma_health_attr h = {};
    struct rdma_runtime_status rt = {0};
    if (rdma_query_runtime(dev, &rt) == 0) {
        char code[5] = {0};
        for (int i = 0; i < 4; i++) {
            unsigned char c = (unsigned char)(rt.quarantine_reason >> (8 * (3 - i)));
            code[i] = (c >= 0x20 && c < 0x7f) ? (char)c : '.';
        }
        printf("dma: pinned=%llu MiB peak=%llu MiB client=%llu/%llu MiB device_limit=%llu MiB failures=%llu\n",
               (unsigned long long)(rt.pinned_bytes >> 20), (unsigned long long)(rt.peak_pinned_bytes >> 20),
               (unsigned long long)(rt.client_pinned_bytes >> 20),
               (unsigned long long)(rt.client_pinned_limit >> 20),
               (unsigned long long)(rt.device_pinned_limit >> 20),
               (unsigned long long)rt.pin_failures);
        static const char *stages[] = {"-", "umr_roce", "umr_pa_encode", "umr_pa_mkey",
            "umr_gid", "umr_cq", "umr_qp", "umr_rts", "mtt_octwords", "umr_state",
            "mtt_buffer", "mkey_encode", "mkey_exec", "umr_post", "umr_cqe", "umr_timeout",
            "umr_verify", "umr_slots"};
        uint32_t mrStage = rt.last_mr_failure >> 24;
        uint32_t mrLow = rt.last_mr_failure & 0xffffffu;
        if (mrStage == 14)   /* umr_cqe packs the completion's own verdict */
            printf("last large-MR failure: stage=umr_cqe wc_status=%u vendor_syndrome=0x%04x\n",
                   (mrLow >> 16) & 0xffu, mrLow & 0xffffu);
        else if (mrStage == 16) {
            /* umr_verify packs which fields the card disagreed about, plus
             * the protection domain it actually holds the key in. */
            static const char *fields[] = {"still-free", "pd", "no-local-read",
                "page-shift", "start-addr", "len", "xlt-size", "query-failed"};
            printf("last large-MR failure: stage=umr_verify card_pd=%u asked_pd=%u mismatch=",
                   (mrLow >> 8) & 0xffu, (mrLow >> 16) & 0xffu);
            for (int i = 0, first = 1; i < 8; i++)
                if (mrLow & (1u << i)) {
                    printf("%s%s", first ? "" : ",", fields[i]);
                    first = 0;
                }
            printf("\n");
        } else
            printf("last large-MR failure: stage=%s kr=0x%06x\n",
                   mrStage < sizeof(stages) / sizeof(stages[0]) ? stages[mrStage] : "?", mrLow);
        printf("commands: last_timeout_opcode=0x%03x page_requests_seen=%u pages_granted=%u\n",
               rt.last_cmd_timeout_opcode, rt.page_requests_seen, rt.pages_granted);
        printf("quarantine: %s reason=0x%08x '%s' retained=%llu objects / %llu MiB bme_fenced=%u\n",
               rt.quarantined ? "ACTIVE" : "no", rt.quarantine_reason, code,
               (unsigned long long)rt.quarantine_objects,
               (unsigned long long)(rt.quarantine_bytes >> 20), rt.bme_fenced);
    }
    if (rdma_query_health(dev, &h) == 0) {
        printf("health=%u syndrome=0x%02x (%s) ext_syndrome=0x%04x device_removed=%u\n",
               h.healthy, h.syndrome, mlxHealthSyndromeName((uint8_t)h.syndrome),
               h.ext_syndrome, h.device_removed);
        int any = h.assert_exit_ptr || h.assert_callra || h.fw_ver || h.hw_id ||
                  h.rfr_severity || h.irisc_index;
        for (int i = 0; i < 6 && !any; i++) any = h.assert_var[i] != 0;
        if (any) {
            printf("  assert_var %08x %08x %08x %08x %08x %08x\n",
                   h.assert_var[0], h.assert_var[1], h.assert_var[2],
                   h.assert_var[3], h.assert_var[4], h.assert_var[5]);
            printf("  assert_exit=0x%08x callra=0x%08x time=0x%08x "
                   "fw_ver=0x%08x hw_id=0x%08x rfr=0x%02x irisc=%u\n",
                   h.assert_exit_ptr, h.assert_callra, h.health_time,
                   h.fw_ver, h.hw_id, h.rfr_severity, h.irisc_index);
        }
    }
    rdma_close_device(dev);
    return 0;
}
