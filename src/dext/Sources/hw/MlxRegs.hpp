/*
 * MlxRegs.hpp — Hardware register layouts (generic Mellanox mlx5 family)
 *
 * Reference: Linux include/linux/mlx5/device.h
 * These layouts are hard-imposed by hardware, consistent across
 * ConnectX-4 ~ ConnectX-8, and must not be changed.
 *
 * DriverKit port: no libkern dependency (pure stdint/stdbool).
 */
#ifndef MLX_REGS_HPP
#define MLX_REGS_HPP

#include <stdint.h>
#include <stdbool.h>

/*
 * Init Segment — BAR0 base address
 * See: device.h:568 struct mlx5_init_seg
 */
struct MlxInitSeg {
    uint32_t fw_rev;               /* +0x0000 firmware version */
    uint32_t cmdif_rev_fw_sub;     /* +0x0004 command interface version */
    uint32_t rsvd0[2];             /* +0x0008 */
    uint32_t cmdq_addr_h;          /* +0x0010 command queue DMA high 32 bits */
    uint32_t cmdq_addr_l_sz;       /* +0x0014 low 12 bits: log_sz/log_stride */
    uint32_t cmd_dbell;            /* +0x0018 command doorbell */
    uint32_t rsvd1[120];           /* +0x001C */
    uint32_t initializing;         /* +0x01FC bit31 = firmware initializing */
    struct MlxHealthBuffer {
        uint32_t assert_var[6];
        uint32_t rsvd0[2];
        uint32_t assert_exit_ptr;
        uint32_t assert_callra;
        uint32_t rsvd1;
        uint32_t time;
        uint32_t fw_ver;
        uint32_t hw_id;
        uint8_t rfr_severity;
        uint8_t rsvd2[3];
        uint8_t irisc_index;
        uint8_t synd;
        uint16_t ext_synd;
    } health;
    uint32_t rsvd2[878];
    uint32_t cmd_exec_to;          /* command execution timeout */
    uint32_t cmd_q_init_to;
    uint32_t internal_timer_h;
    uint32_t internal_timer_l;
    uint32_t rsvd3[2];
    uint32_t health_counter;
};

/* Command interface version (See CMD_IF_REV) */
#define MLX_CMD_IF_REV          5

/* Command descriptor ownership bit */
#define MLX_CMD_OWNER_HW        (1u << 0)

/* Command descriptor size (bytes) */
#define MLX_COMMAND_DESCRIPTOR_SIZE 64

/*
 * Register doorbell offsets (relative to the UAR page)
 * See: include/linux/mlx5/doorbell.h
 */
#define MLX_BF_OFFSET           0x800   /* BF register (user-space doorbell) */

/* A UAR page holds one blue-flame register per bfRegSize bytes from
 * MLX_BF_OFFSET to the end of the page. All QPs of one client share that
 * client's UAR page, so this is how many of them can post without sharing a
 * doorbell register and its ping-pong toggle. The cap bounds the counting
 * array in CreateQP; a page can hold at most (4096-0x800)/64 = 32 registers
 * at the smallest legal register size, so 64 is headroom, not a limit. */
#define MLX_BF_MAX_REGS         64u

/* The card always lays its BAR out in 4 KiB adapter pages (mlx5's
 * MLX5_ADAPTER_PAGE_SIZE), and a UAR page larger than that is padding, not
 * more hardware. Measured on ConnectX-4 Lx with a 16 KiB UAR: a QP handed a
 * blue-flame register at 0x1800 posts without error and never completes —
 * mlx_qp_scale at 8 lanes left exactly the four lanes above 0x1000 spinning
 * in ibv_poll_cq. So the registers of a UAR live in its first adapter page
 * whatever page size firmware granted, and a larger page buys isolation
 * rather than parallelism. More registers per client come from allocating
 * more UAR indices, not from striding inside one. */
#define MLX_UAR_ADAPTER_PAGE_SIZE 4096u

/* log_uar_page_sz we ask firmware for in SET_HCA_CAP. Every Apple silicon host
 * has 16 KiB pages, and Apple's own mlx5 DEXT writes 2 here (handleHCACap at
 * 0x100010c44) and then addresses UAR pages as index << 14. Matching it makes
 * a client's UAR mapping exactly one host page: a 4 KiB sub-range handed to a
 * 16 KiB-page process cannot map only 4 KiB, so the window used to cover three
 * neighbouring UARs. */
#define MLX_LOG_UAR_PAGE_SZ     2u

/* UAR page size in bytes. uar_4k makes firmware hand out UAR indices in 4 KiB
 * units (mlx5's uar2pfn shifts the index down by PAGE_SHIFT-12 in that case);
 * with it clear the index counts whole log_uar_page_sz pages, which is the
 * configuration Apple runs. */
static inline uint32_t mlxUarPageSizeBytes(bool uar4k, uint16_t logUarPageSz)
{
    if (uar4k || logUarPageSz > 8) return MLX_UAR_ADAPTER_PAGE_SIZE;
    return MLX_UAR_ADAPTER_PAGE_SIZE << logUarPageSz;
}

/* The window inside a UAR page that actually carries registers. */
static inline uint32_t mlxUarRegisterWindow(uint32_t uarPageSize)
{
    return uarPageSize < MLX_UAR_ADAPTER_PAGE_SIZE ?
        uarPageSize : MLX_UAR_ADAPTER_PAGE_SIZE;
}

static inline uint32_t mlxBfRegsPerUar(uint32_t uarPageSize, uint32_t bfRegSize)
{
    const uint32_t window = mlxUarRegisterWindow(uarPageSize);
    if (!bfRegSize || window <= MLX_BF_OFFSET) return 0;
    const uint32_t n = (window - MLX_BF_OFFSET) / bfRegSize;
    return n > MLX_BF_MAX_REGS ? MLX_BF_MAX_REGS : n;
}

/* Byte offset of blue-flame register `index` within the UAR page, and its
 * inverse. mlxBfRegIndex returns MLX_BF_MAX_REGS for anything that is not a
 * register start, so a caller reverse-mapping a stored offset can tell a
 * stale or out-of-window value from a real one. */
static inline uint32_t mlxBfRegOffset(uint32_t index, uint32_t uarPageSize,
                                      uint32_t bfRegSize)
{
    (void)uarPageSize;
    return MLX_BF_OFFSET + index * bfRegSize;
}

static inline uint32_t mlxBfRegIndex(uint32_t offset, uint32_t uarPageSize,
                                     uint32_t bfRegSize)
{
    if (!bfRegSize || offset < MLX_BF_OFFSET ||
        offset >= mlxUarRegisterWindow(uarPageSize) ||
        (offset - MLX_BF_OFFSET) % bfRegSize != 0) return MLX_BF_MAX_REGS;
    return (offset - MLX_BF_OFFSET) / bfRegSize;
}

#define MLX_CQ_DOORBELL         0x20    /* CQ doorbell */
#define MLX_EQ_DOORBELL         0x40    /* EQ doorbell */

/* CQ arm doorbell request mode (include/linux/mlx5/cq.h).
 * dbrec[1] stores consumer_index in bits 0..23, request mode in bit 24,
 * and arm_sn in bits 28..29. */
#define MLX_CQ_DB_REQ_NOT       (0u << 24)  /* arm on next CQE */
#define MLX_CQ_DB_REQ_NOT_SOL   (1u << 24)  /* arm on next solicited CQE */

/*
 * Command opcodes — independent of hardware version, shared across the whole family
 * See: mlx5_ifc.h:115-247
 */
enum {
    MLX_CMD_OP_QUERY_HCA_CAP          = 0x100,
    MLX_CMD_OP_QUERY_ADAPTER          = 0x101,
    MLX_CMD_OP_SET_HCA_CAP            = 0x109,
    MLX_CMD_OP_ENABLE_HCA             = 0x104,
    MLX_CMD_OP_DISABLE_HCA            = 0x105,
    MLX_CMD_OP_QUERY_ISSI             = 0x10A,
    MLX_CMD_OP_SET_ISSI               = 0x10B,
    MLX_CMD_OP_INIT_HCA               = 0x102,
    MLX_CMD_OP_TEARDOWN_HCA           = 0x103,
    MLX_CMD_OP_MANAGE_PAGES           = 0x108,
    MLX_CMD_OP_QUERY_PAGES            = 0x107,
    MLX_CMD_OP_ALLOC_UAR              = 0x802,
    MLX_CMD_OP_FREE_UAR               = 0x803,
    MLX_CMD_OP_ACCESS_REG             = 0x805,
    /* ACCESS_REG register ids. PPCNT carries the port counter sets; MPEIN
     * describes the PCIe link the card sits behind, which on this host is a
     * Thunderbolt tunnel rather than a slot. */
    MLX_REG_ID_PMTU                   = 0x5003,
    MLX_REG_ID_PTYS                   = 0x5004,
    MLX_REG_ID_PAOS                   = 0x5006,
    MLX_REG_ID_PFCC                   = 0x5007,
    MLX_REG_ID_PPCNT                  = 0x5008,
    MLX_REG_ID_MPEIN                  = 0x9050,
    /* Management temperature: MTCAP lists the sensors, MTMP reads one. */
    MLX_REG_ID_MTCAP                  = 0x9009,
    MLX_REG_ID_MTMP                   = 0x900A,
    MLX_CMD_OP_CREATE_MKEY            = 0x200,
    MLX_CMD_OP_QUERY_MKEY             = 0x201,
    MLX_CMD_OP_DESTROY_MKEY           = 0x202,
    MLX_CMD_OP_QUERY_SPECIAL_CONTEXTS = 0x203,
    MLX_CMD_OP_CREATE_EQ              = 0x301,
    MLX_CMD_OP_DESTROY_EQ             = 0x302,
    MLX_CMD_OP_QUERY_EQ               = 0x303,
    MLX_CMD_OP_CREATE_CQ              = 0x400,
    MLX_CMD_OP_DESTROY_CQ             = 0x401,
    MLX_CMD_OP_QUERY_CQ               = 0x402,
    MLX_CMD_OP_MODIFY_CQ              = 0x403,
};

/* MODIFY_CQ field select (include/linux/mlx5/cq.h). */
enum {
    MLX_CQ_MODIFY_PERIOD  = 1u << 0,
    MLX_CQ_MODIFY_COUNT   = 1u << 1,
    MLX_CQ_MODIFY_OVERRUN = 1u << 2,

    MLX_CMD_OP_CREATE_QP              = 0x500,
    MLX_CMD_OP_DESTROY_QP             = 0x501,
    MLX_CMD_OP_QUERY_QP               = 0x50B,
    MLX_CMD_OP_RST2INIT_QP            = 0x502,
    MLX_CMD_OP_INIT2RTR_QP            = 0x503,
    MLX_CMD_OP_RTR2RTS_QP             = 0x504,
    MLX_CMD_OP_RTS2RTS_QP             = 0x505,
    MLX_CMD_OP_SQERR2RTS_QP           = 0x506,
    MLX_CMD_OP_2RST_QP                = 0x50A,
    MLX_CMD_OP_2ERR_QP                = 0x507,
    MLX_CMD_OP_SET_ROCE_ADDRESS       = 0x761,
    MLX_CMD_OP_QUERY_ROCE_ADDRESS     = 0x760,
    MLX_CMD_OP_QUERY_VPORT_STATE      = 0x750,
    MLX_CMD_OP_QUERY_NIC_VPORT_CONTEXT = 0x754,
    /* Per-vport queue counters. The set a QP belongs to is its QPC
     * counter_set_id, which is zero unless something sets it, so set 0 is
     * where this driver's traffic lands without allocating anything. */
    MLX_CMD_OP_ALLOC_Q_COUNTER        = 0x771,
    MLX_CMD_OP_DEALLOC_Q_COUNTER      = 0x772,
    MLX_CMD_OP_QUERY_Q_COUNTER        = 0x773,
    MLX_CMD_OP_MODIFY_NIC_VPORT_CONTEXT = 0x755,
    MLX_CMD_OP_MODIFY_CONG_PARAMS     = 0x825,
    MLX_CMD_OP_QUERY_CONG_PARAMS      = 0x824,
    MLX_CMD_OP_QUERY_CONG_STATUS      = 0x822,
    MLX_CMD_OP_QUERY_CONG_STATISTICS  = 0x826,
    MLX_CMD_OP_ALLOC_PD                = 0x800,
    MLX_CMD_OP_DEALLOC_PD              = 0x801,
    MLX_CMD_OP_ALLOC_XRCD              = 0x80e,
    MLX_CMD_OP_DEALLOC_XRCD            = 0x80f,
    MLX_CMD_OP_CREATE_SRQ              = 0x700,
    MLX_CMD_OP_DESTROY_SRQ             = 0x701,
    /* A basic SRQ on firmware with ISSI set is an RMP, not a CREATE_SRQ object:
     * mlx5 dispatches IB_SRQT_BASIC to create_rmp_cmd whenever issi is non-zero.
     * Its receive queue is a linked list, so it does not share the QP's cyclic
     * RQ machinery. MODIFY_RMP arms the limit watermark; QUERY_RMP is what
     * proves the context layout before anything is built on it. */
    MLX_CMD_OP_CREATE_RMP              = 0x90c,
    MLX_CMD_OP_MODIFY_RMP              = 0x90d,
    MLX_CMD_OP_DESTROY_RMP             = 0x90e,
    MLX_CMD_OP_QUERY_RMP               = 0x90f,
    MLX_CMD_OP_ALLOC_TRANSPORT_DOMAIN  = 0x816,
    MLX_CMD_OP_DEALLOC_TRANSPORT_DOMAIN = 0x817,
    MLX_CMD_OP_CREATE_TIR              = 0x900,
    MLX_CMD_OP_DESTROY_TIR             = 0x902,
    MLX_CMD_OP_CREATE_SQ               = 0x904,
    MLX_CMD_OP_MODIFY_SQ               = 0x905,
    MLX_CMD_OP_DESTROY_SQ              = 0x906,
    MLX_CMD_OP_CREATE_RQ               = 0x908,
    MLX_CMD_OP_MODIFY_RQ               = 0x909,
    MLX_CMD_OP_DESTROY_RQ              = 0x90a,
    MLX_CMD_OP_CREATE_TIS              = 0x912,
    MLX_CMD_OP_DESTROY_TIS             = 0x914,
    MLX_CMD_OP_CREATE_RQT              = 0x916,
    MLX_CMD_OP_DESTROY_RQT             = 0x918,
    MLX_CMD_OP_SET_FLOW_TABLE_ROOT      = 0x92f,
    MLX_CMD_OP_CREATE_FLOW_TABLE        = 0x930,
    MLX_CMD_OP_DESTROY_FLOW_TABLE       = 0x931,
    MLX_CMD_OP_CREATE_FLOW_GROUP        = 0x933,
    MLX_CMD_OP_DESTROY_FLOW_GROUP       = 0x934,
    MLX_CMD_OP_SET_FLOW_TABLE_ENTRY     = 0x936,
    MLX_CMD_OP_DELETE_FLOW_TABLE_ENTRY  = 0x938,
};

/* RoCE versions (See device.h:402) */
enum {
    MLX_ROCE_VERSION_1 = 0,      /* RoCE v1: EtherType 0x8915 */
    MLX_ROCE_VERSION_2 = 2,      /* RoCE v2: UDP 4791 */
};

/* RoCE v2 ports (See drivers/infiniband/core/lag.c:39) */
#define MLX_ROCE_V2_UDP_DPORT    4791
#define MLX_ROCE_V2_CNP_DPORT    4792   /* CNP = dport + 1 */

/*
 * EQ event types (See device.h:354)
 */
enum {
    MLX_EVENT_TYPE_COMPLETION     = 0x00,
    MLX_EVENT_TYPE_PATH_MIG       = 0x01,
    MLX_EVENT_TYPE_COMM_EST       = 0x02,
    MLX_EVENT_TYPE_SQ_DRAINED     = 0x03,
    MLX_EVENT_TYPE_WQ_CATAS_ERROR = 0x05,
    MLX_EVENT_TYPE_PATH_MIG_FAILED = 0x07,
    MLX_EVENT_TYPE_CMD            = 0x0a,   /* command completion */
    MLX_EVENT_TYPE_PAGE_REQUEST   = 0x0b,   /* firmware requests pages */
    MLX_EVENT_TYPE_WQ_INVAL_REQ_ERROR = 0x10,
    MLX_EVENT_TYPE_WQ_ACCESS_ERROR = 0x11,
    MLX_EVENT_TYPE_SRQ_LAST_WQE   = 0x13,
    MLX_EVENT_TYPE_SRQ_RQ_LIMIT   = 0x14,
    MLX_EVENT_TYPE_NIC_VPORT_CHANGE = 0x0d,
    /* port/device-level events (See Linux device.h:354 mlx5_event) */
    MLX_EVENT_TYPE_DEVICE_FATAL      = 0x08,
    MLX_EVENT_TYPE_PORT_STATE_CHANGE = 0x09,
    /* Values from mlx5's own enum mlx5_event (device.h). Decoding these instead
     * of dropping them is the difference between a log line naming an unplugged
     * transceiver and silence. */
    MLX_EVENT_TYPE_CQ_ERROR          = 0x04,
    MLX_EVENT_TYPE_SRQ_CATAS_ERROR   = 0x12,
    MLX_EVENT_TYPE_PORT_MODULE_EVENT = 0x16,
    MLX_EVENT_TYPE_TEMP_WARN_EVENT   = 0x17,
};

/* Transport type st field (QPC) — mlx5_ifc.h: MLX5_QPC_ST_* */
enum {
    /* Bit offsets inside the QP context, and the optional-parameter bit that
     * makes firmware read the queue key. q_key sits immediately after the
     * doorbell address and immediately before rq_type, which this driver
     * already writes at 0x565 — a useful cross-check on the layout. The send
     * PSN offset is the one mlxEncodeRtr2RtsQpc already uses. */
    /* Global routing header carried ahead of every datagram payload. */
    MLX_GRH_BYTES             = 40,
    MLX_QPC_QKEY_BIT_OFFSET   = 0x540,
    MLX_QPC_SQ_PSN_BIT_OFFSET = 0x3c8,
    /* Scatter-to-CQE QPC fields (mlx5_ifc.h mlx5_ifc_qpc_bits) and the values
     * the kernel writes (drivers/infiniband/hw/mlx5/mlx5_ib.h). */
    MLX_QPC_CS_REQ_BIT_OFFSET = 0x630,
    MLX_QPC_CS_RES_BIT_OFFSET = 0x638,
    MLX_REQ_SCAT_DATA32_CQE   = 0x11,
    MLX_REQ_SCAT_DATA64_CQE   = 0x22,
    MLX_RES_SCAT_DATA32_CQE   = 0x1,
    MLX_RES_SCAT_DATA64_CQE   = 0x2,
    MLX_QP_OPTPAR_Q_KEY       = 1u << 5,
    MLX_QP_OPTPAR_PKEY_INDEX  = 1u << 4,
    MLX_QP_OPTPAR_PRI_PORT    = 1u << 16,

    MLX_QP_ST_RC   = 0x0,
    MLX_QP_ST_UC   = 0x1,
    MLX_QP_ST_UD   = 0x2,
    MLX_QP_ST_XRC  = 0x3,
};

/* QP states (See qp.c:858 to_mlx5_state) */
enum {
    MLX_QP_STATE_RST   = 0,
    MLX_QP_STATE_INIT  = 1,
    MLX_QP_STATE_RTR   = 2,
    MLX_QP_STATE_RTS   = 3,
    MLX_QP_STATE_SQER  = 4,
    MLX_QP_STATE_SQD   = 5,
    MLX_QP_STATE_ERR   = 6,
};

#endif /* MLX_REGS_HPP */
