#ifndef PS2CELL_GFX_PIPELINE_H
#define PS2CELL_GFX_PIPELINE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * libps2cell Tier 1 Clean-Room PS2 Graphics Pipeline
 *   EE DMAC (Ch1 VIF1 / Ch2 GIF) -> VIF1 Unpacker -> Binary VU1 Executor
 *   -> GIF Tag Parser -> GS Context Shadow & 4 MB VRAM -> RSX Backend
 *
 * 100% game-agnostic and clean-room from public PS2 hardware specifications.
 * Compiles identically on Host Big-Endian PPC64 (QEMU verification) and PS3.
 * ============================================================================ */

#define PS2_VU1_CODE_BYTES   (16u * 1024u)
#define PS2_VU1_DATA_BYTES   (16u * 1024u)
#define PS2_VU1_CODE_INSNS   (PS2_VU1_CODE_BYTES / 8u)  /* 2,048 dual-instructions */
#define PS2_VU1_DATA_QWORDS  (PS2_VU1_DATA_BYTES / 16u) /* 1,024 quadwords */

/* Forward declarations */
typedef struct ps2_vu1  ps2_vu1_t;
typedef struct ps2_vif1 ps2_vif1_t;
typedef struct ps2_gs   ps2_gs_t;

/* Callback invoked when VU1 executes XGKICK (address in VU1 data quadwords). */
typedef void (*ps2_xgkick_fn)(ps2_vu1_t *vu, uint32_t qword_addr, void *user);

/* Generic clean-room AOT-lifted VU1 microprogram function (keyed by 64-bit code hash). */
typedef int (*ps2_vu1_aot_fn)(ps2_vu1_t *vu, uint16_t start_pc, uint32_t max_cycles);

/* Normalized vertex emitted by GIF/GS primitive assembly to RSX or host test sink. */
typedef struct ps2_gs_vertex {
    float   x, y, z;         /* Screen-space coordinates (12.4 decoded to float) */
    float   s, t, q;         /* Perspective STQ or normalized UV */
    uint8_t r, g, b, a;      /* Raw PS2 GS 0..255 (0x80 == 1.0 modulation!) */
    uint8_t fog;
    uint8_t prim_type;       /* GS PRIM[2:0] (0=Point..6=Sprite) */
    uint8_t ctxt;            /* GS context 0 or 1 */
    uint8_t flags;           /* bit 0 = FST (UV mode), bit 1 = TME, bit 2 = ABE, bit 3 = IIP */
} ps2_gs_vertex_t;

typedef void (*ps2_gs_draw_cb)(const ps2_gs_t *gs, const ps2_gs_vertex_t *verts,
                               uint32_t count, uint8_t prim_type, void *user);

/* Pre-decoded 16-byte VU1 dual-instruction cache entry (32 KB fits in Cell PPU L1 D-cache!) */
typedef struct ps2_vu1_dec {
    uint8_t  up_op;
    uint8_t  up_dest;
    uint8_t  up_fd;
    uint8_t  up_fs;
    uint8_t  up_ft;
    uint8_t  up_bc;
    uint8_t  flags;   /* bit0=I, bit1=E|T, bit2=WAITQ_PRE, bit3=UP_MAC */
    uint8_t  lo_op;
    uint8_t  lo_dest;
    uint8_t  lo_fs;
    uint8_t  lo_ft;
    uint8_t  lo_id;
    int32_t  lo_imm;
} ps2_vu1_dec_t;

typedef union ps2_vu1_qword {
    float    f[4];
    uint32_t u[4];
    int32_t  s[4];
} ps2_vu1_qword_t;

/* ---------------- Binary PS2 VU1 Machine State ---------------- */
struct ps2_vu1 {
    /* 16 KB VU1 Code Memory (2,048 little-endian 64-bit upper|lower pairs) */
    uint64_t code[PS2_VU1_CODE_INSNS] __attribute__((aligned(16)));
#if !defined(PS2_VU1_SPU_AOT_ONLY)
    /* 32 KB Pre-decoded VU1 instruction cache (populated on MPG / MMIO code upload) */
    ps2_vu1_dec_t dec[PS2_VU1_CODE_INSNS] __attribute__((aligned(16)));
#endif
    /* 16 KB VU1 Data Memory (1,024 128-bit quadwords, host-endian floats/u32s) */
    ps2_vu1_qword_t data[PS2_VU1_DATA_QWORDS] __attribute__((aligned(16)));

    /* 32 x 128-bit vector float registers (VF00 = {0,0,0,1} immutable) */
    ps2_vu1_qword_t vf[32] __attribute__((aligned(16)));

    float    acc[4] __attribute__((aligned(16)));
    uint16_t vi[16];     /* 16 x 16-bit integer registers (VI00 = 0 immutable) */

    float    q;          /* DIV/SQRT/RSQRT quotient register */
    float    q_pending;  /* In-flight DIV/SQRT/RSQRT result (6-cycle / 12-cycle latency) */
    uint32_t q_delay;    /* Remaining cycles until q_pending commits to q (0 = idle) */
    float    p;          /* EFU result register */
    uint32_t i_reg;      /* 32-bit immediate (I-bit) */
    uint32_t r_reg;      /* LFSR random register (bits 22:0 mutable, 31:23 = 0x3F800000) */

    uint16_t mac_flags;
    uint16_t status_flags;
    uint32_t clip_flags;

    uint16_t pc;         /* Current PC in 8-byte instruction units (0..2047) */
    uint16_t top;        /* Double-buffer XTOP register (set by VIF1 MSCAL/MSCNT) */
    uint16_t itop;       /* XITOP register (set by VIF1 ITOP) */
    uint8_t  code_dirty; /* Set if raw vu->code[] was modified via MMIO outside load_code */
    uint8_t  has_fs_read;/* Nonzero if loaded VU1 microcode reads status_flags (FSEQ/FSAND/FSOR) */
    uint8_t  aot_checked;/* Nonzero if code_hash / aot_fn is synced with current code[] */
    uint64_t code_hash;  /* 64-bit FNV-1a hash of active 16 KB VU1 microcode */
    ps2_vu1_aot_fn aot_fn;

    uint64_t insns_executed;
    uint32_t xgkicks_issued;

    ps2_xgkick_fn xgkick_cb;
    void         *xgkick_user;
};

/* ---------------- VIF1 Command & Unpack Engine ---------------- */
struct ps2_vif1 {
    uint8_t  cl;         /* CYCLE.CL (cycle length) */
    uint8_t  wl;         /* CYCLE.WL (write length) */
    uint8_t  mode;       /* STMOD: 0=Normal, 1=Offset(+ROW), 2=Diff(+ROW, update ROW) */
    uint8_t  mark_seen;
    uint8_t  dbf;        /* Double-buffer flag (cleared on OFFSET, toggled on MSCAL/MSCNT) */

    uint16_t base;       /* Double-buffer base (qwords) */
    uint16_t offset;     /* Double-buffer offset (qwords) */
    uint16_t tops;       /* Next buffer top */
    uint16_t top;        /* Active buffer top (swapped on MSCAL/MSCNT) */
    uint16_t itops;
    uint16_t itop;

    uint32_t mask;       /* STMASK 32-bit write mask (2 bits per cycle/field) */
    uint32_t row[4];     /* STROW R0..R3 */
    uint32_t col[4];     /* STCOL C0..C3 */
    uint32_t mark;       /* MARK register */

    uint32_t unpacks_executed;
    uint32_t direct_qwords;
    uint32_t mpg_insns;

    /* Stateful streaming across TTE and split DMA tags */
    uint8_t  stream_mode;      /* 0=idle, 1=DIRECT, 2=MPG, 3=UNPACK, 4=STMASK, 5=STROW, 6=STCOL */
    uint32_t stream_rem_words;
    uint32_t stream_code;
    uint32_t stream_pos;
    uint32_t stream_buf[2048]; /* Holds up to max single UNPACK (1024 words) or partial DIRECT/MPG */

    ps2_vu1_t *vu1;
    ps2_gs_t  *gs;
};

/* ---------------- GIF Parser & GS Virtual State ---------------- */
/* MUST be a multiple of 6 (divisible by 1, 2, 3, and 6) so flushing a full batch
 * NEVER splits a LINE (2), TRIANGLE (3), or SPRITE (6) primitive mid-primitive! */
#define PS2_GS_BATCH_MAX_VERTS 1536u
#define PS2_GS_LAZY_RING_SIZE  (8u * 1024u * 1024u)
#define PS2_GS_LAZY_MAX_SLOTS  1024u
#define PS2_GS_KNOWN_HASH_SETS 2048u

typedef struct ps2_gs_lazy_slot {
    uint32_t ring_ofs;
    uint32_t byte_len;
    uint32_t bytes_written;
    uint32_t dbp;          /* 64-word block address (BITBLTBUF.DBP) */
    uint32_t dbw;
    uint32_t dpsm;
    uint32_t rrw;
    uint32_t rrh;
    uint32_t page_start;
    uint32_t page_gen;     /* gs->vram_page_gen[page_start] at TRXDIR */
    uint32_t page_end_ofs; /* number of covered pages */
    uint32_t stride_p;     /* page stride per vertical page row */
    uint32_t px_count;     /* horizontal pages covered */
    uint32_t py_count;     /* vertical pages covered */
    uint64_t linear_hash;  /* 64-bit hash of raw linear upload pixels */
    const uint8_t *ext_rev_src; /* Non-NULL when zero-copy hash hit skipped lazy_ring copy */
    uint8_t  valid;
    uint8_t  materialized;
    uint8_t  reversed;     /* 1 = bytes are byte-reversed (from REV_MEM); reverse lazily on miss */
    uint8_t  skipped_copy; /* 1 = pixels were not copied into lazy_ring (already cached in RSX) */
} ps2_gs_lazy_slot_t;

struct ps2_gs {
    uint8_t *vram;       /* 4 MB Virtual GS VRAM (128-byte aligned, heap < 4 GiB) */
    bool     owns_vram;

    /* Optional 8 MB Lazy Linear-Hash TRXDIR Staging Ring (eliminates 5-6 ms/f of
     * redundant GS VRAM swizzling + hashing on repeated PSMT8/PSMT4 texture uploads!) */
    uint8_t           *lazy_ring;
    uint32_t           lazy_cursor;
    uint32_t           lazy_next_slot;
    int32_t            trx_lazy_slot;
    ps2_gs_lazy_slot_t lazy_slots[PS2_GS_LAZY_MAX_SLOTS];
    int16_t            lazy_page_owner[512];
    /* 2-way x 2048-set (32 KB L2-hot) table of pixel hashes already cached in RSX Main Memory:
     * lets ps2_gs_feed_gif_rev_ram() hash read-only in EE RAM and skip 2-4 MB/f cold ring copies! */
    uint64_t           known_pixel_hashes[PS2_GS_KNOWN_HASH_SETS][2];
    uint8_t            known_pixel_rr[PS2_GS_KNOWN_HASH_SETS];

    /* Active GS drawing state (Context 0 & 1) */
    uint64_t prim;
    uint64_t rgbaq;
    uint64_t st;
    uint64_t uv;
    uint8_t  fog;
    uint8_t  prmodecont;
    uint64_t prmode;

    uint64_t tex0[2];
    uint64_t tex1[2];
    uint64_t clamp[2];
    uint64_t alpha[2];
    uint64_t test[2];
    uint64_t zbuf[2];
    uint64_t frame[2];
    uint64_t scissor[2];
    uint64_t xyoffset[2];
    uint64_t fba[2];

    uint64_t pabe;
    uint64_t colclamp;
    uint64_t dthe;
    uint64_t scanmsk;
    uint64_t fogcol;

    /* Local/Host VRAM transfer state (BITBLTBUF/TRXPOS/TRXREG/TRXDIR) */
    uint64_t bitbltbuf;
    uint64_t trxpos;
    uint64_t trxreg;
    uint32_t trx_active;
    uint32_t trx_x;
    uint32_t trx_y;

    /* Stateful GIFtag parser state across split DIRECT/PATH3 DMA tags */
    uint8_t  gif_active;
    uint8_t  gif_flg;
    uint8_t  gif_eop;
    uint8_t  gif_nreg;
    uint8_t  gif_reg_idx;
    uint32_t gif_loop_rem;
    uint64_t gif_regs;

    /* Primitive vertex assembly queue (last 3 vertices for strip/fan/sprite) */
    ps2_gs_vertex_t vq[3] __attribute__((aligned(16)));
    uint32_t        vq_count;

    /* Output vertex batch */
    ps2_gs_vertex_t batch[PS2_GS_BATCH_MAX_VERTS] __attribute__((aligned(16)));
    uint32_t        batch_count;
    uint8_t         batch_prim;

    uint64_t giftags_parsed;
    uint64_t verts_kicked;
    uint64_t prims_drawn;
    uint64_t vram_bytes_uploaded;
    uint32_t vram_page_gen[512]; /* Per-page (8 KB) generation counter bumped on TRXDIR upload */
    uint32_t disp_fbp;           /* Active GS DISPFB2 FBP (page index 0..511) for direct-VRAM blits */

    ps2_gs_draw_cb draw_cb;
    void          *draw_user;
};

/* ---------------- Lifecycle & Execution APIs ---------------- */

/* VU1 */
void     ps2_vu1_init(ps2_vu1_t *vu, ps2_xgkick_fn xgkick_cb, void *user);
void     ps2_vu1_load_code(ps2_vu1_t *vu, uint32_t addr_insns, const void *le_bytes, uint32_t insn_count);
uint64_t ps2_vu1_hash_code(const uint64_t code[PS2_VU1_CODE_INSNS]);
int      ps2_vu1_register_aot(uint64_t code_hash, ps2_vu1_aot_fn fn);
int      ps2_vu1_run_interp(ps2_vu1_t *vu, uint16_t start_pc, uint32_t max_cycles);
int      ps2_vu1_run(ps2_vu1_t *vu, uint16_t start_pc, uint32_t max_cycles);
int      ps2_vu0_callms_fast(ps2_vu1_t *vu0, uint16_t start_pc, void *ctx_vf_raw,
                             float ctx_acc[4], uint32_t *out_rd_mask, uint32_t *out_wr_mask);

/* VIF1 & DMAC */
void ps2_vif1_init(ps2_vif1_t *vif, ps2_vu1_t *vu1, ps2_gs_t *gs);
int  ps2_vif1_feed(ps2_vif1_t *vif, const uint32_t *words_le, uint32_t word_count);
int  ps2_dmac_send_chain(int channel, const void *tag_ptr, bool tte);
int  ps2_dmac_send_normal(int channel, const void *data_ptr, uint32_t qwc);

/* Global active Tier 1 pipeline (bound automatically by ps2cell_gfx_init) */
int        ps2cell_gfx_init(void);
void       ps2cell_gfx_shutdown(void);
ps2_vif1_t *ps2cell_get_vif0(void);
ps2_vu1_t  *ps2cell_get_vu0(void);
ps2_vif1_t *ps2cell_get_vif1(void);
ps2_vu1_t  *ps2cell_get_vu1(void);
ps2_gs_t   *ps2cell_get_gs(void);

/* GIF & GS */
int  ps2_gs_init(ps2_gs_t *gs, ps2_gs_draw_cb cb, void *user);
void ps2_gs_shutdown(ps2_gs_t *gs);
int  ps2_gs_feed_gif(ps2_gs_t *gs, const void *qwords_le, uint32_t max_qwords);
/* Zero-reverse 1-pass fused copy+hash fast-path for single-chunk REV_MEM PATH3 IMAGE uploads.
 * Returns 1 if consumed directly from reversed EE RAM, 0 if caller should use standard path. */
int  ps2_gs_feed_gif_rev_ram(ps2_gs_t *gs, const uint8_t *rev_src, uint32_t bytes);
void ps2_gs_flush_batch(ps2_gs_t *gs);
void ps2_gs_submit_spu_verts(ps2_gs_t *gs, const ps2_gs_vertex_t *verts,
                             uint32_t count, uint8_t prim_type);
void ps2_gs_enable_lazy(ps2_gs_t *gs, bool enable);
const ps2_gs_lazy_slot_t *ps2_gs_lookup_lazy_tex(ps2_gs_t *gs, uint64_t tex0,
                                                 uint32_t tw, uint32_t th);
void ps2_gs_materialize_slot(ps2_gs_t *gs, const ps2_gs_lazy_slot_t *slot);
void ps2_gs_materialize_all_lazy(ps2_gs_t *gs);
void ps2_gs_note_cached_pixel_hash(ps2_gs_t *gs, uint64_t linear_hash);
void ps2_gs_clear_known_hashes(ps2_gs_t *gs);

/* Async SPE 1 VIF1 + SPU-AOT VU1 + SPU-SIMD XGKICK Offload Engine (no-op on host) */
int      ps2cell_vif_spu_init(const void *spu_elf_image);
void     ps2cell_vif_spu_shutdown(void);
int      ps2cell_vif_spu_active(void);
int      ps2cell_vif_spu_in_drain(void);
void     ps2cell_vif_spu_push_words(const void *le_words, uint32_t word_count);
void     ps2cell_vif_spu_push_rev_ref(uint32_t ee_off, uint32_t byte_len);
uint8_t *ps2cell_vif_spu_reserve_in(uint32_t bytes, uint32_t *out_contig);
void     ps2cell_vif_spu_commit_in(uint32_t bytes);
void     ps2cell_vif_spu_commit_in_deferred(uint32_t bytes);
void     ps2cell_vif_spu_push_rev_ref_deferred(uint32_t ee_off, uint32_t byte_len);
void     ps2cell_vif_spu_push_words_deferred(const void *le_words, uint32_t word_count);
void     ps2cell_vif_spu_flush_in(void);
void     ps2cell_vif_spu_drain_available(void);
void     ps2cell_vif_spu_sync(void);
void     ps2cell_vif_spu_sync_gs_state(const ps2_gs_t *gs);
uint32_t ps2cell_vif_spu_get_mark(void);
void     ps2cell_vif_spu_set_mark(uint32_t mark);
void     ps2cell_vif_spu_get_stats(uint64_t *vu1_insns, uint32_t *xgkicks, uint64_t *spu_busy_us);
void     ps2cell_vif_spu_get_prof_us(uint64_t *vu1_us, uint64_t *unp_us, uint64_t *xg_us, uint64_t *wait_us);

/* Exact PS2 GS VRAM Swizzle & CSM1 CLUT Texture Decoders */
uint32_t ps2_gs_addr_psmct32(uint32_t x, uint32_t y, uint32_t bp, uint32_t bw);
uint32_t ps2_gs_addr_psmt8(uint32_t x, uint32_t y, uint32_t bp, uint32_t bw);
uint32_t ps2_gs_addr_psmt4(uint32_t x, uint32_t y, uint32_t bp, uint32_t bw);

void ps2_gs_vram_write_psmct32(uint8_t *vram, uint32_t bp, uint32_t bw,
                               uint32_t x, uint32_t y, uint32_t rgba_le);
uint32_t ps2_gs_vram_read_psmct32(const uint8_t *vram, uint32_t bp, uint32_t bw,
                                  uint32_t x, uint32_t y);
void ps2_gs_vram_write_psmt8(uint8_t *vram, uint32_t bp, uint32_t bw,
                             uint32_t x, uint32_t y, uint8_t idx);
uint8_t ps2_gs_vram_read_psmt8(const uint8_t *vram, uint32_t bp, uint32_t bw,
                               uint32_t x, uint32_t y);
void ps2_gs_vram_write_psmt4(uint8_t *vram, uint32_t bp, uint32_t bw,
                             uint32_t x, uint32_t y, uint8_t idx4);
uint8_t ps2_gs_vram_read_psmt4(const uint8_t *vram, uint32_t bp, uint32_t bw,
                               uint32_t x, uint32_t y);

/* Decode a GS texture described by TEX0 register into linear RGBA8888 (out_rgba = w*h u32s). */
int ps2_gs_decode_tex0_rgba8(const uint8_t *vram, uint64_t tex0,
                             uint32_t *out_rgba, uint32_t max_pixels);
/* Fast direct PSMCT32 framebuffer unswizzler -> opaque 0xFFRRGGBB (RSX A8R8G8B8). */
void ps2_gs_decode_psmct32_rect_argb8(const uint8_t *vram, uint32_t bp_blk, uint32_t bw,
                                      uint32_t w, uint32_t h, uint32_t *out_argb);

/* PS3 Hardware RSX Tiled Display, ZCull & GS Draw Submission Manager (no-op on host) */
int  ps2cell_rsx_init(uint32_t width, uint32_t height);
void ps2cell_rsx_attach_gs(ps2_gs_t *gs);
void ps2cell_rsx_shutdown(void);
void ps2cell_rsx_begin_frame(uint32_t clear_argb);
void ps2cell_rsx_end_frame_and_flip(void);

#ifdef __cplusplus
}
#endif

#endif /* PS2CELL_GFX_PIPELINE_H */
