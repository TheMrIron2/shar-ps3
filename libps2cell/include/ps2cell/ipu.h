#ifndef PS2CELL_IPU_H
#define PS2CELL_IPU_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Clean-Room PlayStation 2 IPU (Image Processing Unit) MPEG-2 Intra-Frame
 * Hardware Decoder for libps2cell (PPU / SPE-ready).
 *
 * Implements the public Sony PS2 EE User's Manual §7 IPU register & command
 * interface (IPU_CMD 0x10002000, IPU_CTRL 0x10002010, IPU_BP 0x10002020,
 * IPU_TOP 0x10002030) and DMAC Ch3 (fromIPU) / Ch4 (toIPU) streaming:
 *   - BCLR (0): Bitstream FIFO clear & bit-offset skip
 *   - IDEC (1): MPEG-2 / MPEG-1 Intra Macroblock Decode -> 16x16 RGBA32
 *   - BDEC (2): Block Decode
 *   - VDEC (3): Variable-Length Code Decode (MBAI / MBtype)
 *   - FDEC (4): Fixed-Length Bit Advance & 32-bit peek
 *   - SETIQ (5): Load 64-byte Intra / Non-Intra Quantizer Matrix
 *   - SETVQ (6): Load 16-color VQ CLUT
 *   - CSC   (7): YCbCr 4:2:0 -> RGB32/RGB16 Color Space Conversion
 *
 * Authored strictly from public ISO/IEC 13818-2 and PS2 EE hardware specs. */

void     ps2cell_ipu_reset(void);
void     ps2cell_ipu_shutdown(void);

/* Attach DMAC Ch4 (toIPU) source transfer in guest EE RAM (reversed or linear via callback). */
typedef void (*ps2_ipu_mem_rd_fn)(void *user, uint32_t ee_addr, uint8_t *dst, uint32_t len);
typedef void (*ps2_ipu_mem_wr_fn)(void *user, uint32_t ee_addr, const uint8_t *src, uint32_t len);
typedef void (*ps2_ipu_dma_done_fn)(void *user, int ch, uint32_t final_madr);

void ps2cell_ipu_bind_bus(ps2_ipu_mem_rd_fn rd_fn, ps2_ipu_mem_wr_fn wr_fn,
                          ps2_ipu_dma_done_fn done_fn, void *user);

/* Kick or abort DMAC Ch4 (toIPU) and Ch3 (fromIPU) transfers. */
void ps2cell_ipu_kick_to_dma(uint32_t madr, uint32_t qwc);
void ps2cell_ipu_kick_from_dma(uint32_t madr, uint32_t qwc);
void ps2cell_ipu_stop_dma(int ch);

/* Query whether Ch3 / Ch4 DMA channels are still active (STR=1). */
bool ps2cell_ipu_to_dma_busy(void);
bool ps2cell_ipu_from_dma_busy(void);

/* Hardware MMIO register reads/writes (0x10002000..0x10002030). */
void     ps2cell_ipu_write_cmd(uint32_t cmd);
void     ps2cell_ipu_write_ctrl(uint32_t val);
uint64_t ps2cell_ipu_read_cmd(void);
uint32_t ps2cell_ipu_read_ctrl(void);
uint32_t ps2cell_ipu_read_bp(void);
uint64_t ps2cell_ipu_read_top(void);

/* Standalone direct frame decode helper (for host unit tests & tools):
 * Decodes one PS2 IPU IDEC frame (starting after 0x000001B0 + flags byte)
 * into 16x16 tiled RGBA32 macroblocks (1024 bytes/MB). Returns number of
 * macroblocks decoded, or < 0 on bitstream error. */
int ps2cell_ipu_decode_idec_frame(const uint8_t *bitstream, uint32_t bit_len,
                                  uint8_t flags_byte, uint8_t *out_rgba_mbs,
                                  uint32_t max_mbs, uint32_t *out_bytes_consumed);

#ifdef __cplusplus
}
#endif

#endif /* PS2CELL_IPU_H */
