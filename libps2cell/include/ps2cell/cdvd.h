#ifndef PS2CELL_CDVD_H
#define PS2CELL_CDVD_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PS2_CDVD_SECTOR_SIZE 2048u

typedef struct ps2cell_cd_file {
    uint32_t lsn;
    uint32_t size;
    char     name[64];
} ps2cell_cd_file_t;

/* Mount a retail PS2 ISO9660 disc image (and/or optional HDD extracted directory). */
int  ps2cell_cdvd_mount_iso(const char *iso_path);
void ps2cell_cdvd_unmount(void);

/* Locate a file inside the mounted ISO9660 image.
 * Accepts PS2-style paths ("cdrom0:\\ART.RCF;1", "\\IRX\\RADSOUND.IRX;1", "/SLUS_206.24").
 * Returns 1 if found, 0 if not found, <0 on error. */
int  ps2cell_cdvd_search_file(ps2cell_cd_file_t *out, const char *ps2_path);

/* Read `sectors` 2048-byte sectors starting at `lsn` into `buf`. Returns sectors read or <0. */
int  ps2cell_cdvd_read_sectors(uint32_t lsn, uint32_t sectors, void *buf);

/* Byte-granular read relative to an ISO file's LSN (for streaming & RCF parsing). */
int64_t ps2cell_cdvd_read_file_range(const ps2cell_cd_file_t *f,
                                     uint64_t offset, void *buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* PS2CELL_CDVD_H */
