#include "ps2cell/cdvd.h"
#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"
#include "sce/libcdvd.h"
#include "sce/libscf.h"

#include <ctype.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

/* ISO9660 Primary Volume Descriptor sits at LSN 16 */
#define ISO_PVD_LSN 16u

/* Use unbuffered POSIX fd (open/lseek/read) rather than stdio FILE* because
 * PSL1GHT's newlib struct __sFILE declares 32-bit `int _offset`, silently
 * corrupting fseeko()/fread() past 2 GB (0x80000000) on PS2 DVD ISOs! */
static int      g_iso_fd = -1;
static uint64_t g_iso_pos = 0ULL;
static uint32_t g_root_lsn = 0;
static uint32_t g_root_size = 0;
static int      g_cd_err = 0;

static int64_t iso_read_at(uint64_t ofs, void *buf, size_t len) {
    if (g_iso_fd < 0 || !buf) {
        return -1;
    }
    if (len == 0) {
        return 0;
    }
    if (g_iso_pos != ofs) {
        off_t res = lseek(g_iso_fd, (off_t)ofs, SEEK_SET);
        if (res < 0 || (uint64_t)res != ofs) {
            g_iso_pos = UINT64_MAX;
            return -1;
        }
        g_iso_pos = ofs;
    }
    uint8_t *dst = (uint8_t *)buf;
    size_t total = 0;
    while (total < len) {
        ssize_t n = read(g_iso_fd, dst + total, len - total);
        if (n <= 0) {
            break;
        }
        total += (size_t)n;
        g_iso_pos += (uint64_t)n;
    }
    return (int64_t)total;
}

static int seg_ieq(const char *iso_name, size_t iso_len, const char *seg, size_t seg_len) {
    /* Strip ISO9660 ";1" version suffix from iso_name for comparison */
    size_t eff_iso = iso_len;
    for (size_t i = 0; i < iso_len; ++i) {
        if (iso_name[i] == ';') {
            eff_iso = i;
            break;
        }
    }
    /* Strip optional ";1" from caller's segment too */
    size_t eff_seg = seg_len;
    for (size_t i = 0; i < seg_len; ++i) {
        if (seg[i] == ';') {
            eff_seg = i;
            break;
        }
    }
    if (eff_iso != eff_seg) {
        return 0;
    }
    for (size_t i = 0; i < eff_iso; ++i) {
        if (toupper((unsigned char)iso_name[i]) != toupper((unsigned char)seg[i])) {
            return 0;
        }
    }
    return 1;
}

int ps2cell_cdvd_mount_iso(const char *iso_path) {
    ps2cell_cdvd_unmount();
    if (!iso_path) {
        return -1;
    }
    int fd = open(iso_path, O_RDONLY);
    if (fd < 0) {
        return -1;
    }
    g_iso_fd  = fd;
    g_iso_pos = 0ULL;
    uint8_t pvd[PS2_CDVD_SECTOR_SIZE];
    if (iso_read_at((uint64_t)ISO_PVD_LSN * PS2_CDVD_SECTOR_SIZE, pvd, sizeof(pvd)) != (int64_t)sizeof(pvd)) {
        close(fd);
        g_iso_fd = -1;
        return -1;
    }
    if (pvd[0] != 1 || memcmp(&pvd[1], "CD001", 5) != 0) {
        close(fd);
        g_iso_fd = -1;
        return -1;
    }
    /* Root directory record begins at PVD offset 156 */
    const uint8_t *root_rec = &pvd[156];
    g_root_lsn  = ps2_rd_le32(&root_rec[2]);
    g_root_size = ps2_rd_le32(&root_rec[10]);
    g_cd_err    = 0;
    return 0;
}

void ps2cell_cdvd_unmount(void) {
    if (g_iso_fd >= 0) {
        close(g_iso_fd);
        g_iso_fd = -1;
    }
    g_iso_pos = 0ULL;
    g_root_lsn = 0;
    g_root_size = 0;
}

static int find_in_dir(uint32_t dir_lsn, uint32_t dir_size,
                       const char *seg, size_t seg_len,
                       uint32_t *out_lsn, uint32_t *out_size, int *out_is_dir) {
    if (g_iso_fd < 0 || dir_size == 0 || dir_size > (16u * 1024u * 1024u)) {
        return -1;
    }
    uint8_t *buf = (uint8_t *)malloc(dir_size);
    if (!buf) {
        return -1;
    }
    if (iso_read_at((uint64_t)dir_lsn * PS2_CDVD_SECTOR_SIZE, buf, dir_size) != (int64_t)dir_size) {
        free(buf);
        return -1;
    }

    uint32_t pos = 0;
    int found = 0;
    while (pos < dir_size) {
        uint8_t rec_len = buf[pos];
        if (rec_len == 0) {
            /* Zero byte pads to next 2048-byte sector boundary */
            uint32_t next_sec = (pos / PS2_CDVD_SECTOR_SIZE + 1u) * PS2_CDVD_SECTOR_SIZE;
            pos = next_sec;
            continue;
        }
        if (pos + rec_len > dir_size || rec_len < 33) {
            break;
        }
        uint8_t name_len = buf[pos + 32];
        if (33u + name_len <= rec_len) {
            const char *rec_name = (const char *)&buf[pos + 33];
            if (!(name_len == 1 && (rec_name[0] == 0 || rec_name[0] == 1))) {
                if (seg_ieq(rec_name, name_len, seg, seg_len)) {
                    *out_lsn = ps2_rd_le32(&buf[pos + 2]);
                    *out_size = ps2_rd_le32(&buf[pos + 10]);
                    *out_is_dir = (buf[pos + 25] & 0x02u) ? 1 : 0;
                    found = 1;
                    break;
                }
            }
        }
        pos += rec_len;
    }

    free(buf);
    return found;
}

int ps2cell_cdvd_search_file(ps2cell_cd_file_t *out, const char *ps2_path) {
    if (g_iso_fd < 0 || !out || !ps2_path) {
        return -1;
    }
    /* Strip optional "cdrom0:" prefix */
    const char *p = ps2_path;
    const char *colon = strchr(p, ':');
    if (colon) {
        p = colon + 1;
    }
    while (*p == '/' || *p == '\\') {
        ++p;
    }
    if (*p == '\0') {
        return 0;
    }

    uint32_t cur_lsn = g_root_lsn;
    uint32_t cur_size = g_root_size;
    int is_dir = 1;

    while (*p) {
        const char *start = p;
        while (*p && *p != '/' && *p != '\\') {
            ++p;
        }
        size_t len = (size_t)(p - start);
        while (*p == '/' || *p == '\\') {
            ++p;
        }
        if (len == 0) {
            continue;
        }
        uint32_t next_lsn = 0, next_size = 0;
        int next_is_dir = 0;
        int r = find_in_dir(cur_lsn, cur_size, start, len, &next_lsn, &next_size, &next_is_dir);
        if (r <= 0) {
            return r;
        }
        cur_lsn = next_lsn;
        cur_size = next_size;
        is_dir = next_is_dir;
        if (*p && !is_dir) {
            return 0;
        }
        if (!*p) {
            memset(out, 0, sizeof(*out));
            out->lsn = cur_lsn;
            out->size = cur_size;
            size_t copy_n = len < sizeof(out->name) - 1 ? len : sizeof(out->name) - 1;
            memcpy(out->name, start, copy_n);
            out->name[copy_n] = '\0';
            return 1;
        }
    }
    return 0;
}

int ps2cell_cdvd_read_sectors(uint32_t lsn, uint32_t sectors, void *buf) {
    if (g_iso_fd < 0 || !buf) {
        return -1;
    }
    if (sectors == 0) {
        return 0;
    }
    uint64_t ofs = (uint64_t)lsn * PS2_CDVD_SECTOR_SIZE;
    size_t bytes = (size_t)sectors * PS2_CDVD_SECTOR_SIZE;
    int64_t got = iso_read_at(ofs, buf, bytes);
    if (got < 0) {
        return -1;
    }
    return (int)((uint64_t)got / PS2_CDVD_SECTOR_SIZE);
}

int64_t ps2cell_cdvd_read_file_range(const ps2cell_cd_file_t *f,
                                     uint64_t offset, void *buf, size_t len) {
    if (g_iso_fd < 0 || !f || !buf) {
        return -1;
    }
    if (offset >= f->size) {
        return 0;
    }
    if (offset + len > f->size) {
        len = (size_t)(f->size - offset);
    }
    uint64_t ofs = (uint64_t)f->lsn * PS2_CDVD_SECTOR_SIZE + offset;
    return iso_read_at(ofs, buf, len);
}

/* ---------------- Tier 1 SCE libcdvd API ---------------- */

int sceCdInit(int init_mode) {
    (void)init_mode;
    return 1;
}

int sceCdMmode(int media) {
    (void)media;
    return 1;
}

int sceCdDiskReady(int mode) {
    (void)mode;
    return (g_iso_fd >= 0) ? SCECdComplete : SCECdNotReady;
}

int sceCdGetDiskType(void) {
    return (g_iso_fd >= 0) ? SCECdPS2DVD : SCECdNODISC;
}

int sceCdStatus(void) {
    return (g_iso_fd >= 0) ? SCECdStatPause : SCECdStatStop;
}

int sceCdTrayReq(int param, uint32_t *traychk) {
    (void)param;
    if (traychk) *traychk = 0u;
    return 1;
}

static uint8_t to_bcd(int v) {
    return (uint8_t)(((v / 10) << 4) | (v % 10));
}

int sceCdReadClock(sceCdCLOCK *rtc) {
    if (!rtc) return 0;
    time_t now = time(NULL);
    struct tm t;
    localtime_r(&now, &t);
    rtc->stat   = 0;
    rtc->second = to_bcd(t.tm_sec);
    rtc->minute = to_bcd(t.tm_min);
    rtc->hour   = to_bcd(t.tm_hour);
    rtc->pad    = 0;
    rtc->day    = to_bcd(t.tm_mday);
    rtc->month  = to_bcd(t.tm_mon + 1);
    rtc->year   = to_bcd(t.tm_year % 100);
    return 1;
}

void sceScfGetLocalTimefromRTC(sceCdCLOCK *rtc) {
    (void)rtc; /* Already populated in local time by sceCdReadClock */
}

int sceCdSearchFile(sceCdlFILE *fp, const char *name) {
    if (!fp || !name) {
        return 0;
    }
    ps2cell_cd_file_t tmp;
    int r = ps2cell_cdvd_search_file(&tmp, name);
    if (r != 1) {
        return 0;
    }
    memset(fp, 0, sizeof(*fp));
    fp->lsn = tmp.lsn;
    fp->size = tmp.size;
    snprintf(fp->name, sizeof(fp->name), "%.*s", (int)(sizeof(fp->name) - 1), tmp.name);
    return 1;
}

int sceCdRead(uint32_t lsn, uint32_t sectors, void *buf, sceCdRMode *mode) {
    (void)mode;
    int got = ps2cell_cdvd_read_sectors(lsn, sectors, buf);
    if (got < 0) {
        g_cd_err = -1;
        return 0;
    }
    g_cd_err = 0;
    return 1;
}

int sceCdReadIOPm(uint32_t lsn, uint32_t sectors, void *buf, sceCdRMode *mode) {
    return sceCdRead(lsn, sectors, buf, mode);
}

int sceCdSync(int mode) {
    (void)mode;
    return 0;
}

int sceCdGetError(void) {
    return g_cd_err;
}
