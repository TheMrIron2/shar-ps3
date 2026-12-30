/* libps2cell Virtual PS2 Memory Card (Tier 1 libmc implementation).
 * Maps PS2 Memory Card port 0/slot 0 to a real HDD/host directory so unmodified
 * PS2 memory card drivers work transparently without physical PS2 cards. */

#include "ps2cell/ps2cell.h"
#include "sce/libmc.h"

#include <dirent.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define MAX_MC_HANDLES 16

static char  g_mc_root[256] = "build/mc0";
static char  g_mc_cwd[256]  = "";
static FILE *g_mc_fds[MAX_MC_HANDLES];
static int   g_last_cmd = 0;
static int   g_last_res = sceMcResSucceed;

/* Incremental GetDir enumeration cache (supports PS2 mode==0 start / mode!=0 continue) */
#define MAX_MC_DIR_CACHE 128
static sceMcTblGetDir g_mc_dir_cache[MAX_MC_DIR_CACHE];
static int            g_mc_dir_count  = 0;
static int            g_mc_dir_cursor = 0;

void ps2cell_mc_set_root(const char *root_dir) {
    if (root_dir && root_dir[0]) {
        snprintf(g_mc_root, sizeof(g_mc_root), "%s", root_dir);
    }
}

static void ensure_dir_exists(const char *path) {
    if (!path || !path[0]) return;
    char tmp[512];
    snprintf(tmp, sizeof(tmp), "%s", path);
    for (char *p = tmp + 1; *p; ++p) {
        if (*p == '/' || *p == '\\') {
            char saved = *p;
            *p = '\0';
            mkdir(tmp, 0777);
            *p = saved;
        }
    }
    mkdir(tmp, 0777);
}

static int mc_wildcard_match(const char *pat, const char *str) {
    while (*pat) {
        if (*pat == '*') {
            while (*pat == '*') ++pat;
            if (!*pat) return 1;
            while (*str) {
                if (mc_wildcard_match(pat, str)) return 1;
                ++str;
            }
            return 0;
        }
        if (!*str || (*pat != '?' && *pat != *str)) return 0;
        ++pat;
        ++str;
    }
    return *str == '\0';
}

static void build_mc_path(char *out, size_t out_sz, const char *name) {
    int is_abs = (name && (*name == '/' || *name == '\\'));
    while (name && (*name == '/' || *name == '\\')) {
        ++name;
    }
    if (!name || name[0] == '\0') {
        if (!is_abs && g_mc_cwd[0]) {
            snprintf(out, out_sz, "%.200s/%.120s", g_mc_root, g_mc_cwd);
        } else {
            snprintf(out, out_sz, "%s", g_mc_root);
        }
        return;
    }
    if (!is_abs && g_mc_cwd[0]) {
        snprintf(out, out_sz, "%.200s/%.120s/%.160s", g_mc_root, g_mc_cwd, name);
    } else {
        snprintf(out, out_sz, "%.200s/%.280s", g_mc_root, name);
    }
    for (char *p = out; *p; ++p) {
        if (*p == '\\') *p = '/';
    }
}

int sceMcInit(void) {
    ensure_dir_exists(g_mc_root);
    memset(g_mc_fds, 0, sizeof(g_mc_fds));
    g_mc_cwd[0] = '\0';
    g_mc_dir_count = 0;
    g_mc_dir_cursor = 0;
    g_last_cmd = 0;
    g_last_res = sceMcResSucceed;
    return 0;
}

int sceMcGetInfo(int port, int slot, int *type, int *free_clusters, int *format) {
    g_last_cmd = sceMcFuncNoCardInfo;
    if (port == 0 && slot == 0) {
        ensure_dir_exists(g_mc_root);
        if (type) *type = sceMcTypePS2;
        if (free_clusters) *free_clusters = 8000; /* ~8 MB virtual PS2 card */
        if (format) *format = 1;
        g_last_res = sceMcResSucceed;
    } else {
        if (type) *type = sceMcTypeNoCard;
        if (free_clusters) *free_clusters = 0;
        if (format) *format = 0;
        g_last_res = sceMcResNoEntry;
    }
    return 0;
}

int sceMcOpen(int port, int slot, const char *name, int mode) {
    g_last_cmd = sceMcFuncNoOpen;
    if (port != 0 || slot != 0 || !name) {
        g_last_res = sceMcResNoEntry;
        return 0;
    }
    int fd = -1;
    for (int i = 1; i < MAX_MC_HANDLES; ++i) {
        if (!g_mc_fds[i]) {
            fd = i;
            break;
        }
    }
    if (fd < 0) {
        g_last_res = sceMcResUpLimitHandle;
        return 0;
    }
    char path[512];
    build_mc_path(path, sizeof(path), name);
    const char *fmode = "rb";
    if ((mode & SCE_CREAT) || (mode & SCE_TRUNC)) {
        fmode = "w+b";
    } else if ((mode & SCE_RDWR) == SCE_RDWR) {
        fmode = "r+b";
    } else if (mode & SCE_WRONLY) {
        fmode = "r+b";
    }
    FILE *fp = fopen(path, fmode);
    if (!fp && (mode & (SCE_WRONLY | SCE_RDWR))) {
        fp = fopen(path, "w+b");
    }
    if (!fp) {
        g_last_res = sceMcResNoEntry;
        return 0;
    }
    g_mc_fds[fd] = fp;
    g_last_res = fd;
    return 0;
}

int sceMcClose(int fd) {
    g_last_cmd = sceMcFuncNoClose;
    if (fd <= 0 || fd >= MAX_MC_HANDLES || !g_mc_fds[fd]) {
        g_last_res = sceMcResNoEntry;
        return 0;
    }
    fclose(g_mc_fds[fd]);
    g_mc_fds[fd] = NULL;
    g_last_res = sceMcResSucceed;
    return 0;
}

int sceMcSeek(int fd, int offset, int origin) {
    g_last_cmd = sceMcFuncNoSeek;
    if (fd <= 0 || fd >= MAX_MC_HANDLES || !g_mc_fds[fd]) {
        g_last_res = sceMcResNoEntry;
        return 0;
    }
    if (fseek(g_mc_fds[fd], offset, origin) != 0) {
        g_last_res = sceMcResNoEntry;
        return 0;
    }
    g_last_res = (int)ftell(g_mc_fds[fd]);
    return 0;
}

int sceMcRead(int fd, void *buff, int size) {
    g_last_cmd = sceMcFuncNoRead;
    if (fd <= 0 || fd >= MAX_MC_HANDLES || !g_mc_fds[fd] || !buff || size < 0) {
        g_last_res = sceMcResNoEntry;
        return 0;
    }
    g_last_res = (int)fread(buff, 1, (size_t)size, g_mc_fds[fd]);
    return 0;
}

int sceMcWrite(int fd, const void *buff, int size) {
    g_last_cmd = sceMcFuncNoWrite;
    if (fd <= 0 || fd >= MAX_MC_HANDLES || !g_mc_fds[fd] || !buff || size < 0) {
        g_last_res = sceMcResNoEntry;
        return 0;
    }
    g_last_res = (int)fwrite(buff, 1, (size_t)size, g_mc_fds[fd]);
    return 0;
}

int sceMcFlush(int fd) {
    g_last_cmd = sceMcFuncNoFlush;
    if (fd > 0 && fd < MAX_MC_HANDLES && g_mc_fds[fd]) {
        fflush(g_mc_fds[fd]);
    }
    g_last_res = sceMcResSucceed;
    return 0;
}

int sceMcMkdir(int port, int slot, const char *name) {
    g_last_cmd = sceMcFuncNoMkdir;
    if (port != 0 || slot != 0 || !name) {
        g_last_res = sceMcResNoEntry;
        return 0;
    }
    ensure_dir_exists(g_mc_root);
    char path[512];
    build_mc_path(path, sizeof(path), name);
    int r = mkdir(path, 0777);
    g_last_res = (r == 0 || errno == EEXIST) ? sceMcResSucceed : sceMcResNoEntry;
    return 0;
}

int sceMcChdir(int port, int slot, const char *name, char *pwd) {
    g_last_cmd = sceMcFuncNoChdir;
    if (port != 0 || slot != 0 || !name) {
        g_last_res = sceMcResNoEntry;
        return 0;
    }
    if (strcmp(name, "/") == 0 || strcmp(name, "\\") == 0) {
        g_mc_cwd[0] = '\0';
    } else {
        const char *p = name;
        while (*p == '/' || *p == '\\') ++p;
        snprintf(g_mc_cwd, sizeof(g_mc_cwd), "%s", p);
    }
    if (pwd) {
        snprintf(pwd, 256, "/%s", g_mc_cwd);
    }
    g_last_res = sceMcResSucceed;
    return 0;
}

int sceMcGetDir(int port, int slot, const char *name, unsigned int mode,
                int maxent, sceMcTblGetDir *table) {
    g_last_cmd = sceMcFuncNoGetDir;
    if (port != 0 || slot != 0) {
        g_last_res = sceMcResNoEntry;
        return 0;
    }
    ensure_dir_exists(g_mc_root);

    if (mode == 0u) {
        g_mc_dir_count  = 0;
        g_mc_dir_cursor = 0;

        char clean[256];
        snprintf(clean, sizeof(clean), "%s", name ? name : "*");
        for (char *p = clean; *p; ++p) {
            if (*p == '\\') *p = '/';
        }
        const char *pattern = "*";
        char dir_part[256] = "";
        char *slash = strrchr(clean, '/');
        if (slash) {
            size_t dlen = (size_t)(slash - clean);
            if (dlen >= sizeof(dir_part)) dlen = sizeof(dir_part) - 1u;
            memcpy(dir_part, clean, dlen);
            dir_part[dlen] = '\0';
            pattern = (slash[1] != '\0') ? (slash + 1) : "*";
            if (dir_part[0] == '\0') {
                dir_part[0] = '/';
                dir_part[1] = '\0';
            }
        } else if (clean[0] != '\0') {
            pattern = clean;
        }

        char dirpath[512];
        build_mc_path(dirpath, sizeof(dirpath), dir_part);

        DIR *d = opendir(dirpath);
        if (d) {
            struct dirent *de;
            while (g_mc_dir_count < MAX_MC_DIR_CACHE && (de = readdir(d)) != NULL) {
                if (strcmp(de->d_name, ".") == 0 || strcmp(de->d_name, "..") == 0) continue;
                if (!mc_wildcard_match(pattern, de->d_name)) continue;
                sceMcTblGetDir *e = &g_mc_dir_cache[g_mc_dir_count];
                memset(e, 0, sizeof(*e));
                snprintf((char *)e->EntryName, sizeof(e->EntryName), "%.*s",
                         (int)(sizeof(e->EntryName) - 1), de->d_name);
                char full[800];
                snprintf(full, sizeof(full), "%.500s/%.255s", dirpath, de->d_name);
                struct stat st;
                if (stat(full, &st) == 0) {
                    e->FileSizeByte = (unsigned int)st.st_size;
                    e->AttrFile = S_ISDIR(st.st_mode) ? sceMcFileAttrSubdir : sceMcFileAttrFile;
                    e->AttrFile |= sceMcFileAttrReadable | sceMcFileAttrWriteable | 0x8000u;
                    e->_Create.Year = 2026u; e->_Create.Month = 12u; e->_Create.Day = 27u;
                    e->_Modify.Year = 2026u; e->_Modify.Month = 12u; e->_Modify.Day = 27u;
                }
                g_mc_dir_count++;
            }
            closedir(d);
        }
    }

    int rem = g_mc_dir_count - g_mc_dir_cursor;
    if (rem <= 0) {
        g_last_res = 0;
        return 0;
    }

    /* PS2 libmc convention: maxent < 0 returns total matching count (used for existence
     * checks with a 1-entry table buffer); maxent > 0 returns up to maxent entries. */
    if (maxent < 0) {
        if (table) {
            table[0] = g_mc_dir_cache[g_mc_dir_cursor];
        }
        g_mc_dir_cursor = g_mc_dir_count;
        g_last_res = rem;
        return 0;
    }
    if (maxent == 0) {
        g_last_res = 0;
        return 0;
    }

    int take = (rem < maxent) ? rem : maxent;
    if (table) {
        for (int i = 0; i < take; ++i) {
            table[i] = g_mc_dir_cache[g_mc_dir_cursor + i];
        }
    }
    g_mc_dir_cursor += take;
    g_last_res = take;
    return 0;
}

int sceMcRename(int port, int slot, const char *org, const char *new_name) {
    g_last_cmd = sceMcFuncNoRename;
    if (port != 0 || slot != 0 || !org || !org[0] || !new_name || !new_name[0]) {
        g_last_res = sceMcResNoEntry;
        return 0;
    }
    ensure_dir_exists(g_mc_root);
    char old_path[512];
    char new_path[512];
    build_mc_path(old_path, sizeof(old_path), org);
    if (strchr(new_name, '/') || strchr(new_name, '\\')) {
        build_mc_path(new_path, sizeof(new_path), new_name);
    } else {
        /* PS2 sceMcRename takes a bare basename in the same parent directory as org */
        snprintf(new_path, sizeof(new_path), "%s", old_path);
        char *slash = strrchr(new_path, '/');
        if (slash) {
            snprintf(slash + 1, sizeof(new_path) - (size_t)(slash + 1 - new_path), "%s", new_name);
        } else {
            snprintf(new_path, sizeof(new_path), "%s", new_name);
        }
    }
    /* Overwrite target if it exists (POSIX rename is atomic, remove first for safety on CellOS) */
    if (strcmp(old_path, new_path) != 0) {
        unlink(new_path);
    }
    int r = rename(old_path, new_path);
    g_last_res = (r == 0) ? sceMcResSucceed : sceMcResNoEntry;
    return 0;
}

int sceMcSetFileInfo(int port, int slot, const char *name, const char *info, unsigned int valid) {
    (void)port;(void)slot;(void)name;(void)info;(void)valid;
    g_last_cmd = sceMcFuncNoFileInfo;
    g_last_res = sceMcResSucceed;
    return 0;
}

int sceMcDelete(int port, int slot, const char *name) {
    g_last_cmd = sceMcFuncNoDelete;
    if (port != 0 || slot != 0 || !name) {
        g_last_res = sceMcResNoEntry;
        return 0;
    }
    char path[512];
    build_mc_path(path, sizeof(path), name);
    int r = unlink(path);
    if (r != 0) r = rmdir(path);
    g_last_res = (r == 0) ? sceMcResSucceed : sceMcResNoEntry;
    return 0;
}

int sceMcFormat(int port, int slot) {
    (void)port;(void)slot;
    g_last_cmd = sceMcFuncNoFormat;
    ensure_dir_exists(g_mc_root);
    g_last_res = sceMcResSucceed;
    return 0;
}

int sceMcUnformat(int port, int slot) {
    (void)port;(void)slot;
    g_last_cmd = sceMcFuncNoUnformat;
    g_last_res = sceMcResSucceed;
    return 0;
}

int sceMcGetEntSpace(int port, int slot, const char *path) {
    (void)port;(void)slot;(void)path;
    g_last_cmd = sceMcFuncNoEntSpace;
    g_last_res = 256;
    return 0;
}

int sceMcGetSlotMax(int port) {
    return (port == 0) ? 1 : 0;
}

int sceMcSync(int mode, int *cmd, int *result) {
    (void)mode;
    if (cmd) *cmd = g_last_cmd;
    if (result) *result = g_last_res;
    return 1; /* Completed */
}
