/*
 * gif_decode -- see gif_decode.h.
 *
 * GIF89a in brief: header, logical screen descriptor (+ global palette),
 * then blocks: 0x21 extensions (0xF9 = graphic control: delay, disposal,
 * transparent index), 0x2C images (descriptor, optional local palette,
 * LZW-compressed indices in <=255-byte sub-blocks), 0x3B trailer.
 */
#include "gif_decode.h"

#include <string.h>

#define GIFD_ERR_FORMAT  (-1)
#define GIFD_ERR_DATA    (-2)

static inline int rd16(const uint8_t *p)
{
    return p[0] | (p[1] << 8);
}

static void build_lut(gifd_t *g, const uint8_t *pal, int n)
{
    for (int i = 0; i < 256; i++) {
        uint16_t c = 0;
        if (pal && i < n) {
            const uint8_t r = pal[i * 3], gr = pal[i * 3 + 1], b = pal[i * 3 + 2];
            c = (uint16_t)(((r & 0xF8) << 8) | ((gr & 0xFC) << 3) | (b >> 3));
            if (g->swap565) {
                c = (uint16_t)((c >> 8) | (c << 8));
            }
        }
        g->lut[i] = c;
    }
}

int gifd_open(gifd_t *g, const uint8_t *data, size_t len, bool swap565)
{
    if (!g || !data || len < 13 || (memcmp(data, "GIF87a", 6) != 0 && memcmp(data, "GIF89a", 6) != 0)) {
        return GIFD_ERR_FORMAT;
    }
    memset(g, 0, offsetof(gifd_t, prefix));
    g->data = data;
    g->len = len;
    g->swap565 = swap565;
    g->canvas_w = rd16(data + 6);
    g->canvas_h = rd16(data + 8);
    const uint8_t flags = data[10];
    g->bg_index = data[11];
    g->pos = 13;
    if (flags & 0x80) {
        g->global_pal_n = 2 << (flags & 7);
        if (g->pos + (size_t)g->global_pal_n * 3 > len) {
            return GIFD_ERR_FORMAT;
        }
        g->global_pal = data + g->pos;
        g->pos += (size_t)g->global_pal_n * 3;
    }
    g->first_block = g->pos;
    g->gce_transparent = -1;
    if (g->canvas_w <= 0 || g->canvas_h <= 0) {
        return GIFD_ERR_FORMAT;
    }
    return 0;
}

uint16_t gifd_background565(const gifd_t *g)
{
    if (!g->global_pal || g->bg_index >= g->global_pal_n) {
        return 0;
    }
    const uint8_t *p = g->global_pal + g->bg_index * 3;
    uint16_t c = (uint16_t)(((p[0] & 0xF8) << 8) | ((p[1] & 0xFC) << 3) | (p[2] >> 3));
    return g->swap565 ? (uint16_t)((c >> 8) | (c << 8)) : c;
}

/* Skip a chain of sub-blocks starting at g->pos. False if it runs off the end. */
static bool skip_subblocks(gifd_t *g)
{
    while (g->pos < g->len) {
        const uint8_t n = g->data[g->pos++];
        if (n == 0) {
            return true;
        }
        g->pos += n;
    }
    return false;
}

/* ── LZW bit reader across sub-blocks ── */
typedef struct {
    gifd_t  *g;
    size_t   blk_left;               /* bytes left in the current sub-block */
    uint32_t bits;
    int      nbits;
    bool     end;                    /* hit the 0 terminator (or end of data) */
} bitrd_t;

static int read_code(bitrd_t *r, int size)
{
    gifd_t *g = r->g;
    while (r->nbits < size) {
        if (r->blk_left == 0) {
            if (r->end || g->pos >= g->len) {
                r->end = true;
                return -1;
            }
            r->blk_left = g->data[g->pos++];
            if (r->blk_left == 0) {
                r->end = true;
                return -1;
            }
        }
        if (g->pos >= g->len) {
            r->end = true;
            return -1;
        }
        r->bits |= (uint32_t)g->data[g->pos++] << r->nbits;
        r->nbits += 8;
        r->blk_left--;
    }
    const int code = (int)(r->bits & ((1u << size) - 1));
    r->bits >>= size;
    r->nbits -= size;
    return code;
}

/* Row number of the n-th stored line of an interlaced image of height h. */
static int interlace_row(int n, int h)
{
    const int p1 = (h + 7) / 8;              /* rows 0, 8, 16, ... */
    const int p2 = (h + 3) / 8;              /* rows 4, 12, ...    */
    const int p3 = (h + 1) / 4;              /* rows 2, 6, ...     */
    if (n < p1) {
        return n * 8;
    }
    n -= p1;
    if (n < p2) {
        return 4 + n * 8;
    }
    n -= p2;
    if (n < p3) {
        return 2 + n * 4;
    }
    n -= p3;
    return 1 + n * 2;
}

static int decode_image(gifd_t *g, const gifd_frame_t *f, gifd_line_cb cb, void *user)
{
    if (g->pos >= g->len) {
        return GIFD_ERR_DATA;
    }
    const int min_size = g->data[g->pos++];
    if (min_size < 2 || min_size > 11) {
        return GIFD_ERR_DATA;
    }
    const int clear = 1 << min_size, eoi = clear + 1;
    int code_size = min_size + 1, next = clear + 2, old = -1;
    uint8_t first = 0;
    bitrd_t rd = { .g = g };

    for (int i = 0; i < clear; i++) {
        g->prefix[i] = 0xFFFF;
        g->suffix[i] = (uint8_t)i;
    }

    const int lw = f->w > GIFD_MAX_WIDTH ? GIFD_MAX_WIDTH : f->w;
    const long total = (long)f->w * f->h;
    long done = 0;
    int col = 0, row = 0;
    gifd_line_t ln = { .x = f->x, .w = lw, .idx = g->line, .lut = g->lut, .transparent = f->transparent };

    while (done < total) {
        int code = read_code(&rd, code_size);
        if (code < 0 || code == eoi) {
            break;                                     /* short image: keep what we have */
        }
        if (code == clear) {
            code_size = min_size + 1;
            next = clear + 2;
            old = -1;
            continue;
        }
        int sp = 0;
        if (old < 0) {
            if (code >= clear) {
                return GIFD_ERR_DATA;
            }
            g->stack[sp++] = (uint8_t)code;
            first = (uint8_t)code;
        } else {
            const int in = code;
            if (code > next) {
                return GIFD_ERR_DATA;
            }
            if (code == next) {                        /* KwKwK */
                g->stack[sp++] = first;
                code = old;
            }
            while (code >= clear) {
                if (sp >= (int)sizeof(g->stack) - 1) {
                    return GIFD_ERR_DATA;
                }
                g->stack[sp++] = g->suffix[code];
                code = g->prefix[code];
            }
            first = (uint8_t)code;
            g->stack[sp++] = first;
            if (next < 4096) {
                g->prefix[next] = (uint16_t)old;
                g->suffix[next] = first;
                next++;
                if (next == (1 << code_size) && code_size < 12) {
                    code_size++;
                }
            }
            code = in;
        }
        old = code;
        /* the stack holds the string backwards */
        while (sp > 0 && done < total) {
            const uint8_t px = g->stack[--sp];
            if (col < lw) {
                g->line[col] = px;
            }
            col++;
            done++;
            if (col == f->w) {
                const int r = f->interlaced ? interlace_row(row, f->h) : row;
                ln.y = f->y + r;
                if (cb) {
                    cb(user, &ln);
                }
                row++;
                col = 0;
            }
        }
    }
    /* skip whatever is left of the data (a trailing EOI, padding) */
    if (!rd.end) {
        if (rd.blk_left) {
            g->pos += rd.blk_left;
        }
        if (!skip_subblocks(g)) {
            return GIFD_ERR_DATA;
        }
    }
    return 0;
}

int gifd_next_frame(gifd_t *g, gifd_line_cb cb, void *user, gifd_frame_t *info)
{
    while (g->pos < g->len) {
        const uint8_t b = g->data[g->pos++];
        if (b == 0x21) {                               /* extension */
            if (g->pos >= g->len) {
                break;
            }
            const uint8_t label = g->data[g->pos++];
            if (label == 0xF9 && g->pos + 5 <= g->len && g->data[g->pos] >= 4) {
                const uint8_t *p = g->data + g->pos + 1;
                g->gce_disposal = (p[0] >> 2) & 7;
                g->gce_transparent = (p[0] & 1) ? p[3] : -1;
                g->gce_delay_ms = rd16(p + 1) * 10;
            }
            if (!skip_subblocks(g)) {
                return GIFD_ERR_DATA;
            }
        } else if (b == 0x2C) {                        /* image */
            if (g->pos + 9 > g->len) {
                return GIFD_ERR_DATA;
            }
            const uint8_t *d = g->data + g->pos;
            gifd_frame_t f = {
                .x = rd16(d), .y = rd16(d + 2), .w = rd16(d + 4), .h = rd16(d + 6),
                .delay_ms = g->gce_delay_ms,
                .disposal = g->gce_disposal > 3 ? 0 : g->gce_disposal,
                .transparent = g->gce_transparent,
                .interlaced = (d[8] & 0x40) != 0,
            };
            const uint8_t flags = d[8];
            g->pos += 9;
            if (flags & 0x80) {
                const int n = 2 << (flags & 7);
                if (g->pos + (size_t)n * 3 > g->len) {
                    return GIFD_ERR_DATA;
                }
                build_lut(g, g->data + g->pos, n);
                g->pos += (size_t)n * 3;
            } else {
                build_lut(g, g->global_pal, g->global_pal_n);
            }
            /* a GCE applies to the one image that follows it */
            g->gce_disposal = 0;
            g->gce_transparent = -1;
            g->gce_delay_ms = 0;
            const int err = decode_image(g, &f, cb, user);
            if (err < 0) {
                return err;
            }
            if (info) {
                *info = f;
            }
            return 1;
        } else if (b == 0x3B) {                        /* trailer */
            break;
        } else {
            return GIFD_ERR_DATA;
        }
    }
    g->pos = g->first_block;
    g->gce_disposal = 0;
    g->gce_transparent = -1;
    g->gce_delay_ms = 0;
    return 0;
}
