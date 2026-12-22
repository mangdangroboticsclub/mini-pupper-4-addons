/*
 * gif_decode -- a small streaming GIF decoder for the face screen.
 *
 * Decodes straight out of a GIF held in memory (an EMBED_FILES blob) one
 * line at a time. It keeps no canvas: every decoded line of a frame is
 * handed to a callback as palette indices plus a ready-made RGB565 lookup
 * table, and the caller pushes it to the panel. The panel's own GRAM is the
 * canvas, which is exactly right for GIFs whose frames use disposal 0/1
 * ("leave it there") -- what every GIF exporter writes for a face animation.
 *
 * RAM: one gifd_t, about 16 KB (LZW tables + one line), no other heap.
 * Pure C, no ESP-IDF headers, so it builds and can be tested on a PC too.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GIFD_MAX_WIDTH  320          /* widest frame line kept (= the panel width) */

/* One decoded line of the current frame. x/y are canvas coordinates. */
typedef struct {
    int             x, y, w;
    const uint8_t  *idx;             /* w palette indices */
    const uint16_t *lut;             /* 256 RGB565 colours for those indices */
    int             transparent;     /* index meaning "keep what is there", or -1 */
} gifd_line_t;

typedef void (*gifd_line_cb)(void *user, const gifd_line_t *ln);

/* What the frame just decoded was. */
typedef struct {
    int  x, y, w, h;                 /* its rectangle on the canvas */
    int  delay_ms;                   /* as stored; 0 if none */
    int  disposal;                   /* 0..3, applies AFTER this frame is shown */
    int  transparent;                /* -1 if none */
    bool interlaced;
} gifd_frame_t;

typedef struct {
    const uint8_t *data;
    size_t         len;
    size_t         pos;              /* parse position */
    size_t         first_block;      /* where frames start; rewound to on loop */
    int            canvas_w, canvas_h;
    int            bg_index;
    bool           swap565;          /* store the LUT byte-swapped (big-endian panels) */
    const uint8_t *global_pal;       /* RGB triplets, or NULL */
    int            global_pal_n;
    uint16_t       lut[256];
    /* the graphic control extension waiting for the next image */
    int            gce_disposal, gce_transparent, gce_delay_ms;
    /* LZW */
    uint16_t       prefix[4096];
    uint8_t        suffix[4096];
    uint8_t        stack[4097];
    uint8_t        line[GIFD_MAX_WIDTH];
} gifd_t;

/* 0 on success; <0 if this is not a GIF this decoder can play. */
int gifd_open(gifd_t *g, const uint8_t *data, size_t len, bool swap565);

/* Decode the next frame, calling cb for each of its lines.
 *   1  a frame was decoded (info filled in)
 *   0  end of the animation reached; the decoder rewound to the first frame
 *  <0  the file is broken */
int gifd_next_frame(gifd_t *g, gifd_line_cb cb, void *user, gifd_frame_t *info);

/* The RGB565 colour (in the same byte order as the LUT) of the GIF's
 * background index, or 0 (black) when there is no global palette. */
uint16_t gifd_background565(const gifd_t *g);

#ifdef __cplusplus
}
#endif
