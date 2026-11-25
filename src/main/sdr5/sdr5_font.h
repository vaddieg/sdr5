#pragma once
/* 5x7 glyphs, 6-pixel advance, 8-pixel line at scale 1. '#' = ink. */
#define FONT_W       5
#define FONT_H       7
#define FONT_ADVANCE 6

/* Row-major glyph, or NULL for blank (space / unknown). */
const char *font_glyph(char c);
