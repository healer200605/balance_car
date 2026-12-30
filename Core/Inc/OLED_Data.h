#ifndef __OLED_DATA_H
#define __OLED_DATA_H

#include <stdint.h>

/* 6x8 ASCII font: index = char - ' ', 95 glyphs, 6 bytes per glyph (SSD1306 page format) */
extern const uint8_t OLED_F6x8[95][6];
/* 8x16 ASCII font: 2 pages x 8 columns = 16 bytes per glyph */
extern const uint8_t OLED_F8x16[95][16];

typedef struct {
    char Index[3];          /* GB2312 two-byte Chinese character + '\0' */
    const uint8_t *Data;    /* 16x16 dot matrix, 32 bytes */
} OLED_CJK_t;

/* Terminated by an entry whose Index[0] == '\0'. Add Chinese glyphs here if needed. */
extern const OLED_CJK_t OLED_CF16x16[];

#endif
