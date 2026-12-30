#ifndef __OLED_DATA_H
#define __OLED_DATA_H

#include <stdint.h>

extern const uint8_t OLED_F6x8[95][6];

extern const uint8_t OLED_F8x16[95][16];

typedef struct {
    char Index[3];
    const uint8_t *Data;
} OLED_CJK_t;

extern const OLED_CJK_t OLED_CF16x16[];

#endif
