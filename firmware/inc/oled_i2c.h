#ifndef __OLED_I2C_H
#define __OLED_I2C_H

#include <stdint.h>

/*
 * Software I2C driver on PB8 (SCL) and PB9 (SDA) for 0.96" SSD1306 OLED (addr 0x3C).
 * Automatically detects whether external pull-ups (OLED module) are present:
 * - Present: uses true Open-Drain mode so OLED ACKs every byte and displays live status.
 * - Absent:  falls back to push-pull + IPU-on-ACK so the logic analyzer still captures valid I2C frames.
 */

/* Probe bus and initialize SSD1306 OLED if detected. Returns 1 if OLED ACKed, 0 otherwise. */
int oled_init(void);

/* Re-configure PB8/PB9 pins for I2C output (call before emitting I2C traffic). */
void oled_bus_prepare(void);

/* Emit a short non-destructive SSD1306 I2C command sequence (0x3C W -> 0x00 -> 0x81 -> 0xCF). */
void oled_emit_probe_transaction(void);

/* Update a text line (row 0..3, up to 16 chars) on OLED if present. */
void oled_draw_line(uint8_t row, const char *text);

#endif /* __OLED_I2C_H */
