#ifndef __USB_CDC_H
#define __USB_CDC_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

/*
 * Lightweight bare-metal USB 2.0 Full-Speed CDC-ACM (Virtual COM Port) driver for STM32F103C8T6.
 * - Native driverless enumeration on Windows 10/11 (usbser.sys), Linux (cdc_acm), and macOS.
 * - EP0 (64B Control), EP1 IN/OUT (64B Bulk data), EP2 IN (8B Interrupt notification).
 * - Zero busy-waiting on TX using FreeRTOS binary semaphore; RX feeds shared command parser.
 */

void usb_cdc_init(TaskHandle_t cmd_task, SemaphoreHandle_t tx_sem);

/* Returns 1 when enumerated and host has opened the virtual COM port (DTR asserted or RX seen). */
int usb_cdc_is_ready(void);

/* Pop one received command byte from USB CDC OUT ring buffer. Returns 1 if available, 0 if empty. */
int usb_cdc_rx_pop(uint8_t *out);

/* Blocking 64-byte packetized Bulk IN send (yields via semaphore). Returns 1 on success, 0 on timeout/disconnect. */
int usb_cdc_send_block(const uint8_t *data, uint16_t len, uint32_t timeout_ms);

/* ISR hook called from USB_LP_CAN1_RX0_IRQHandler */
void usb_cdc_lp_isr(void);

#endif /* __USB_CDC_H */
