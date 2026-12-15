#include <string.h>
#include "usb_cdc.h"
#include "stm32f10x.h"

/* ---------------- STM32F103 USB Peripheral Register Map ---------------- */
#define USB_BASE_ADDR       0x40005C00u
#define USB_PMA_ADDR        0x40006000u

#define USB_EPR(n)          (*(volatile uint32_t *)(USB_BASE_ADDR + (n) * 4u))
#define USB_CNTR            (*(volatile uint32_t *)(USB_BASE_ADDR + 0x40u))
#define USB_ISTR            (*(volatile uint32_t *)(USB_BASE_ADDR + 0x44u))
#define USB_FNR             (*(volatile uint32_t *)(USB_BASE_ADDR + 0x48u))
#define USB_DADDR           (*(volatile uint32_t *)(USB_BASE_ADDR + 0x4Cu))
#define USB_BTABLE          (*(volatile uint32_t *)(USB_BASE_ADDR + 0x50u))

/* CNTR bits */
#define CNTR_FRES           (1u << 0)
#define CNTR_PDWN           (1u << 1)
#define CNTR_RESETM         (1u << 10)
#define CNTR_CTRM           (1u << 15)

/* ISTR bits */
#define ISTR_EP_ID_MASK     0x000Fu
#define ISTR_DIR            (1u << 4)
#define ISTR_RESET          (1u << 10)
#define ISTR_CTR            (1u << 15)

/* DADDR */
#define DADDR_EF            (1u << 7)

/* EPR bits */
#define EP_CTR_RX           (1u << 15)
#define EP_DTOG_RX          (1u << 14)
#define EP_STAT_RX_MASK     (3u << 12)
#define EP_SETUP            (1u << 11)
#define EP_TYPE_BULK        (0u << 9)
#define EP_TYPE_CONTROL     (1u << 9)
#define EP_TYPE_INTERRUPT   (3u << 9)
#define EP_CTR_TX           (1u << 7)
#define EP_DTOG_TX          (1u << 6)
#define EP_STAT_TX_MASK     (3u << 4)
#define EP_REG_MASK         (EP_CTR_RX | EP_SETUP | (3u << 9) | (1u << 8) | EP_CTR_TX | 0x0Fu)

#define EP_RX_DIS           (0u << 12)
#define EP_RX_STALL         (1u << 12)
#define EP_RX_NAK           (2u << 12)
#define EP_RX_VALID         (3u << 12)

#define EP_TX_DIS           (0u << 4)
#define EP_TX_STALL         (1u << 4)
#define EP_TX_NAK           (2u << 4)
#define EP_TX_VALID         (3u << 4)

/* PMA Layout (BTABLE = 0x0000, 3 endpoints = 24 bytes BTABLE, buffers start at 0x40) */
#define EP0_TX_ADDR         0x0040u
#define EP0_RX_ADDR         0x0080u
#define EP1_TX_ADDR         0x00C0u
#define EP1_RX_ADDR         0x0100u
#define EP2_TX_ADDR         0x0140u

#define EP0_MAX_PKT         64u
#define EP1_MAX_PKT         64u

/* BTABLE helpers: each 16-bit PMA word sits on a 32-bit address boundary */
static inline volatile uint16_t *pma_word(uint16_t pma_offset)
{
    return (volatile uint16_t *)(USB_PMA_ADDR + ((uint32_t)pma_offset * 2u));
}

static void btable_set(uint8_t ep, uint16_t tx_addr, uint16_t tx_cnt, uint16_t rx_addr, uint16_t rx_cnt)
{
    uint16_t base = (uint16_t)(ep * 8u);
    *pma_word(base + 0u) = tx_addr;
    *pma_word(base + 2u) = tx_cnt;
    *pma_word(base + 4u) = rx_addr;
    *pma_word(base + 6u) = rx_cnt;
}

static inline void btable_set_tx_count(uint8_t ep, uint16_t cnt)
{
    *pma_word((uint16_t)(ep * 8u + 2u)) = cnt;
}

static inline uint16_t btable_get_rx_count(uint8_t ep)
{
    return (uint16_t)(*pma_word((uint16_t)(ep * 8u + 6u)) & 0x03FFu);
}

static void pma_write(uint16_t pma_offset, const uint8_t *src, uint16_t len)
{
    uint16_t words = (uint16_t)((len + 1u) >> 1);
    for (uint16_t i = 0; i < words; i++) {
        uint16_t lo = src[i * 2u];
        uint16_t hi = ((uint16_t)(i * 2u + 1u) < len) ? src[i * 2u + 1u] : 0u;
        *pma_word((uint16_t)(pma_offset + i * 2u)) = (uint16_t)(lo | (hi << 8));
    }
}

static void pma_read(uint16_t pma_offset, uint8_t *dst, uint16_t len)
{
    uint16_t words = (uint16_t)((len + 1u) >> 1);
    for (uint16_t i = 0; i < words; i++) {
        uint16_t w = *pma_word((uint16_t)(pma_offset + i * 2u));
        dst[i * 2u] = (uint8_t)(w & 0xFFu);
        if ((uint16_t)(i * 2u + 1u) < len) {
            dst[i * 2u + 1u] = (uint8_t)(w >> 8);
        }
    }
}

static void ep_set_tx_status(uint8_t ep, uint32_t stat)
{
    uint32_t reg = USB_EPR(ep);
    uint32_t toggle = (reg ^ stat) & EP_STAT_TX_MASK;
    USB_EPR(ep) = (reg & EP_REG_MASK) | toggle | EP_CTR_RX | EP_CTR_TX;
}

static void ep_set_rx_status(uint8_t ep, uint32_t stat)
{
    uint32_t reg = USB_EPR(ep);
    uint32_t toggle = (reg ^ stat) & EP_STAT_RX_MASK;
    USB_EPR(ep) = (reg & EP_REG_MASK) | toggle | EP_CTR_RX | EP_CTR_TX;
}

static void ep_clear_ctr_rx(uint8_t ep)
{
    USB_EPR(ep) = (USB_EPR(ep) & EP_REG_MASK & ~EP_CTR_RX) | EP_CTR_TX;
}

static void ep_clear_ctr_tx(uint8_t ep)
{
    USB_EPR(ep) = (USB_EPR(ep) & EP_REG_MASK & ~EP_CTR_TX) | EP_CTR_RX;
}

/* ---------------- USB 2.0 CDC-ACM Descriptors ---------------- */
/* VID 0x1209 / PID 0x0001 (pid.codes test PID) — Windows 10/11 loads usbser.sys automatically via Class 0x02 */
static const uint8_t s_dev_desc[18] = {
    18, 0x01,             /* bLength, DEVICE */
    0x00, 0x02,           /* bcdUSB 2.00 */
    0x02, 0x00, 0x00,     /* bDeviceClass=CDC, SubClass=0, Protocol=0 */
    EP0_MAX_PKT,          /* bMaxPacketSize0 */
    0x09, 0x12,           /* idVendor = 0x1209 */
    0x01, 0x00,           /* idProduct = 0x0001 */
    0x00, 0x02,           /* bcdDevice = 2.00 */
    1, 2, 3,              /* iManufacturer, iProduct, iSerialNumber */
    1                     /* bNumConfigurations */
};

static const uint8_t s_cfg_desc[67] = {
    /* Configuration Descriptor (9) */
    9, 0x02, 67, 0, 2, 1, 0, 0x80, 150,

    /* Interface 0: CDC Control (9) */
    9, 0x04, 0, 0, 1, 0x02, 0x02, 0x01, 0,
    /* CDC Header Functional (5) */
    5, 0x24, 0x00, 0x10, 0x01,
    /* CDC Call Management Functional (5) */
    5, 0x24, 0x01, 0x00, 1,
    /* CDC ACM Functional (4) */
    4, 0x24, 0x02, 0x02,
    /* CDC Union Functional (5) */
    5, 0x24, 0x06, 0, 1,
    /* Endpoint 2 IN (Interrupt, 8B) (7) */
    7, 0x05, 0x82, 0x03, 8, 0, 16,

    /* Interface 1: CDC Data (9) */
    9, 0x04, 1, 0, 2, 0x0A, 0x00, 0x00, 0,
    /* Endpoint 1 OUT (Bulk, 64B) (7) */
    7, 0x05, 0x01, 0x02, EP1_MAX_PKT, 0, 0,
    /* Endpoint 1 IN (Bulk, 64B) (7) */
    7, 0x05, 0x81, 0x02, EP1_MAX_PKT, 0, 0
};

static const uint8_t s_str_lang[4] = { 4, 0x03, 0x09, 0x04 };
static const uint8_t s_str_mfg[24] = {
    24, 0x03, 'S',0,'T',0,'M',0,'3',0,'2',0,' ',0,'S',0,'c',0,'o',0,'p',0,'e',0
};
static const uint8_t s_str_prod[40] = {
    40, 0x03, 'S',0,'T',0,'M',0,'3',0,'2',0,' ',0,'V',0,'i',0,'r',0,'t',0,'u',0,'a',0,'l',0,' ',0,'S',0,'c',0,'o',0,'p',0,'e',0
};
static const uint8_t s_str_ser[18] = {
    18, 0x03, 'S',0,'C',0,'O',0,'P',0,'E',0,'2',0,'0',0,'0',0
};

/* ---------------- Runtime State ---------------- */
#define USB_RX_RING_MASK 127u

static volatile uint8_t  s_usb_rx_ring[USB_RX_RING_MASK + 1u];
static volatile uint8_t  s_usb_rx_head = 0;
static volatile uint8_t  s_usb_rx_tail = 0;

static volatile uint8_t  s_pending_addr = 0;
static volatile uint8_t  s_configured   = 0;
static volatile uint8_t  s_dtr_active   = 0;
static volatile uint8_t  s_ep1_tx_busy  = 0;

static const uint8_t    *s_ep0_tx_ptr   = NULL;
static volatile uint16_t s_ep0_tx_rem   = 0;
static volatile uint8_t  s_ep0_set_lc   = 0;

static uint8_t s_line_coding[7] = { 0x00, 0x10, 0x0E, 0x00, 0x00, 0x00, 0x08 }; /* 921600 8N1 */

static TaskHandle_t      s_cmd_task = NULL;
static SemaphoreHandle_t s_tx_sem   = NULL;

static void ep0_send_next(void)
{
    uint16_t chunk = (s_ep0_tx_rem > EP0_MAX_PKT) ? EP0_MAX_PKT : s_ep0_tx_rem;
    if (chunk > 0u && s_ep0_tx_ptr != NULL) {
        pma_write(EP0_TX_ADDR, s_ep0_tx_ptr, chunk);
        s_ep0_tx_ptr += chunk;
        s_ep0_tx_rem = (uint16_t)(s_ep0_tx_rem - chunk);
    }
    btable_set_tx_count(0u, chunk);
    ep_set_tx_status(0u, EP_TX_VALID);
}

static void ep0_send_zlp(void)
{
    s_ep0_tx_ptr = NULL;
    s_ep0_tx_rem = 0u;
    btable_set_tx_count(0u, 0u);
    ep_set_tx_status(0u, EP_TX_VALID);
}

static void handle_usb_reset(void)
{
    s_pending_addr = 0u;
    s_configured   = 0u;
    s_dtr_active   = 0u;
    s_ep1_tx_busy  = 0u;
    s_ep0_tx_rem   = 0u;
    s_ep0_set_lc   = 0u;

    USB_BTABLE = 0u;

    /* RX count encoding for 64 bytes: BL_SIZE=1 (32B blocks), NUM_BLOCK=2 => (1<<15)|(1<<10) = 0x8400 */
    btable_set(0u, EP0_TX_ADDR, 0u, EP0_RX_ADDR, 0x8400u);
    btable_set(1u, EP1_TX_ADDR, 0u, EP1_RX_ADDR, 0x8400u);
    btable_set(2u, EP2_TX_ADDR, 0u, 0u, 0u);

    /* Configure EP0 Control */
    USB_EPR(0u) = EP_TYPE_CONTROL | 0u;
    ep_set_rx_status(0u, EP_RX_VALID);
    ep_set_tx_status(0u, EP_TX_NAK);

    /* Configure EP1 Bulk IN/OUT */
    USB_EPR(1u) = EP_TYPE_BULK | 1u;
    ep_set_rx_status(1u, EP_RX_VALID);
    ep_set_tx_status(1u, EP_TX_NAK);

    /* Configure EP2 Interrupt IN */
    USB_EPR(2u) = EP_TYPE_INTERRUPT | 2u;
    ep_set_rx_status(2u, EP_RX_DIS);
    ep_set_tx_status(2u, EP_TX_NAK);

    USB_DADDR = DADDR_EF | 0u;
}

static void handle_ep0_setup(void)
{
    uint8_t req[8];
    pma_read(EP0_RX_ADDR, req, 8u);

    uint8_t bmReqType = req[0];
    uint8_t bRequest  = req[1];
    uint16_t wValue   = (uint16_t)req[2] | ((uint16_t)req[3] << 8);
    uint16_t wLength  = (uint16_t)req[6] | ((uint16_t)req[7] << 8);

    s_ep0_set_lc = 0u;

    /* Standard device/interface requests */
    if ((bmReqType & 0x60u) == 0x00u) {
        switch (bRequest) {
        case 0x00u: { /* GET_STATUS */
            static const uint8_t zero2[2] = { 0, 0 };
            s_ep0_tx_ptr = zero2;
            s_ep0_tx_rem = (wLength < 2u) ? wLength : 2u;
            ep0_send_next();
            return;
        }
        case 0x05u: /* SET_ADDRESS */
            s_pending_addr = (uint8_t)(wValue & 0x7Fu);
            ep0_send_zlp();
            return;

        case 0x06u: { /* GET_DESCRIPTOR */
            uint8_t desc_type = (uint8_t)(wValue >> 8);
            uint8_t desc_idx  = (uint8_t)(wValue & 0xFFu);
            const uint8_t *ptr = NULL;
            uint16_t len = 0;

            if (desc_type == 0x01u) {
                ptr = s_dev_desc; len = sizeof(s_dev_desc);
            } else if (desc_type == 0x02u) {
                ptr = s_cfg_desc; len = sizeof(s_cfg_desc);
            } else if (desc_type == 0x03u) {
                if (desc_idx == 0u)      { ptr = s_str_lang; len = sizeof(s_str_lang); }
                else if (desc_idx == 1u) { ptr = s_str_mfg;  len = sizeof(s_str_mfg); }
                else if (desc_idx == 2u) { ptr = s_str_prod; len = sizeof(s_str_prod); }
                else if (desc_idx == 3u) { ptr = s_str_ser;  len = sizeof(s_str_ser); }
            }

            if (ptr != NULL) {
                s_ep0_tx_ptr = ptr;
                s_ep0_tx_rem = (wLength < len) ? wLength : len;
                ep0_send_next();
                return;
            }
            break;
        }
        case 0x09u: /* SET_CONFIGURATION */
            s_configured = (uint8_t)(wValue & 0xFFu);
            ep0_send_zlp();
            return;

        case 0x08u: /* GET_CONFIGURATION */
            s_ep0_tx_ptr = (const uint8_t *)&s_configured;
            s_ep0_tx_rem = 1u;
            ep0_send_next();
            return;

        default:
            break;
        }
    } else if ((bmReqType & 0x60u) == 0x20u) {
        /* CDC Class requests */
        switch (bRequest) {
        case 0x20u: /* SET_LINE_CODING (7-byte OUT data follows) */
            s_ep0_set_lc = 1u;
            ep_set_rx_status(0u, EP_RX_VALID);
            return;

        case 0x21u: /* GET_LINE_CODING */
            s_ep0_tx_ptr = s_line_coding;
            s_ep0_tx_rem = (wLength < 7u) ? wLength : 7u;
            ep0_send_next();
            return;

        case 0x22u: /* SET_CONTROL_LINE_STATE (bit0 = DTR) */
            s_dtr_active = (uint8_t)(wValue & 0x01u);
            ep0_send_zlp();
            return;

        default:
            ep0_send_zlp();
            return;
        }
    }

    /* Unsupported request: STALL EP0 */
    ep_set_tx_status(0u, EP_TX_STALL);
    ep_set_rx_status(0u, EP_RX_VALID);
}

void usb_cdc_lp_isr(void)
{
    BaseType_t woken = pdFALSE;
    uint32_t istr = USB_ISTR;

    if (istr & ISTR_RESET) {
        USB_ISTR = (uint32_t)(~ISTR_RESET);
        handle_usb_reset();
    }

    while ((istr = USB_ISTR) & ISTR_CTR) {
        uint8_t ep = (uint8_t)(istr & ISTR_EP_ID_MASK);

        if (ep == 0u) {
            if (istr & ISTR_DIR) {
                /* EP0 OUT / SETUP */
                uint32_t epr = USB_EPR(0u);
                ep_clear_ctr_rx(0u);
                if (epr & EP_SETUP) {
                    handle_ep0_setup();
                } else {
                    if (s_ep0_set_lc) {
                        uint16_t cnt = btable_get_rx_count(0u);
                        if (cnt > 7u) cnt = 7u;
                        pma_read(EP0_RX_ADDR, s_line_coding, cnt);
                        s_ep0_set_lc = 0u;
                        ep0_send_zlp();
                    }
                    ep_set_rx_status(0u, EP_RX_VALID);
                }
            } else {
                /* EP0 IN complete */
                ep_clear_ctr_tx(0u);
                if (s_pending_addr != 0u) {
                    USB_DADDR = DADDR_EF | s_pending_addr;
                    s_pending_addr = 0u;
                } else if (s_ep0_tx_rem > 0u) {
                    ep0_send_next();
                } else {
                    ep_set_rx_status(0u, EP_RX_VALID);
                }
            }
        } else if (ep == 1u) {
            if (istr & ISTR_DIR) {
                /* EP1 Bulk OUT: host sent command bytes */
                uint16_t cnt = btable_get_rx_count(1u);
                uint8_t tmp[EP1_MAX_PKT];
                if (cnt > EP1_MAX_PKT) cnt = EP1_MAX_PKT;
                pma_read(EP1_RX_ADDR, tmp, cnt);
                ep_clear_ctr_rx(1u);
                ep_set_rx_status(1u, EP_RX_VALID);

                if (cnt > 0u) {
                    s_dtr_active = 1u;
                    for (uint16_t i = 0; i < cnt; i++) {
                        uint8_t next = (uint8_t)((s_usb_rx_head + 1u) & USB_RX_RING_MASK);
                        if (next != s_usb_rx_tail) {
                            s_usb_rx_ring[s_usb_rx_head] = tmp[i];
                            s_usb_rx_head = next;
                        }
                    }
                    if (s_cmd_task != NULL) {
                        vTaskNotifyGiveFromISR(s_cmd_task, &woken);
                    }
                }
            } else {
                /* EP1 Bulk IN complete: wake CaptureTxTask for next 64B chunk */
                ep_clear_ctr_tx(1u);
                s_ep1_tx_busy = 0u;
                if (s_tx_sem != NULL) {
                    xSemaphoreGiveFromISR(s_tx_sem, &woken);
                }
            }
        } else {
            if (istr & ISTR_DIR) {
                ep_clear_ctr_rx(ep);
            } else {
                ep_clear_ctr_tx(ep);
            }
        }
    }

    portYIELD_FROM_ISR(woken);
}

void usb_cdc_init(TaskHandle_t cmd_task, SemaphoreHandle_t tx_sem)
{
    s_cmd_task = cmd_task;
    s_tx_sem   = tx_sem;

    /* Force clean USB re-enumeration by pulsing PA12 (D+) low for ~15 ms */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_12;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);
    GPIO_ResetBits(GPIOA, GPIO_Pin_12);
    for (volatile uint32_t i = 0; i < 150000u; i++) {
        __NOP();
    }
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    /* USB clock = 72 MHz / 1.5 = 48 MHz */
    RCC_USBCLKConfig(RCC_USBCLKSource_PLLCLK_1Div5);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USB, ENABLE);

    /* Power up USB transceiver, wait tSTARTUP, release reset, enable CTR + RESET IRQs */
    USB_CNTR = CNTR_FRES;
    for (volatile uint32_t i = 0; i < 2000u; i++) {
        __NOP();
    }
    USB_CNTR = 0u;
    USB_ISTR = 0u;
    USB_CNTR = CNTR_CTRM | CNTR_RESETM;

    NVIC_InitTypeDef nvic;
    nvic.NVIC_IRQChannel = USB_LP_CAN1_RX0_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 6;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);
}

int usb_cdc_is_ready(void)
{
    return (s_configured != 0u && s_dtr_active != 0u) ? 1 : 0;
}

int usb_cdc_rx_pop(uint8_t *out)
{
    if (s_usb_rx_tail == s_usb_rx_head) {
        return 0;
    }
    *out = s_usb_rx_ring[s_usb_rx_tail];
    s_usb_rx_tail = (uint8_t)((s_usb_rx_tail + 1u) & USB_RX_RING_MASK);
    return 1;
}

int usb_cdc_send_block(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    if (!usb_cdc_is_ready()) {
        return 0;
    }

    uint16_t offset = 0u;
    while (offset < len) {
        if (!usb_cdc_is_ready()) {
            return 0;
        }
        uint16_t chunk = (uint16_t)(len - offset);
        if (chunk > EP1_MAX_PKT) {
            chunk = EP1_MAX_PKT;
        }

        (void)xSemaphoreTake(s_tx_sem, 0);
        s_ep1_tx_busy = 1u;
        pma_write(EP1_TX_ADDR, &data[offset], chunk);
        btable_set_tx_count(1u, chunk);
        ep_set_tx_status(1u, EP_TX_VALID);

        if (xSemaphoreTake(s_tx_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            /* Host closed port or stopped reading */
            s_ep1_tx_busy = 0u;
            return 0;
        }
        offset = (uint16_t)(offset + chunk);
    }

    /* Send ZLP if total length was an exact multiple of 64 bytes */
    if (len > 0u && (len % EP1_MAX_PKT) == 0u) {
        (void)xSemaphoreTake(s_tx_sem, 0);
        s_ep1_tx_busy = 1u;
        btable_set_tx_count(1u, 0u);
        ep_set_tx_status(1u, EP_TX_VALID);
        (void)xSemaphoreTake(s_tx_sem, pdMS_TO_TICKS(timeout_ms));
    }
    return 1;
}
