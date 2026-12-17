#if !defined(TARGET_STM32H7_HW)
#error "usb_cdc_stm32h7.c must only be compiled when TARGET_STM32H7_HW is defined"
#endif

#include "usb_cdc.h"
#include "board.h"
#include "mem_layout.h"
#include "stm32h743_regs.h"

#include <string.h>

/* ============================================================================
 * Zero-HAL Bare-Metal STM32H743 USB2_OTG_FS (0x40080000) CDC-ACM Driver
 *
 *   - Hardware: OpenMV4 H7 R2 Micro-USB -> PA11 (DM AF10) / PA12 (DP AF10)
 *   - Clock   : Internal HSI48 (48 MHz) + CRS USB2 SOF auto-trim (zero PLL changes)
 *   - Power   : PWR->CR3.USB33DEN -> wait USB33RDY + GOTGCTL.BVALOEN|BVALOVAL
 *   - Class   : Standard USB CDC-ACM (0x02/0x02/0x01) -> Windows 10/11 inbox
 *               usbser.sys, Linux cdc_acm, macOS AppleUSBCDC (zero .inf needed!)
 *   - Buffers : 2 KB TX ring + 1 KB RX ring, 64-byte Bulk EP1 IN/OUT (~800 KB/s)
 * ============================================================================ */

#define USB2_BASE               (0x40080000UL)
#define CRS_BASE                (0x40008400UL)

#define USB_REG(off)            (*(volatile uint32_t *)(USB2_BASE + (off)))
#define USB_FIFO(ep)            (*(volatile uint32_t *)(USB2_BASE + 0x1000UL + ((uint32_t)(ep) * 0x1000UL)))

/* Core Global Registers */
#define USB_GOTGCTL             USB_REG(0x000UL)
#define USB_GAHBCFG             USB_REG(0x008UL)
#define USB_GUSBCFG             USB_REG(0x00CUL)
#define USB_GRSTCTL             USB_REG(0x010UL)
#define USB_GINTSTS             USB_REG(0x014UL)
#define USB_GINTMSK             USB_REG(0x018UL)
#define USB_GRXSTSP             USB_REG(0x020UL)
#define USB_GRXFSIZ             USB_REG(0x024UL)
#define USB_DIEPTXF0            USB_REG(0x028UL)
#define USB_GCCFG               USB_REG(0x038UL)
#define USB_DIEPTXF(n)          USB_REG(0x104UL + ((uint32_t)(n) * 4UL)) /* n=0 -> EP1, n=1 -> EP2 */

/* Device & Power Registers */
#define USB_DCFG                USB_REG(0x800UL)
#define USB_DCTL                USB_REG(0x804UL)
#define USB_DSTS                USB_REG(0x808UL)
#define USB_DIEPMSK             USB_REG(0x810UL)
#define USB_DOEPMSK             USB_REG(0x814UL)
#define USB_DAINT               USB_REG(0x818UL)
#define USB_DAINTMSK            USB_REG(0x81CUL)
#define USB_DIEPEMPMSK          USB_REG(0x834UL)
#define USB_PCGCCTL             USB_REG(0xE00UL)

/* Endpoint Registers */
#define USB_DIEPCTL(n)          USB_REG(0x900UL + ((uint32_t)(n) * 0x20UL))
#define USB_DIEPINT(n)          USB_REG(0x908UL + ((uint32_t)(n) * 0x20UL))
#define USB_DIEPTSIZ(n)         USB_REG(0x910UL + ((uint32_t)(n) * 0x20UL))
#define USB_DTXFSTS(n)          USB_REG(0x918UL + ((uint32_t)(n) * 0x20UL))

#define USB_DOEPCTL(n)          USB_REG(0xB00UL + ((uint32_t)(n) * 0x20UL))
#define USB_DOEPINT(n)          USB_REG(0xB08UL + ((uint32_t)(n) * 0x20UL))
#define USB_DOEPTSIZ(n)         USB_REG(0xB10UL + ((uint32_t)(n) * 0x20UL))

/* CRS Registers */
#define CRS_CR                  (*(volatile uint32_t *)(CRS_BASE + 0x00UL))
#define CRS_CFGR                (*(volatile uint32_t *)(CRS_BASE + 0x04UL))

/* RCC / NVIC bits for STM32H743 USB2_OTG_FS */
#define RCC_CR_HSI48ON          (1UL << 12)
#define RCC_CR_HSI48RDY         (1UL << 13)
#define RCC_AHB1RSTR_REG        (*(volatile uint32_t *)(RCC_BASE + 0x80UL))
#define RCC_AHB1ENR_USB2OTGEN   (1UL << 27)
#define RCC_AHB1ENR_USB2ULPIEN  (1UL << 28)
#define RCC_AHB1LPENR_REG       (*(volatile uint32_t *)(RCC_BASE + 0x100UL))
#define RCC_APB1HENR_CRSEN      (1UL << 1)
#define NVIC_IRQ_OTG_FS         (101U)

/* DWC2 Bit Definitions */
#define GINT_RXFLVL             (1UL << 4)
#define GINT_USBSUSP            (1UL << 11)
#define GINT_USBRST             (1UL << 12)
#define GINT_ENUMDNE            (1UL << 13)
#define GINT_IEPINT             (1UL << 18)
#define GINT_OEPINT             (1UL << 19)

#define EPCTL_USBAEP            (1UL << 15)
#define EPCTL_STALL             (1UL << 21)
#define EPCTL_CNAK              (1UL << 26)
#define EPCTL_SNAK              (1UL << 27)
#define EPCTL_SD0PID            (1UL << 28)
#define EPCTL_EPDIS             (1UL << 30)
#define EPCTL_EPENA             (1UL << 31)

#define CDC_TX_RING_SIZE        (2048U)
#define CDC_RX_RING_SIZE        (4096U)
#define CDC_EP_MPS              (64U)

/* ----------------------------------------------------------------------------
 * Standard USB 2.0 CDC-ACM Descriptors
 * ---------------------------------------------------------------------------- */
static const uint8_t k_dev_desc[18] = {
    18, 0x01,               /* bLength, bDescriptorType=DEVICE */
    0x00, 0x02,             /* bcdUSB = 2.00 */
    0x02, 0x00, 0x00,       /* bDeviceClass=CDC (0x02), SubClass=0, Proto=0 */
    64,                     /* bMaxPacketSize0 = 64 */
    0x09, 0x12,             /* idVendor  = 0x1209 (pid.codes open hardware) */
    0x01, 0x53,             /* idProduct = 0x5301 (minorCV CDC) */
    0x00, 0x02,             /* bcdDevice = 2.00 */
    1, 2, 3,                /* iManufacturer, iProduct, iSerialNumber */
    1                       /* bNumConfigurations */
};

static const uint8_t k_cfg_desc[67] = {
    /* Configuration Descriptor (9 B) */
    9, 0x02, 67, 0, 2, 1, 0, 0x80, 250,
    /* Interface 0: CDC Control (9 B) */
    9, 0x04, 0, 0, 1, 0x02, 0x02, 0x01, 0,
    /* CDC Header Functional (5 B) */
    5, 0x24, 0x00, 0x10, 0x01,
    /* CDC Call Management (5 B) */
    5, 0x24, 0x01, 0x00, 1,
    /* CDC ACM Functional (4 B) */
    4, 0x24, 0x02, 0x02,
    /* CDC Union Functional (5 B) */
    5, 0x24, 0x06, 0, 1,
    /* Endpoint 0x82: Interrupt IN, 8 B, 16 ms (7 B) */
    7, 0x05, 0x82, 0x03, 8, 0, 16,
    /* Interface 1: CDC Data (9 B) */
    9, 0x04, 1, 0, 2, 0x0A, 0x00, 0x00, 0,
    /* Endpoint 0x01: Bulk OUT, 64 B (7 B) */
    7, 0x05, 0x01, 0x02, 64, 0, 0,
    /* Endpoint 0x81: Bulk IN, 64 B (7 B) */
    7, 0x05, 0x81, 0x02, 64, 0, 0,
};

static const uint8_t k_str_lang[4] = { 4, 0x03, 0x09, 0x04 };
static const uint8_t k_str_mfg[16] = {
    16, 0x03, 'm',0,'i',0,'n',0,'o',0,'r',0,'C',0,'V',0
};
static const uint8_t k_str_prod[40] = {
    40, 0x03,
    'm',0,'i',0,'n',0,'o',0,'r',0,'C',0,'V',0,' ',0,
    'S',0,'T',0,'M',0,'3',0,'2',0,'H',0,'7',0,' ',0,
    'C',0,'D',0,'C',0
};
static const uint8_t k_str_ser[20] = {
    20, 0x03, 'H',0,'7',0,'4',0,'3',0,'-',0,'0',0,'0',0,'0',0,'1',0
};

/* ----------------------------------------------------------------------------
 * Driver State
 * ---------------------------------------------------------------------------- */
static volatile uint8_t  s_configured   = 0U;
static volatile uint8_t  s_dtr_active   = 0U;
static volatile uint8_t  s_ep1_tx_busy  = 0U;
static volatile uint8_t  s_ep1_zlp_need = 0U;
static volatile uint8_t  s_ep1_out_armed = 0U;
static volatile uint8_t  s_tx_stalled   = 0U;
static volatile uint8_t  s_rx_has_ctrl_c = 0U;
static volatile uint32_t s_irq_count    = 0U;
static volatile uint32_t s_rst_count    = 0U;
static volatile uint32_t s_setup_count  = 0U;

static uint8_t           s_setup_pkt[8];
static uint8_t           s_line_coding[7] = { 0x00, 0x10, 0x0E, 0x00, 0x00, 0x00, 0x08 }; /* 921600 8N1 */
static uint8_t           s_expect_line_coding = 0U;

/* EP0 multi-packet IN transfer state */
static const uint8_t    *s_ep0_tx_ptr   = NULL;
static uint16_t          s_ep0_tx_rem   = 0U;

MEM_SECTION_D2_DMA static uint8_t s_tx_ring[CDC_TX_RING_SIZE];
static volatile uint16_t s_tx_head      = 0U;
static volatile uint16_t s_tx_tail      = 0U;

MEM_SECTION_D2_DMA static uint8_t s_rx_ring[CDC_RX_RING_SIZE];
static volatile uint16_t s_rx_head      = 0U;
static volatile uint16_t s_rx_tail      = 0U;

static inline uint16_t cdc_rx_free(void) {
    uint16_t used = (uint16_t)((s_rx_head - s_rx_tail + CDC_RX_RING_SIZE) % CDC_RX_RING_SIZE);
    return (uint16_t)((CDC_RX_RING_SIZE - 1U) - used);
}

static inline uint32_t usb_irq_lock(void) {
    uint32_t primask;
    __asm__ volatile("mrs %0, primask\ncpsid i\n" : "=r"(primask) :: "memory");
    return primask;
}

static inline void usb_irq_unlock(uint32_t primask) {
    __asm__ volatile("msr primask, %0\n" :: "r"(primask) : "memory");
}

static void usb_fifo_write(uint8_t ep, const uint8_t *data, uint16_t len) {
    uint32_t words = ((uint32_t)len + 3U) >> 2;
    for (uint32_t i = 0U; i < words; ++i) {
        uint32_t w = 0U;
        uint32_t base = i * 4U;
        if (base + 0U < len) { w |= (uint32_t)data[base + 0U]; }
        if (base + 1U < len) { w |= (uint32_t)data[base + 1U] << 8; }
        if (base + 2U < len) { w |= (uint32_t)data[base + 2U] << 16; }
        if (base + 3U < len) { w |= (uint32_t)data[base + 3U] << 24; }
        USB_FIFO(ep) = w;
    }
}

static void usb_fifo_read(uint8_t *dst, uint16_t len) {
    uint32_t words = ((uint32_t)len + 3U) >> 2;
    for (uint32_t i = 0U; i < words; ++i) {
        uint32_t w = USB_FIFO(0);
        uint32_t base = i * 4U;
        if (dst != NULL) {
            if (base + 0U < len) { dst[base + 0U] = (uint8_t)(w & 0xFFU); }
            if (base + 1U < len) { dst[base + 1U] = (uint8_t)((w >> 8) & 0xFFU); }
            if (base + 2U < len) { dst[base + 2U] = (uint8_t)((w >> 16) & 0xFFU); }
            if (base + 3U < len) { dst[base + 3U] = (uint8_t)((w >> 24) & 0xFFU); }
        }
    }
}

static void ep0_arm_out(void) {
    USB_DOEPTSIZ(0) = (3UL << 29) | (1UL << 19) | 64UL;
    USB_DOEPCTL(0) |= EPCTL_CNAK | EPCTL_EPENA;
}

static void ep0_send_chunk(void) {
    uint16_t n = (s_ep0_tx_rem > 64U) ? 64U : s_ep0_tx_rem;
    USB_DIEPTSIZ(0) = (1UL << 19) | (uint32_t)n;
    USB_DIEPCTL(0) |= EPCTL_CNAK | EPCTL_EPENA;
    if (n > 0U && s_ep0_tx_ptr != NULL) {
        usb_fifo_write(0U, s_ep0_tx_ptr, n);
        s_ep0_tx_ptr += n;
        s_ep0_tx_rem = (uint16_t)(s_ep0_tx_rem - n);
    }
}

static void ep0_start_in(const uint8_t *data, uint16_t len, uint16_t req_len) {
    if (len > req_len) {
        len = req_len;
    }
    s_ep0_tx_ptr = data;
    s_ep0_tx_rem = len;
    ep0_send_chunk();
}

static void ep0_send_zlp(void) {
    s_ep0_tx_ptr = NULL;
    s_ep0_tx_rem = 0U;
    USB_DIEPTSIZ(0) = (1UL << 19) | 0UL;
    USB_DIEPCTL(0) |= EPCTL_CNAK | EPCTL_EPENA;
}

static void ep0_stall(void) {
    USB_DIEPCTL(0) |= EPCTL_STALL;
    ep0_arm_out();
}

static void ep1_arm_out_if_space(void) {
    if (!s_configured || s_ep1_out_armed) {
        return;
    }
    if (cdc_rx_free() < CDC_EP_MPS) {
        return; /* Hardware NAKs host Bulk OUT until RX ring drains (lossless flow control!) */
    }
    s_ep1_out_armed = 1U;
    USB_DOEPTSIZ(1) = (1UL << 19) | CDC_EP_MPS;
    USB_DOEPCTL(1) |= EPCTL_CNAK | EPCTL_EPENA;
}

static void ep1_flush_tx_locked(void) {
    if (s_configured && (s_ep1_tx_busy || (USB_DIEPCTL(1) & EPCTL_EPENA) != 0U)) {
        if ((USB_DIEPCTL(1) & EPCTL_EPENA) != 0U) {
            USB_DIEPCTL(1) |= EPCTL_SNAK;
            uint32_t g = 50000UL;
            while ((USB_DIEPINT(1) & (1UL << 6)) == 0U && --g > 0U) {
            }
            USB_DIEPCTL(1) |= EPCTL_EPDIS | EPCTL_SNAK;
            g = 50000UL;
            while ((USB_DIEPCTL(1) & EPCTL_EPENA) != 0U && --g > 0U) {
            }
        }
        /* Wait for AHB idle, then flush TX FIFO #1 (EP1 IN) */
        uint32_t g = 50000UL;
        while ((USB_GRSTCTL & (1UL << 31)) == 0U && --g > 0U) {
        }
        USB_GRSTCTL = (1UL << 6) | (1UL << 5);
        g = 50000UL;
        while ((USB_GRSTCTL & (1UL << 5)) != 0U && --g > 0U) {
        }
        USB_DIEPINT(1) = 0xFFUL;
    }
    s_tx_head      = 0U;
    s_tx_tail      = 0U;
    s_ep1_tx_busy  = 0U;
    s_ep1_zlp_need = 0U;
    s_tx_stalled   = 0U;
}

static void ep1_kick_tx_locked(void) {
    if (!s_configured || s_ep1_tx_busy) {
        return;
    }
    uint16_t head = s_tx_head;
    uint16_t tail = s_tx_tail;
    if (head == tail) {
        if (s_ep1_zlp_need) {
            s_ep1_zlp_need = 0U;
            s_ep1_tx_busy  = 1U;
            USB_DIEPTSIZ(1) = (1UL << 19) | 0UL;
            USB_DIEPCTL(1) |= EPCTL_CNAK | EPCTL_EPENA;
        }
        return;
    }

    uint8_t pkt[CDC_EP_MPS];
    uint16_t n = 0U;
    while (n < CDC_EP_MPS && tail != head) {
        pkt[n++] = s_tx_ring[tail];
        tail = (uint16_t)((tail + 1U) % CDC_TX_RING_SIZE);
    }
    s_tx_tail      = tail;
    s_ep1_tx_busy  = 1U;
    s_ep1_zlp_need = (n == CDC_EP_MPS && tail == head) ? 1U : 0U;

    USB_DIEPTSIZ(1) = (1UL << 19) | (uint32_t)n;
    USB_DIEPCTL(1) |= EPCTL_CNAK | EPCTL_EPENA;
    usb_fifo_write(1U, pkt, n);
}

static void handle_setup(void) {
    s_setup_count++;
    s_expect_line_coding = 0U;
    uint8_t  bmReqType = s_setup_pkt[0];
    uint8_t  bRequest  = s_setup_pkt[1];
    uint16_t wValue    = (uint16_t)s_setup_pkt[2] | ((uint16_t)s_setup_pkt[3] << 8);
    uint16_t wLength   = (uint16_t)s_setup_pkt[6] | ((uint16_t)s_setup_pkt[7] << 8);

    uint8_t req_type = bmReqType & 0x60U;

    if (req_type == 0x00U) {
        /* Standard USB Device / Interface Requests */
        if (bRequest == 0x06U) { /* GET_DESCRIPTOR */
            uint8_t desc_type = (uint8_t)(wValue >> 8);
            uint8_t desc_idx  = (uint8_t)(wValue & 0xFFU);
            if (desc_type == 0x01U) {
                ep0_start_in(k_dev_desc, sizeof(k_dev_desc), wLength);
                return;
            } else if (desc_type == 0x02U) {
                ep0_start_in(k_cfg_desc, sizeof(k_cfg_desc), wLength);
                return;
            } else if (desc_type == 0x03U) {
                if (desc_idx == 0U) { ep0_start_in(k_str_lang, sizeof(k_str_lang), wLength); return; }
                if (desc_idx == 1U) { ep0_start_in(k_str_mfg,  sizeof(k_str_mfg),  wLength); return; }
                if (desc_idx == 2U) { ep0_start_in(k_str_prod, sizeof(k_str_prod), wLength); return; }
                if (desc_idx == 3U) { ep0_start_in(k_str_ser,  sizeof(k_str_ser),  wLength); return; }
            }
            ep0_stall();
            return;
        } else if (bRequest == 0x05U) { /* SET_ADDRESS */
            uint32_t addr = (uint32_t)(wValue & 0x7FU);
            USB_DCFG = (USB_DCFG & ~(0x7FUL << 4)) | (addr << 4);
            ep0_send_zlp();
            return;
        } else if (bRequest == 0x09U) { /* SET_CONFIGURATION */
            s_configured    = (wValue != 0U) ? 1U : 0U;
            s_ep1_tx_busy   = 0U;
            s_ep1_zlp_need  = 0U;
            s_ep1_out_armed = 0U;
            s_tx_stalled    = 0U;
            if (s_configured) {
                /* Activate Bulk EP1 IN (TX FIFO 1), Bulk EP1 OUT, INT EP2 IN (TX FIFO 2) */
                USB_DIEPCTL(1) = EPCTL_USBAEP | (2UL << 18) | (1UL << 22) | EPCTL_SD0PID | CDC_EP_MPS;
                USB_DOEPCTL(1) = EPCTL_USBAEP | (2UL << 18) | EPCTL_SD0PID | CDC_EP_MPS;
                USB_DIEPCTL(2) = EPCTL_USBAEP | (3UL << 18) | (2UL << 22) | EPCTL_SD0PID | 8UL;
                USB_DAINTMSK  |= (1UL << 1) | (1UL << 17);
                ep1_arm_out_if_space();
            }
            ep0_send_zlp();
            return;
        } else if (bRequest == 0x00U) { /* GET_STATUS */
            static const uint8_t zero2[2] = { 0, 0 };
            ep0_start_in(zero2, 2U, wLength);
            return;
        } else if (bRequest == 0x08U) { /* GET_CONFIGURATION */
            uint8_t cfg = s_configured;
            ep0_start_in(&cfg, 1U, wLength);
            return;
        }
    } else if (req_type == 0x20U) {
        /* CDC Class-Specific Requests */
        if (bRequest == 0x20U) { /* SET_LINE_CODING (7-byte OUT data stage follows) */
            s_expect_line_coding = 1U;
            ep0_arm_out();
            return;
        } else if (bRequest == 0x21U) { /* GET_LINE_CODING */
            ep0_start_in(s_line_coding, sizeof(s_line_coding), wLength);
            return;
        } else if (bRequest == 0x22U) { /* SET_CONTROL_LINE_STATE (DTR = bit 0) */
            uint8_t new_dtr = (wValue & 1U) ? 1U : 0U;
            if (!new_dtr || (new_dtr && !s_dtr_active)) {
                /* Clear any orphaned EP1 IN transfer from previous host session */
                ep1_flush_tx_locked();
            }
            s_dtr_active = new_dtr;
            ep0_send_zlp();
            if (s_dtr_active) {
                ep1_arm_out_if_space();
                ep1_kick_tx_locked();
            }
            return;
        }
    }

    ep0_stall();
}

void OTG_FS_IRQHandler(void) {
    s_irq_count++;
    uint32_t g = USB_GINTSTS & USB_GINTMSK;

    if ((g & GINT_USBSUSP) != 0U) {
        USB_GINTSTS  = GINT_USBSUSP;
        s_dtr_active = 0U;
        ep1_flush_tx_locked();
    }

    if ((g & GINT_USBRST) != 0U) {
        s_rst_count++;
        USB_GINTSTS     = GINT_USBRST;
        s_configured    = 0U;
        s_dtr_active    = 0U;
        s_ep1_tx_busy   = 0U;
        s_ep1_zlp_need  = 0U;
        s_ep1_out_armed = 0U;
        s_tx_stalled    = 0U;
        s_ep0_tx_rem    = 0U;
        s_expect_line_coding = 0U;

        USB_DCFG      &= ~(0x7FUL << 4);
        USB_DAINTMSK   = (1UL << 0) | (1UL << 16);
        USB_DOEPMSK    = (1UL << 0) | (1UL << 3);
        USB_DIEPMSK    = (1UL << 0);
        USB_DIEPCTL(0) = 0UL; /* MPS=64 */
        USB_DOEPCTL(0) = 0UL;
        ep0_arm_out();
    }

    if ((g & GINT_ENUMDNE) != 0U) {
        USB_GINTSTS    = GINT_ENUMDNE;
        USB_DIEPCTL(0) &= ~3UL; /* 64-byte MPS */
        ep0_arm_out();
    }

    if ((g & GINT_RXFLVL) != 0U) {
        uint32_t grx    = USB_GRXSTSP;
        uint8_t  ep     = (uint8_t)(grx & 0x0FUL);
        uint16_t bcnt   = (uint16_t)((grx >> 4) & 0x7FFU);
        uint8_t  pktsts = (uint8_t)((grx >> 17) & 0x0FU);

        if (pktsts == 6U && ep == 0U && bcnt == 8U) {
            /* SETUP packet received */
            usb_fifo_read(s_setup_pkt, 8U);
        } else if (pktsts == 2U) {
            /* OUT data packet received */
            if (ep == 0U && s_expect_line_coding && bcnt == 7U) {
                usb_fifo_read(s_line_coding, 7U);
                s_expect_line_coding = 0U;
                ep0_send_zlp();
            } else if (ep == 1U && bcnt > 0U) {
                uint8_t tmp[CDC_EP_MPS];
                uint16_t n = (bcnt > CDC_EP_MPS) ? CDC_EP_MPS : bcnt;
                usb_fifo_read(tmp, n);
                if (bcnt > n) {
                    /* Drain any oversize/babble tail words safely without overflowing tmp[] */
                    usb_fifo_read(NULL, (uint16_t)(bcnt - n));
                }
                for (uint16_t i = 0U; i < n; ++i) {
                    uint16_t next = (uint16_t)((s_rx_head + 1U) % CDC_RX_RING_SIZE);
                    if (next != s_rx_tail) {
                        s_rx_ring[s_rx_head] = tmp[i];
                        if (tmp[i] == 0x03U) {
                            s_rx_has_ctrl_c = 1U;
                        }
                        __asm__ volatile("" ::: "memory");
                        s_rx_head = next;
                    }
                }
                if (s_tx_stalled) {
                    /* Host is actively talking on USB CDC again; clear stall latch */
                    s_tx_stalled = 0U;
                    ep1_kick_tx_locked();
                }
            } else if (bcnt > 0U) {
                usb_fifo_read(NULL, bcnt);
            }
        }
    }

    if ((g & GINT_OEPINT) != 0U) {
        uint32_t daint = (USB_DAINT & USB_DAINTMSK) >> 16;
        if ((daint & (1UL << 0)) != 0U) {
            uint32_t oep0 = USB_DOEPINT(0);
            USB_DOEPINT(0) = oep0;
            if ((oep0 & (1UL << 3)) != 0U) { /* STUP */
                handle_setup();
            } else if ((oep0 & (1UL << 0)) != 0U) { /* XFRC */
                ep0_arm_out();
            }
        }
        if ((daint & (1UL << 1)) != 0U) {
            uint32_t oep1 = USB_DOEPINT(1);
            USB_DOEPINT(1) = oep1;
            if ((oep1 & (1UL << 0)) != 0U) { /* XFRC */
                s_ep1_out_armed = 0U;
                ep1_arm_out_if_space();
            }
        }
    }

    if ((g & GINT_IEPINT) != 0U) {
        uint32_t daint = USB_DAINT & USB_DAINTMSK;
        if ((daint & (1UL << 0)) != 0U) {
            uint32_t iep0 = USB_DIEPINT(0);
            USB_DIEPINT(0) = iep0;
            if ((iep0 & (1UL << 0)) != 0U) { /* XFRC */
                if (s_ep0_tx_rem > 0U) {
                    ep0_send_chunk();
                } else {
                    ep0_arm_out();
                }
            }
        }
        if ((daint & (1UL << 1)) != 0U) {
            uint32_t iep1 = USB_DIEPINT(1);
            USB_DIEPINT(1) = iep1;
            if ((iep1 & (1UL << 0)) != 0U) { /* XFRC */
                s_ep1_tx_busy = 0U;
                s_tx_stalled  = 0U;
                ep1_kick_tx_locked();
            }
        }
    }
}

static void usb_busy_delay_ms(uint32_t ms) {
    /* ~480 MHz CPU, ~4 cycles/loop -> ~120,000 iters/ms */
    volatile uint32_t n = ms * 120000UL;
    while (n-- > 0U) {
        __asm__ volatile("nop");
    }
}

void usb_cdc_init(void) {
    /* 0. Ensure IRQ 101 is masked and not pending while reinitializing USB2 */
    NVIC_ICER[NVIC_IRQ_OTG_FS >> 5] = (1UL << (NVIC_IRQ_OTG_FS & 31U));
    NVIC_ICPR[NVIC_IRQ_OTG_FS >> 5] = (1UL << (NVIC_IRQ_OTG_FS & 31U));

    uint32_t already_retried = (*(volatile uint32_t *)BOOT_MAGIC_USB_RETRY_ADDR == BOOT_MAGIC_USB_RETRY_VAL) ? 1U : 0U;
    *(volatile uint32_t *)BOOT_MAGIC_USB_RETRY_ADDR = 0UL;

    /* 1. Ensure USB 3.3V regulator + voltage level detector are enabled & settled
     *    (critical on cold POR when VDD33USB has just ramped up!) */
    PWR->CR3 |= PWR_CR3_USB33DEN | PWR_CR3_USBREGEN;
    uint32_t guard = 4000000UL;
    while ((PWR->CR3 & PWR_CR3_USB33RDY) == 0U && --guard > 0U) {
    }
    usb_busy_delay_ms(20U);

    /* 2. Enable internal 48 MHz HSI48 + CRS SOF auto-trim & route to USB */
    RCC->CR |= RCC_CR_HSI48ON;
    guard = 4000000UL;
    while ((RCC->CR & RCC_CR_HSI48RDY) == 0U && --guard > 0U) {
    }
    RCC->D2CCIP2R = (RCC->D2CCIP2R & ~(3UL << 20)) | (3UL << 20); /* USBSEL = HSI48 */
    RCC->APB1HENR |= RCC_APB1HENR_CRSEN;
    (void)RCC->APB1HENR;
    CRS_CFGR = (3UL << 28) | (0x22UL << 16) | 47999UL; /* SYNCSRC=3 (USB2 SOF), 48 MHz / 1 kHz - 1 */
    CRS_CR   = (0x20UL << 8) | (1UL << 6) | (1UL << 5); /* TRIM=32 | AUTOTRIMEN | CEN */

    /* 3. Configure PA11 (DM) & PA12 (DP) as AF10 and disable ULPI sleep clock for WFI */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    RCC->AHB1ENR &= ~RCC_AHB1ENR_USB2ULPIEN;
    RCC->AHB1ENR |= RCC_AHB1ENR_USB2OTGEN;
    RCC_AHB1LPENR_REG = (RCC_AHB1LPENR_REG & ~RCC_AHB1ENR_USB2ULPIEN) | RCC_AHB1ENR_USB2OTGEN;
    (void)RCC->AHB1ENR;

    GPIOA->MODER   &= ~((3UL << (11U * 2U)) | (3UL << (12U * 2U)));
    GPIOA->MODER   |=  ((2UL << (11U * 2U)) | (2UL << (12U * 2U)));
    GPIOA->OSPEEDR |=  ((3UL << (11U * 2U)) | (3UL << (12U * 2U)));
    GPIOA->PUPDR   &= ~((3UL << (11U * 2U)) | (3UL << (12U * 2U)));
    GPIOA->AFRH    &= ~((0xFUL << ((11U - 8U) * 4U)) | (0xFUL << ((12U - 8U) * 4U)));
    GPIOA->AFRH    |=  ((10UL  << ((11U - 8U) * 4U)) | (10UL  << ((12U - 8U) * 4U)));

    /* 4. Hard-reset USB2, power up embedded FS PHY BEFORE CSRST, and force Device Mode
     *    (retry once on cold POR if CMOD takes an extra cycle to drop from Host to Device) */
    for (uint32_t attempt = 0U; attempt < 2U; ++attempt) {
        RCC_AHB1RSTR_REG |= RCC_AHB1ENR_USB2OTGEN;
        usb_busy_delay_ms(5U);
        RCC_AHB1RSTR_REG &= ~RCC_AHB1ENR_USB2OTGEN;
        usb_busy_delay_ms(5U);

        /* Power up embedded FS PHY transceiver FIRST so 48 MHz PHY clock is active for CSRST */
        USB_PCGCCTL  = 0UL;
        USB_GUSBCFG |= (1UL << 6); /* PHYSEL = internal FS PHY */
        USB_GCCFG    = (1UL << 16); /* PWRDWN=1, VBDEN=0 */
        usb_busy_delay_ms(5U);

        /* Core soft reset */
        guard = 2000000UL;
        while ((USB_GRSTCTL & (1UL << 31)) == 0U && --guard > 0U) {
        }
        USB_GRSTCTL |= (1UL << 0); /* CSRST */
        guard = 2000000UL;
        while ((USB_GRSTCTL & (1UL << 0)) != 0U && --guard > 0U) {
        }
        usb_busy_delay_ms(10U);

        /* Re-assert PHY power, disable VBUS sensing, override B-session valid */
        USB_PCGCCTL  = 0UL;
        USB_GCCFG    = (1UL << 16); /* PWRDWN=1, VBDEN=0 */
        USB_GOTGCTL |= (1UL << 6) | (1UL << 7); /* BVALOEN | BVALOVAL */

        /* Force Device Mode (FDMOD=1, FHMOD=0) */
        USB_GUSBCFG = (USB_GUSBCFG & ~(1UL << 29)) | (1UL << 6) | (1UL << 30);

        /* Wait until hardware ACTUALLY enters Device Mode (CMOD == 0) */
        for (uint32_t ms = 0U; ms < 100U; ++ms) {
            if ((USB_GINTSTS & 1UL) == 0U) {
                break;
            }
            usb_busy_delay_ms(1U);
        }
        if ((USB_GINTSTS & 1UL) == 0U) {
            break;
        }
        usb_busy_delay_ms(20U);
    }

    /* STM32H743 Rev V cold-POR erratum workaround: on fresh POR, PWR->CR3
     * USB33DEN latches for the first time and USB2_OTG_FS may stay clamped in
     * Host Mode (CMOD=1) until a 2 ms SYSRESETREQ executes with PWR->CR3
     * already latched. Perform at most ONE guarded soft-reset so cold plug-in
     * enumerates USB CDC 100% reliably without ever looping. */
    if ((USB_GINTSTS & 1UL) != 0U && !already_retried) {
        *(volatile uint32_t *)BOOT_MAGIC_USB_RETRY_ADDR = BOOT_MAGIC_USB_RETRY_VAL;
        __asm__ volatile("dsb\nisb" ::: "memory");
        board_reset();
    }

    /* Program Device-Mode-Only TRDT=6 (for HCLK=240 MHz) AFTER CMOD == 0 */
    USB_GUSBCFG = (USB_GUSBCFG & ~(0xFUL << 10)) | (6UL << 10);
    usb_busy_delay_ms(25U);

    /* Restart PHY clock & hold soft-disconnect >=150 ms so Windows xHCI always
     * cleanly tears down ROM DFU (0483:df11) before enumerating CDC (1209:5301) */
    USB_PCGCCTL = 0UL;
    USB_DCTL   |= (1UL << 1); /* SDIS=1 */
    usb_busy_delay_ms(150U);

    /* Full-Speed device, allocate 4 KB FIFO RAM (1024 words) */
    USB_DCFG      = 3UL; /* DSPD = Full Speed */
    USB_GRXFSIZ   = 128UL;
    USB_DIEPTXF0  = (64UL  << 16) | 128UL;
    USB_DIEPTXF(0)= (128UL << 16) | 192UL;
    USB_DIEPTXF(1)= (32UL  << 16) | 320UL;

    /* Flush all FIFOs */
    USB_GRSTCTL = (0x10UL << 6) | (1UL << 5) | (1UL << 4);
    guard = 2000000UL;
    while ((USB_GRSTCTL & ((1UL << 5) | (1UL << 4))) != 0U && --guard > 0U) {
    }

    /* Clear pending interrupts, unmask core events, enable NVIC IRQ 101 */
    USB_GINTSTS = 0xFFFFFFFFUL;
    USB_GINTMSK = GINT_RXFLVL | GINT_USBSUSP | GINT_USBRST | GINT_ENUMDNE | GINT_IEPINT | GINT_OEPINT;
    USB_GAHBCFG = (1UL << 0); /* GINTMSK */
    NVIC_ISER[NVIC_IRQ_OTG_FS >> 5] = (1UL << (NVIC_IRQ_OTG_FS & 31U));

    /* Release soft-disconnect -> pull D+ high to trigger Windows enumeration! */
    USB_DCTL &= ~(1UL << 1);
}

void usb_cdc_disconnect(void) {
    /* Force D+ pull-up LOW for 150 ms before DFU/reset so Windows xHCI cleanly
     * drops the CDC device (1209:5301) before ROM DFU (0483:df11) enumerates. */
    NVIC_ICER[NVIC_IRQ_OTG_FS >> 5] = (1UL << (NVIC_IRQ_OTG_FS & 31U));
    s_configured = 0U;
    s_dtr_active = 0U;
    USB_DCTL |= (1UL << 1); /* SDIS=1 */
    usb_busy_delay_ms(150U);
}

void usb_cdc_get_debug(uint32_t out[6]) {
    out[0] = RCC->CR;
    out[1] = RCC->D2CCIP2R;
    out[2] = USB_GUSBCFG;
    out[3] = USB_DCTL;
    out[4] = USB_GINTSTS;
    out[5] = (s_irq_count << 16) | (s_rst_count << 8) | (s_setup_count & 0xFFU);
}

int usb_cdc_is_connected(void) {
    return (s_configured && s_dtr_active) ? 1 : 0;
}

int usb_cdc_try_getc(void) {
    if (s_rx_head != s_rx_tail) {
        int ch = (int)s_rx_ring[s_rx_tail];
        __asm__ volatile("" ::: "memory");
        s_rx_tail = (uint16_t)((s_rx_tail + 1U) % CDC_RX_RING_SIZE);
        if (!s_ep1_out_armed && s_configured && cdc_rx_free() >= CDC_EP_MPS) {
            uint32_t key = usb_irq_lock();
            ep1_arm_out_if_space();
            usb_irq_unlock(key);
        }
        return ch;
    }
    return -1;
}

int usb_cdc_consume_if(uint8_t target) {
    if (target == 0x03U && !s_rx_has_ctrl_c) {
        return 0;
    }
    uint16_t head = s_rx_head;
    uint16_t tail = s_rx_tail;
    if (head == tail) {
        if (target == 0x03U) {
            s_rx_has_ctrl_c = 0U;
        }
        return 0;
    }
    uint16_t cur = tail;
    while (cur != head) {
        if (s_rx_ring[cur] == target) {
            uint16_t next = (uint16_t)((cur + 1U) % CDC_RX_RING_SIZE);
            __asm__ volatile("" ::: "memory");
            s_rx_tail = next;
            if (target == 0x03U) {
                /* Keep flag set only if another Ctrl-C remains buffered ahead of next */
                uint8_t more = 0U;
                uint16_t scan = next;
                while (scan != head) {
                    if (s_rx_ring[scan] == 0x03U) {
                        more = 1U;
                        break;
                    }
                    scan = (uint16_t)((scan + 1U) % CDC_RX_RING_SIZE);
                }
                s_rx_has_ctrl_c = more;
            }
            if (!s_ep1_out_armed && s_configured && cdc_rx_free() >= CDC_EP_MPS) {
                uint32_t key = usb_irq_lock();
                ep1_arm_out_if_space();
                usb_irq_unlock(key);
            }
            return 1;
        }
        cur = (uint16_t)((cur + 1U) % CDC_RX_RING_SIZE);
    }
    if (target == 0x03U) {
        s_rx_has_ctrl_c = 0U;
    }
    return 0;
}

void usb_cdc_write(const uint8_t *buf, size_t len) {
    if (!usb_cdc_is_connected() || s_tx_stalled || buf == NULL || len == 0U) {
        return;
    }
    size_t i = 0U;
    uint32_t last_progress_ms = board_millis();
    while (i < len) {
        uint32_t key = usb_irq_lock();
        if (!usb_cdc_is_connected() || s_tx_stalled) {
            usb_irq_unlock(key);
            return;
        }
        size_t pushed = 0U;
        while (i < len) {
            uint16_t next = (uint16_t)((s_tx_head + 1U) % CDC_TX_RING_SIZE);
            if (next == s_tx_tail) {
                break;
            }
            s_tx_ring[s_tx_head] = buf[i++];
            s_tx_head = next;
            pushed++;
        }
        ep1_kick_tx_locked();
        if (pushed == 0U && i < len && s_ep1_tx_busy &&
            (uint32_t)(board_millis() - last_progress_ms) >= 250U) {
            /* Host stopped reading EP1 IN while an IN packet is still in flight;
             * latch stall atomically under IRQ lock so XFRC cannot race and wedge TX. */
            s_tx_stalled = 1U;
            usb_irq_unlock(key);
            return;
        }
        usb_irq_unlock(key);
        if (pushed > 0U) {
            last_progress_ms = board_millis();
        } else if (i < len) {
            __asm__ volatile("wfi");
        }
    }
}
