#pragma once
#include <cstdint>
#include <cstring>

namespace usb_cdc {

static constexpr uint32_t RCC_BASE    = 0x40023800UL;
static constexpr uint32_t GPIOA_BASE  = 0x40020000UL;
static constexpr uint32_t OTG_FS_BASE = 0x50000000UL;

#define USB_REG32(addr) (*(volatile uint32_t*)(addr))

#define OTG_GUSBCFG     USB_REG32(OTG_FS_BASE + 0x00C)
#define OTG_GRSTCTL     USB_REG32(OTG_FS_BASE + 0x010)
#define OTG_GINTSTS     USB_REG32(OTG_FS_BASE + 0x014)
#define OTG_GRXSTSP     USB_REG32(OTG_FS_BASE + 0x020)
#define OTG_GRXFSIZ     USB_REG32(OTG_FS_BASE + 0x024)
#define OTG_DIEPTXF0    USB_REG32(OTG_FS_BASE + 0x028)
#define OTG_GCCFG       USB_REG32(OTG_FS_BASE + 0x038)
#define OTG_DIEPTXF(n)  USB_REG32(OTG_FS_BASE + 0x104 + ((n) - 1) * 4)

#define OTG_DCFG        USB_REG32(OTG_FS_BASE + 0x800)
#define OTG_DCTL        USB_REG32(OTG_FS_BASE + 0x804)

#define OTG_DIEPCTL(n)  USB_REG32(OTG_FS_BASE + 0x900 + (n) * 0x20)
#define OTG_DIEPINT(n)  USB_REG32(OTG_FS_BASE + 0x908 + (n) * 0x20)
#define OTG_DIEPTSIZ(n) USB_REG32(OTG_FS_BASE + 0x910 + (n) * 0x20)
#define OTG_DTXFSTS(n)  USB_REG32(OTG_FS_BASE + 0x918 + (n) * 0x20)

#define OTG_DOEPCTL(n)  USB_REG32(OTG_FS_BASE + 0xB00 + (n) * 0x20)
#define OTG_DOEPINT(n)  USB_REG32(OTG_FS_BASE + 0xB08 + (n) * 0x20)
#define OTG_DOEPTSIZ(n) USB_REG32(OTG_FS_BASE + 0xB10 + (n) * 0x20)

#define OTG_FIFO(n)     USB_REG32(OTG_FS_BASE + 0x1000 + (n) * 0x1000)

alignas(4) static const uint8_t dev_desc[] = {
    18, 0x01, 0x00, 0x02, 0x02, 0x02, 0x00, 64,
    0x83, 0x04, 0x40, 0x57, 0x00, 0x02, 1, 2, 3, 1
};

alignas(4) static const uint8_t cfg_desc[] = {
    9, 0x02, 67, 0, 2, 1, 0, 0xC0, 50,
    9, 0x04, 0, 0, 1, 0x02, 0x02, 0x01, 0,
    5, 0x24, 0x00, 0x10, 0x01,
    5, 0x24, 0x01, 0x00, 1,
    4, 0x24, 0x02, 0x02,
    5, 0x24, 0x06, 0, 1,
    7, 0x05, 0x82, 0x03, 8, 0, 16,
    9, 0x04, 1, 0, 2, 0x0A, 0x00, 0x00, 0,
    7, 0x05, 0x01, 0x02, 64, 0, 0,
    7, 0x05, 0x81, 0x02, 64, 0, 0
};

alignas(4) static const uint8_t str_lang[] = { 4, 0x03, 0x09, 0x04 };
alignas(4) static const uint8_t str_mfg[]  = { 12, 0x03, 'S',0,'T',0,'M',0,'3',0,'2',0 };
alignas(4) static const uint8_t str_prod[] = { 24, 0x03, 'W',0,'i',0,'n',0,'d',0,' ',0,'T',0,'u',0,'n',0,'n',0,'e',0,'l',0 };

alignas(4) static uint8_t line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 };
static volatile bool configured = false;
static volatile bool dtr_active = false;
static uint8_t setup_pkt[8];

static volatile uint8_t target_obs_x = 22;
static volatile uint8_t target_obs_y = 14;
static volatile int8_t  wheel_aoa_offset = 0;

inline void write_fifo(uint8_t ep, const uint8_t* data, uint16_t len) {
    uint32_t words = (len + 3U) / 4U;
    for (uint32_t i = 0; i < words; ++i) {
        uint32_t w = 0;
        std::memcpy(&w, data + i * 4U, (len - i * 4U >= 4U) ? 4U : (len - i * 4U));
        OTG_FIFO(ep) = w;
    }
}

inline void ep0_send(const uint8_t* data, uint16_t len) {
    if (len > 64) len = 64;
    OTG_DIEPINT(0)  = 0xFF;
    OTG_DIEPTSIZ(0) = (1U << 19) | len;
    OTG_DIEPCTL(0) |= (1U << 31) | (1U << 26);
    if (len > 0) write_fifo(0, data, len);
}

inline void ep0_prepare_out() {
    OTG_DOEPTSIZ(0) = (3U << 29) | (1U << 19) | 64U;
    OTG_DOEPCTL(0) |= (1U << 31) | (1U << 26);
}

inline void init() {
    uint32_t pllcfgr = USB_REG32(RCC_BASE + 0x04);
    pllcfgr = (pllcfgr & ~(0xFU << 24)) | (7U << 24);
    USB_REG32(RCC_BASE + 0x04) = pllcfgr;

    USB_REG32(RCC_BASE + 0x30) |= (1U << 0);
    USB_REG32(RCC_BASE + 0x34) |= (1U << 7);

    USB_REG32(GPIOA_BASE + 0x00) &= ~((3U << 22) | (3U << 24));
    USB_REG32(GPIOA_BASE + 0x00) |=  ((2U << 22) | (2U << 24));
    USB_REG32(GPIOA_BASE + 0x24) &= ~((0xFU << 12) | (0xFU << 16));
    USB_REG32(GPIOA_BASE + 0x24) |=  ((10U << 12) | (10U << 16));

    OTG_GUSBCFG |= (1U << 30) | (1U << 6);
    for (volatile int i = 0; i < 100000; ++i);
    OTG_GRSTCTL |= (1U << 0);
    while (OTG_GRSTCTL & (1U << 0));

    OTG_GCCFG = (1U << 16) | (1U << 21);
    OTG_DCFG  = (3U << 0);

    OTG_GRXFSIZ    = 128;
    OTG_DIEPTXF0   = (64U << 16) | 128U;
    OTG_DIEPTXF(1) = (64U << 16) | 192U;
    OTG_DIEPTXF(2) = (32U << 16) | 256U;

    OTG_DCTL &= ~(1U << 1);
}

inline void poll() {
    uint32_t gint = OTG_GINTSTS;

    if (gint & ((1U << 12) | (1U << 11))) {
        OTG_GINTSTS = (1U << 12) | (1U << 11);
        if (gint & (1U << 12)) {
            configured = false;
            dtr_active = false;
            OTG_DCFG &= ~(0x7FU << 4);
            ep0_prepare_out();
        }
    }

    if (gint & (1U << 13)) {
        OTG_GINTSTS = (1U << 13);
        OTG_DIEPCTL(0) = 0;
        ep0_prepare_out();
    }

    if (gint & (1U << 4)) {
        uint32_t status = OTG_GRXSTSP;
        uint8_t  ep     = status & 0x0F;
        uint16_t bcnt   = (status >> 4) & 0x7FF;
        uint8_t  pktsts = (status >> 17) & 0x0F;

        uint32_t words = (bcnt + 3U) / 4U;
        uint32_t buf[16];
        for (uint32_t i = 0; i < words && i < 16; ++i) buf[i] = OTG_FIFO(0);

        if (ep == 0 && pktsts == 6 && bcnt == 8) {
            std::memcpy(setup_pkt, buf, 8);
        } else if (ep == 1 && pktsts == 2) {
            const uint8_t* rx = reinterpret_cast<const uint8_t*>(buf);
            if (bcnt >= 5 && rx[0] == 0xBB && rx[1] == 0x66) {
                target_obs_x     = rx[2];
                target_obs_y     = rx[3];
                wheel_aoa_offset = static_cast<int8_t>(rx[4]);
            }
            OTG_DOEPTSIZ(1) = (1U << 19) | 64U;
            OTG_DOEPCTL(1) |= (1U << 31) | (1U << 26);
        }
    }

    if (OTG_DOEPINT(0) & (1U << 3)) {
        OTG_DOEPINT(0) = (1U << 3);
        uint8_t bmReq = setup_pkt[0];
        uint8_t bReq  = setup_pkt[1];
        uint16_t wVal = setup_pkt[2] | (setup_pkt[3] << 8);
        uint16_t wLen = setup_pkt[6] | (setup_pkt[7] << 8);

        if (bmReq == 0x80 && bReq == 0x06) {
            uint8_t desc_type = wVal >> 8;
            uint8_t desc_idx  = wVal & 0xFF;
            if (desc_type == 1) ep0_send(dev_desc, wLen < 18 ? wLen : 18);
            else if (desc_type == 2) {
                if (wLen <= 9) ep0_send(cfg_desc, 9);
                else {
                    ep0_send(cfg_desc, 64);
                    uint32_t guard = 0;
                    while ((OTG_DIEPCTL(0) & (1U << 31)) && (++guard < 50000U));
                    ep0_send(cfg_desc + 64, 3);
                }
            } else if (desc_type == 3) {
                if (desc_idx == 0) ep0_send(str_lang, 4);
                else if (desc_idx == 1) ep0_send(str_mfg, 12);
                else ep0_send(str_prod, 24);
            } else ep0_send(nullptr, 0);
        } else if (bmReq == 0x00 && bReq == 0x05) {
            OTG_DCFG = (OTG_DCFG & ~(0x7FU << 4)) | ((wVal & 0x7FU) << 4);
            ep0_send(nullptr, 0);
        } else if (bmReq == 0x00 && bReq == 0x09) {
            OTG_GRSTCTL = (1U << 10) | (1U << 5);
            while (OTG_GRSTCTL & (1U << 5));
            OTG_DIEPINT(1)  = 0xFF;
            OTG_DIEPCTL(1)  = (1U << 28) | (1U << 22) | (2U << 18) | (1U << 15) | 64U;
            OTG_DOEPCTL(1)  = (1U << 31) | (1U << 28) | (1U << 26) | (2U << 18) | (1U << 15) | 64U;
            OTG_DOEPTSIZ(1) = (1U << 19) | 64U;
            configured = true;
            ep0_send(nullptr, 0);
        } else if (bmReq == 0xA1 && bReq == 0x21) {
            ep0_send(line_coding, 7);
        } else if (bmReq == 0x21 && bReq == 0x22) {
            dtr_active = (wVal & 0x01) != 0;
            ep0_send(nullptr, 0);
        } else {
            ep0_send(nullptr, 0);
        }
        ep0_prepare_out();
    }
}

// 4 byte başlık + 1792 byte kare + 12 byte aerodinamik telemetri (aoa, cl, cd) = 1808 byte
inline void send_frame(const uint8_t* frame_buf, uint16_t len, float aoa_deg, float cl, float cd) {
    if (!configured || !dtr_active) return;

    alignas(4) static uint8_t pkt[4 + 1792 + 12] = { 0xAA, 0x55, 0xAA, 0x55 };
    std::memcpy(pkt + 4, frame_buf, len);
    std::memcpy(pkt + 4 + len,     &aoa_deg, 4);
    std::memcpy(pkt + 4 + len + 4, &cl,      4);
    std::memcpy(pkt + 4 + len + 8, &cd,      4);
    uint16_t total = 4 + len + 12;

    uint16_t offset = 0;
    uint32_t timeout = 0;
    while (offset < total) {
        poll();
        if (!configured || !dtr_active) return;

        if ((OTG_DIEPCTL(1) & (1U << 31)) || ((OTG_DTXFSTS(1) & 0xFFFFU) < 16U)) {
            if (++timeout > 4000U) return;
            continue;
        }
        timeout = 0;

        uint16_t chunk = (total - offset > 64) ? 64 : (total - offset);
        OTG_DIEPINT(1)  = 0xFF;
        OTG_DIEPTSIZ(1) = (1U << 19) | chunk;
        OTG_DIEPCTL(1) |= (1U << 31) | (1U << 26);
        write_fifo(1, pkt + offset, chunk);
        offset += chunk;
    }
}

} // namespace usb_cdc
