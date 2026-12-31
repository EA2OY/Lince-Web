/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Driver Universal USB-Ethernet (AX88179 nativo + ASIX + RTL8152 + CDC-ECM/NCM/RNDIS)
 * conectado a LwIP / esp_netif con cliente DHCP automático y prioridad Ethernet sobre WiFi.
 */
#include "link_eth.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_heap_caps.h"

#include "usbh_core.h"
#include "usbh_asix.h"
#include "usbh_rtl8152.h"
#include "usbh_cdc_ecm.h"
#include "usbh_cdc_ncm.h"
#include "usbh_rndis.h"

static const char *TAG = "LINK_ETH";

static link_eth_status_t s_st = {0};
static esp_netif_t      *s_eth_netif = NULL;

typedef enum {
    ETH_DRV_NONE = 0,
    ETH_DRV_AX88179,
    ETH_DRV_ASIX,
    ETH_DRV_RTL8152,
    ETH_DRV_ECM,
    ETH_DRV_NCM,
    ETH_DRV_RNDIS,
} eth_drv_t;

static volatile eth_drv_t s_active_drv = ETH_DRV_NONE;

/* ---- Driver nativo ASIX AX88179 (0B95:1790) / AX88178A (0B95:178A) ---- */
#define AX179_ACCESS_MAC         0x01
#define AX179_ACCESS_PHY         0x02
#define AX179_PHY_ID             0x03
#define AX179_REG_PLSR           0x02 /* Physical Link Status Register */
#define AX179_REG_NODE_ID        0x10 /* 6-byte MAC */
#define AX179_REG_RX_CTL         0x0B
#define AX179_REG_MEDIUM_STATUS  0x22
#define AX179_REG_PHYPWR_RSTCTL  0x26
#define AX179_REG_CLK_SELECT     0x33
#define AX179_REG_PAUSE_WATERLVL_HI 0x54
#define AX179_REG_PAUSE_WATERLVL_LO 0x55

typedef struct {
    struct usbh_hubport           *hport;
    struct usb_endpoint_descriptor *bulkin;
    struct usb_endpoint_descriptor *bulkout;
    uint8_t                       *rx_buf;
    uint8_t                       *tx_buf;
    volatile bool                  running;
} ax179_dev_t;

static ax179_dev_t s_ax179 = {0};

static int ax179_read_cmd(struct usbh_hubport *hp, uint8_t cmd, uint16_t val, uint16_t idx, void *buf, uint16_t len)
{
    uint8_t *tmp = heap_caps_calloc(1, len < 16 ? 16 : len, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!tmp) return -1;
    struct usb_setup_packet *s = hp->setup;
    s->bmRequestType = USB_REQUEST_DIR_IN | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_DEVICE;
    s->bRequest      = cmd;
    s->wValue        = val;
    s->wIndex        = idx;
    s->wLength       = len;
    int rc = usbh_control_transfer(hp, s, tmp);
    if (rc >= 0 && buf && len > 0) memcpy(buf, tmp, len);
    free(tmp);
    return rc;
}

static int ax179_write_cmd(struct usbh_hubport *hp, uint8_t cmd, uint16_t val, uint16_t idx, const void *buf, uint16_t len)
{
    uint8_t *tmp = NULL;
    if (len > 0) {
        tmp = heap_caps_calloc(1, len < 16 ? 16 : len, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (!tmp) return -1;
        if (buf) memcpy(tmp, buf, len);
    }
    struct usb_setup_packet *s = hp->setup;
    s->bmRequestType = USB_REQUEST_DIR_OUT | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_DEVICE;
    s->bRequest      = cmd;
    s->wValue        = val;
    s->wIndex        = idx;
    s->wLength       = len;
    int rc = usbh_control_transfer(hp, s, tmp);
    free(tmp);
    return rc;
}

static void eth_ip_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base;
    if (id == IP_EVENT_ETH_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        snprintf(s_st.ip, sizeof(s_st.ip), IPSTR, IP2STR(&ev->ip_info.ip));
        ESP_LOGI(TAG, "USB-Ethernet IP obtenida: %s (%s)", s_st.ip, s_st.driver);
    } else if (id == IP_EVENT_ETH_LOST_IP) {
        s_st.ip[0] = '\0';
    }
}

static esp_err_t eth_netif_tx(void *h, void *buffer, size_t len)
{
    (void)h;
    if (!buffer || len == 0 || len > 1536) return ESP_ERR_INVALID_ARG;
    s_st.tx_pkts++;
    switch (s_active_drv) {
    case ETH_DRV_AX88179: {
        if (!s_ax179.running || !s_ax179.hport || !s_ax179.bulkout || !s_ax179.tx_buf) return ESP_FAIL;
        uint32_t hdr1 = (uint32_t)len;
        uint32_t hdr2 = 0;
        memcpy(s_ax179.tx_buf, &hdr1, 4);
        memcpy(s_ax179.tx_buf + 4, &hdr2, 4);
        memcpy(s_ax179.tx_buf + 8, buffer, len);
        struct usbh_urb urb = {0};
        usbh_bulk_urb_fill(&urb, s_ax179.hport, s_ax179.bulkout, s_ax179.tx_buf, (uint32_t)(len + 8), 200, NULL, NULL);
        return (usbh_submit_urb(&urb) >= 0) ? ESP_OK : ESP_FAIL;
    }
    default:
        return ESP_FAIL;
    }
}

static void eth_netif_rx_free(void *h, void *buffer) { (void)h; free(buffer); }

static void eth_deliver_rx(const uint8_t *buf, uint32_t len)
{
    if (!s_eth_netif || !buf || len < 14 || len > 1600) return;
    uint8_t *cp = malloc(len);
    if (!cp) return;
    memcpy(cp, buf, len);
    s_st.rx_pkts++;
    if (esp_netif_receive(s_eth_netif, cp, len, NULL) != ESP_OK) {
        free(cp);
    }
}

static void eth_bring_up(eth_drv_t drv, const char *name, uint16_t vid, uint16_t pid, const uint8_t mac[6])
{
    s_active_drv = drv;
    s_st.connected = true;
    s_st.vid = vid;
    s_st.pid = pid;
    strncpy(s_st.driver, name, sizeof(s_st.driver) - 1);
    memcpy(s_st.mac, mac, 6);
    ESP_LOGI(TAG, "USB-Ethernet conectado: %s (%04X:%04X) MAC=%02X:%02X:%02X:%02X:%02X:%02X",
             s_st.driver, vid, pid, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    if (s_eth_netif) {
        esp_netif_set_mac(s_eth_netif, (uint8_t *)mac);
        esp_netif_action_start(s_eth_netif, NULL, 0, NULL);
    }
}

static void eth_set_link(bool up)
{
    if (s_st.link_up == up) return;
    s_st.link_up = up;
    ESP_LOGI(TAG, "USB-Ethernet enlace %s (%s)", up ? "UP (cable RJ45 conectado)" : "DOWN (sin cable)", s_st.driver);
    if (s_eth_netif) {
        if (up) esp_netif_action_connected(s_eth_netif, NULL, 0, NULL);
        else {
            s_st.ip[0] = '\0';
            esp_netif_action_disconnected(s_eth_netif, NULL, 0, NULL);
        }
    }
}

static void eth_bring_down(void)
{
    eth_set_link(false);
    s_active_drv = ETH_DRV_NONE;
    s_st.connected = false;
    s_st.ip[0] = '\0';
    if (s_eth_netif) esp_netif_action_stop(s_eth_netif, NULL, 0, NULL);
}

/* ---- Tarea RX + Link Monitor para ASIX AX88179 (0B95:1790) ---- */
static void ax179_rx_task(void *arg)
{
    (void)arg;
    uint32_t last_lnk_ms = 0;
    while (s_ax179.running && s_ax179.hport) {
        uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        if (now - last_lnk_ms >= 1000) {
            last_lnk_ms = now;
            uint8_t plsr = 0;
            if (ax179_read_cmd(s_ax179.hport, AX179_ACCESS_MAC, AX179_REG_PLSR, 1, &plsr, 1) >= 0) {
                bool up = (plsr & 0x07) != 0; /* Bit 0=USBFS, 1=USBHS, 2=USBSS / link */
                uint16_t bmsr = 0;
                if (ax179_read_cmd(s_ax179.hport, AX179_ACCESS_PHY, AX179_PHY_ID, 0x01, &bmsr, 2) >= 0) {
                    up = (bmsr & 0x0004) != 0; /* PHY BMSR Link Status bit */
                }
                eth_set_link(up);
            }
        }
        if (s_st.link_up && s_ax179.bulkin && s_ax179.rx_buf) {
            struct usbh_urb urb = {0};
            usbh_bulk_urb_fill(&urb, s_ax179.hport, s_ax179.bulkin, s_ax179.rx_buf, 2048, 80, NULL, NULL);
            if (usbh_submit_urb(&urb) >= 0 && urb.actual_length > 8) {
                /* AX88179 RX footer: últimos 4 bytes contienen pkt_cnt y hdr_off */
                uint32_t rx_hdr = 0;
                memcpy(&rx_hdr, s_ax179.rx_buf + urb.actual_length - 4, 4);
                uint16_t pkt_cnt = (uint16_t)(rx_hdr & 0xFFFF);
                uint16_t hdr_off = (uint16_t)(rx_hdr >> 16);
                uint32_t pos = 0;
                for (uint16_t i = 0; i < pkt_cnt && hdr_off + i * 4 + 4 <= urb.actual_length; i++) {
                    uint32_t ph = 0;
                    memcpy(&ph, s_ax179.rx_buf + hdr_off + i * 4, 4);
                    uint16_t plen = (uint16_t)((ph >> 16) & 0x1FFF);
                    if (plen >= 14 && pos + 2 + plen <= hdr_off) {
                        eth_deliver_rx(s_ax179.rx_buf + pos + 2, plen);
                    }
                    pos += ((plen + 7u) & ~7u);
                }
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(150));
        }
    }
    vTaskDelete(NULL);
}

static int ax179_connect(struct usbh_hubport *hport, uint8_t intf)
{
    struct usbh_interface_altsetting *as = &hport->config.intf[intf].altsetting[0];
    s_ax179.hport = hport;
    s_ax179.bulkin = NULL;
    s_ax179.bulkout = NULL;
    for (int e = 0; e < as->intf_desc.bNumEndpoints && e < CONFIG_USBHOST_MAX_ENDPOINTS; e++) {
        struct usb_endpoint_descriptor *ep = &as->ep[e].ep_desc;
        if (USB_GET_ENDPOINT_TYPE(ep->bmAttributes) == USB_ENDPOINT_TYPE_BULK) {
            if (ep->bEndpointAddress & 0x80) s_ax179.bulkin = ep;
            else s_ax179.bulkout = ep;
        }
    }
    if (!s_ax179.bulkin || !s_ax179.bulkout) return -1;

    /* Encender PHY interno y configurar RX/TX básico */
    uint16_t val16 = 0;
    ax179_write_cmd(hport, AX179_ACCESS_MAC, AX179_REG_PHYPWR_RSTCTL, 2, &val16, 2);
    val16 = 0x0020; /* IP_RL */
    ax179_write_cmd(hport, AX179_ACCESS_MAC, AX179_REG_PHYPWR_RSTCTL, 2, &val16, 2);
    vTaskDelay(pdMS_TO_TICKS(120));
    uint8_t clk = 0x03; /* BCS | ACS */
    ax179_write_cmd(hport, AX179_ACCESS_MAC, AX179_REG_CLK_SELECT, 1, &clk, 1);
    val16 = 0x0336; /* Medium: RE | FD | RFC | TFC | PS */
    ax179_write_cmd(hport, AX179_ACCESS_MAC, AX179_REG_MEDIUM_STATUS, 2, &val16, 2);
    val16 = 0x0098; /* RX_CTL: START | AB | AMALL | DROPCRCERR */
    ax179_write_cmd(hport, AX179_ACCESS_MAC, AX179_REG_RX_CTL, 2, &val16, 2);

    uint8_t mac[6] = { 0x02, 0x73, 0x00, 0xEA, 0x20, 0x79 };
    (void)ax179_read_cmd(hport, AX179_ACCESS_MAC, AX179_REG_NODE_ID, 6, mac, 6);

    if (!s_ax179.rx_buf) s_ax179.rx_buf = heap_caps_calloc(1, 2048, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!s_ax179.tx_buf) s_ax179.tx_buf = heap_caps_calloc(1, 1600, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    s_ax179.running = true;
    eth_bring_up(ETH_DRV_AX88179, "ASIX AX88179", hport->device_desc.idVendor, hport->device_desc.idProduct, mac);
    xTaskCreatePinnedToCore(ax179_rx_task, "ax179_rx", 4096, NULL, 4, NULL, 0);
    return 0;
}

static int ax179_disconnect(struct usbh_hubport *hport, uint8_t intf)
{
    (void)hport; (void)intf;
    s_ax179.running = false;
    vTaskDelay(pdMS_TO_TICKS(100));
    s_ax179.hport = NULL;
    eth_bring_down();
    return 0;
}

static const uint16_t s_ax179_ids[][2] = {
    { 0x0B95, 0x1790 }, /* ASIX AX88179 Gigabit */
    { 0x0B95, 0x178A }, /* ASIX AX88178A */
    { 0, 0 }
};

static const struct usbh_class_driver s_ax179_drv = {
    .driver_name = "ax88179",
    .connect     = ax179_connect,
    .disconnect  = ax179_disconnect,
};

CLASS_INFO_DEFINE const struct usbh_class_info lince_ax88179_class_info = {
    .match_flags = USB_CLASS_MATCH_VID_PID,
    .id_table    = s_ax179_ids,
    .class_driver = &s_ax179_drv,
};

/* ASIX AX88772, Realtek RTL8152/8153, CDC-ECM, CDC-NCM y RNDIS son gestionados
 * directamente por cherryusb/platform/idf/usbh_net.c con esp_netif + DHCP automático. */

esp_err_t link_eth_init(void)
{
    esp_netif_inherent_config_t base = ESP_NETIF_INHERENT_DEFAULT_ETH();
    base.if_key   = "USB_ETH";
    base.if_desc  = "usb_ethernet";
    base.route_prio = 64; /* Mayor prioridad que WiFi (50) cuando hay cable Ethernet */

    esp_netif_driver_ifconfig_t drv_cfg = {
        .handle            = (void *)1,
        .transmit          = eth_netif_tx,
        .driver_free_rx_buffer = eth_netif_rx_free,
    };
    esp_netif_config_t cfg = {
        .base   = &base,
        .driver = &drv_cfg,
        .stack  = ESP_NETIF_NETSTACK_DEFAULT_ETH,
    };
    s_eth_netif = esp_netif_new(&cfg);
    if (!s_eth_netif) return ESP_ERR_NO_MEM;
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, eth_ip_event_handler, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_LOST_IP, eth_ip_event_handler, NULL);
    ESP_LOGI(TAG, "USB-Ethernet multi-chip listo (AX88179 + AX88772 + RTL8152 + CDC-ECM/NCM/RNDIS)");
    return ESP_OK;
}

void link_eth_get_status(link_eth_status_t *out)
{
    if (out) *out = s_st;
}
