/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3-N16R8 DevKitC-1) — Firmware Fase 1 (MVP + Auditoría completa).
 */
#include <stdio.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "link_transport.h"
#include "link_wifi.h"
#include "link_hid.h"
#include "link_scope.h"
#include "link_audio.h"
#include "link_net.h"
#include "link_eth.h"
#include "link_rtlsdr.h"
#include "link_sdr_bus.h"
#include "link_remote.h"
#include "link_cluster.h"
#include "link_web.h"
#include "link_sys.h"
#include "link_cli.h"
#include "link_radio.h"

static const char *TAG = "LINCE_LINK";

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    link_sys_early();

    ESP_LOGI(TAG, "=== LINCE-Link ESP32-S3-N16R8 · LINCE Web + Cascada 0x27 + Cluster + HID ===");
    ESP_LOGI(TAG, "SRAM interna libre: %u B | Octal PSRAM libre: %u B / %u B",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             (unsigned)heap_caps_get_total_size(MALLOC_CAP_SPIRAM));

    ESP_ERROR_CHECK(link_scope_init());
    ESP_ERROR_CHECK(link_audio_init());
    ESP_ERROR_CHECK(link_hid_init());
    ESP_ERROR_CHECK(link_transport_init());
    ESP_ERROR_CHECK(link_wifi_init());
    ESP_ERROR_CHECK(link_eth_init());
    ESP_ERROR_CHECK(link_rtlsdr_init());
    ESP_ERROR_CHECK(link_net_init());
    ESP_ERROR_CHECK(link_sdr_bus_init());
    link_radio_init();
    ESP_ERROR_CHECK(link_remote_init());
    ESP_ERROR_CHECK(link_cluster_init());
    ESP_ERROR_CHECK(link_web_init());
    link_cli_start();
    link_sys_start();
}
