#include "proximity_link.h"

#include <stdbool.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "../../proximity_protocol.h"

static const char *TAG = "PROXIMITY_LINK";

static const uint8_t broadcast_address[ESP_NOW_ETH_ALEN] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

static uint16_t packet_sequence;
static bool link_initialized;

esp_err_t proximity_link_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS init failed: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_netif_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Network interface init failed: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_event_loop_create_default();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Event loop init failed: %s", esp_err_to_name(err));
        return err;
    }

    wifi_init_config_t wifi_config = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&wifi_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi init failed: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi storage setup failed: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi station mode setup failed: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_wifi_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi start failed: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_wifi_set_channel(PROXIMITY_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi channel setup failed: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_now_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ESP-NOW init failed: %s", esp_err_to_name(err));
        return err;
    }

    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, broadcast_address, sizeof(broadcast_address));
    peer.channel = PROXIMITY_WIFI_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;

    err = esp_now_add_peer(&peer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ESP-NOW broadcast peer setup failed: %s", esp_err_to_name(err));
        return err;
    }

    link_initialized = true;
    ESP_LOGI(TAG, "ESP-NOW ready on channel %u", PROXIMITY_WIFI_CHANNEL);
    return ESP_OK;
}

esp_err_t proximity_link_send(
    uint16_t left_distance_mm,
    uint16_t right_distance_mm)
{
    if (!link_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t packet[PROXIMITY_PACKET_SIZE];
    proximity_packet_encode(
        packet,
        packet_sequence++,
        left_distance_mm,
        right_distance_mm
    );

    esp_err_t err = esp_now_send(
        broadcast_address,
        packet,
        sizeof(packet)
    );
    return err;
}
