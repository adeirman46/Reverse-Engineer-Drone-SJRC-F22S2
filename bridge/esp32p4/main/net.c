/*
 * Network side of the bridge: the board's 100 Mbit/s Ethernet port (IP101GRI PHY).
 * Address: from a router (DHCP) when there is one; with no answer within 6 s (cable straight into the DGX
 * Spark, or a switch without a router) the fixed address CONFIG_BRIDGE_FIXED_IP/24, for a ground-station port set
 * to 192.168.50.1/24: 192.168.50.2 on drone 1's board, 192.168.50.4 on the second ESP32-P4 (sdkconfig.board2).
 * The ESP-IDF defaults for the ESP32-P4 match the Waveshare board: MDC GPIO31, MDIO GPIO52, RMII clock from the
 * PHY into GPIO50, TX_EN 49, TXD0/1 34/35, CRS_DV 28, RXD0/1 29/30. PHY address 1, reset on GPIO51.
 * Wi-Fi is not used: it is 2.4 GHz, like the remote's radio to the drone.
 */
#include <stdio.h>

#include "esp_eth.h"
#include "esp_eth_mac_esp.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "bridge.h"

static const char *TAG = "eth";

#define PHY_ADDR      1
#define PHY_RESET_PIN 51
#define FIXED_IP      CONFIG_BRIDGE_FIXED_IP
#define FIXED_MASK    "255.255.255.0"
#define DHCP_WAIT_US  (6 * 1000 * 1000)

static esp_netif_t *s_netif;
static volatile bool s_has_ip;
static esp_timer_handle_t s_fixed_timer;

static void use_fixed_address(void *arg)
{
    if (s_has_ip) {
        return;
    }
    ESP_LOGI(TAG, "No router answered: using the fixed address " FIXED_IP " (ground station at 192.168.50.1).");
    esp_netif_dhcpc_stop(s_netif);
    esp_netif_ip_info_t ip = {0};
    esp_netif_str_to_ip4(FIXED_IP, &ip.ip);
    esp_netif_str_to_ip4(FIXED_MASK, &ip.netmask);
    esp_netif_set_ip_info(s_netif, &ip);  // posts IP_EVENT_ETH_GOT_IP
}

static void on_eth(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (id == ETHERNET_EVENT_CONNECTED) {
        ESP_LOGI(TAG, "Ethernet cable connected, asking for an address.");
        esp_netif_dhcpc_start(s_netif);  // again after a fixed address: the new cable may lead to a router
        esp_timer_stop(s_fixed_timer);
        esp_timer_start_once(s_fixed_timer, DHCP_WAIT_US);
    } else if (id == ETHERNET_EVENT_DISCONNECTED) {
        s_has_ip = false;
        esp_timer_stop(s_fixed_timer);
        ESP_LOGW(TAG, "Ethernet cable disconnected.");
    }
}

static void on_ip(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    const ip_event_got_ip_t *e = data;
    s_has_ip = true;
    ESP_LOGI(TAG, "Address " IPSTR ". Ground station: python3 -m pindad_gcs --link tcp://" IPSTR ":%d",
             IP2STR(&e->ip_info.ip), IP2STR(&e->ip_info.ip), BRIDGE_TCP_PORT);
}

void net_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    s_netif = esp_netif_new(&netif_cfg);
    esp_netif_set_hostname(s_netif, CONFIG_BRIDGE_HOSTNAME);
    const esp_timer_create_args_t timer_args = {.callback = use_fixed_address, .name = "fixed-ip"};
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &s_fixed_timer));

    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    mac_cfg.flags |= ETH_MAC_FLAG_PIN_TO_CORE;  // receive task on core 0 with the network; core 1 is USB's
    eth_esp32_emac_config_t emac_cfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.phy_addr = PHY_ADDR;
    phy_cfg.reset_gpio_num = PHY_RESET_PIN;

    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac_cfg, &mac_cfg);
    esp_eth_phy_t *phy = esp_eth_phy_new_generic(&phy_cfg);
    esp_eth_config_t eth_cfg = ETH_DEFAULT_CONFIG(mac, phy);
    esp_eth_handle_t eth = NULL;
    if (mac == NULL || phy == NULL || esp_eth_driver_install(&eth_cfg, &eth) != ESP_OK) {
        ESP_LOGE(TAG, "Ethernet did not start: the bridge works only over USB until the next reset.");
        return;
    }
    ESP_ERROR_CHECK(esp_netif_attach(s_netif, esp_eth_new_netif_glue(eth)));
    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, on_eth, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, on_ip, NULL));
    ESP_ERROR_CHECK(esp_eth_start(eth));
}

bool net_ip(char *buf, size_t len)
{
    esp_netif_ip_info_t ip;
    if (!s_has_ip || s_netif == NULL || esp_netif_get_ip_info(s_netif, &ip) != ESP_OK) {
        return false;
    }
    snprintf(buf, len, IPSTR, IP2STR(&ip.ip));
    return true;
}
