// Wired Ethernet on the chip's own MAC (ESP32-P4): an RMII PHY the board
// definition describes -- management bus, reference clock, data lines, reset.
//
// The port comes up with the board. It asks for no credentials and holds no
// radio memory: the MAC's DMA rings are the whole cost. Link negotiation and
// DHCP run on the event loop; the framework reads the result through
// gea::framework::network::ethernet().
//
// The PHY is driven through ESP-IDF's IEEE 802.3 generic driver. Every PHY a
// board here carries (IP101, LAN8720, RTL8201, ...) answers the standard
// registers for reset, auto-negotiation and the negotiated speed and duplex.

#include "board.h"

#if GEA_BOARD_HAS_ETHERNET

#include "ethernet.h"

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <string>

#include "esp_eth.h"
#include "esp_eth_mac_esp.h"
#include "esp_eth_netif_glue.h"
#include "esp_eth_phy.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace gea::targets::esp32::ethernet {

namespace {

constexpr const char *kTag = "ethernet";

class EthernetPort final : public gea::framework::network::EthernetDriver {
public:
  static EthernetPort &instance() {
    static EthernetPort port;
    return port;
  }

  bool start() override {
    if (started_)
      return true;
    if (failed_)
      return false;
    if (!install()) {
      failed_ = true;
      return false;
    }
    started_ = true;
    return true;
  }

  bool linkUp() const override { return linkUp_.load(); }
  bool connected() const override { return connected_.load(); }

  std::string ip() const override {
    return connected_.load() ? std::string(ip_) : std::string("0.0.0.0");
  }

  std::string mac() override {
    std::uint8_t bytes[6] = {};
    if (esp_read_mac(bytes, ESP_MAC_ETH) != ESP_OK)
      return std::string();
    char text[18] = {};
    std::snprintf(text, sizeof(text), "%02X:%02X:%02X:%02X:%02X:%02X",
                  bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5]);
    return std::string(text);
  }

private:
  bool install() {
    const auto &board = gea::platform::board::ethernet;

    esp_err_t err = esp_netif_init();
    if (err != ESP_OK) {
      ESP_LOGE(kTag, "esp_netif_init failed: %s", esp_err_to_name(err));
      return false;
    }
    // WiFi bring-up creates the same loop when it runs first.
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
      ESP_LOGE(kTag, "event loop failed: %s", esp_err_to_name(err));
      return false;
    }

    eth_mac_config_t macConfig = ETH_MAC_DEFAULT_CONFIG();
    eth_esp32_emac_config_t emacConfig = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emacConfig.smi_gpio.mdc_num = board.mdc;
    emacConfig.smi_gpio.mdio_num = board.mdio;
    // The PHY's 50MHz oscillator clocks the MAC.
    emacConfig.clock_config.rmii.clock_mode = EMAC_CLK_EXT_IN;
    emacConfig.clock_config.rmii.clock_gpio = board.refClock;
    emacConfig.emac_dataif_gpio.rmii.tx_en_num = board.txEnable;
    emacConfig.emac_dataif_gpio.rmii.txd0_num = board.txd0;
    emacConfig.emac_dataif_gpio.rmii.txd1_num = board.txd1;
    emacConfig.emac_dataif_gpio.rmii.crs_dv_num = board.crsDv;
    emacConfig.emac_dataif_gpio.rmii.rxd0_num = board.rxd0;
    emacConfig.emac_dataif_gpio.rmii.rxd1_num = board.rxd1;

    eth_phy_config_t phyConfig = ETH_PHY_DEFAULT_CONFIG();
    phyConfig.phy_addr = board.phyAddress;
    phyConfig.reset_gpio_num = board.reset;

    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emacConfig, &macConfig);
    esp_eth_phy_t *phy = esp_eth_phy_new_generic(&phyConfig);
    if (!mac || !phy) {
      ESP_LOGE(kTag, "MAC or PHY allocation failed");
      if (mac) mac->del(mac);
      if (phy) phy->del(phy);
      return false;
    }

    const esp_eth_config_t config = ETH_DEFAULT_CONFIG(mac, phy);
    err = esp_eth_driver_install(&config, &handle_);
    if (err != ESP_OK) {
      ESP_LOGE(kTag, "%s PHY at address %d did not answer: %s", board.phy,
               board.phyAddress, esp_err_to_name(err));
      mac->del(mac);
      phy->del(phy);
      handle_ = nullptr;
      return false;
    }

    const esp_netif_config_t netifConfig = ESP_NETIF_DEFAULT_ETH();
    netif_ = esp_netif_new(&netifConfig);
    if (!netif_ ||
        esp_netif_attach(netif_, esp_eth_new_netif_glue(handle_)) != ESP_OK) {
      ESP_LOGE(kTag, "network interface attach failed");
      return false;
    }

    esp_event_handler_instance_register(ETH_EVENT, ESP_EVENT_ANY_ID,
                                        &EthernetPort::onEvent, this, nullptr);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_ETH_GOT_IP,
                                        &EthernetPort::onEvent, this, nullptr);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_ETH_LOST_IP,
                                        &EthernetPort::onEvent, this, nullptr);

    // Starting the MAC restarts auto-negotiation and waits on it for seconds;
    // that wait belongs off the boot path.
    if (xTaskCreate(&EthernetPort::startTask, "eth_start", 3072, this, 5,
                    nullptr) != pdPASS) {
      ESP_LOGE(kTag, "start task allocation failed");
      return false;
    }
    return true;
  }

  static void startTask(void *arg) {
    auto *self = static_cast<EthernetPort *>(arg);
    const auto &board = gea::platform::board::ethernet;
    const esp_err_t err = esp_eth_start(self->handle_);
    if (err != ESP_OK)
      ESP_LOGE(kTag, "esp_eth_start failed: %s", esp_err_to_name(err));
    else
      ESP_LOGI(kTag, "%s PHY at address %d started", board.phy,
               board.phyAddress);
    vTaskDelete(nullptr);
  }

  static void onEvent(void *arg, esp_event_base_t base, std::int32_t id,
                      void *data) {
    auto *self = static_cast<EthernetPort *>(arg);
    if (base == ETH_EVENT) {
      if (id == ETHERNET_EVENT_CONNECTED) {
        self->linkUp_.store(true);
        ESP_LOGI(kTag, "link up");
      } else if (id == ETHERNET_EVENT_DISCONNECTED ||
                 id == ETHERNET_EVENT_STOP) {
        self->linkUp_.store(false);
        self->connected_.store(false);
        ESP_LOGI(kTag, "link down");
      }
      return;
    }
    if (id == IP_EVENT_ETH_GOT_IP) {
      const auto *event = static_cast<const ip_event_got_ip_t *>(data);
      std::snprintf(self->ip_, sizeof(self->ip_), IPSTR,
                    IP2STR(&event->ip_info.ip));
      // The wired interface carries the default route while it has an address.
      esp_netif_set_default_netif(self->netif_);
      self->connected_.store(true);
      ESP_LOGI(kTag, "address %s", self->ip_);
    } else if (id == IP_EVENT_ETH_LOST_IP) {
      self->connected_.store(false);
    }
  }

  esp_eth_handle_t handle_ = nullptr;
  esp_netif_t *netif_ = nullptr;
  bool started_ = false;
  bool failed_ = false;
  std::atomic<bool> linkUp_{false};
  std::atomic<bool> connected_{false};
  char ip_[16] = "0.0.0.0";
};

} // namespace

// Called from the boot path, which is always linked: a static registration in
// this file would be dropped by the archive linker (see wifi.cpp).
void registerDriver() {
  ::gea::framework::network::EthernetAdapter::setDriver(
      &EthernetPort::instance());
}

} // namespace gea::targets::esp32::ethernet

#else

namespace gea::targets::esp32::ethernet {
void registerDriver() {}
} // namespace gea::targets::esp32::ethernet

#endif
