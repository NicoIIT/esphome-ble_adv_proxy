#pragma once

#include "esphome/core/component.h"
#include "esphome/core/version.h"
#include "esphome/components/esp32_ble/ble.h"
#include "esphome/components/api/custom_api_device.h"
#include "esphome/components/text_sensor/text_sensor.h"

#include <freertos/semphr.h>
#include <esp_gap_ble_api.h>
#include <list>
#include <vector>

namespace esphome {

namespace ble_adv_proxy {

static constexpr size_t MAX_PACKET_LEN = 31;

class BleAdvParam {
 public:
  BleAdvParam(const std::string &hex_string, uint32_t duration);
  BleAdvParam(const uint8_t *buf, size_t len, const esp_bd_addr_t &orig, uint32_t duration);
  BleAdvParam(BleAdvParam &&) = default;
  BleAdvParam &operator=(BleAdvParam &&) = default;

  uint32_t duration_{100};
  uint8_t buf_[MAX_PACKET_LEN]{0};
  size_t len_{0};
  esp_bd_addr_t orig_{0};
};

/**
  BleAdvProxy:
 */
#if ESPHOME_VERSION_CODE >= VERSION_CODE(2026, 4, 0)
class BleAdvProxy : public Component, public Parented<esp32_ble::ESP32BLE>, public api::CustomAPIDevice {
#else
class BleAdvProxy : public Component,
                    public esp32_ble::GAPScanEventHandler,
                    public Parented<esp32_ble::ESP32BLE>,
                    public api::CustomAPIDevice {
#endif
 public:
  // component handling
  void setup() override;
  void loop() override;
  void dump_config() override;

  // Scanner registration
#if ESPHOME_VERSION_CODE >= VERSION_CODE(2026, 4, 0)
  void gap_scan_event_handler(const esp32_ble::BLEScanResult &scan_result);
#else
  void gap_scan_event_handler(const esp32_ble::BLEScanResult &scan_result) override;
#endif

  void set_use_max_tx_power(bool use_max_tx_power) { this->use_max_tx_power_ = use_max_tx_power; }
  void set_sensor_name(text_sensor::TextSensor *sens, const std::string &adapter_name) {
    this->sensor_name_ = sens;
    this->sensor_name_->state = adapter_name;
  }
  void on_setup_v0(float ign_duration, std::vector<float> ignored_cids, std::vector<std::string> ignored_macs);
  void on_advertise_v0(std::string raw, float duration);
  void on_advertise_v1(std::string raw, float duration, float repeat, std::vector<std::string> ignored_advs,
                       float ign_duration);
  void on_raw_recv(const BleAdvParam &param, const std::string &str_mac);
  bool check_add_dupe_packet(BleAdvParam &&packet);

 protected:
  /**
    Performing RAW ADV
   */
  std::list<BleAdvParam> send_packets_;
  uint32_t adv_stop_time_ = 0;
  esp_bd_addr_t rand_mac_{};

  esp_ble_adv_params_t adv_params_ = {
      .adv_int_min = 0x20,
      .adv_int_max = 0x20,
      .adv_type = ADV_TYPE_IND,
      .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
      .peer_addr = {0x00},
      .peer_addr_type = BLE_ADDR_TYPE_PUBLIC,
      .channel_map = ADV_CHNL_ALL,
      .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
  };

  bool use_max_tx_power_ = false;
  bool max_tx_power_setup_done_ = false;
  void setup_max_tx_power();

  /**
    Listening to ADV
   */
  SemaphoreHandle_t scan_result_lock_;
  uint32_t dupe_ignore_duration_ = 20000;
  std::list<esp32_ble::BLEScanResult> recv_packets_;
  std::list<BleAdvParam> dupe_packets_;
  std::vector<std::string> ign_macs_;
  std::vector<uint16_t> ign_cids_;

  /*
  API Discovery
  */
  bool setup_done_ = false;
  text_sensor::TextSensor *sensor_name_ = nullptr;
};

}  // namespace ble_adv_proxy
}  // namespace esphome
