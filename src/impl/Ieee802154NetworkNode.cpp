// Copyright (c) Johan Böhlin
// SPDX-License-Identifier: GPL-3.0-or-later

#include "Ieee802154NetworkNode.h"
#include <Ieee802154NetworkShared.h>
#include <algorithm>
#include <atomic>
#include <cinttypes>
#include <cstring>
#include <esp_attr.h>
#include <esp_chip_info.h>
#include <esp_flash.h>
#include <esp_idf_version.h>
#include <esp_log.h>
#include <esp_ota_ops.h>
#include <esp_random.h>
#include <esp_rom_crc.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/task.h>
#include <map>
#include <nvs_flash.h>
#include <string>
#if CONFIG_SPIRAM
#include <esp_psram.h>
#endif
#if IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154
#include <esp_rom_md5.h>
#include <memory>
#include <strings.h>
#else
#include <WiFiHelper.h>
#endif

// Keep track of next sequence number during sleep and esp_restart()
// Using RTC_NOINIT_ATTR will keep the value during both sleep and esp_restart(), but we cannot initalize it.
// We want to initialize it with a random value, so we not start with 0 on every power on.
#define SEQUENCE_NUMBER_IS_SET 0x3fbd73e2
RTC_NOINIT_ATTR uint8_t _Ieee802154NetworkNode_next_sequence_number;
RTC_NOINIT_ATTR uint32_t _Ieee802154NetworkNode_next_sequence_number_is_set;

// Discovery backoff, kept during sleep and esp_restart(). See Configuration::discovery_backoff_max_skips.
#define DISCOVERY_BACKOFF_IS_SET 0x6c1e94b7
RTC_NOINIT_ATTR uint32_t _Ieee802154NetworkNode_discovery_backoff_is_set;
RTC_NOINIT_ATTR uint8_t _Ieee802154NetworkNode_discovery_failures;   // Failed discoveries in a row.
RTC_NOINIT_ATTR uint8_t _Ieee802154NetworkNode_discovery_skips_left; // Discoveries to skip before trying again.

// Adaptive transmit power, kept during sleep and esp_restart(). See Configuration::adaptive_tx_power.
#define TX_POWER_IS_SET 0x2b8f51d3
RTC_NOINIT_ATTR uint32_t _Ieee802154NetworkNode_tx_power_is_set;
RTC_NOINIT_ATTR int8_t _Ieee802154NetworkNode_tx_power;

// Hash of the device information last acknowledged by the host, kept during sleep and esp_restart(), so it doesn't
// have to be read from NVS on every wake. See sendDeviceInfoIfChanged().
#define DEVICE_INFO_HASH_IS_SET 0x5d2a7e19
RTC_NOINIT_ATTR uint32_t _Ieee802154NetworkNode_device_info_hash_is_set;
RTC_NOINIT_ATTR uint32_t _Ieee802154NetworkNode_device_info_hash;

// Lower the adaptive transmit power at most this much per message, in dB.
#define ADAPTIVE_TX_POWER_MAX_STEP_DOWN 3

#define REQUESTED_DATA_MESSAGE_ANY BIT0

#if IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154
// Firmware update over 802.15.4. The node asks for a few chunks at a time, and writes them to flash between requests,
// when the host is not sending.
#define FIRMWARE_CHUNK_RECEIVED BIT0
#define FIRMWARE_CHUNK_REQUEST_DONE BIT1
namespace {
// Chunks to ask for in each FirmwareChunkRequestV1.
constexpr uint8_t FIRMWARE_CHUNKS_PER_REQUEST = 16;
// How long to wait for the next chunk before asking again from the first missing chunk.
constexpr uint32_t FIRMWARE_CHUNK_TIMEOUT_MS = 300;
// Give up after this many requests in a row that got no answer at all.
constexpr uint8_t FIRMWARE_MAX_UNANSWERED_REQUESTS = 10;
// Give up if no firmware data was received for this long, like when the host keeps asking to retry later.
constexpr uint32_t FIRMWARE_MAX_TIME_WITHOUT_PROGRESS_MS = 60000;
// Longest wait when the host asks to retry later.
constexpr uint32_t FIRMWARE_MAX_RETRY_AFTER_MS = 5000;
} // namespace
#endif

Ieee802154NetworkNode::Ieee802154NetworkNode(Configuration configuration)
    :
#if !IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154
      _ota_helper({
          .web_ota = {.enabled = false},
          .arduino_ota = {.enabled = false},
          .rollback_strategy = OtaHelper::RollbackStrategy::MANUAL,
      }),
#endif
      _ieee802154(
          {.channel = 0,
           .pan_id = configuration.pan_id,
           .initial_sequence_number = (_Ieee802154NetworkNode_next_sequence_number_is_set == SEQUENCE_NUMBER_IS_SET
                                           ? _Ieee802154NetworkNode_next_sequence_number
                                           : (uint8_t)esp_random()),
           .tx_power = configuration.tx_power}),
      _nvs_storage("Ieee802154"), _configuration(configuration),
      _gcm_encryption(configuration.gcm_encryption_key, configuration.gcm_encryption_secret, false) {
#if !IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154
  esp_log_level_set(OtaHelperLog::TAG, ESP_LOG_ERROR);
  esp_log_level_set(WiFiHelperLog::TAG, ESP_LOG_ERROR);
#endif
  if (_configuration.preferred_host &&
      (_configuration.preferred_host->channel < 11 || _configuration.preferred_host->channel > 26)) {
    ESP_LOGE(Ieee802154NetworkNodeLog::TAG, "Ignoring preferred host, as its channel %d is invalid",
             _configuration.preferred_host->channel);
    _configuration.preferred_host.reset();
  }
  _Ieee802154NetworkNode_next_sequence_number = _ieee802154.nextSequenceNumber();
  _Ieee802154NetworkNode_next_sequence_number_is_set = SEQUENCE_NUMBER_IS_SET;
  if (_Ieee802154NetworkNode_discovery_backoff_is_set != DISCOVERY_BACKOFF_IS_SET) {
    _Ieee802154NetworkNode_discovery_failures = 0;
    _Ieee802154NetworkNode_discovery_skips_left = 0;
    _Ieee802154NetworkNode_discovery_backoff_is_set = DISCOVERY_BACKOFF_IS_SET;
  }
  if (_Ieee802154NetworkNode_tx_power_is_set != TX_POWER_IS_SET) {
    _Ieee802154NetworkNode_tx_power = configuration.tx_power;
    _Ieee802154NetworkNode_tx_power_is_set = TX_POWER_IS_SET;
  }
}

Ieee802154NetworkNode::SendMessageResult Ieee802154NetworkNode::sendMessage(const std::vector<uint8_t> &message) {
  return sendMessage(message.data(), message.size());
}

Ieee802154NetworkNode::SendMessageResult Ieee802154NetworkNode::sendMessage(const uint8_t *message,
                                                                            uint8_t message_size) {
  if (message == nullptr && message_size > 0) {
    ESP_LOGE(Ieee802154NetworkNodeLog::TAG, "Message is null but message_size > 0");
    return SendMessageResult::Failure;
  }
  if (message_size > 74) {
    ESP_LOGE(Ieee802154NetworkNodeLog::TAG, "Message size %d exceeds maximum allowed size of 74 bytes", message_size);
    return SendMessageResult::Failure;
  }

  std::scoped_lock lock(_send_mutex);
  _firmware_update_done = false;

  if (!prepareToSend()) {
    return SendMessageResult::Failure;
  }

  std::optional<uint64_t> pending_timestamp;
  std::optional<std::vector<uint8_t>> pending_payload;

  // Try sending application message once.
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, "First attempt of sending message...");
  auto tx_result = sendApplicationMessage(message, message_size);
  auto first_tx_result = tx_result;
  if (tx_result == Ieee802154::TransmitResult::Success || tx_result == Ieee802154::TransmitResult::SuccessWithPending) {
    ESP_LOGI(Ieee802154NetworkNodeLog::TAG, "First attempt of sending message OK (attempts: %u, ACK RSSI: %d, LQI: %u)",
             tx_result.attempts, tx_result.ack_rssi, tx_result.ack_lqi);
    storeHostIfNew();
    resetDiscoveryBackoff();
    acceptFirmware();
    bool req_ok = true;
    if (tx_result == Ieee802154::TransmitResult::SuccessWithPending) {
      req_ok = requestData(pending_timestamp, pending_payload);
      if (!req_ok) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, "Data request failed");
      }
    }
    if (req_ok) {
      sendDeviceInfoIfChanged();
    }
    teardown();
    return SendMessageResult(req_ok ? SendMessageResult::Success : SendMessageResult::Failure, tx_result,
                             pending_timestamp, std::move(pending_payload));
  } else {
    // Not good. Wait and try again.
    ESP_LOGW(Ieee802154NetworkNodeLog::TAG,
             "First attempt of sending message failed (attempts: %u, errors: %u, last_error: %d)", tx_result.attempts,
             tx_result.errors, tx_result.last_error);
    vTaskDelay(pdMS_TO_TICKS(_configuration.send_retry_delay_ms));
    ESP_LOGI(Ieee802154NetworkNodeLog::TAG, "Second attempt of sending message...");
    tx_result = sendApplicationMessage(message, message_size);
  }

  if (tx_result == Ieee802154::TransmitResult::Success || tx_result == Ieee802154::TransmitResult::SuccessWithPending) {
    ESP_LOGI(Ieee802154NetworkNodeLog::TAG,
             "Second attempt of sending message OK (attempts: %u, ACK RSSI: %d, LQI: %u)", tx_result.attempts,
             tx_result.ack_rssi, tx_result.ack_lqi);
    storeHostIfNew();
    resetDiscoveryBackoff();
    acceptFirmware();
    bool req_ok = true;
    if (tx_result == Ieee802154::TransmitResult::SuccessWithPending) {
      req_ok = requestData(pending_timestamp, pending_payload);
      if (!req_ok) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, "Data request failed");
      }
    }
    if (req_ok) {
      sendDeviceInfoIfChanged();
    }
    teardown();
    return SendMessageResult(req_ok ? SendMessageResult::Success : SendMessageResult::Failure, tx_result,
                             pending_timestamp, std::move(pending_payload));
  } else {
    ESP_LOGW(Ieee802154NetworkNodeLog::TAG,
             "Second attempt of sending message failed (attempts: %u, errors: %u, last_error: %d)", tx_result.attempts,
             tx_result.errors, tx_result.last_error);

    // If no attempt got as far as waiting for an ACK, the host was never asked. Scanning all channels then most likely
    // fails the same way.
    bool only_channel_busy = first_tx_result.no_ack == 0 && tx_result.no_ack == 0 &&
                             (first_tx_result.cca_busy > 0 || tx_result.cca_busy > 0);
    if (_configuration.skip_discovery_on_cca_busy && only_channel_busy) {
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG, "Channel busy, skipping discovery");
      teardown();
      return SendMessageResult(SendMessageResult::Failure, tx_result, pending_timestamp, std::move(pending_payload));
    }
    if (skipDiscoveryForBackoff()) {
      teardown();
      return SendMessageResult(SendMessageResult::Failure, tx_result, pending_timestamp, std::move(pending_payload));
    }

    // Not good. Assume faulty host or channel.
    // Try the preferred host first, unless that is the one that failed.
    bool sent = false;
    if (_configuration.preferred_host && !usesPreferredHost()) {
      usePreferredHost();
      tx_result = sendApplicationMessage(message, message_size);
      sent = tx_result == Ieee802154::TransmitResult::Success ||
             tx_result == Ieee802154::TransmitResult::SuccessWithPending;
    }
    if (sent) {
      resetDiscoveryBackoff();
    } else {
      // Go into discovery mode.
      auto r = performDiscovery();
      if (!r) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, "Device discovery failed");
        teardown();
        return SendMessageResult(SendMessageResult::Failure, tx_result, pending_timestamp, std::move(pending_payload));
      }
      // Discovery OK, try sending message.
      ESP_LOGI(Ieee802154NetworkNodeLog::TAG, "Third attempt of sending message (after discovery)...");
      tx_result = sendApplicationMessage(message, message_size);
    }
  }

  bool success =
      (tx_result == Ieee802154::TransmitResult::Success || tx_result == Ieee802154::TransmitResult::SuccessWithPending);
  if (success) {
    ESP_LOGI(Ieee802154NetworkNodeLog::TAG, "Third attempt of sending message OK (attempts: %u, ACK RSSI: %d, LQI: %u)",
             tx_result.attempts, tx_result.ack_rssi, tx_result.ack_lqi);
    storeHostIfNew();
    acceptFirmware();
  } else {
    ESP_LOGW(Ieee802154NetworkNodeLog::TAG,
             "Third attempt of sending message failed (attempts: %u, errors: %u, last_error: %d)", tx_result.attempts,
             tx_result.errors, tx_result.last_error);
  }
  if (success && tx_result == Ieee802154::TransmitResult::SuccessWithPending) {
    if (!requestData(pending_timestamp, pending_payload)) {
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG, "Data request failed");
      success = false;
    }
  }
  if (success) {
    sendDeviceInfoIfChanged();
  }

  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, "End of sendMessage: %d", success);
  teardown();
  return SendMessageResult(success ? SendMessageResult::Success : SendMessageResult::Failure, tx_result,
                           pending_timestamp, std::move(pending_payload));
}

bool Ieee802154NetworkNode::prepareToSend() {
  if (!_nvs_initialized) {
    initializeNvs();
    _nvs_initialized = true;
  }

  bool initialize_nvs = false;
  if (!_ieee802154.initialize(initialize_nvs)) {
    ESP_LOGE(Ieee802154NetworkNodeLog::TAG, "Failed to initialize 802.15.4 radio");
    return false;
  }

  // Read channel and host address from NVS.
  _host_is_new = false;
  uint8_t channel = 0;
  bool read_ok = _nvs_storage.readFromNVS(NVS_KEY_CHANNEL, channel);
  if (read_ok) {
    _channel = channel;
    _ieee802154.setChannel(_channel);
    read_ok = _nvs_storage.readFromNVS(NVS_KEY_HOST, _host_address);
  }
  if (read_ok) {
    ESP_LOGI(Ieee802154NetworkNodeLog::TAG, "Read channel %d and host 0x%llx from NVS", channel, _host_address);
  } else {
    ESP_LOGW(Ieee802154NetworkNodeLog::TAG, "Failed to read channel and host from NVS");
  }

  // A host found with another preferred host, or without one, is not used.
  if (read_ok && _configuration.preferred_host) {
    PreferredHost stored = {};
    read_ok = _nvs_storage.readFromNVS(NVS_KEY_PREFERRED_HOST, stored) &&
              stored.mac_address == _configuration.preferred_host->mac_address &&
              stored.channel == _configuration.preferred_host->channel;
  }

  // If we failed to load from NVS, go directly to the preferred host or to discovery.
  if (!read_ok) {
    if (!_configuration.preferred_host && skipDiscoveryForBackoff()) {
      teardown();
      return false;
    }
    if (_configuration.preferred_host) {
      // If it can't be reached, sendMessage() goes on with discovery.
      usePreferredHost();
    } else if (!performDiscovery()) {
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG, "Device discovery failed");
      teardown();
      return false;
    }
  }
  return true;
}

Ieee802154::TransmitResult Ieee802154NetworkNode::sendApplicationMessage(const uint8_t *message, uint8_t message_size) {
  if (!_configuration.adaptive_tx_power.enabled) {
    return transmitApplicationMessage(message, message_size, _configuration.data_frame_retries);
  }

  auto is_success = [](const Ieee802154::TransmitResult &result) {
    return result == Ieee802154::TransmitResult::Success || result == Ieee802154::TransmitResult::SuccessWithPending;
  };

  // First try at the lowered power that worked last time, with few retries.
  auto tx_power = adaptiveTxPower();
  if (tx_power < _configuration.tx_power) {
    _ieee802154.setTxPower(tx_power);
    auto tx_result =
        transmitApplicationMessage(message, message_size, _configuration.adaptive_tx_power.reduced_power_retries);
    if (is_success(tx_result)) {
      adaptTxPower(tx_power, tx_result.ack_rssi);
      return tx_result;
    }
    ESP_LOGW(Ieee802154NetworkNodeLog::TAG, "Sending at %d dBm failed (attempts: %u), sending at %d dBm", tx_power,
             tx_result.attempts, _configuration.tx_power);
  }

  // Then at full power, kept until a message gets through.
  setAdaptiveTxPower(_configuration.tx_power);
  auto tx_result = transmitApplicationMessage(message, message_size, _configuration.data_frame_retries);
  if (is_success(tx_result)) {
    adaptTxPower(_configuration.tx_power, tx_result.ack_rssi);
  }
  return tx_result;
}

int8_t Ieee802154NetworkNode::adaptiveTxPower() const {
  int8_t max_tx_power = _configuration.tx_power;
  int8_t min_tx_power = std::min(_configuration.adaptive_tx_power.min_tx_power, max_tx_power);
  return std::clamp(_Ieee802154NetworkNode_tx_power, min_tx_power, max_tx_power);
}

void Ieee802154NetworkNode::setAdaptiveTxPower(int8_t tx_power) {
  _Ieee802154NetworkNode_tx_power = tx_power;
  _ieee802154.setTxPower(tx_power);
}

void Ieee802154NetworkNode::adaptTxPower(int8_t tx_power, int8_t ack_rssi) {
  const auto &adaptive = _configuration.adaptive_tx_power;
  int max_tx_power = _configuration.tx_power;
  int min_tx_power = std::min<int>(adaptive.min_tx_power, max_tx_power);

  // Assume the same path loss in both directions, and find the power that gives the wanted signal strength at the host.
  int path_loss = adaptive.host_tx_power - ack_rssi;
  int wanted = adaptive.target_rssi_at_host + path_loss;
  int next = wanted >= tx_power ? wanted : std::max(wanted, tx_power - ADAPTIVE_TX_POWER_MAX_STEP_DOWN);
  next = std::clamp(next, min_tx_power, max_tx_power);

  // Only stored for the next message. The power in use now worked, so keep it for the rest of this one.
  _Ieee802154NetworkNode_tx_power = next;
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, "Sent at %d dBm with ACK RSSI %d dBm, next message at %d dBm", tx_power,
           ack_rssi, next);
}

Ieee802154::TransmitResult Ieee802154NetworkNode::transmitApplicationMessage(const uint8_t *message,
                                                                             uint8_t message_size, uint8_t retries) {
  auto wire_message_size = sizeof(Ieee802154NetworkShared::MessageV1) + message_size;
  std::unique_ptr<uint8_t[]> buffer(new (std::nothrow) uint8_t[wire_message_size]);
  if (!buffer) {
    ESP_LOGE(Ieee802154NetworkNodeLog::TAG, "Failed to allocate memory for application message");
    return Ieee802154::TransmitResult::Failure;
  }
  Ieee802154NetworkShared::MessageV1 *wire_message =
      reinterpret_cast<Ieee802154NetworkShared::MessageV1 *>(buffer.get());
  wire_message->id = Ieee802154NetworkShared::MESSAGE_ID_MESSAGE;
  wire_message->firmware_version = _configuration.firmware_version;
  if (message != nullptr && message_size > 0) {
    memcpy(wire_message->payload, message, message_size);
  }

  auto encrypted = _gcm_encryption.encrypt(wire_message, wire_message_size);

  return _ieee802154.transmit(_host_address, encrypted.data(), encrypted.size(), retries);
}

bool Ieee802154NetworkNode::usesPreferredHost() const {
  return _configuration.preferred_host && _host_address == _configuration.preferred_host->mac_address &&
         _channel == _configuration.preferred_host->channel;
}

void Ieee802154NetworkNode::usePreferredHost() {
  _host_address = _configuration.preferred_host->mac_address;
  _channel = _configuration.preferred_host->channel;
  _ieee802154.setChannel(_channel);
  _host_is_new = true;
  if (_configuration.adaptive_tx_power.enabled) {
    setAdaptiveTxPower(_configuration.tx_power); // It can be further away than the last host.
  }
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, "Using preferred host 0x%llx on channel %d", _host_address, _channel);
}

bool Ieee802154NetworkNode::performDiscovery() {
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, "In device discovery");

  // Discover at full power, so hosts further away are found too.
  if (_configuration.adaptive_tx_power.enabled) {
    setAdaptiveTxPower(_configuration.tx_power);
  }

  Ieee802154NetworkShared::DiscoveryRequestV1 discovery_request;
  std::vector<DiscoveredHost> discovered_hosts;
  std::atomic<uint8_t> current_scan_channel{26};
  std::atomic<bool> found_on_channel{false};

  _ieee802154.receive([&](Ieee802154::Message message) {
    if (message.source_address == deviceMacAddress()) {
      return; // Ignore own frames if reflected
    }
    auto decrypted = _gcm_encryption.decrypt(
        message.payload, std::min(static_cast<size_t>(message.payload_size), sizeof(message.payload)));
    if (decrypted.empty()) {
      return;
    }
    uint8_t message_id = decrypted.data()[0];
    if (message_id == Ieee802154NetworkShared::MESSAGE_ID_DISCOVERY_RESPONSE_V1) {
      if (decrypted.size() < sizeof(Ieee802154NetworkShared::DiscoveryResponseV1)) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Discovery response packet too small: %d bytes", decrypted.size());
        return;
      }
      Ieee802154NetworkShared::DiscoveryResponseV1 *response =
          reinterpret_cast<Ieee802154NetworkShared::DiscoveryResponseV1 *>(decrypted.data());
      if (response->channel < 11 || response->channel > 26) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Discovery response has invalid channel: %d", response->channel);
        return;
      }

      uint8_t scanned_channel = current_scan_channel.load(std::memory_order_relaxed);
      DiscoveredHost host = {
          .mac_address = message.source_address,
          .channel = response->channel,
          .rssi = message.rssi,
          .lqi = message.lqi,
          .on_channel = (response->channel == scanned_channel),
      };
      discovered_hosts.push_back(host);
      if (host.on_channel) {
        found_on_channel.store(true, std::memory_order_relaxed);
      }
      ESP_LOGI(Ieee802154NetworkNodeLog::TAG,
               " -- Got discovery response from 0x%llx on channel %d (scanned ch %d) with RSSI %d, LQI %u",
               host.mac_address, host.channel, scanned_channel, host.rssi, host.lqi);
    } else {
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Got unknown message %d while waiting for device discovery response",
               message_id);
    }
  });

  auto encrypted = _gcm_encryption.encrypt(&discovery_request, sizeof(Ieee802154NetworkShared::DiscoveryRequestV1));

  auto broadcasts_per_channel = std::max(_configuration.discovery_broadcasts_per_channel, (uint8_t)1);
  auto scan_channel = [&](uint8_t channel) {
    current_scan_channel.store(channel, std::memory_order_relaxed);
    _ieee802154.setChannel(channel);
    for (uint8_t attempt = 1; attempt <= broadcasts_per_channel; ++attempt) {
      ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Broadcasting discovery on channel %d, attempt %d...", channel,
               attempt);
      auto bcast_result =
          _ieee802154.broadcast(encrypted.data(), encrypted.size(), _configuration.discovery_broadcast_retries);
      if (!bcast_result) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG,
                 " -- Broadcast failed on channel %d (attempts: %u, errors: %u, last_error: %d)", channel,
                 bcast_result.attempts, bcast_result.errors, bcast_result.last_error);
      }

      // Wait a full 40 ms collection window after each broadcast.
      // Unlike xEventGroupWaitBits (which aborts the wait as soon as the first host responds),
      // a fixed window allows multiple hosts on the same channel (including any host doing a CCA/ACK retry)
      // to finish responding without colliding with the next broadcast attempt or channel switch.
      vTaskDelay(40 / portTICK_PERIOD_MS);
    }
  };

  // Optionally try the last known channel first, and stop there if the host answered on that channel.
  uint8_t first_channel = 0;
  if (_configuration.discovery_try_last_channel_first && _channel >= 11 && _channel <= 26) {
    first_channel = _channel;
    ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Trying last known channel %d first", first_channel);
    scan_channel(first_channel);
  }

  // Try each channel multiple times to gather all possible hosts.
  if (!found_on_channel.load(std::memory_order_relaxed)) {
    for (uint8_t channel = 26; channel >= 11; --channel) {
      if (channel != first_channel) {
        scan_channel(channel);
      }
    }
  }

  _ieee802154.receive({}); // Stop receiving.

  if (discovered_hosts.empty()) {
    ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Never received any device discovery response");
    onDiscoveryFailed();
    return false;
  }
  resetDiscoveryBackoff();

  // Returns true if 'b' is better than 'a':
  // 1. Genuine on-channel responses always beat cross-channel bleed responses.
  // 2. Higher LQI (link quality / lower symbol error rate) beats lower LQI.
  // 3. Higher RSSI (signal strength) acts as tie-breaker when LQI is equal (e.g. saturated at 255).
  auto is_better_host = [](const DiscoveredHost &a, const DiscoveredHost &b) {
    if (a.on_channel != b.on_channel) {
      return !a.on_channel && b.on_channel;
    }
    if (a.lqi != b.lqi) {
      return a.lqi < b.lqi;
    }
    return a.rssi < b.rssi;
  };

  // Group responses by MAC address and keep only the best response for each host.
  // This avoids favoring cross-channel responses or measurement anomalies.
  std::map<uint64_t, DiscoveredHost> best_per_host;
  for (const auto &host : discovered_hosts) {
    auto it = best_per_host.find(host.mac_address);
    if (it == best_per_host.end() || is_better_host(it->second, host)) {
      best_per_host[host.mac_address] = host;
    }
  }

  // Find the overall best host among deduplicated entries
  auto best_host_it = std::max_element(best_per_host.begin(), best_per_host.end(), [&](const auto &a, const auto &b) {
    return is_better_host(a.second, b.second);
  });

  // The preferred host is best, if it answered.
  if (_configuration.preferred_host) {
    auto preferred_host_it = best_per_host.find(_configuration.preferred_host->mac_address);
    if (preferred_host_it != best_per_host.end()) {
      best_host_it = preferred_host_it;
    }
  }

  _channel = best_host_it->second.channel;
  _ieee802154.setChannel(_channel);
  _host_address = best_host_it->second.mac_address;
  storeHost();

  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Best host found: 0x%llx on channel %d with RSSI %d, LQI %u",
           best_host_it->second.mac_address, best_host_it->second.channel, best_host_it->second.rssi,
           best_host_it->second.lqi);

  return true;
}

void Ieee802154NetworkNode::storeHost() {
  _nvs_storage.writeToNVS(NVS_KEY_CHANNEL, _channel);
  _nvs_storage.writeToNVS(NVS_KEY_HOST, _host_address);
  if (_configuration.preferred_host) {
    _nvs_storage.writeToNVS(NVS_KEY_PREFERRED_HOST, *_configuration.preferred_host);
  } else {
    _nvs_storage.eraseKey(NVS_KEY_PREFERRED_HOST);
  }
  _host_is_new = false;
  // Makes sendMessage() send the device information to the new host, on this wake or a later one.
  forgetSentDeviceInfo();
}

void Ieee802154NetworkNode::storeHostIfNew() {
  if (_host_is_new) {
    storeHost();
  }
}

bool Ieee802154NetworkNode::skipDiscoveryForBackoff() {
  if (_Ieee802154NetworkNode_discovery_skips_left == 0) {
    return false;
  }
  _Ieee802154NetworkNode_discovery_skips_left--;
  ESP_LOGW(Ieee802154NetworkNodeLog::TAG, "Skipping discovery after %u failed discoveries (%u more skips)",
           _Ieee802154NetworkNode_discovery_failures, _Ieee802154NetworkNode_discovery_skips_left);
  return true;
}

void Ieee802154NetworkNode::onDiscoveryFailed() {
  if (_Ieee802154NetworkNode_discovery_failures < UINT8_MAX) {
    _Ieee802154NetworkNode_discovery_failures++;
  }
  // Skip 1, 2, 4, ... discoveries, up to the configured maximum.
  uint32_t skips = 1u << std::min(_Ieee802154NetworkNode_discovery_failures - 1, 8);
  _Ieee802154NetworkNode_discovery_skips_left =
      std::min(skips, static_cast<uint32_t>(_configuration.discovery_backoff_max_skips));
}

void Ieee802154NetworkNode::resetDiscoveryBackoff() {
  _Ieee802154NetworkNode_discovery_failures = 0;
  _Ieee802154NetworkNode_discovery_skips_left = 0;
}

bool Ieee802154NetworkNode::requestData(std::optional<uint64_t> &pending_timestamp,
                                        std::optional<std::vector<uint8_t>> &pending_payload) {
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, "Requesting data");

  // Pending data is rare but can be important, like a firmware update. Ask for it at full power.
  if (_configuration.adaptive_tx_power.enabled) {
    _ieee802154.setTxPower(_configuration.tx_power);
  }

  auto result = _ieee802154.dataRequest(_host_address, _configuration.data_request_retries);
  EventGroupHandle_t event_group = xEventGroupCreate();

  if (result == Ieee802154::DataRequestResult::Failure) {
    ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Failed to request data (attempts: %u, errors: %u, last_error: %d)",
             result.attempts, result.errors, result.last_error);
    vEventGroupDelete(event_group);
    return false;
  }

  if (result == Ieee802154::DataRequestResult::NoDataAvailable) {
    ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- No data available (attempts: %u, ACK RSSI: %d, LQI: %u)",
             result.attempts, result.ack_rssi, result.ack_lqi);
    vEventGroupDelete(event_group);
    return true;
  }

  // We have data. Wait for it.
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Data available, waiting (attempts: %u, ACK RSSI: %d, LQI: %u)",
           result.attempts, result.ack_rssi, result.ack_lqi);
#if IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154
  std::optional<FirmwareUpdateIeee802154> _pending_firmware;
#else
  uint32_t firmware_url_identifier = 0;
  uint32_t firmware_checksum_identifier = 0;
  uint32_t firmware_credentials_identifier = 0;
  std::optional<FirmwareUpdateWifi> _pending_firmware;
#endif
  bool rediscover_requested = false;
  bool pending_complete = false;
  _ieee802154.receive([&](Ieee802154::Message message) {
    auto decrypted = _gcm_encryption.decrypt(
        message.payload, std::min(static_cast<size_t>(message.payload_size), sizeof(message.payload)));
    if (decrypted.empty()) {
      return;
    }
    uint8_t message_id = decrypted.data()[0];
    switch (message_id) {
    case Ieee802154NetworkShared::MESSAGE_ID_FORGET_HOST_RESPONSE_V1: {
      ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Got forgetHostResponseV1");
      forget();
      rediscover_requested = true;
      xEventGroupSetBits(event_group, REQUESTED_DATA_MESSAGE_ANY);
      break;
    }

    case Ieee802154NetworkShared::MESSAGE_ID_PENDING_TIMESTAMP_RESPONSE_V1: {
      if (decrypted.size() < sizeof(Ieee802154NetworkShared::PendingTimestampResponseV1)) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Timestamp response packet too small: %d bytes", decrypted.size());
        return;
      }
      ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Got PendingTimestampResponseV1 (RSSI: %d, LQI: %u)", message.rssi,
               message.lqi);
      Ieee802154NetworkShared::PendingTimestampResponseV1 *response =
          reinterpret_cast<Ieee802154NetworkShared::PendingTimestampResponseV1 *>(decrypted.data());
      auto timestamp = response->timestamp;
      pending_timestamp = timestamp;
      xEventGroupSetBits(event_group, REQUESTED_DATA_MESSAGE_ANY);
      break;
    }

    case Ieee802154NetworkShared::MESSAGE_ID_PENDING_PAYLOAD_RESPONSE_V1: {
      if (decrypted.size() < sizeof(Ieee802154NetworkShared::PendingPayloadResponseV1)) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Payload response packet too small: %d bytes", decrypted.size());
        return;
      }
      ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Got PendingPayloadResponseV1 (RSSI: %d, LQI: %u)", message.rssi,
               message.lqi);
      pending_payload = std::vector<uint8_t>(
          decrypted.begin() + sizeof(Ieee802154NetworkShared::PendingPayloadResponseV1), decrypted.end());
      xEventGroupSetBits(event_group, REQUESTED_DATA_MESSAGE_ANY);
      break;
    }

#if IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154
    case Ieee802154NetworkShared::MESSAGE_ID_PENDING_FIRMWARE_OTA_RESPONSE_V1: {
      if (decrypted.size() < sizeof(Ieee802154NetworkShared::PendingFirmwareOtaResponseV1)) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Firmware update over 802.15.4 packet too small: %d bytes",
                 decrypted.size());
        return;
      }
      ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Got PendingFirmwareOtaResponseV1 (RSSI: %d, LQI: %u)", message.rssi,
               message.lqi);
      Ieee802154NetworkShared::PendingFirmwareOtaResponseV1 *response =
          reinterpret_cast<Ieee802154NetworkShared::PendingFirmwareOtaResponseV1 *>(decrypted.data());
      FirmwareUpdateIeee802154 firmware_update;
      firmware_update.identifier = response->identifier;
      firmware_update.size = response->size;
      memcpy(firmware_update.md5, response->md5, sizeof(response->md5));
      firmware_update.md5[sizeof(response->md5)] = '\0';
      firmware_update.firmware_version = response->firmware_version;
      _pending_firmware = firmware_update;
      xEventGroupSetBits(event_group, REQUESTED_DATA_MESSAGE_ANY);
      break;
    }

    case Ieee802154NetworkShared::MESSAGE_ID_PENDING_FIRMWARE_WIFI_CREDENTIALS_RESPONSE_V1:
    case Ieee802154NetworkShared::MESSAGE_ID_PENDING_FIRMWARE_CHECKSUM_RESPONSE_V1:
    case Ieee802154NetworkShared::MESSAGE_ID_PENDING_FIRMWARE_URL_RESPONSE_V1: {
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG,
               " -- Ignoring firmware update over WiFi (message %d), this node updates firmware over 802.15.4",
               message_id);
      xEventGroupSetBits(event_group, REQUESTED_DATA_MESSAGE_ANY);
      break;
    }
#else
    case Ieee802154NetworkShared::MESSAGE_ID_PENDING_FIRMWARE_OTA_RESPONSE_V1: {
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG,
               " -- Ignoring firmware update over 802.15.4, this node updates firmware over WiFi");
      xEventGroupSetBits(event_group, REQUESTED_DATA_MESSAGE_ANY);
      break;
    }

    case Ieee802154NetworkShared::MESSAGE_ID_PENDING_FIRMWARE_WIFI_CREDENTIALS_RESPONSE_V1: {
      if (decrypted.size() < sizeof(Ieee802154NetworkShared::PendingFirmwareWifiCredentialsResponseV1)) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Firmware wifi credentials packet too small: %d bytes",
                 decrypted.size());
        return;
      }
      ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Got PendingFirmwareWifiCredentialsResponseV1 (RSSI: %d, LQI: %u)",
               message.rssi, message.lqi);
      Ieee802154NetworkShared::PendingFirmwareWifiCredentialsResponseV1 *response =
          reinterpret_cast<Ieee802154NetworkShared::PendingFirmwareWifiCredentialsResponseV1 *>(decrypted.data());
      if (!_pending_firmware) {
        FirmwareUpdateWifi empty_firmware_update;
        _pending_firmware = empty_firmware_update;
      }
      memcpy(_pending_firmware->wifi_ssid, response->wifi_ssid, sizeof(response->wifi_ssid));
      _pending_firmware->wifi_ssid[sizeof(response->wifi_ssid)] = '\0';
      memcpy(_pending_firmware->wifi_password, response->wifi_password, sizeof(response->wifi_password));
      _pending_firmware->wifi_password[sizeof(response->wifi_password)] = '\0';
      firmware_credentials_identifier = response->identifier;
      xEventGroupSetBits(event_group, REQUESTED_DATA_MESSAGE_ANY);
      break;
    }

    case Ieee802154NetworkShared::MESSAGE_ID_PENDING_FIRMWARE_CHECKSUM_RESPONSE_V1: {
      if (decrypted.size() < sizeof(Ieee802154NetworkShared::PendingFirmwareChecksumResponseV1)) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Firmware checksum packet too small: %d bytes", decrypted.size());
        return;
      }
      ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Got PendingFirmwareChecksumResponseV1 (RSSI: %d, LQI: %u)",
               message.rssi, message.lqi);
      Ieee802154NetworkShared::PendingFirmwareChecksumResponseV1 *response =
          reinterpret_cast<Ieee802154NetworkShared::PendingFirmwareChecksumResponseV1 *>(decrypted.data());
      if (!_pending_firmware) {
        FirmwareUpdateWifi empty_firmware_update;
        _pending_firmware = empty_firmware_update;
      }
      memcpy(_pending_firmware->md5, response->md5, sizeof(response->md5));
      _pending_firmware->md5[sizeof(response->md5)] = '\0';
      firmware_checksum_identifier = response->identifier;
      xEventGroupSetBits(event_group, REQUESTED_DATA_MESSAGE_ANY);
      break;
    }

    case Ieee802154NetworkShared::MESSAGE_ID_PENDING_FIRMWARE_URL_RESPONSE_V1: {
      if (decrypted.size() < sizeof(Ieee802154NetworkShared::PendingFirmwareUrlResponseV1)) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Firmware url packet too small: %d bytes", decrypted.size());
        return;
      }
      ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Got PendingFirmwareUrlResponseV1 (RSSI: %d, LQI: %u)", message.rssi,
               message.lqi);
      Ieee802154NetworkShared::PendingFirmwareUrlResponseV1 *response =
          reinterpret_cast<Ieee802154NetworkShared::PendingFirmwareUrlResponseV1 *>(decrypted.data());
      if (!_pending_firmware) {
        FirmwareUpdateWifi empty_firmware_update;
        _pending_firmware = empty_firmware_update;
      }
      memcpy(_pending_firmware->url, response->url, sizeof(response->url));
      _pending_firmware->url[sizeof(response->url)] = '\0';
      firmware_url_identifier = response->identifier;
      xEventGroupSetBits(event_group, REQUESTED_DATA_MESSAGE_ANY);
      break;
    }
#endif

    case Ieee802154NetworkShared::MESSAGE_ID_SEND_DEVICE_INFO_RESPONSE_V1: {
      ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Got SendDeviceInfoResponseV1 (RSSI: %d, LQI: %u)", message.rssi,
               message.lqi);
      // Sent at the end of sendMessage(), or on the next wake if that fails.
      forgetSentDeviceInfo();
      xEventGroupSetBits(event_group, REQUESTED_DATA_MESSAGE_ANY);
      break;
    }

    case Ieee802154NetworkShared::MESSAGE_ID_PENDING_COMPLETE_RESPONSE_V1: {
      ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Got PendingCompleteResponseV1 (RSSI: %d, LQI: %u)", message.rssi,
               message.lqi);
      pending_complete = true;
      xEventGroupSetBits(event_group, REQUESTED_DATA_MESSAGE_ANY);
      break;
    }

    default:
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Got unhandled message %d", message_id);
      break;
    }
  });

  // Wait until the host says it is done, or no more messages has been received within a period.
  while (1) {
    auto bits = xEventGroupWaitBits(event_group, REQUESTED_DATA_MESSAGE_ANY, pdTRUE, pdFALSE,
                                    pdMS_TO_TICKS(_configuration.pending_data_idle_timeout_ms));
    auto got_any_message = ((bits & REQUESTED_DATA_MESSAGE_ANY) != 0);
    if (!got_any_message || rediscover_requested || pending_complete) {
      break;
    }
  }
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Data wait complete");

  _ieee802154.receive({}); // Stop receiving.

  if (rediscover_requested) {
    ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Looking for a host after forget host request");
    bool discovery_ok = true;
    if (_configuration.preferred_host) {
      forget(); // The next message starts with the preferred host.
    } else {
      discovery_ok = performDiscovery();
    }
    vEventGroupDelete(event_group);
    return discovery_ok;
  }

  // If we now have a complete firmware update, lets go and update the firmware.
#if IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154
  if (_pending_firmware) {
    auto result = performFirmwareUpdateViaIeee802154(*_pending_firmware);
    if (result != Ieee802154NetworkShared::FIRMWARE_OTA_RESULT_ALREADY_UPDATED) {
      auto successful = result == Ieee802154NetworkShared::FIRMWARE_OTA_RESULT_SUCCESS;
      teardown(); // Turn off 802.15.4, like after a firmware update over WiFi.
      onFirmwareUpdateDone(successful);
      vEventGroupDelete(event_group);
      return successful;
    }
  }
#else
  if (_pending_firmware) {
    if (firmware_credentials_identifier != firmware_url_identifier ||
        firmware_credentials_identifier != firmware_checksum_identifier) {
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Got firmware update but identifiers does not match in messages.");
    } else if (strlen(_pending_firmware->wifi_ssid) > 0 && strlen(_pending_firmware->wifi_password) > 0 &&
               strlen(_pending_firmware->url) > 0) {

      auto successful = performFirmwareUpdateViaWifi(*_pending_firmware);
      onFirmwareUpdateDone(successful);
      vEventGroupDelete(event_group);
      return successful;
    } else {
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG,
               " -- Got firmware update but with missing fields. Unable to perform firmware update.");
    }
  }
#endif

  vEventGroupDelete(event_group);
  return true;
}

void Ieee802154NetworkNode::onFirmwareUpdateDone(bool successful) {
  _firmware_update_done = true;
  bool restart = false;
  if (_on_firmware_update_complete) {
    restart = _on_firmware_update_complete(successful);
  } else {
    restart = successful;
  }

  if (restart) {
    ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Restarting...");
    vTaskDelay(1000 / portTICK_PERIOD_MS);
    esp_restart();
  }
}

void Ieee802154NetworkNode::acceptFirmware() {
  // The host acknowledged a message, so this firmware can reach the host and be updated again. Before this, the
  // bootloader rolls back a new firmware on reset (if CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE is set). Done before
  // requestData(), as a new firmware update can't be written while this one is not accepted.
  if (_firmware_accepted) {
    return;
  }
  _firmware_accepted = true;
  cancelRollback();
}

void Ieee802154NetworkNode::cancelRollback() {
#if IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154
  // Same as OtaHelper::cancelRollback(), used with firmware updates over WiFi.
  if (esp_ota_check_rollback_is_possible()) {
    ESP_LOGI(Ieee802154NetworkNodeLog::TAG,
             "Canceling rollback and accepting the new firmware (if firmware was written)");
    esp_ota_mark_app_valid_cancel_rollback();
  }
#else
  _ota_helper.cancelRollback();
#endif
}

#if IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154
uint8_t Ieee802154NetworkNode::performFirmwareUpdateViaIeee802154(const FirmwareUpdateIeee802154 &firmware_update) {
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, "Performing firmware update over 802.15.4");
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Size: %" PRIu32 " bytes", firmware_update.size);
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- MD5 checksum: %s", firmware_update.md5);
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Firmware version: %" PRIu32, firmware_update.firmware_version);

  using namespace Ieee802154NetworkShared;
  const uint32_t identifier = firmware_update.identifier;
  const uint32_t size = firmware_update.size;

  if (firmware_update.firmware_version != 0 && firmware_update.firmware_version == _configuration.firmware_version) {
    ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Already running this firmware version, no update needed.");
    sendFirmwareUpdateResult(identifier, FIRMWARE_OTA_RESULT_ALREADY_UPDATED);
    return FIRMWARE_OTA_RESULT_ALREADY_UPDATED;
  }

  if (size == 0 || strlen(firmware_update.md5) != sizeof(PendingFirmwareOtaResponseV1::md5)) {
    ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Invalid size or MD5 checksum. Firmware update aborted.");
    sendFirmwareUpdateResult(identifier, FIRMWARE_OTA_RESULT_INVALID);
    return FIRMWARE_OTA_RESULT_INVALID;
  }

  const esp_partition_t *partition = esp_ota_get_next_update_partition(nullptr);
  if (partition == nullptr || size > partition->size) {
    ESP_LOGW(Ieee802154NetworkNodeLog::TAG,
             " -- No OTA partition with room for the firmware. Firmware update aborted.");
    sendFirmwareUpdateResult(identifier, FIRMWARE_OTA_RESULT_FLASH_ERROR);
    return FIRMWARE_OTA_RESULT_FLASH_ERROR;
  }

  // Chunks for the current request, filled in by the receive callback. Shared with the callback, as it may still run
  // for a moment after receiving has been stopped.
  struct Chunks {
    ~Chunks() {
      if (event_group != nullptr) {
        vEventGroupDelete(event_group);
      }
    }
    EventGroupHandle_t event_group = nullptr;
    std::mutex mutex;
    uint32_t offset = 0;                              // Offset of the first chunk asked for.
    uint8_t count = 0;                                // Number of chunks asked for, or 0 when not taking chunks.
    uint8_t received = 0;                             // Number of chunks received.
    uint8_t sizes[FIRMWARE_CHUNKS_PER_REQUEST] = {0}; // Size of each chunk, or 0 if not received.
    uint8_t data[FIRMWARE_CHUNKS_PER_REQUEST * FIRMWARE_CHUNK_MAX_DATA_SIZE] = {0};
    bool unavailable = false; // Host sent FirmwareChunkUnavailableResponseV1.
    uint8_t unavailable_reason = 0;
    uint16_t retry_after_ms = 0;
  };
  std::shared_ptr<Chunks> chunks(new (std::nothrow) Chunks());
  if (!chunks || (chunks->event_group = xEventGroupCreate()) == nullptr) {
    ESP_LOGE(Ieee802154NetworkNodeLog::TAG, " -- Out of memory. Firmware update aborted.");
    sendFirmwareUpdateResult(identifier, FIRMWARE_OTA_RESULT_FLASH_ERROR);
    return FIRMWARE_OTA_RESULT_FLASH_ERROR;
  }

  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Erasing partition %s", partition->label);
  esp_ota_handle_t ota_handle = 0;
  auto err = esp_ota_begin(partition, size, &ota_handle);
  if (err != ESP_OK) {
    ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Failed to start writing firmware: %s", esp_err_to_name(err));
    sendFirmwareUpdateResult(identifier, FIRMWARE_OTA_RESULT_FLASH_ERROR);
    return FIRMWARE_OTA_RESULT_FLASH_ERROR;
  }

  _ieee802154.receive([this, chunks, identifier, size](Ieee802154::Message message) {
    if (message.source_address != _host_address) {
      return;
    }
    auto decrypted = _gcm_encryption.decrypt(
        message.payload, std::min(static_cast<size_t>(message.payload_size), sizeof(message.payload)));
    if (decrypted.empty()) {
      return;
    }
    uint8_t message_id = decrypted.data()[0];
    switch (message_id) {
    case MESSAGE_ID_FIRMWARE_CHUNK_RESPONSE_V1: {
      if (decrypted.size() <= sizeof(FirmwareChunkResponseV1)) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Firmware chunk packet too small: %d bytes", decrypted.size());
        return;
      }
      FirmwareChunkResponseV1 *response = reinterpret_cast<FirmwareChunkResponseV1 *>(decrypted.data());
      uint32_t chunk_offset = response->offset;
      size_t chunk_size = decrypted.size() - sizeof(FirmwareChunkResponseV1);
      if (response->identifier != identifier || chunk_offset >= size ||
          chunk_size != std::min<size_t>(FIRMWARE_CHUNK_MAX_DATA_SIZE, size - chunk_offset)) {
        return;
      }

      bool all_received = false;
      {
        std::scoped_lock lock(chunks->mutex);
        if (chunks->count == 0 || chunk_offset < chunks->offset ||
            (chunk_offset - chunks->offset) % FIRMWARE_CHUNK_MAX_DATA_SIZE != 0) {
          return; // Not for the current request.
        }
        uint32_t index = (chunk_offset - chunks->offset) / FIRMWARE_CHUNK_MAX_DATA_SIZE;
        if (index >= chunks->count) {
          return;
        }
        if (chunks->sizes[index] == 0) {
          memcpy(&chunks->data[chunk_offset - chunks->offset], response->data, chunk_size);
          chunks->sizes[index] = chunk_size;
          chunks->received++;
        }
        all_received = chunks->received == chunks->count;
      }
      xEventGroupSetBits(chunks->event_group, all_received ? FIRMWARE_CHUNK_REQUEST_DONE : FIRMWARE_CHUNK_RECEIVED);
      break;
    }

    case MESSAGE_ID_FIRMWARE_CHUNK_UNAVAILABLE_RESPONSE_V1: {
      if (decrypted.size() < sizeof(FirmwareChunkUnavailableResponseV1)) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Firmware chunk unavailable packet too small: %d bytes",
                 decrypted.size());
        return;
      }
      FirmwareChunkUnavailableResponseV1 *response =
          reinterpret_cast<FirmwareChunkUnavailableResponseV1 *>(decrypted.data());
      if (response->identifier != identifier) {
        return;
      }
      {
        std::scoped_lock lock(chunks->mutex);
        if (chunks->count == 0) {
          return;
        }
        chunks->unavailable = true;
        chunks->unavailable_reason = response->reason;
        chunks->retry_after_ms = response->retry_after_ms;
      }
      xEventGroupSetBits(chunks->event_group, FIRMWARE_CHUNK_REQUEST_DONE);
      break;
    }

    default:
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Got unhandled message %d during firmware update", message_id);
      break;
    }
  });

  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Downloading firmware");
  uint8_t result = FIRMWARE_OTA_RESULT_SUCCESS;
  md5_context_t md5_context;
  esp_rom_md5_init(&md5_context);
  uint32_t offset = 0; // Firmware written so far.
  uint32_t requests = 0;
  uint8_t unanswered_requests = 0;
  uint32_t next_progress_log = size / 10;
  TickType_t started_at = xTaskGetTickCount();
  TickType_t last_progress_at = started_at;

  while (offset < size) {
    if (xTaskGetTickCount() - last_progress_at > pdMS_TO_TICKS(FIRMWARE_MAX_TIME_WITHOUT_PROGRESS_MS)) {
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- No firmware data for %" PRIu32 " ms. Firmware update aborted.",
               FIRMWARE_MAX_TIME_WITHOUT_PROGRESS_MS);
      result = FIRMWARE_OTA_RESULT_TIMEOUT;
      break;
    }

    uint32_t chunks_left = (size - offset + FIRMWARE_CHUNK_MAX_DATA_SIZE - 1) / FIRMWARE_CHUNK_MAX_DATA_SIZE;
    uint8_t count = std::min<uint32_t>(FIRMWARE_CHUNKS_PER_REQUEST, chunks_left);
    {
      std::scoped_lock lock(chunks->mutex);
      chunks->offset = offset;
      chunks->count = count;
      chunks->received = 0;
      memset(chunks->sizes, 0, sizeof(chunks->sizes));
      chunks->unavailable = false;
    }
    xEventGroupClearBits(chunks->event_group, FIRMWARE_CHUNK_RECEIVED | FIRMWARE_CHUNK_REQUEST_DONE);

    FirmwareChunkRequestV1 chunk_request = {
        .identifier = identifier,
        .offset = offset,
        .count = count,
    };
    auto encrypted = _gcm_encryption.encrypt(&chunk_request, sizeof(chunk_request));
    Ieee802154::TransmitResult tx_result;
    if (!encrypted.empty()) {
      tx_result =
          _ieee802154.transmit(_host_address, encrypted.data(), encrypted.size(), _configuration.data_frame_retries);
    }
    requests++;

    if (tx_result) {
      // Wait until all chunks asked for are received, the host says it does not have them, or no chunk was received
      // for a while.
      while (true) {
        auto bits = xEventGroupWaitBits(chunks->event_group, FIRMWARE_CHUNK_RECEIVED | FIRMWARE_CHUNK_REQUEST_DONE,
                                        pdTRUE, pdFALSE, pdMS_TO_TICKS(FIRMWARE_CHUNK_TIMEOUT_MS));
        if ((bits & FIRMWARE_CHUNK_REQUEST_DONE) != 0 || (bits & FIRMWARE_CHUNK_RECEIVED) == 0) {
          break;
        }
      }
    } else {
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG,
               " -- Failed to send chunk request (attempts: %u, errors: %u, last_error: %d)", tx_result.attempts,
               tx_result.errors, tx_result.last_error);
    }

    // Stop taking chunks for this request, so they can be written to flash without holding the lock. Chunks after a
    // missing one are dropped, and asked for again.
    uint32_t received_size = 0;
    uint8_t received = 0;
    bool unavailable = false;
    uint8_t unavailable_reason = 0;
    uint16_t retry_after_ms = 0;
    {
      std::scoped_lock lock(chunks->mutex);
      for (uint8_t i = 0; i < chunks->count && chunks->sizes[i] != 0; ++i) {
        received_size += chunks->sizes[i];
      }
      received = chunks->received;
      unavailable = chunks->unavailable;
      unavailable_reason = chunks->unavailable_reason;
      retry_after_ms = chunks->retry_after_ms;
      chunks->count = 0;
    }

    if (received_size > 0) {
      err = esp_ota_write(ota_handle, chunks->data, received_size);
      if (err != ESP_OK) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Failed to write firmware: %s", esp_err_to_name(err));
        result = FIRMWARE_OTA_RESULT_FLASH_ERROR;
        break;
      }
      esp_rom_md5_update(&md5_context, chunks->data, received_size);
      offset += received_size;
      unanswered_requests = 0;
      last_progress_at = xTaskGetTickCount();
      if (offset >= next_progress_log) {
        ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Downloaded %" PRIu32 " of %" PRIu32 " bytes (%" PRIu32 "%%)",
                 offset, size, static_cast<uint32_t>(static_cast<uint64_t>(offset) * 100 / size));
        next_progress_log = offset + size / 10;
      }
    }

    if (unavailable) {
      if (unavailable_reason == FIRMWARE_CHUNK_UNAVAILABLE_ABORT) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Host aborted the firmware update.");
        result = FIRMWARE_OTA_RESULT_ABORTED;
        break;
      }
      // Ask again later.
      vTaskDelay(pdMS_TO_TICKS(std::min<uint32_t>(retry_after_ms, FIRMWARE_MAX_RETRY_AFTER_MS)));
    } else if (received == 0) {
      if (++unanswered_requests >= FIRMWARE_MAX_UNANSWERED_REQUESTS) {
        ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- No answer from host. Firmware update aborted.");
        result = FIRMWARE_OTA_RESULT_TIMEOUT;
        break;
      }
    }
  }

  _ieee802154.receive({}); // Stop receiving.

  if (result == FIRMWARE_OTA_RESULT_SUCCESS) {
    uint8_t digest[16];
    esp_rom_md5_final(digest, &md5_context);
    char md5[33];
    for (size_t i = 0; i < sizeof(digest); ++i) {
      snprintf(&md5[i * 2], 3, "%02x", digest[i]);
    }
    if (strncasecmp(md5, firmware_update.md5, sizeof(md5) - 1) != 0) {
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- MD5 checksum mismatch, got %s. Firmware update aborted.", md5);
      result = FIRMWARE_OTA_RESULT_INVALID;
    }
  }

  if (result == FIRMWARE_OTA_RESULT_SUCCESS) {
    // Also checks that the firmware is a valid image. Frees the handle even on failure.
    err = esp_ota_end(ota_handle);
    if (err != ESP_OK) {
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Firmware not accepted: %s", esp_err_to_name(err));
      result = err == ESP_ERR_OTA_VALIDATE_FAILED ? FIRMWARE_OTA_RESULT_INVALID : FIRMWARE_OTA_RESULT_FLASH_ERROR;
    } else if ((err = esp_ota_set_boot_partition(partition)) != ESP_OK) {
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Failed to set boot partition: %s", esp_err_to_name(err));
      result = FIRMWARE_OTA_RESULT_FLASH_ERROR;
    }
  } else {
    esp_ota_abort(ota_handle);
  }

  uint32_t elapsed_ms = (xTaskGetTickCount() - started_at) * portTICK_PERIOD_MS;
  if (result == FIRMWARE_OTA_RESULT_SUCCESS) {
    ESP_LOGI(Ieee802154NetworkNodeLog::TAG,
             " -- Firmware update successful (%" PRIu32 " bytes in %" PRIu32 " ms, %" PRIu32 " requests).", size,
             elapsed_ms, requests);
  } else {
    ESP_LOGW(Ieee802154NetworkNodeLog::TAG,
             " -- Firmware update failed with result %u (%" PRIu32 " of %" PRIu32 " bytes in %" PRIu32 " ms, %" PRIu32
             " requests).",
             result, offset, size, elapsed_ms, requests);
  }
  sendFirmwareUpdateResult(identifier, result);
  return result;
}

void Ieee802154NetworkNode::sendFirmwareUpdateResult(uint32_t identifier, uint8_t result) {
  Ieee802154NetworkShared::FirmwareOtaResultV1 message = {
      .identifier = identifier,
      .result = result,
  };
  auto encrypted = _gcm_encryption.encrypt(&message, sizeof(message));
  if (encrypted.empty()) {
    ESP_LOGE(Ieee802154NetworkNodeLog::TAG, " -- Failed to encrypt firmware update result");
    return;
  }
  auto tx_result =
      _ieee802154.transmit(_host_address, encrypted.data(), encrypted.size(), _configuration.data_frame_retries);
  if (tx_result) {
    ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Sent firmware update result %u (attempts: %u)", result,
             tx_result.attempts);
  } else {
    ESP_LOGW(Ieee802154NetworkNodeLog::TAG,
             " -- Failed to send firmware update result %u (attempts: %u, errors: %u, last_error: %d)", result,
             tx_result.attempts, tx_result.errors, tx_result.last_error);
  }
}
#else
bool Ieee802154NetworkNode::performFirmwareUpdateViaWifi(FirmwareUpdateWifi &firmware_update) {
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, "Performing firmware update");
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- SSID: %s", firmware_update.wifi_ssid);
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Password (length): %d", strlen(firmware_update.wifi_password));
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- MD5 checksum: %s", firmware_update.md5);
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- URL: %s", firmware_update.url);

  char hostname[32]; // Max allowed is 32
  snprintf(hostname, sizeof(hostname), "ieee802154node_%llx", deviceMacAddress());
  WiFiHelper _wifi_helper(hostname);

  // Turn of 802.15.4
  teardown();

  if (!_wifi_helper.connectToAp(firmware_update.wifi_ssid, firmware_update.wifi_password, false, 10000)) {
    ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Unable to connect to WiFi. Firmware update aborted.");
    _wifi_helper.disconnect();
    return false;
  }

  // Start OTA.
  auto url = std::string(firmware_update.url);
  auto md5str = std::string(firmware_update.md5);
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Starting firmware update from %s", firmware_update.url);
  if (!_ota_helper.updateFrom(url, OtaHelper::FlashMode::FIRMWARE, md5str)) {
    ESP_LOGW(Ieee802154NetworkNodeLog::TAG, " -- Failed to download firmware update.");
    _wifi_helper.disconnect();
    return false;
  }

  // Successful update.
  _wifi_helper.disconnect();
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, " -- Firmware update successful.");
  return true;
}
#endif

bool Ieee802154NetworkNode::sendDeviceInfo() {
  std::scoped_lock lock(_send_mutex);
  _firmware_update_done = false;

  if (!prepareToSend()) {
    return false;
  }

  uint8_t fields[DEVICE_INFO_BUFFER_SIZE];
  auto size = collectDeviceInfo(fields, sizeof(fields));
  bool sent = transmitDeviceInfo(fields, size);
  if (sent) {
    storeHostIfNew();
    setSentDeviceInfo(deviceInfoHash(fields, size));
  }
  teardown();
  return sent;
}

void Ieee802154NetworkNode::sendDeviceInfoIfChanged() {
  if (!_configuration.send_device_info || _firmware_update_done) {
    return;
  }

  uint8_t fields[DEVICE_INFO_BUFFER_SIZE];
  auto size = collectDeviceInfo(fields, sizeof(fields));
  auto hash = deviceInfoHash(fields, size);
  if (_Ieee802154NetworkNode_device_info_hash_is_set == DEVICE_INFO_HASH_IS_SET &&
      _Ieee802154NetworkNode_device_info_hash == hash) {
    return; // The host has it.
  }
  // Not in RTC memory, like after power on, or changed. Reading NVS takes about 0.3 ms, so only done then.
  uint32_t sent_hash = 0;
  if (_nvs_storage.readFromNVS(NVS_KEY_DEVICE_INFO, sent_hash) && sent_hash == hash) {
    _Ieee802154NetworkNode_device_info_hash = hash;
    _Ieee802154NetworkNode_device_info_hash_is_set = DEVICE_INFO_HASH_IS_SET;
    return; // The host has it.
  }

  if (transmitDeviceInfo(fields, size)) {
    setSentDeviceInfo(hash);
  }
}

void Ieee802154NetworkNode::setSentDeviceInfo(uint32_t hash) {
  _nvs_storage.writeToNVS(NVS_KEY_DEVICE_INFO, hash);
  _Ieee802154NetworkNode_device_info_hash = hash;
  _Ieee802154NetworkNode_device_info_hash_is_set = DEVICE_INFO_HASH_IS_SET;
}

void Ieee802154NetworkNode::forgetSentDeviceInfo() {
  _Ieee802154NetworkNode_device_info_hash_is_set = 0;
  _nvs_storage.eraseKey(NVS_KEY_DEVICE_INFO);
}

size_t Ieee802154NetworkNode::collectDeviceInfo(uint8_t *buffer, size_t capacity) {
  using namespace Ieee802154NetworkShared;
  DeviceInfoWriter writer(buffer, capacity);

  esp_chip_info_t chip_info;
  esp_chip_info(&chip_info);
  writer.addUint(DEVICE_INFO_TAG_CHIP_MODEL, chip_info.model);
  writer.addUint(DEVICE_INFO_TAG_CHIP_REVISION, chip_info.revision);

  // The size of the flash chip, or if that can't be read, the size in the firmware image header.
  uint32_t flash_size = 0;
  if (esp_flash_get_physical_size(nullptr, &flash_size) == ESP_OK ||
      esp_flash_get_size(nullptr, &flash_size) == ESP_OK) {
    writer.addUint(DEVICE_INFO_TAG_FLASH_SIZE, flash_size);
  }

#if CONFIG_SPIRAM
  size_t psram_size = esp_psram_get_size();
  if (psram_size > 0) {
    writer.addUint(DEVICE_INFO_TAG_PSRAM_SIZE, psram_size);
  }
#endif

  const esp_partition_t *partition = esp_ota_get_next_update_partition(nullptr);
  if (partition != nullptr) {
    writer.addUint(DEVICE_INFO_TAG_MAX_FIRMWARE_SIZE, partition->size);
  }

#if IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154
  writer.addUint(DEVICE_INFO_TAG_FIRMWARE_UPDATE, DEVICE_INFO_FIRMWARE_UPDATE_IEEE802154);
#else
  writer.addUint(DEVICE_INFO_TAG_FIRMWARE_UPDATE, DEVICE_INFO_FIRMWARE_UPDATE_WIFI);
#endif

  uint32_t flags = 0;
#if CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE
  flags |= DEVICE_INFO_FLAG_ROLLBACK;
#endif
  writer.addUint(DEVICE_INFO_TAG_FLAGS, flags);

  writer.addVersion(DEVICE_INFO_TAG_IDF_VERSION, ESP_IDF_VERSION_MAJOR, ESP_IDF_VERSION_MINOR, ESP_IDF_VERSION_PATCH);
  writer.addVersion(DEVICE_INFO_TAG_LIBRARY_VERSION, VERSION_MAJOR, VERSION_MINOR, VERSION_PATCH);

  if (_configuration.hardware != nullptr && _configuration.hardware[0] != '\0') {
    writer.addString(DEVICE_INFO_TAG_HARDWARE, _configuration.hardware);
  }

  if (_on_device_info) {
    _on_device_info(writer);
  }

  return writer.size();
}

uint32_t Ieee802154NetworkNode::deviceInfoHash(const uint8_t *fields, size_t size) const {
  // Includes the firmware version, so the device information is sent again after a firmware update. A host that
  // didn't know the message before the update then gets it too.
  uint32_t hash = esp_rom_crc32_le(0, reinterpret_cast<const uint8_t *>(&_configuration.firmware_version),
                                   sizeof(_configuration.firmware_version));
  return esp_rom_crc32_le(hash, fields, size);
}

bool Ieee802154NetworkNode::transmitDeviceInfo(const uint8_t *fields, size_t size) {
  using namespace Ieee802154NetworkShared;

  // Split the fields into parts that fit in one message each, with whole fields in each part.
  struct Part {
    size_t offset;
    size_t size;
  };
  std::vector<Part> parts;
  DeviceInfoReader reader(fields, size);
  DeviceInfoField field;
  size_t offset = 0;
  while (reader.next(field)) {
    size_t field_size = 2 + field.length;
    if (parts.empty() || parts.back().size + field_size > DEVICE_INFO_MAX_FIELDS_SIZE) {
      parts.push_back({.offset = offset, .size = 0});
    }
    parts.back().size += field_size;
    offset += field_size;
  }
  if (parts.empty() || parts.size() > UINT8_MAX) {
    return false;
  }

  uint8_t message[MAX_MESSAGE_SIZE];
  auto *device_info = reinterpret_cast<DeviceInfoV1 *>(message);
  for (size_t i = 0; i < parts.size(); ++i) {
    device_info->id = MESSAGE_ID_DEVICE_INFO_V1;
    device_info->part = i;
    device_info->parts = parts.size();
    memcpy(device_info->fields, &fields[parts[i].offset], parts[i].size);
    auto encrypted = _gcm_encryption.encrypt(message, sizeof(DeviceInfoV1) + parts[i].size);
    if (encrypted.empty()) {
      ESP_LOGE(Ieee802154NetworkNodeLog::TAG, "Failed to encrypt device information");
      return false;
    }
    auto tx_result =
        _ieee802154.transmit(_host_address, encrypted.data(), encrypted.size(), _configuration.data_frame_retries);
    if (!tx_result) {
      ESP_LOGW(Ieee802154NetworkNodeLog::TAG,
               "Failed to send device information, part %u of %u (attempts: %u, errors: %u, last_error: %d)",
               (unsigned)(i + 1), (unsigned)parts.size(), tx_result.attempts, tx_result.errors, tx_result.last_error);
      return false;
    }
  }
  ESP_LOGI(Ieee802154NetworkNodeLog::TAG, "Sent device information (%u bytes in %u messages)", (unsigned)size,
           (unsigned)parts.size());
  return true;
}

uint64_t Ieee802154NetworkNode::deviceMacAddress() const { return _ieee802154.deviceMacAddress(); }

void Ieee802154NetworkNode::teardown() {
  // Store in RTC memory
  _Ieee802154NetworkNode_next_sequence_number = _ieee802154.nextSequenceNumber();
  _ieee802154.teardown();
}

void Ieee802154NetworkNode::forget() {
  _host_address = 0;
  _channel = 0;
  _nvs_storage.eraseKey(NVS_KEY_HOST);
  _nvs_storage.eraseKey(NVS_KEY_CHANNEL);
}

void Ieee802154NetworkNode::setChannel(uint8_t channel) {
  if (!_nvs_initialized) {
    initializeNvs();
    _nvs_initialized = true;
  }
  _channel = std::clamp(channel, (uint8_t)11, (uint8_t)26);
  _ieee802154.setChannel(_channel);
  _nvs_storage.writeToNVS(NVS_KEY_CHANNEL, _channel);
}

uint8_t Ieee802154NetworkNode::channel() const { return _channel; }

bool Ieee802154NetworkNode::energyDetect(int8_t &power, uint32_t duration_symbols, uint32_t timeout_ms) {
  std::scoped_lock lock(_send_mutex);

  if (!_nvs_initialized) {
    initializeNvs();
    _nvs_initialized = true;
  }

  if (_channel == 0) {
    uint8_t channel = 0;
    if (_nvs_storage.readFromNVS(NVS_KEY_CHANNEL, channel)) {
      _channel = channel;
      _ieee802154.setChannel(_channel);
    }
  }

  if (!_ieee802154.initialize(false)) {
    ESP_LOGE(Ieee802154NetworkNodeLog::TAG, "Failed to initialize 802.15.4 radio");
    return false;
  }

  bool ok = _ieee802154.energyDetect(power, duration_symbols, timeout_ms);
  teardown();
  return ok;
}

uint64_t Ieee802154NetworkNode::hostMacAddress() const { return _host_address; }

void Ieee802154NetworkNode::initializeNvs() {
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);
}
