// Copyright (c) Johan Böhlin
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include "impl/NvsStorage.h"
#include <GCMEncryption.h>
#include <Ieee802154.h>
#include <Ieee802154NetworkShared.h>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <sdkconfig.h>
#include <vector>

// How the node downloads a firmware update, set in Kconfig (menuconfig: IEEE 802.15.4 Network Node -> Firmware update).
// Without Kconfig, like on Arduino or as a PlatformIO library, firmware is updated over WiFi. There, define
// CONFIG_IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_IEEE802154 to update over 802.15.4 instead.
#if defined(CONFIG_IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_IEEE802154)
#define IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154 1
#else
#define IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154 0
#endif

#if !IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154
#include <OtaHelper.h>
// Firmware updates over WiFi download the firmware with OtaHelper::updateFrom(). The other OTA methods in
// ConnectionHelper are not used, and can be left out.
#if defined(CONNECTION_HELPER_OTA_URL) && !CONNECTION_HELPER_OTA_URL
#error "Firmware updates over WiFi need CONFIG_CONNECTION_HELPER_OTA_URL (menuconfig: ConnectionHelper)."
#endif
#endif

namespace Ieee802154NetworkNodeLog {
const char TAG[] = "802.15.4 Node";
} // namespace Ieee802154NetworkNodeLog

class Ieee802154NetworkNode {
public:
  static constexpr uint16_t DEFAULT_PAN_ID = 0x9191;

  // Version of this library, sent to the host in the device information. Same as in idf_component.yml.
  static constexpr uint8_t VERSION_MAJOR = 2;
  static constexpr uint8_t VERSION_MINOR = 1;
  static constexpr uint8_t VERSION_PATCH = 1;

  struct PayloadMessage {
    Ieee802154NetworkNode &host;
    std::vector<uint8_t> payload;
  };

  struct TimestampMessage {
    Ieee802154NetworkNode &host;
    uint64_t timestamp; // unix timestamp in seconds, UTC.
  };

  /**
   * Lower the transmit power when the host is close, to save battery. The signal strength at the host is estimated from
   * the ACK the host sends back, assuming the same path loss in both directions. The transmit power is lowered at most
   * 3 dB per message, and raised right away when needed. If sending at a lowered power fails, the message is sent again
   * at full power (Configuration::tx_power), which is then used until the next successful message. Discovery and
   * requests for pending data are always done at full power. The power is kept in RTC memory over deep sleep, and
   * starts at full power on power on.
   */
  struct AdaptiveTxPower {
    /**
     * @brief Enable adaptive transmit power.
     * Defaults to false (always send at Configuration::tx_power).
     */
    bool enabled = false;
    /**
     * @brief Lowest transmit power to use, in dBm. The ESP32-C6 supports -15 to 20 dBm.
     * Defaults to 0 dBm.
     */
    int8_t min_tx_power = 0;
    /**
     * @brief Wanted signal strength at the host, in dBm. Lower saves more battery but leaves less margin for changes in
     * the surroundings, like opened doors or people moving around.
     * Defaults to -65 dBm.
     */
    int8_t target_rssi_at_host = -65;
    /**
     * @brief Transmit power of the host, in dBm, to estimate the path loss from the signal strength of its ACKs. Should
     * match the tx_power of the host.
     * Defaults to 20 dBm.
     */
    int8_t host_tx_power = 20;
    /**
     * @brief How many times to retry sending at lowered power before sending at full power instead.
     * Defaults to 3.
     */
    uint8_t reduced_power_retries = 3;
  };

  /**
   * A host to use instead of the best one found with discovery. See Configuration::preferred_host.
   */
  struct PreferredHost {
    uint64_t mac_address; // Of the host, like 0x404ccafffe123456. See deviceMacAddress() on the host.
    uint8_t channel;      // Channel the host is on, between 11 and 26.
  };

  struct Configuration {
    /**
     * Encyption key used for the GCM packet encryption. Must be exact 16 bytes long. \0 does not count.
     *
     */
    const char *gcm_encryption_key;
    /**
     * Secret used for the GCM packet encryption to validate the integrity of the messages. We expect the decrypted
     * payload to contain this string. Must be exact 8 bytes long. \0 does not count.
     */
    const char *gcm_encryption_secret;
    /**
     * This is the firmware version of the node. This is important so the host knows when to indicate when there is a
     * new firmware, and only send a firmware update payload if so. Incremental.
     */
    const uint32_t firmware_version;
    /**
     * Private Area Network Identifier. Should be same between host and node.
     */
    uint16_t pan_id = DEFAULT_PAN_ID;
    /**
     * @brief Transmit power in dB.
     * Unknown allowed range.
     */
    int8_t tx_power = 20;
    /**
     * @brief How many times to try resending a data frame on failure (no ACK, busy CCA, etc.).
     * Defaults to 30.
     */
    uint8_t data_frame_retries = 30;
    /**
     * @brief How many times to try resending a data request frame on failure (no ACK, busy CCA, etc.).
     * Defaults to 30.
     */
    uint8_t data_request_retries = 30;
    /**
     * @brief How many times to try resending a discovery broadcast frame on failure (busy CCA, etc.).
     * Defaults to 3 (since discovery already sends multiple broadcast attempts per channel, a low retry count avoids
     * stalling on heavily Wi-Fi-congested channels).
     */
    uint8_t discovery_broadcast_retries = 3;
    /**
     * @brief When the host has pending data, how long to wait for the next message from the host before giving up and
     * returning. A host that sends PendingCompleteResponseV1 after its last message ends the wait right away, so this
     * timeout is only waited out with older hosts, or if that message is lost.
     * Defaults to 1000 ms.
     */
    uint32_t pending_data_idle_timeout_ms = 1000;
    /**
     * @brief How long to wait before sending the message a second time, after the first attempt failed.
     * Defaults to 1000 ms.
     */
    uint32_t send_retry_delay_ms = 1000;
    /**
     * @brief How many discovery broadcasts to send on each channel during discovery. At least 1.
     * Defaults to 4.
     */
    uint8_t discovery_broadcasts_per_channel = 4;
    /**
     * @brief During discovery, first scan the channel the host was last known to be on, and stop there if a host on
     * that channel answers. All channels are scanned only if none does. Saves most of the discovery time when the host
     * was only unreachable for a while, but the node will then not move to a better host on another channel.
     * Defaults to false (always scan all channels).
     */
    bool discovery_try_last_channel_first = false;
    /**
     * @brief After a failed discovery, skip discovery the next 1, 2, 4, ... times it would be done, up to this many
     * times, so a node whose host is down does not scan all channels every time it wakes up. Sending a message still
     * fails while discovery is skipped. Kept in RTC memory over deep sleep, and reset on the first successful send or
     * discovery.
     * Defaults to 0 (never skip).
     */
    uint8_t discovery_backoff_max_skips = 0;
    /**
     * @brief Skip discovery when sending failed only because the channel was busy (CCA), so no attempt ever got to
     * wait for an ACK from the host. The host was not asked, so scanning all channels is unlikely to help.
     * Defaults to false.
     */
    bool skip_discovery_on_cca_busy = false;
    /**
     * @brief Lower the transmit power when the host is close. See AdaptiveTxPower.
     * Defaults to disabled.
     */
    AdaptiveTxPower adaptive_tx_power = {};
    /**
     * @brief Send the device information to the host by itself, at the end of sendMessage(): after host discovery,
     * after the firmware changed (an update, a rollback or a flash over USB), when the fields of the application
     * change, and when the host asks for it. Takes one more message to the host each time. When false, the device
     * information is only sent with sendDeviceInfo(). See sendDeviceInfo().
     * Defaults to true.
     */
    bool send_device_info = true;
    /**
     * @brief Hardware the node runs on, like the name of the board. Sent to the host in the device information. At most
     * 32 bytes, longer is cut.
     * Defaults to nullptr (not sent).
     */
    const char *hardware = nullptr;
    /**
     * @brief Use this host, without discovery. Only if it can't be reached, the node looks for a host with discovery,
     * and keeps using the host it finds. Each time it would look for a host again, like when that one can't be reached
     * either, or after forget(), it tries the preferred host first. If the preferred host answers the discovery, like
     * when it has moved to another channel, it is used even if another host is better.
     * A node that already has a host changes to the preferred one when this is set or changed.
     * Defaults to std::nullopt (use the best host found with discovery).
     */
    std::optional<PreferredHost> preferred_host = std::nullopt;
  };

  Ieee802154NetworkNode(Configuration configuration);

public:
  /**
   * Result of a sendMessage() operation, including transmit status (attempts, errors, last error, ACK RSSI, ACK LQI)
   * and any pending timestamp or payload received from the host.
   * Converts implicitly to bool for easy `if (result)` checks.
   */
  struct SendMessageResult : Ieee802154::TransmitStatus {
    enum class Status {
      Success,
      Failure,
    };
    static constexpr Status Success = Status::Success;
    static constexpr Status Failure = Status::Failure;

    Status status = Status::Failure;
    std::optional<uint64_t> timestamp;
    std::optional<std::vector<uint8_t>> payload;

    constexpr SendMessageResult() = default;
    constexpr SendMessageResult(Status status) : Ieee802154::TransmitStatus(), status(status) {}
    constexpr SendMessageResult(Status status, const Ieee802154::TransmitStatus &tx_status)
        : Ieee802154::TransmitStatus(tx_status), status(status) {}
    SendMessageResult(Status status, const Ieee802154::TransmitStatus &tx_status, std::optional<uint64_t> timestamp,
                      std::optional<std::vector<uint8_t>> payload)
        : Ieee802154::TransmitStatus(tx_status), status(status), timestamp(timestamp), payload(std::move(payload)) {}

    constexpr operator Status() const { return status; }
    constexpr operator bool() const { return status == Status::Success; }
  };

  /**
   * Send a message to the host.
   * If no host can be found or there is channel mismatch, will go into discovery mode and try to find the host.
   * If a timestamp or payload was received during the send, it is returned in the timestamp and payload fields of the
   * result. In case of a firmware update, this function will never return and instead firmware will commence and
   * the device will restart on update complete.
   *
   * @param message the message to send. Maximum message size is 74 bytes.
   * @return SendMessageResult indicating Success or Failure, along with attempts, errors, last_error, ack_rssi,
   * ack_lqi, and any pending timestamp or payload.
   */
  SendMessageResult sendMessage(const std::vector<uint8_t> &message);
  /**
   * Send a message to the host.
   * If no host can be found or there is channel mismatch, will go into discovery mode and try to find the host.
   * If a timestamp or payload was received during the send, it is returned in the timestamp and payload fields of the
   * result. In case of a firmware update, this function will never return and instead firmware will commence and
   * the device will restart on update complete.
   *
   * @param message the message to send.
   * @param message_size maxium message size is 74 bytes.
   * @return SendMessageResult indicating Success or Failure, along with attempts, errors, last_error, ack_rssi,
   * ack_lqi, and any pending timestamp or payload.
   */
  SendMessageResult sendMessage(const uint8_t *message, uint8_t message_size);

  /**
   * return true to restart the device (default behavior), or false to not restart the device. Usually you want to
   * restart the device upon firmware update complete. Parameter successful indicates if the firmware update was
   * successful or not.
   */
  typedef std::function<bool(bool successful)> OnFirmwareUpdateComplete;

  /**
   * Set the function to be called upon firmare update completed.
   * If no callback is set, device will restart on sucessful firmware update, but not on failure.
   *
   */
  void setOnFirmwareUpdated(OnFirmwareUpdateComplete on_firmware_update_complete) {
    _on_firmware_update_complete = on_firmware_update_complete;
  }

  /**
   * Send the device information to the host: chip model and revision, flash and PSRAM size, largest firmware the node
   * can update to, how the node updates its firmware, ESP-IDF and library version, Configuration::hardware, and fields
   * added with setOnDeviceInfo(). The host gets it in one or more DeviceInfoV1 messages.
   *
   * With Configuration::send_device_info, the node also sends it by itself, at the end of sendMessage(), so this is
   * only needed to send it at other times. Unlike sendMessage(), this does not look for a new host if sending fails.
   *
   * @return true if the host acknowledged all messages.
   */
  bool sendDeviceInfo();

  /**
   * Called each time the device information is put together, to add fields of the application with
   * DeviceInfoWriter, with tags from Ieee802154NetworkShared::DEVICE_INFO_TAG_APPLICATION_FIRST. Should add the same
   * fields each time unless something has changed, as a change makes the node send the device information again.
   */
  typedef std::function<void(Ieee802154NetworkShared::DeviceInfoWriter &writer)> OnDeviceInfo;

  /**
   * Set the function that adds fields of the application to the device information. See OnDeviceInfo.
   */
  void setOnDeviceInfo(OnDeviceInfo on_device_info) { _on_device_info = on_device_info; }

  /**
   * @brief Change the 802.15.4 channel and persist it to NVS.
   *
   * @param channel channel number between 11 and 26.
   */
  void setChannel(uint8_t channel);

  /**
   * @brief Get the currently configured channel.
   * Returns 0 if no channel has been configured or loaded from NVS yet.
   */
  uint8_t channel() const;

  /**
   * @brief Perform an energy detection (ED) measurement on the current channel.
   *
   * @param power Output parameter receiving the measured RF power in dBm.
   * @param duration_symbols Duration in symbol periods (1 symbol = 16 us). Standard is 8 symbols (128 us).
   * @param timeout_ms Max time in ms to wait for the measurement. Default is 50 ms.
   * @return true if measurement succeeded, false on error or timeout.
   */
  bool energyDetect(int8_t &power, uint32_t duration_symbols = 8, uint32_t timeout_ms = 50);

  /**
   * @brief Get the MAC address of the host this node is currently associated with.
   * Returns 0 if not associated/discovered yet.
   */
  uint64_t hostMacAddress() const;

  /**
   * Forget any previous stored channel and host MAC address.
   */
  void forget();

  /**
   * @brief Get the device mac address for this device. This would be the source address in the 802.15.4 frame (or the
   * destination address for a sender).
   */
  uint64_t deviceMacAddress() const;

private:
#if IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154
  struct FirmwareUpdateIeee802154 {
    uint32_t identifier = 0;       // From the host, used in all messages for this firmware update.
    uint32_t size = 0;             // Size of the firmware, in bytes.
    char md5[33] = {0};            // MD5 hash of firmware. Includes trailing \0
    uint32_t firmware_version = 0; // Firmware version of the firmware, or 0 if unknown.
  };
#else
  struct FirmwareUpdateWifi {
    char wifi_ssid[33] = {0};     // WiFi SSID that node should connect to. Includes trailing \0
    char wifi_password[33] = {0}; // WiFi password that the node should connect to. Includes trailing \0
    char url[75] = {0};           // url where to find firmware binary. Includes trailing \0
    char md5[33] = {0};           // MD5 hash of firmware. Includes trailing \0
  };
#endif

  void initializeNvs();
  bool prepareToSend();
  void teardown();
  Ieee802154::TransmitResult sendApplicationMessage(const uint8_t *message, uint8_t message_size);
  Ieee802154::TransmitResult transmitApplicationMessage(const uint8_t *message, uint8_t message_size, uint8_t retries);
  int8_t adaptiveTxPower() const;
  void setAdaptiveTxPower(int8_t tx_power);
  void adaptTxPower(int8_t tx_power, int8_t ack_rssi);
  bool usesPreferredHost() const;
  void usePreferredHost();
  bool performDiscovery();
  void storeHost();
  void storeHostIfNew();
  bool skipDiscoveryForBackoff();
  void onDiscoveryFailed();
  void resetDiscoveryBackoff();
  bool requestData(std::optional<uint64_t> &pending_timestamp, std::optional<std::vector<uint8_t>> &pending_payload);
  void acceptFirmware();
  void cancelRollback();
  void onFirmwareUpdateDone(bool successful);
  size_t collectDeviceInfo(uint8_t *buffer, size_t capacity);
  uint32_t deviceInfoHash(const uint8_t *fields, size_t size) const;
  bool transmitDeviceInfo(const uint8_t *fields, size_t size);
  void sendDeviceInfoIfChanged();
  void setSentDeviceInfo(uint32_t hash);
  void forgetSentDeviceInfo();
#if IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154
  uint8_t performFirmwareUpdateViaIeee802154(const FirmwareUpdateIeee802154 &firmware_update);
  void sendFirmwareUpdateResult(uint32_t identifier, uint8_t result);
#else
  bool performFirmwareUpdateViaWifi(FirmwareUpdateWifi &firmware_update);
#endif

  struct DiscoveredHost {
    uint64_t mac_address;
    uint8_t channel;
    int8_t rssi;
    uint8_t lqi;
    bool on_channel = false;
  };

private:
  static constexpr char NVS_KEY_HOST[] = "host";
  static constexpr char NVS_KEY_CHANNEL[] = "channel";
  // The preferred host at the time the host was stored. With another one now, the stored host is not used.
  static constexpr char NVS_KEY_PREFERRED_HOST[] = "preferred_host";
  // Hash of the device information last acknowledged by the host. Erased to send it again.
  static constexpr char NVS_KEY_DEVICE_INFO[] = "device_info";
  // Room for the device information before it is split into DeviceInfoV1 messages.
  static constexpr size_t DEVICE_INFO_BUFFER_SIZE = 192;

private:
#if !IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_OVER_IEEE802154
  OtaHelper _ota_helper;
#endif
  Ieee802154 _ieee802154;
  NvsStorage _nvs_storage;
  Configuration _configuration;
  GCMEncryption _gcm_encryption;

private:
  uint64_t _host_address = 0;
  uint8_t _channel = 0;
  bool _host_is_new = false; // The host is not stored, as it has not acknowledged a message yet.
  std::mutex _send_mutex;
  bool _nvs_initialized = false;
  bool _firmware_accepted = false;
  bool _firmware_update_done = false; // A firmware update was done, and 802.15.4 was turned off for it.
  OnFirmwareUpdateComplete _on_firmware_update_complete;
  OnDeviceInfo _on_device_info;
};