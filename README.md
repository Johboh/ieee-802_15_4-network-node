# IEEE 802.15.4 Network - Node
[![PlatformIO CI](https://github.com/Johboh/ieee-802_15_4-network-node/actions/workflows/platformio.yaml/badge.svg)](https://registry.platformio.org/libraries/johboh/ieee-802_15_4-network-node)
[![ESP-IDF CI](https://github.com/Johboh/ieee-802_15_4-network-node/actions/workflows/espidf.yaml/badge.svg)](https://components.espressif.com/components/johboh/ieee-802_15_4-network-node)
[![Arduino IDE](https://github.com/Johboh/ieee-802_15_4-network-node/actions/workflows/arduino_cli.yaml/badge.svg)](https://downloads.arduino.cc/libraries/logs/github.com/Johboh/ieee-802_15_4-network-node/)
[![GitHub release](https://img.shields.io/github/release/Johboh/ieee-802_15_4-network-node.svg)](https://github.com/Johboh/ieee-802_15_4-network-node/releases)
[![Clang-format](https://github.com/Johboh/ieee-802_15_4-network-node/actions/workflows/clang-format.yaml/badge.svg)](https://github.com/Johboh/ieee-802_15_4-network-node)

### Summary
Arduino (using Arduino IDE) and ESP-IDF (using Espressif IoT Development Framework or PlatformIO) compatible libraries for setting up a network of IEEE 802.15.4 nodes that send data to a [host](https://github.com/Johboh/ieee-802_15_4-network-host). This is the node library; also see [the host library](https://github.com/Johboh/ieee-802_15_4-network-host).

### Usage/Purpose
The primary use case for the IEEE 802.15.4 Network is to run a network of battery-powered nodes with sensors, where the nodes sleep most of the time, and low power consumption is an important factor. Nodes wake up either due to an external interrupt (like a PIR sensor or switch) or periodically based on time. Upon waking up, they send their sensor values and go back to sleep. On the receiving side, there is an always-powered router board that receives the sensor values and acts on or forwards them for consumption elsewhere, such as MQTT and/or [Home Assistant](https://www.home-assistant.io).

### Features
- **Encryption**: Encryption and integrity using GCM (no protection for replay attacks currently).
- **Generic firmware**: For boards with the same hardware, the same firmware can be used for all of them. No unique ID needs to be programmed into each board/node.
- **Over The Air (OTA)**: A node can be updated over the air. Nodes report their firmware version upon handshake, and the host can offer a new firmware. The node downloads the firmware over Wi-Fi or over 802.15.4, flashes it, and restarts. See [Firmware updates](#firmware-updates).
- **Remote configuration**: The host can send configuration or other payloads to configure the nodes, such as setting the wakeup period or similar parameters.
- **Device information**: The node tells the host about itself, like chip, flash size and how it updates its firmware. See [Device information](#device-information).

### Package Flow and Challenge Requests
```mermaid
sequenceDiagram
    participant Host
    participant Node

    Note right of Node: Sleeping...
    Note right of Node: Zzz...

    Node->>Host: Application Message
    Host-->>Node: ACK (with pending flag)
    alt Pending data waiting on host
        Node->>Host: Data Request
        Host-->>Node: ACK (Data Available)
        Note right of Node: Waits for data...
        Host->>Node: Timestamp, Payload, or Firmware Package
        Note right of Node: Sets payload to application and/or performs firmware update
    end
    Note right of Node: Goes back to sleep
```

### Installation
#### PlatformIO using ESP-IDF framework (Arduino for PlatformIO not supported, see notes under [Compatibility](#compatibility)):
In your existing `idf_component.yml` or in a new `idf_component.yml` in your `src` or `main` folder:
```
dependencies:
  johboh/ieee-802_15_4-network-node:
    version: ">=2.1.2"
```

#### Arduino IDE:
Search for `ieee-802_15_4-network-node` by `johboh` in the library manager. Dependent libraries should install automatically, but if not, you also need to install `GCMEncryption`, `ieee-802_15_4`, `ieee-802_15_4-network-shared` and `ConnectionHelper`, all by `johboh`.

#### Espressif IoT Development Framework:
In your existing `idf_component.yml` or in a new `idf_component.yml` in your `main` folder:
```
dependencies:
  johboh/ieee-802_15_4-network-node:
    version: ">=2.1.2"
```

### Examples
- [Using Arduino IDE/CLI, sleeping node](examples/arduino/sleeping_node/sleeping_node.ino)
- [Using ESP-IDF framework/PlatformIO, sleeping node](examples/espidf/sleeping_node/main/main.cpp)

### Firmware updates
When a node asks for pending data, the host can offer it a new firmware. The node downloads it in one of two ways, chosen when building the node in menuconfig, under `IEEE 802.15.4 Network Node` -> `Firmware update`. Only the chosen way is built into the firmware.

| | Over Wi-Fi | Over 802.15.4 |
|---|---|---|
| Kconfig option | `CONFIG_IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_WIFI` | `CONFIG_IEEE802154_NETWORK_NODE_FIRMWARE_UPDATE_IEEE802154` |
| Default on | Chips with Wi-Fi, like the ESP32-C6. | Chips without Wi-Fi, like the ESP32-H2. |
| How | The host sends Wi-Fi credentials and a URL, and the node downloads the firmware over Wi-Fi. | The node downloads the firmware from the host, 70 bytes per frame. |
| Speed | Fast. | Slower, as 802.15.4 sends at most 250 kbit/s. |
| Firmware size | Includes the Wi-Fi stack and `ConnectionHelper`. | No Wi-Fi stack. The ESP-IDF example is 340 KB instead of 1.1 MB on an ESP32-C6. |
| Host | `setPendingFirmwareWifi()` (`setPendingFirmware()` before host 2.0.0) | `setPendingFirmwareIeee802154()`, in [ieee-802_15_4-network-host](https://github.com/Johboh/ieee-802_15_4-network-host) 2.0.0 or later. |

A node ignores an offer of the other kind, so the host has to know how each node is updated.

Over Wi-Fi, the node only uses `OtaHelper::updateFrom()` from `ConnectionHelper`, so `CONFIG_CONNECTION_HELPER_OTA_URL` must stay enabled. The other `ConnectionHelper` OTA methods can be left out in menuconfig, like in [the example](examples/espidf/sleeping_node/sdkconfig.defaults.esp32c6).

Either way, the node writes the firmware to the next OTA partition and checks its MD5 checksum, then restarts (see `setOnFirmwareUpdated()`). The first time the host acknowledges a message from the new firmware, the new firmware is marked as valid, so it is not rolled back. Until then, with `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`, the bootloader goes back to the previous firmware if the node resets, like after a crash. A wake-up from deep sleep with `CONFIG_BOOTLOADER_SKIP_VALIDATE_IN_DEEP_SLEEP` is not such a reset. Use a partition table with two OTA partitions, like [the one in the example](examples/espidf/sleeping_node/partitions_with_ota.csv).

Over 802.15.4, the node pulls the firmware from the host a few chunks at a time, and writes them to flash between requests:
```mermaid
sequenceDiagram
    participant Host
    participant Node

    Node->>Host: Application Message
    Host-->>Node: ACK (with pending flag)
    Node->>Host: Data Request
    Host->>Node: Firmware offer (size, MD5, version)
    loop Until the whole firmware is written
        Node->>Host: Chunk request (offset, count)
        Host->>Node: Chunks, or "not available yet, ask again later"
        Note right of Node: Writes the chunks to flash
    end
    Node->>Host: Result
    Note right of Node: Restarts with the new firmware
```
A node that already runs the offered firmware version skips the update. If the update fails, the node reports why, and the host offers it again on a later wake-up.

On Arduino there is no Kconfig, and firmware is always updated over Wi-Fi.

### Device information
After the host has acknowledged a message, the node can tell the host about itself with one more message, `DeviceInfoV1`:

| Field | Example |
|---|---|
| Chip model and revision | 13, the `esp_chip_model_t` of the ESP32-C6, and v0.1 |
| Flash and PSRAM size | 4 MB, no PSRAM |
| Largest firmware the node can update to | Size of its next OTA partition |
| How the node updates its firmware | Over Wi-Fi or over 802.15.4, see [Firmware updates](#firmware-updates) |
| Flags | Rollback, if `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` is set |
| ESP-IDF and library version | 5.4.3 and 2.1.0 |
| Hardware | `Configuration::hardware`, like the name of the board |
| Fields of the application | Added with `setOnDeviceInfo()`, with tags from `DEVICE_INFO_TAG_APPLICATION_FIRST` |

The node only sends it when the host might not have it, on the first acknowledged message after it found a host with discovery, after its firmware changed (an update, a rollback or a flash over USB), when the application's own fields change, and when the host asks for it. The node keeps a hash of its firmware version and the information the host last acknowledged in NVS and in RTC memory, so the check takes about 0.1 ms per wake-up on an ESP32-C6, and sending takes about 10 ms. To send it at other times, call `sendDeviceInfo()`. To only send it then, set `send_device_info` to false.

```cpp
_ieee802154_node.setOnDeviceInfo([](Ieee802154NetworkShared::DeviceInfoWriter &writer) {
  writer.addString(Ieee802154NetworkShared::DEVICE_INFO_TAG_APPLICATION_FIRST, "Sensor rev B");
});
```

Hosts before [ieee-802_15_4-network-host](https://github.com/Johboh/ieee-802_15_4-network-host) 2.1.0 ignore the message. Their radio still acknowledges it, so the node takes it as delivered, and sends it again after its next firmware update.

### Preferred host
Normally, the node uses the best host it finds with discovery. To use a specific one, set `preferred_host`, for example to split the nodes between two hosts, or to test one of them:

```cpp
Ieee802154NetworkNode _ieee802154_node({
    .gcm_encryption_key = gcm_encryption_key,
    .gcm_encryption_secret = gcm_encryption_secret,
    .firmware_version = 0xabcd,
    .preferred_host = {{.mac_address = 0x404ccafffe123456, .channel = 15}},
});
```

The node then sends to that host right away, without discovery. If the host can't be reached, the node falls back to discovery and keeps using the host it finds. It tries the preferred host first the next time it would look for a host: when the host it found can't be reached, after `forget()`, or when the host asks it to. It doesn't go back to the preferred host by itself while the other one works.

If the preferred host answers the discovery, like when it has moved to another channel, it is used even if another host is better. A node that already has a host changes to the preferred one when `preferred_host` is set or changed.

### Battery optimization
A node uses energy for as long as it is awake, and the radio is the largest consumer. Normally a wake-up is short: one message, one ACK, and back to sleep. It gets expensive in three situations, and the library has options for each. All options default to the previous behaviour, so you have to opt in.

#### 1. Use a host that says when it is done
When the host has pending data for a node, the node listens until the host has nothing more to send. With [ieee-802_15_4-network-host](https://github.com/Johboh/ieee-802_15_4-network-host) 1.1.2 or later, the host says when it has sent its last message, and the node stops listening right away. With older hosts, the node waits `pending_data_idle_timeout_ms` (default 1000 ms) after the last message. Updating the host is the fix; keep the default timeout, as a shorter one can make the node miss messages from a busy host.

#### 2. Give up sooner when the host can't be reached
This is where most of the battery goes when something is wrong, like the host being powered off. With the default configuration, a message that can't be delivered costs:
1. A send attempt with up to 30 retries (`data_frame_retries`).
2. A 1 s pause (`send_retry_delay_ms`), then a second send attempt with up to 30 retries.
3. Discovery on all 16 channels, with 4 broadcasts per channel and 40 ms of listening after each: over 2.5 s with the radio on.

The node does all of this again on every wake-up for as long as the host is unreachable.

| Option | Default | Suggested | Effect | Trade-off |
|---|---|---|---|---|
| `data_frame_retries` | 30 | 8 | Fewer retries per send attempt. | More messages fail on a busy or noisy channel. |
| `send_retry_delay_ms` | 1000 | 200 | Shorter pause before the second send attempt. The node is awake during the pause. | Short interference may not have passed yet. |
| `discovery_broadcasts_per_channel` | 4 | 2 | Halves the time discovery takes. | A host that misses a broadcast is found less reliably. |
| `discovery_try_last_channel_first` | false | true | Scans the channel the host was last on first, and stops there if a host on that channel answers. If the host is still there, discovery takes 40 ms per broadcast instead of a full scan. | The node no longer moves to a better host on another channel. |
| `discovery_backoff_max_skips` | 0 | 8 | After a failed discovery, skips discovery the next 1, 2, 4, ... times, up to this many. Both send attempts are still made, so a host that comes back on the same channel is reached right away. | A host that moved to another channel, or was replaced, can take up to this many wake-ups to be found. |
| `skip_discovery_on_cca_busy` | false | true | Skips discovery when sending failed only because the channel was busy, typically from Wi-Fi. The host was never asked, so a scan is unlikely to help. | If the channel stays busy all the time, the node never looks for the host on other channels. |

#### 3. Lower the transmit power
The default `tx_power` is 20 dBm, the maximum. Nodes close to the host need much less. There are two ways to lower it:
- **A fixed lower `tx_power`**, if all your nodes are close to the host. Discovery then uses the lower power too.
- **Adaptive transmit power**, with `adaptive_tx_power`. The node estimates its signal strength at the host from the host's ACKs, and lowers its transmit power towards `target_rssi_at_host`, at most 3 dB per message. It raises the power right away when needed. If sending at a lowered power fails, the message is sent again at full power. Discovery and data requests always use full power.

| `adaptive_tx_power` field | Default | Description |
|---|---|---|
| `enabled` | false | Turns adaptive transmit power on. |
| `min_tx_power` | 0 | Lowest transmit power to use, in dBm. |
| `target_rssi_at_host` | -65 | Wanted signal strength at the host, in dBm. Lower saves more, but leaves less margin for changes like opened doors or people moving around. |
| `host_tx_power` | 20 | The host's transmit power in dBm, used to estimate the path loss from its ACKs. Set it to the host's `tx_power`. |
| `reduced_power_retries` | 3 | Retries at a lowered power before sending at full power instead. |

A message is on air for only a few milliseconds, so this saves less than the options above, but it adds up for nodes that wake up often.

#### Example
All of the suggestions above:
```cpp
Ieee802154NetworkNode _ieee802154_node({
    .gcm_encryption_key = gcm_encryption_key,
    .gcm_encryption_secret = gcm_encryption_secret,
    .firmware_version = 0xabcd,
    .pan_id = 0x1234,
    .data_frame_retries = 8,
    .send_retry_delay_ms = 200,
    .discovery_broadcasts_per_channel = 2,
    .discovery_try_last_channel_first = true,
    .discovery_backoff_max_skips = 8,
    .skip_discovery_on_cca_busy = true,
    .adaptive_tx_power = {.enabled = true, .min_tx_power = 0, .target_rssi_at_host = -65},
});
```

#### Outside the library
- Go to deep sleep as soon as `sendMessage()` returns.
- The discovery backoff, the adaptive transmit power and the hash of the device information are kept in RTC memory. It survives deep sleep and restarts, but not loss of power, so after power on the node starts at full power with no backoff, and reads the hash from NVS once.

### Compatibility
- Currently, ESP32-C6 and ESP32-H2 are the only devices supporting 802.15.4, but more may be supported in the future.
- Requires at least ESP-IDF 5.1.0.
- Can be used as an Arduino library when using the Arduino IDE or the ESP-IDF framework with the Arduino core.
- Can be used as an ESP-IDF component when using the ESP-IDF framework.
- For PlatformIO, it can only be used with the ESP-IDF framework, as the PlatformIO Arduino version (4.4.7) is too old (end of life).

### License
Licensed under the GNU General Public License v3.0 or later
