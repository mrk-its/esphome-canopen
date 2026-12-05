# OTA over CAN
The `canopen_entities` OTA platform allows to flash firmware over CAN bus, so a node needs USB/serial access only for
the first flash. [can2mqtt](https://github.com/mrk-its/can2mqtt) uploads the image and shows the update in Home
Assistant.
```yaml
ota:
  - platform: canopen_entities
```
* `canopen_id` (Optional, id): the `canopen` node, defaults to the only one. It needs a `node_id`. One
  `canopen_entities` OTA entry per `canopen` node.
* the common OTA automations: `on_begin`, `on_progress`, `on_end`, `on_error`, `on_abort`, `on_state_change`.
  `on_progress` gets no percentage (the node isn't told the image size); Home Assistant's progress comes from
  can2mqtt.
* `swap_method` (Optional, Zephyr only), see [below](#zephyr-platform-zephyr-with-mcuboot).

The node takes the image on the standard program download objects of CiA 302-3: `0x1F50` program data, `0x1F51`
program control, `0x1F56` program identification (a CRC-32 of the received image), `0x1F57` flash status. can2mqtt
writes stop, clear, the image, checks the flash status and compares the CRC-32 with the file's, then writes start; the
node reboots into the new image only then. A failed upload leaves an error in `0x1F57`. An update without a write to
`0x1F50` / `0x1F51` for 60 seconds is dropped (a host that went away doesn't keep the node busy). Platforms: those with
an OTA backend (ESP32, ESP8266, RP2040, BK72xx, LN882x, RTL87xx) and Zephyr with MCUboot. Needs can2mqtt 0.2.13 or
newer.

## Updating a node
1. Build the firmware: `esphome compile node.yaml`. The image is
   `.esphome/build/<node>/build/firmware.ota.bin` with ESP-IDF (on ESP32 by default),
   `.esphome/build/<node>/.pioenvs/<node>/firmware.bin` with PlatformIO builds (e.g. ESP8266), on Zephyr see
   [below](#zephyr-platform-zephyr-with-mcuboot). can2mqtt finds the node id in the image itself, so the file name
   doesn't matter.
2. Copy it into a per-node subdirectory of can2mqtt's firmware directory, e.g. `firmware/<node>/firmware.bin`:
   * HA add-on: `/addon_configs/<SLUG>_can2mqtt/<node>/firmware.bin` (SLUG is shown on the add-on page)
   * standalone: `--firmware-dir` (default `./firmware`)
3. can2mqtt logs `new_firmware: ...` and an update entity appears in Home Assistant. Install it there. Progress is
   shown in HA and in the can2mqtt log (the node logs `Received N kB`), and the node reboots when the image has been
   verified and started.

CAN OTA uses SDO block transfer with `sdo_block_size` frames per block (an option of `canopen:`, 16 if not set, see
[Configuration](configuration.md#canopen-options)). A block arrives back to back, so it has to fit the node's canbus
RX queue (on an MCP2515 use `2`, its two receive buffers). If the upload is very slow, see
[Troubleshooting](../README.md#troubleshooting).

The image is sent uncompressed (about 3.2 KB/s on a 125 kbit/s bus with block size 16).

## Security
CANopen has no authentication: any device on the CAN bus can write the program download objects and so install
firmware on the node. The `password` of `platform: esphome` doesn't apply here, and the CRC-32 only detects a damaged
image. Use CAN OTA only on a bus where every connected device is trusted, unless the node checks image signatures:
* ESP32: [`signed_ota_verification`](https://esphome.io/components/esp32/#signed-ota-verification) makes the node
  refuse images not signed with a trusted key, whatever OTA method sends them.
* Zephyr: MCUboot verifies the image's signature before it boots it, and keeps the old image if it fails. Use your
  own key pair: by default the build signs with MCUboot's sample key (`root-ec-p256.pem` in MCUboot's sources), which
  is public, so anyone could sign an image the node accepts. One option sets both the key MCUboot verifies with and
  the key the build signs with:
  ```yaml
  stm32:
    framework:
      kconfig_options:
        SB_CONFIG_BOOT_SIGNATURE_KEY_FILE: /path/to/your-key.pem   # imgtool keygen -t ecdsa-p256 -k your-key.pem
  ```
  Keep the private key out of the repository. The key is built into MCUboot, and an OTA update replaces only the
  application: flash the node once over SWD after setting it. Until then the node's MCUboot still has the sample key
  and refuses images signed with yours (it keeps running the old one).

## Nodes with the old OTA (`0x3000`)
Until 2026-11, `ota: - platform: canopen_entities` used manufacturer-specific objects at `0x3000` (with zlib
compression on ESP32 / ESP8266). can2mqtt picks the protocol per node when it registers it, so a node still running
such a firmware is updated through `0x3000` once; from then on it uses the program download objects. The same holds
for nodes with the old component (branch `main`), which keeps `0x3000`.

## Zephyr (`platform: zephyr`) with MCUboot
On `platform: zephyr` the update is written to MCUboot's secondary slot and swapped in on the next reboot:
* MCUboot is required: set `advanced: bootloader: mcuboot` in the `zephyr:` block (with a partition layout that has
  `slot0_partition` / `slot1_partition`).
* `swap_method:` (`scratch`, `move` or `offset`) can be set on the `canopen_entities` OTA platform, same as on
  `platform: esphome`.
* Upload the signed image: `.esphome/build/<node>/.west_build/zephyr/zephyr/zephyr.signed.bin`. Never upload
  `zephyr.bin` (unsigned); the node rejects it at the start of the transfer.
* The new image boots in test mode. `safe_mode` confirms it after a good boot; if it's never confirmed, MCUboot rolls
  back to the previous image on the next reboot. With `safe_mode: disabled: true` nothing confirms it (the build
  warns).
