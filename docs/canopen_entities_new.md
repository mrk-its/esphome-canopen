# canopen_entities: new OD layout (ESPHome API based)

Status: draft (2026-12-05), nothing implemented.

A redesign of the object dictionary of [`canopen_entities`](https://github.com/mrk-its/esphome-canopen/blob/canopen_entities/README.md),
the ESPHome external component exposing ESPHome entities over CANopen (on top of ESPHome's `canopen` hub), with
remote logs and OTA over CAN. The plan is to merge it into ESPHome upstream once the layout is settled; this layout
is meant to be the one that goes there. Grew out of `esphome-canopen-od-protobuf-spec.md` / `-spec2.md`
(exploratory, superseded by this file).

## Goals

- **Device and entity metadata are ESPHome's own** `DeviceInfoResponse` / `ListEntities*Response` messages from
  `esphome/components/api/api.proto`, serialized at codegen and stored in flash. No metadata schema of ours to keep
  in step with ESPHome, and no `api` component or protobuf library on the node.
- **States and commands follow the API's messages**: sub-index = field number in `*StateResponse` /
  `*CommandRequest`, with compact CiA 301 types (bytes instead of floats where that's enough).
- **Fixed addresses per entity slot** (`0x2100 + s`, `0x2200 + s`, `0x2300 + s`), 256 slots, pinned in YAML where it
  matters (peer links), automatic otherwise.
- **The same entities as the native API**: every entity that isn't `internal`, so Home Assistant gets over CAN what
  it would get over Wi-Fi.
- **Client-agnostic**: the node serves its metadata, states, commands and PDO configuration by SDO (and states by
  PDO); nothing in the layout depends on which client reads it (can2mqtt, a dedicated Home Assistant integration,
  a generic CANopen tool).

No compatibility with the current layout is kept (`0x1018` revision 2 tells them apart, see "Compatibility"), so
the node objects move too: TPDO layout hash (`0x3002` today) to `0x2000:06`, TPDO request (`0x3001`) to `0x2001`,
remote logs (`0x3100`) to `0x2002`, remote state slots (`0x4000 + n`, one index each) to one record at `0x2003`.
OTA stays at CiA 302-3's `0x1F50..0x1F57`, like everything in `0x1000..0x1FFF` the hub's. This file is meant to be
complete on its own; sections still to be written are listed under "Open questions".

## Object dictionary

| Index | Content |
|---|---|
| `0x2000` | device: all metadata in one list, slot bitmap, metadata hash, MAC address, TPDO layout hash |
| `0x2001` | TPDO request: a peer asks for TPDOs now |
| `0x2002` | remote logs |
| `0x2003` | remote states: other nodes' states this node receives by RPDO |
| `0x2004..0x20FF` | reserved for node objects |
| `0x2100 + s` | metadata of the entity in slot `s` |
| `0x2200 + s` | its states (`*StateResponse` field numbers) |
| `0x2300 + s` | its commands (`*CommandRequest` field numbers) |

`s` = `0x00..0xFF`. The high byte says what it is, the low byte which slot: `0x2205` is slot 5's state, `0x2305` its
command. `0x2400..0x2FFF` is reserved for more slots ("Banks: more than 256 slots", not implemented).

An API message with a field past 253 would need a second record per entity (`0xFE` of `0x2100 + s` is the API
message type, `0xFF` is reserved by CiA 301). Not planned: today's largest is
`LightCommandRequest`, field 28.

### Device (`0x2000`)

| Sub | Name | Type | Access | Content |
|---|---|---|:-:|---|
| 0x01 | Node info | DOMAIN | R | `CanopenNodeInfo` (below): the device and every entity, by slot |
| 0x02 | Slot bitmap | OCTET_STRING (32) | R | bit `s % 8` of byte `s / 8` set = slot `s` in use |
| 0x03 | Metadata hash | UINT32 | R | FNV-1a 32 of 0x01, computed at codegen |
| 0x04 | Device info | DOMAIN | R | `DeviceInfoResponse` alone: a slice of 0x01 (zero-copy) |
| 0x05 | MAC address | OCTET_STRING (6) | R | the node's MAC address, read at boot |
| 0x06 | TPDO layout hash | UINT32 | R | hash of the TPDO mappings, computed at codegen (below) |

All metadata is static: generated at codegen, stored in flash, the same on every boot. A gateway reads 0x03 (one
expedited read) and fetches 0x01 (one SDO block upload, about 8 KB for 100 entities) only when it doesn't have that
hash cached, i.e. after a reflash. One list instead of a read per entity: on a bus the cost of many small uploads is
their round trips (about 4 per block upload), not their bytes. A failed upload restarts from the beginning (SDO can't
resume), which the cache makes rare.

`DeviceInfoResponse` carries what can2mqtt now partly builds itself: `name` (2), `friendly_name` (13),
`esphome_version` (4), `compilation_time` (5, codegen time, like the timestamp in `0x100A`), `model` (6),
`manufacturer` (12), `project_name` / `project_version` (8, 9), `area` (22), `areas` (21), `devices` (20, ESPHome
sub-devices: replaces `docs/subdevices.md`'s plan), `has_deep_sleep` (7). Values as the API sends them (the same
defines). Fields that only mean something on a native API connection (`webserver_port`, Bluetooth proxy / voice
assistant / Z-Wave feature flags, `api_encryption_*`) are not set: proto3 doesn't serialize unset fields and decodes
them as 0 / false / empty, which for these fields means "not available", true over CAN.

Runtime values are plain reads, not part of the metadata:

- `mac_address` (3) is not in the blob: 0x05.
- `name_add_mac_suffix`: ESPHome generates `name` and `friendly_name` (if not empty) with a placeholder at the end and
  overwrites their last 6 characters with the last 6 hex digits of the MAC address at boot
  (`Application::pre_setup()`). The blob has the placeholder and `CanopenNodeInfo.name_add_mac_suffix` set; the
  gateway does the same replacement with 0x05. (`0x1008` holds the final name too, for generic tools.)

TPDO layout hash (0x06): FNV-1a 32 over the TPDO mappings: for each TPDO 0..7 its number of mapped entries
(`0x1A00 + n:00`) followed by its entries (`0x1A00 + n:01..`), each as a little-endian UINT32. Codegen computes
it from the layout it plans; at boot the node hashes its actual mapping and logs an error if they differ.

### TPDO request (`0x2001`)

| Sub | Name | Type | Access | Content |
|---|---|---|:-:|---|
| 0x00 | TPDO request | UINT8 | W | bit `n` set: send TPDO `n` now |

A peer's TPDOs are sent when a mapped state changes. A node that has just started would have no remote states
(`0x2003`, unknown) until each peer's next change, which for a light can be hours. With this object it asks for
them:

- A write sends every TPDO whose bit is set, right away, whether anything changed or not. A TPDO with nothing
  mapped sends nothing; bits 6 and 7 never send anything (TPDO 6 reserved, TPDO 7 the OD writer's, see "PDOs").
- A node writes it on every peer it has RPDOs from, with exactly the bits of the TPDOs it receives from that peer,
  through the OD writer: one frame per peer, no reply.
- When: 50..500 ms after the node becomes OPERATIONAL (the delay depends on its node id, so nodes that boot
  together, e.g. after a power cut, don't all ask at once). Not when a peer restarts: a peer sends all its TPDOs
  on entering OPERATIONAL anyway (CANopenNode requests every event-driven TPDO while not operational), and its
  boot-up message comes before it is OPERATIONAL, when it wouldn't process the request (see "DAM-MPDO").
- Not asked: peers with `od_writer: false` (they can't receive the write).

Why not standard CANopen: CiA 301's RTR (a remote frame requesting a TPDO) is advised against by CiA and patchily
supported by CAN controllers; SYNC-triggered TPDOs need a SYNC producer and periodic traffic, for a request needed
only at boot.

### Remote logs (`0x2002`)

Present only with `remote_logs:` in the node config. The node records its log lines from boot into a ring buffer,
whether a host reads them or not (a flight recorder); a host polls for them by SDO and can raise the level while it
does. The node never sends unsolicited frames.

| Sub | Name | Type | Access | Content |
|---|---|---|:-:|---|
| 0x01 | Log data | DOMAIN | R | buffered log lines, `\n`-terminated, with ESPHome's ANSI colors; an upload **consumes** what it returns |
| 0x02 | Log pending | UINT32 | R | bytes currently buffered; reading it counts as keepalive |
| 0x03 | Log level | UINT8 | RW | current recording level: 0 off, 1..7 ERROR, WARN, INFO, CONFIG, DEBUG, VERBOSE, VERY_VERBOSE. A write sets it (0: back to the default level) and counts as keepalive |
| 0x04 | Log dropped | UINT32 | R | lines evicted or dropped because the buffer was full, since boot |
| 0x05 | Log default level | UINT8 | R | `remote_logs: level:`, the level the node records at from boot and returns to (0 none) |
| 0x06 | Log timeout | UINT32 | R | `remote_logs: timeout:` in ms, 0 never |
| 0x07 | Log block size | UINT8 | R | SDO block size a host requests for Log data block uploads, `remote_logs: block_size:` |

- Polling: read Log pending; if not 0, upload Log data. Uploading an empty buffer aborts (size 0).
- Log data: the upload's size is a snapshot of Log pending at its start (the first read, offset 0); exactly that
  many bytes are sent and consumed. Lines logged during the transfer stay for the next upload. An aborted or
  timed-out upload loses the bytes already sent.
- Keepalive: a Log pending read, a Log data upload or a Log level write. Without one for Log timeout ms the node
  sets Log level back to Log default level and gives up an upload in progress (its unread bytes stay for the next
  one). Writing Log level never clears the buffer.
- Overflow: the oldest whole lines are evicted to make room (logging never blocks). The next upload starts with
  `[W][canopen.logs]: <N> messages dropped` (counted in Log pending), so every gap is at the start of an upload. An
  upload's snapshot is never evicted: during an upload the lines behind it are, and a line that doesn't fit beside
  the snapshot is dropped.
- Block size: Log block size is only a speed choice (a frame the CAN controller refuses waits in CANopenNode and goes
  out with the next pass), but it can't exceed the hub's SDO block size (`sdo_block_size`): CANopenNode's SDO
  buffer holds one block, and a larger request is refused ("invalid block size").

### Remote states (`0x2003`)

| Sub | Name | Type | Access | Content |
|---|---|---|:-:|---|
| 0x00 | Highest sub-index | UINT8 | R | number of remote states |
| `n` | Remote state `n` | UINT8 / UINT16 / UINT32 | RW, RPDO | the raw value of a peer's state field, as in the peer's TPDO |

States of other nodes this node uses: read by `platform: canopen_entities` entities (a local mirror of a remote
entity) and toggle actions (which need the current state to send the opposite). Each is filled by an RPDO mapped
from the peer's TPDO, which also says where in that TPDO it sits; the node never asks for them otherwise (except
the TPDO request at boot).

- One record, not one index per state: a RECORD's subs may differ in size, an RPDO maps `index:sub` like an
  index, and one OD entry costs less RAM than `n`. Up to 254 remote states.
- Numbered at codegen, sorted by peer (node id), slot and field number; the build logs the table.
- The value is the peer's encoding of that field (its `OdField`: scaled, enum, ...); the node decodes it as the
  peer's YAML says, resolved at build time (nodes don't read each other's metadata).
- RW so a tool can inspect or set one by SDO; normally only the RPDO writes it.

### Entity metadata (`0x2100 + s`)

For a generic CANopen tool interested in one entity; a gateway reads the whole list at `0x2000:01`.
Same rule as states and commands: **sub `k` = field `k` of the entity's `ListEntities*Response`**, as a CANopen
type. All entity `ListEntities*Response` messages start with `object_id` (1, deprecated), `key` (2), `name` (3);
the largest field number today is 28 (climate).

| Sub | Name | Type | Access | Level | Content |
|---|---|---|:-:|---|---|
| 0x01 | Entity info | DOMAIN | R | basic | `CanopenEntityInfo` (below), a slice of `0x2000:01`; in place of field 1 (`object_id`, deprecated) |
| 0x02 | Key | UINT32 | R | basic | field 2, the entity's key; the same storage as `0x2200 + s:01` (the runtime value) |
| 0x03 | Name | VISIBLE_STRING | R | basic | field 3, a slice of the blob |
| `k` (4..0xFD) | field `k` | see below | R | full | field `k` of the `ListEntities*Response` |
| 0xFE | API message type | UINT16 | R | basic | id of the `ListEntities*Response` (e.g. 15 light), so tools without protobuf know the domain |

How much exists is `canopen_entities: entity_info: none | basic | full` (RAM, see "Platform notes"): `none` no
`0x2100 + s` at all, `basic` (default) subs 1, 2, 3 and 0xFE, `full` also every field that maps to a CANopen type.

Fields as CANopen types (`full`). The data stays in flash; most subs point into the blob, by protobuf wire type:

| Protobuf | Examples | CANopen type | Storage |
|---|---|---|---|
| `string` | `unit_of_measurement`, `device_class`, `icon` | VISIBLE_STRING | slice of the blob (contiguous bytes) |
| `float` | `min_mireds`, `max_mireds`, number `min_value` / `max_value` / `step` | REAL32 | slice of the blob (protobuf stores a float as 4 little-endian bytes, as CiA 301's REAL32) |
| `bool`, enum | `disabled_by_default`, `entity_category`, `state_class`, `assumed_state` | UINT8 | slice of the blob (a varint below 128 is one byte of the same value; no API enum reaches 128) |
| packed repeated enum | `supported_color_modes` | OCTET_STRING | slice of the blob, one byte per value |
| `int32`, `uint32` | `accuracy_decimals`, `device_id` | INTEGER32 / UINT32 | a constant in flash (a varint isn't the integer's bytes: a negative `int32` is 10 bytes) |
| repeated `string` | `effects` | — | not exposed: no single value (in the blob for the gateway) |

- A field the blob doesn't carry (proto3 leaves out zero / false / empty values) points at a constant default in
  flash, so every field the message defines and the table maps exists in `full`, whatever its value.
- Deprecated fields (`legacy_*`) aren't exposed.
- A light in `full`: 1, 2, 3, 9 `min_mireds`, 10 `max_mireds`, 12 `supported_color_modes`, 13 `disabled_by_default`,
  14 `icon`, 15 `entity_category`, 16 `device_id`, 0xFE. A sensor: 1, 2, 3, 5 `icon`, 6 `unit_of_measurement`, 7
  `accuracy_decimals`, 8 `force_update`, 9 `device_class`, 10 `state_class`, 12 `disabled_by_default`, 13
  `entity_category`, 14 `device_id`, 0xFE.

```protobuf
syntax = "proto3";
package esphome.canopen;

// Host side only (codegen, can2mqtt): never compiled into firmware.

// 0x2000:01
message CanopenNodeInfo {
  DeviceInfoResponse device = 1;      // ESPHome's api.proto; also 0x2000:04
  repeated CanopenEntityInfo entities = 2;  // by slot; each also 0x2100 + slot, sub 1
  bool name_add_mac_suffix = 3;       // device.name / friendly_name end in a placeholder for the MAC suffix
}

message CanopenEntityInfo {
  uint32 api_msg_type = 1;        // option (id) of the ListEntities*Response, e.g. 15 = light
  bytes list_entities = 2;        // the serialized ListEntities*Response
  bool hidden = 3;                // an internal entity exported for peers: not created in Home Assistant
  repeated OdField state = 4;     // the subs of 0x2200 + slot
  repeated OdField command = 5;   // the subs of 0x2300 + slot
  uint32 slot = 6;
}

message OdField {
  uint32 field = 1;               // field number in *StateResponse / *CommandRequest = sub-index
  uint32 data_type = 2;           // CiA 301 type: 0x05 UINT8, 0x06 UINT16, 0x07 UINT32, 0x08 REAL32, 0x09 VISIBLE_STRING...
  Encoding encoding = 3;
  float min = 4;                  // ENCODING_SCALED: the value range
  float max = 5;
}

enum Encoding {
  ENCODING_RAW = 0;               // the API value as is (ints, enums, REAL32 floats)
  ENCODING_SCALED = 1;            // float as scaled UINT8 / UINT16, see "Encodings"
  ENCODING_INDEX = 2;             // string as 1-based index into a list of the ListEntities message, 0 = none
}
```

- `key` (`fixed32`, field 2 of every `ListEntities*Response`) is ESPHome's: computed at codegen
  (`fnv1_hash_name()` of the entity name, `esphome/core/entity_helpers.py`). Home Assistant identifies the entity by
  it, so it keeps its history when its slot changes. It's not unique on a node (same name in two domains): the
  gateway identifies an entity by (`api_msg_type`, `device_id`, `key`).
- A nameless entity (`name: None`, e.g. the node's main light) has an empty `name` and `key` 0 in the blob (and
  an empty sub 3; its sub 2, like `0x2200 + s:01`, holds the key the entity computed at runtime). The gateway applies ESPHome's rule (`EntityBase::configure_entity_()`): the name is its
  sub-device's name if it has `device_id`, else with `name_add_mac_suffix` the (final) `friendly_name`, else
  `friendly_name` or, if that is empty, the node name; the key is `fnv1_hash_name()` of that name.
- Everything codegen puts in the blob must match the entity's runtime traits (light color modes, cover position /
  tilt...). As today, codegen derives them from the platform config (`layout.py`, `caps:` for unknown platforms) and
  the node logs a warning at boot if the traits differ.
- Slices: offsets and lengths into the list, computed at codegen; how they are read per platform is in "Platform
  notes".

### States (`0x2200 + s`) and commands (`0x2300 + s`)

- Sub 0: highest sub-index (CiA 301). Sub 1: `key` (UINT32, R), field 1 of every state and command message. A tool
  can check with one expedited read which entity a slot holds (it confirms the name, not the domain or sub-device:
  keys aren't unique on a node).
- Sub `k` (`k >= 2`): field `k` of the `*StateResponse` (`0x2200 + s`) or `*CommandRequest` (`0x2300 + s`). The two
  records are numbered independently, each from its own message: a command can have no matching state (cover
  `stop`), change several states, or use a different enum (lock).
- Not mapped: `has_*` flags (writing a sub-index is the "has"), `device_id` (static, in the metadata),
  `missing_state` (the "unknown" value of the state field, see "Encodings"), deprecated fields.
- Only the subs of the entity's capabilities exist (a dimmer has no RGB). The subs never move: a field is always at
  its field number, whatever else the entity has.
- A message with no value fields (`ButtonCommandRequest`: only `key`): writing the entity's key to `0x2300 + s:01`
  sends the command. Other entities: `0x2300 + s:01` is read-only.
- Strings (text sensor state, lock `code`): VISIBLE_STRING subs. Allowed in a record, but no PDO carries them: SDO
  only.

### Encodings

- Integers, enums: their protobuf width and value (`ENCODING_RAW`): `uint32` -> UINT32, an enum -> UINT8 (no API enum
  passes 255).
- `bool`: UINT8, 0 false, 1 true; in a state also 255 = unknown (`missing_state`).
- `float` (default): REAL32 (`ENCODING_RAW`), NaN = unknown.
- `float` scaled (`ENCODING_SCALED`, the same as the current layout's): for `min..max` and an integer type with
  maximum `MAX` (255 UINT8, 65535 UINT16), `wire = round((MAX - 1) * (value - min) / (max - min))` clamped to
  `0..MAX-1`, `value = wire * (max - min) / (MAX - 1) + min`, `wire == MAX` = unknown. Fields that are `0.0..1.0` in the API (brightness, color channels, cover position) are
  always UINT8 `0..1`, so `0..254` = 0..100 %. Sensors and numbers get it with the entity's `size: 1 | 2`
  (`min_value` / `max_value`), as today.
- `string` from a list (light `effect`, climate `custom_preset`): UINT8 (`ENCODING_INDEX`), 1-based index into the
  matching list of the `ListEntities*Response` (`effects`), 0 = none.
- A command value meaning unknown (255, NaN) is ignored.
- Note (to decide): light `color_temperature` is a `float` in the API but UINT16 rounded mireds here, 65535 unknown
  (see "light"). No `Encoding` value describes that: `ENCODING_RAW` is "the API value as is". Either a new
  `ENCODING_ROUNDED` (float rounded to an integer type, `MAX` = unknown), or define `ENCODING_RAW` for a float in an
  integer type as exactly that.

### Applying commands

A write to a command sub (SDO, RPDO, OD writer) stores the value and marks the field pending. Once per main loop pass
the entity applies all its pending fields in one ESPHome call (`make_call()`, `perform()`). An RPDO carrying state
and brightness, or three R / G / B writes in a row, become one call, so a light doesn't flash through intermediate
colors. (Today every sub-index write runs its own call: `MappedEntity::light_command_()`.) As today, a successful
command write also sends the entity's state in its TPDO(s), even if nothing changed, but only after the call's
`perform()`: one frame with the new values (`perform()` sets the target values the state reports, so also during a
transition), not one with the old values at the write and another after the change. A command that changes nothing
still sends it, after its (no-op) `perform()`, so a sender with a stale copy of the state corrects it.

## Entity mappings

Field numbers from ESPHome `dev`'s `api.proto` (2026-12-01). "—" = no such sub.

### sensor

Metadata: `ListEntitiesSensorResponse` (16): `unit_of_measurement`, `accuracy_decimals`, `device_class`,
`state_class`, `force_update`, `icon`, `entity_category`, `disabled_by_default`, `device_id`.

| Field | State `0x2200+s` | Command `0x2300+s` | Type | Encoding |
|---|---|---|---|---|
| `state` | sub 2 | — | REAL32, or UINT8 / UINT16 with `size: 1 / 2` | raw, NaN unknown / scaled `min_value..max_value` |
| `missing_state` (3) | — | — | | folded into `state` |

The API has no `SensorCommandRequest`, and neither has this layout: no `0x2300 + s` for sensors and binary sensors.
Today's command (publish the given value as the sensor's state, used by `rpdo:` to feed a template sensor from
another node) is dropped; a `platform: canopen_entities` sensor does the same ("P2P node linking", open question 2).

### binary_sensor

Metadata: `ListEntitiesBinarySensorResponse` (12): `device_class`, `is_status_binary_sensor`, `icon`,
`entity_category`, `disabled_by_default`, `device_id`.

| Field | State | Command | Type | Encoding |
|---|---|---|---|---|
| `state` | sub 2 | — (as sensor) | UINT8 | 0 off, 1 on, 255 unknown |
| `missing_state` (3) | — | — | | folded into `state` |

### switch

Metadata: `ListEntitiesSwitchResponse` (17): `assumed_state`, `device_class`, `icon`, `entity_category`,
`disabled_by_default`, `device_id`.

| Field | State (`SwitchStateResponse`) | Command (`SwitchCommandRequest`) | Type | Encoding |
|---|---|---|---|---|
| `state` | sub 2 | sub 2 | UINT8 | 0 off, 1 on; state: 255 unknown |
| `missing_state` (4) | — | — | | folded into `state` |

### light

Metadata: `ListEntitiesLightResponse` (15): `supported_color_modes`, `min_mireds`, `max_mireds`, `effects`, `icon`,
`entity_category`, `disabled_by_default`, `device_id`.

Which fields exist follows the capabilities of the supported color modes. An API `ColorMode` value is a capability
mask: ON_OFF 1, BRIGHTNESS 2, WHITE 4, COLOR_TEMPERATURE 8, COLD_WARM_WHITE 16, RGB 32 (e.g. `RGB_WHITE` = 39 =
32 | 4 | 2 | 1). The light gets the fields of every capability bit of any of its modes:

| Field | State (`LightStateResponse`) | Command (`LightCommandRequest`) | Type | Encoding | Present if |
|---|---|---|---|---|---|
| `state` | sub 2 | sub 3 | UINT8 | 0 off, 1 on | always |
| `brightness` | sub 3 | sub 5 | UINT8 | scaled 0..1 | BRIGHTNESS |
| `color_mode` | sub 11 | sub 23 | UINT8 | raw `ColorMode` value | more than one supported mode |
| `color_brightness` | sub 10 | sub 21 | UINT8 | scaled 0..1 | RGB |
| `red` / `green` / `blue` | subs 4 / 5 / 6 | subs 7 / 8 / 9 | UINT8 each | scaled 0..1 | RGB |
| `white` | sub 7 | sub 11 | UINT8 | scaled 0..1 | WHITE |
| `color_temperature` | sub 8 | sub 13 | UINT16 | raw mireds (integer), 65535 unknown | COLOR_TEMPERATURE |
| `cold_white` / `warm_white` | subs 12 / 13 | subs 25 / 27 | UINT8 each | scaled 0..1 | COLD_WARM_WHITE |
| `effect` | sub 9 | sub 19 | UINT8 | index into `effects`, 0 none | `effects` not empty |
| `transition_length` | — | sub 15 | UINT32 | ms | always |
| `flash_length` | — | sub 17 | UINT32 | ms | always |

States report the light's target values (`remote_values`), as today and as the API does.

Footprint: the sub-indices the state record (`0x2200 + s`) has for each kind of light (`LightStateResponse` field
numbers, in the order of the table above), and their total size, i.e. what a TPDO carrying all of them needs:

| Light | Color modes | State sub-indices | Bytes |
|---|---|---|---|
| relay (`binary`) | ON_OFF | 2 | 1 |
| dimmer (`monochromatic`) | BRIGHTNESS | 2, 3 | 2 |
| CT (`color_temperature`) | COLOR_TEMPERATURE | 2, 3, 8 | 4 |
| `cwww` | COLD_WARM_WHITE | 2, 3, 12, 13 | 4 |
| `rgb` | RGB | 2, 3, 10, 4, 5, 6 | 6 |
| `rgbw` | RGB_WHITE | 2, 3, 10, 4, 5, 6, 7 | 7 |
| `rgbw`, `color_interlock: true` | RGB, WHITE | 2, 3, 11, 10, 4, 5, 6, 7 | 8 |
| `rgbww` | RGB_COLD_WARM_WHITE | 2, 3, 10, 4, 5, 6, 12, 13 | 8 |
| `rgbww`, `color_interlock: true` | RGB, COLD_WARM_WHITE | 2, 3, 11, 10, 4, 5, 6, 12, 13 | 9: two TPDOs (`tpdo: [n, m]`) |

Changes from the current layout's light: color temperature is UINT16 mireds instead of UINT8 scaled to
100..1000; a `cwww` light exposes `cold_white` / `warm_white` as the API does, not a color temperature; RGB, white,
color mode, effects and transition are new.

## Slots

- 256 slots, `0..255`. The bitmap (`0x2000:02`) says which are in use.
- Pinned: `slot:` on the entity's entry (YAML below), any of `0..255`. A duplicate fails validation.
- Automatic: every other exported entity takes a free slot from 255 down, in (domain, `device_id`, name) order: what
  ESPHome itself treats as unique on a node, independent of YAML order, packages and the order platforms register
  nested entities. Adding or removing an entity moves only the automatic entities after it in that order. Domain as
  ESPHome names it (`binary_sensor`, `light`...), entities without `device_id` before those with, a nameless entity
  (empty name) first in its group. Nothing outside the node depends on automatic slots (Home Assistant follows the
  key, peers link only to pinned slots), so this is about a rule that is easy to state and a predictable slot table,
  not stability.
- Codegen fails when more than 256 entities are exported (until banks, below, are implemented).
- The build logs the slot table (slot, entity, pinned / automatic), so an automatic slot can be copied into `slot:`.
- Peer links (`rpdo: {node, entity}`, `platform: canopen_entities` entities, the `canopen_entities.*` actions,
  `canopen_buttons`) need the target to be pinned: `remote.py` reads the peer's YAML without validating it, so it
  can't see every entity the peer exports (nested platform entities, entities components create) and can't
  reproduce its automatic order. A link to an unpinned entity fails with the slot to pin.
- Links are resolved at build time only: nodes don't verify their peers at runtime, so a peer reflashed with
  another entity in a linked slot, or another TPDO layout, goes unnoticed until its partners are rebuilt. Linked
  nodes are rebuilt together. (Nodes can't read peers by SDO: can2mqtt uses the same default SDO channel. A later
  runtime check could have each node announce its TPDO layout hash and the keys of its pinned slots, e.g. as
  SAM-MPDOs at OPERATIONAL and on a TPDO request; see "Open questions".)

### Banks: more than 256 slots (reserved, not implemented)

The layout above is bank 0. `0x2000..0x2FFF` holds four banks of `0x400` indices (the node objects stay in bank
0's `0x2000..0x20FF`):

| Bank | Slots | Base | Metadata | States | Commands |
|---|---|---|---|---|---|
| 0 | 0..255 | `0x2000` | `0x2100 + s` | `0x2200 + s` | `0x2300 + s` |
| 1 | 256..511 | `0x2400` | `0x2500 + s` | `0x2600 + s` | `0x2700 + s` |
| 2 | 512..767 | `0x2800` | `0x2900 + s` | `0x2A00 + s` | `0x2B00 + s` |
| 3 | 768..1023 | `0x2C00` | `0x2D00 + s` | `0x2E00 + s` | `0x2F00 + s` |

- Slot `n` = bank `n / 256`, `s` = `n % 256`; its indices are bank 0's plus `0x400 * bank`.
- Every bank has the same shape: base `:02` = the bank's slot bitmap (32 bytes), base + `0x100 + s` metadata,
  `0x200 + s` states, `0x300 + s` commands. Code reading bank 0 reads bank `b` by adding `0x400 * b`.
- Node-level objects exist once, in `0x2000`: node info (its list covers every bank, `CanopenEntityInfo.slot` holds
  any slot number), metadata hash, device info, MAC address. The base of banks 1..3 is a record with only sub 2 (no
  zero-copy aliases of `0x2000`'s subs: they describe the node, not a bank, and would cost a record sub each).
- `0x2000:02` stays 32 bytes, bank 0's bitmap: a node with up to 256 entities is exactly the layout above.
- A bank exists only if it has an entity. A gateway reads `0x2400:02`, `0x2800:02`... until "object does not
  exist" (or takes the slots from the list).
- Pinned slots `0..1023`; automatic slots fill bank 0 (255 down), then bank 1 (511 down), and so on.

Banks add slots, not PDO capacity: a node has 7 usable TPDOs (56 bytes) whatever its slot count, so entities past
the first few dozen are read by SDO, and a gateway polling hundreds of them is a steady bus load. Realistically such
a node is a Modbus-style one with mostly diagnostic sensors, where slow polling fits.

For more PDO capacity a device can run a second CANopen node instead: the hub is `MULTI_CONF` (`canopen:` as a
list, each with its own `node_id`, local nodes reach each other by loopback), and each node has its own TPDOs and
COB-IDs, slots and metadata. Needs `canopen_entities` to become `MULTI_CONF` too (today one instance; its
`CANOPEN_ENTITIES_ENTITIES` define is global): one instance per hub, the first exporting by default, the others only
the entities they list (which the first then leaves out).

## PDOs

States travel as classic TPDOs (packed, without addresses in the frame); commands to other nodes as DAM-MPDOs (one
OD write per frame). States as SAM-MPDOs are a possible later option (TPDO 6 stays reserved for them).

### TPDOs (states)

| TPDO | COB-ID | Use |
|---|---|---|
| 0..3 | `0x180` / `0x280` / `0x380` / `0x480` + node id (CiA 301 defaults) | states |
| 4, 5 | `0x200` / `0x300` + node id | states |
| 6 | `0x400` + node id | reserved (SAM-MPDO states, later) |
| 7 | `0x500` + node id | DAM-MPDOs this node sends (below); never states, on any node |

TPDOs 4..7 use the COB-IDs CiA 301 gives the RPDOs 1..4 of the node with the same id, i.e. its own: nothing else
may send on them (a master writing this node's "default RPDOs" would collide with its TPDOs).

- Transmission type 254 (event-driven), no event timer, no inhibit time. A changed state sends its TPDO at the next
  CANopen processing, and every TPDO is sent once on entering OPERATIONAL. A TPDO request (`0x2001`) sends the
  requested ones at once, changed or not.
- Layout, computed at codegen from the YAML: an entity with `tpdo: n` maps its state fields (`0x2200 + s`, subs 2
  and up in sub-index order; not the key at sub 1, not strings) into TPDO `n`. Entities sharing a TPDO follow each
  other in slot order. At most 8 bytes per TPDO: more fails codegen.
- `tpdo:` is a number or a list (`tpdo: [2, 3]`, `cv.ensure_list`), TPDOs `0..5`. With a list the entity's fields
  go in sub-index order into the first listed TPDO until the next field doesn't fit, then into the next one, never
  back; a field is never split over two TPDOs. Entities are placed in slot order, so an entity listing a TPDO
  another one also uses continues after it. Fields left over after the last listed TPDO fail codegen. For an
  `rgbww` light with `color_interlock` (9 bytes): `tpdo: [2, 3]` puts subs 2, 3, 4, 5, 6, 10, 11, 12 (8 bytes) into
  TPDO 2 and sub 13 into TPDO 3.
- All 8 TPDOs exist in the OD (`0x1800 + n` / `0x1A00 + n`); unused ones are disabled. `0x2000:06` holds the hash
  of the mappings; the node logs an error at boot if its actual mapping differs from codegen's.
- The build logs the layout (per TPDO: COB-ID and the fields at their byte offsets), the table peers' builds use.

### RPDOs (receiving states)

A node receives a peer's states by mapping the peer's TPDO into its own OD. Codegen plans the RPDOs from the YAML
of both nodes (the peer's TPDO layout is computed from its YAML the same way as above):

- One RPDO per (peer, TPDO) the node needs anything from, COB-ID = that TPDO's; a second one on the same COB-ID when
  a field is needed by two targets (below). The RPDO maps the whole frame:
  the needed fields into their targets, the gaps and the rest of the frame into dummy entries (CiA 301 dummy
  mapping, `0x0005`), so it has the TPDO's length (CANopenNode reports a length mismatch with an EMCY).
- Targets: a remote state (`0x2003:n`, read by `platform: canopen_entities` entities and toggle actions), or a
  local command sub (`0x2300 + s:k`, an entity's `rpdo:` entry: the peer's state drives the local entity).
- Raw entries (`rpdo: {node_id, tpdo, offset, tpdo_size}`) map a byte of any CANopen device's TPDO, without its
  YAML.
- CANopenNode writes every mapped object for each frame. A command fed by an RPDO is applied only when its value
  differs from the previous frame's, otherwise a peer's unrelated state change (another field in the same TPDO)
  would re-apply it and undo a local change.
- Links are resolved at build time only (see "Slots"): the RPDO layout is right as long as the peer runs the
  firmware its YAML describes.

### DAM-MPDO (commands to other nodes)

A node writes another node's OD with a destination address mode MPDO (CiA 301), sent on its own TPDO 7 COB-ID.
Used by the `canopen_entities.<domain>.<action>` actions, `canopen_buttons` and the TPDO request; a gateway may
send them too (on the COB-ID of its own node id).

| Byte | Content |
|---|---|
| 0 | `0x80` + target node id |
| 1..2 | OD index (little endian) |
| 3 | OD subindex |
| 4..7 | value (little endian), padded to 4 bytes; DLC always 8 |

- Sent and processed only in OPERATIONAL (CiA 301: an MPDO is a PDO).
- Every node with `od_writer: true` (default) listens on `0x500..0x57F` and acts on frames whose byte 0 addresses it.
  So TPDO 7 is never used for states, on any node: its frames would be read as commands.
- The write goes through the OD like an SDO download (the entry's handler runs, e.g. "Applying commands"), without a
  reply. Values up to 4 bytes: strings only by SDO.
- A successful write to a command sub also sends the entity's state TPDO(s), even if nothing changed, after the
  write is applied ("Applying commands"), so a sender with a stale copy of the state corrects it.
- Deviations from CiA 301: address 0 (all nodes) is ignored, because the same index is a different entity on each
  node; a write to a missing object only logs a warning, without EMCY `0x8230`.

## P2P node linking

The same design as the current `canopen_entities` (`docs/linking-nodes.md`): a node reads states of another node's
entities from its TPDOs and sends commands to them, without a gateway. The other node is referred to by the YAML
file it's built from (`remote_nodes`), its entities by id; node id, slot, TPDO, byte offsets and encodings are
taken from that file at build time. What changes: entities are found by pinned slot instead of `index`, states and
commands are named by their API field, remote states live in `0x2003`, commands are DAM-MPDOs.

```yaml
# dimmer3.yaml
canopen:
  node_id: 0x36

canopen_entities:
  entities:
    - id: light_mudroom
      slot: 3            # pinned: peers link to it
      tpdo: 1            # its state on the bus: needed for remote states and rpdo
```

```yaml
# wall-switch.yaml
canopen:
  node_id: 0x62

canopen_entities:
  remote_nodes:
    dimmer3: dimmer3.yaml

binary_sensor:
  - platform: gpio
    pin: ...
    on_press:
      - canopen_entities.light.toggle: {node: dimmer3, entity: light_mudroom}

sensor:
  - platform: canopen_entities     # optional: a remote state as a local entity
    id: mudroom_brightness
    node: dimmer3
    entity: light_mudroom
    field: brightness
```

- `remote.py` reads only the peer's `canopen:` / `canopen_entities:` sections and the configs of the entities it
  links to (after packages and substitutions); the peer isn't built or validated. Hence the pinned-slot rule
  ("Slots"): a link to an entity without `slot:` fails with the slot to pin.
- The peer's TPDO layout comes from its YAML by the same rules as the node's own ("TPDOs"). Linked nodes are rebuilt
  together; the build logs each node's slot table and TPDO layout.
- Both nodes must be on this layout ("Compatibility"). `remote.py` keeps reading the current format, only to fail
  with a clear message when a link points at a node still on it.

### Fields

States and commands are named by their API field (`LightStateResponse.brightness`, `LightCommandRequest.state`...),
the names of "Entity mappings". `field:` defaults to `state` (every domain mapped so far has one). A remote state's
value is the API's: brightness, color channels and cover position `0..1`, `color_temperature` in mireds, a sensor's
float, an enum its API value; the node decodes the peer's encoding (scaled, index...) as the peer's YAML says.

### Remote states (`0x2003`)

States a node needs (by `platform: canopen_entities` entities, toggle actions, `canopen_buttons` lights) are
collected from the full validated config, one `0x2003` sub per (peer, slot, field), shared by everything that reads
it. They don't show up in Home Assistant.

- Filled only by RPDOs from the peer's TPDOs ("RPDOs"), so the remote entity needs `tpdo:`, and only fields its
  TPDO carries (no strings).
- Unknown (the encoding's unknown value) until the peer's TPDO arrives. The node asks for it with the TPDO request
  (`0x2001`) after it becomes OPERATIONAL; a peer that restarts sends its TPDOs by itself.
- Until then a toggle acts on "unknown" as on off (it turns the light on). The peer answers every command write with
  its state TPDO, even if nothing changed, so the second press works.
- A TPDO request reaches every node listening to that TPDO: nodes with an `rpdo:` entry on it get the frame again
  (they apply only changed fields, "RPDOs").

### `platform: canopen_entities` entities

`binary_sensor`, `sensor`, `text_sensor` showing a remote state (a local mirror, read from `0x2003`):

- `node` (Required): name in `remote_nodes`; `entity` (Required): id of the remote entity (pinned, with `tpdo`).
- `field` (Optional, default `state`): the remote state field.
- Or raw, for a device without an ESPHome YAML (instead of `node` / `entity` / `field`): `node_id`, `tpdo`, `offset`,
  `tpdo_size` (as raw `rpdo:` entries) and the encoding: `size` (`sensor`: 4 REAL32 by default, 1 / 2 scaled with
  `min_value` / `max_value`; `binary_sensor`: 1, 0 off, 1 on, 255 unknown).
- This replaces the sensor / binary sensor command of the current layout: a value from another node is a
  `platform: canopen_entities` entity, not a template sensor fed by `rpdo:`.
- All options of the entity type (`name`, `filters`, `on_value`...). Without `name` the entity is internal, so not
  exported ("YAML"); listing it in `entities:` exports it hidden, e.g. to watch the remote state through can2mqtt.

| Platform | Remote fields | Value |
|---|---|---|
| `binary_sensor` | bool fields (`state` of light / switch / binary sensor) | unknown -> no state |
| `sensor` | any numeric field | the API value (above), NaN unknown |
| `text_sensor` | bool and enum fields | `on` / `off`; an enum's name in `api.proto` in lower case (cover `open`...) |

### Actions

`canopen_entities.<domain>.<action>`: `node`, `entity` (or `slot`) of the remote entity; the domain is checked
against the remote entity's. Each changed command field is one DAM-MPDO to `0x2300 + s:k`, so the remote node needs
`od_writer: true` (the default). The fields of one action go out back to back, value fields first and `state` last;
the target applies the fields pending in one loop pass as one call ("Applying commands").

| Action | Remote entity | Options (templatable) | Command fields written |
|---|---|---|---|
| `canopen_entities.light.turn_on` | light, switch | `brightness`, `color_temperature`, `red` / `green` / `blue`, `white`, `cold_white` / `warm_white`, `color_brightness`, `effect`, `transition_length` | the given ones (if the light has them), then `state` 1 |
| `canopen_entities.light.turn_off` | light, switch | `transition_length` | `state` 0 |
| `canopen_entities.light.toggle` | light, switch | | `state` from the remote state |
| `canopen_entities.switch.turn_on` / `.turn_off` / `.toggle` | switch, light | | `state` |
| `canopen_entities.<domain>.write` | any | `field` (Required), `value` (Required) | one field, encoded as the remote entity's: the raw escape hatch (today's `canopen.entity_cmd`) |

Covers, numbers and alarm control panels keep today's actions once their mappings exist (open question 5).
Toggles read the remote `state` from `0x2003` and send its opposite (there is no toggle command, open question 1),
so the remote entity needs `tpdo:`; other actions don't. A switch
target of a light action (and vice versa) gets `state` only. Other CANopen devices: the hub's `canopen.sdo_write`.

### `rpdo:` on an entity

A peer's state drives a local entity: the RPDO maps the peer's state field straight into a local command sub, no
remote state in between ("RPDOs").

```yaml
canopen_entities:
  entities:
    - id: hall_light          # follows dimmer3's light
      rpdo:
        - node: dimmer3
          entity: light_mudroom
          field: state        # the remote state field (default state)
          command: state      # the local command field (default: the same name)
        - {node: dimmer3, entity: light_mudroom, field: brightness}
```

- The remote state and the local command field must have the same type and encoding (a light's `brightness` into a
  light's `brightness`: both UINT8 scaled `0..1`). Otherwise codegen fails: map it to a remote state and convert in
  an automation. Sensors and binary sensors have no commands, so no `rpdo:` (a `platform: canopen_entities` entity
  instead).
- A field needed both as a remote state (`0x2003`) and by an `rpdo:` target (e.g. a button toggling the peer's
  light and a status LED following it), or by two `rpdo:` targets: one RPDO can map a frame's byte into only one
  object, so codegen adds another RPDO on the same COB-ID mapping it into the other target. The hub's CAN driver
  hands a frame to every matching RX buffer (`driver_can.cpp`, no stop at the first match, unlike CANopenNode's
  reference drivers), so both RPDOs get every frame. The hub has to keep that behavior (a comment and a unit test
  there).
- Raw entries for devices without an ESPHome YAML: `node_id`, `tpdo`, `offset`, `tpdo_size`, plus `command`.
- One RPDO per (peer, TPDO), shared by remote states and `rpdo:` entries, at most 8 mapped entries each (gaps as
  dummy entries), plus one per extra target of the same field (above).

### Wall buttons (`canopen_buttons`)

Unchanged in behavior, on the same remote-entity interface (`RemoteTarget`):

- `lights`: short press `state` toggle from the remote state; hold ramps `brightness` (one DAM-MPDO per step, so
  the remote light should have `default_transition_length: 0s`). Needs the remote light's `state` and `brightness`
  in its TPDO.
- `covers`: open / close while held, stop on release, sent twice. No remote state needed.

## YAML

```yaml
canopen_entities:
  entities:
    # pinned: a fixed slot, for entities peers link to
    - id: kitchen_light
      slot: 1
      tpdo: 0
    # an internal entity (no name, or internal: true): listing it exports it, hidden in Home Assistant
    - id: wall_switch_helper
      slot: 2
      tpdo: 0
    # automatic slot, the entry only carries options
    - id: board_temperature
      size: 2
      min_value: -40
      max_value: 85
  # exported by default, kept off the bus
  exclude:
    - wifi_signal_db
    - uptime_sensor
```

- Default: every entity without `internal` is exported, at an automatic slot. It needs no entry.
- `entities:` entries: `slot`, and today's options (`size`, `min_value`, `max_value`, `tpdo`, `caps`, `rpdo`).
  Listing an internal entity exports it with `hidden` set: can2mqtt doesn't create it in Home Assistant but its
  states are on the bus for peers.
- `exclude:`: ids kept off the bus. An id in both lists is an error; excluding an internal entity, or an entity a
  peer links to, a warning.
- `index:` is gone: `index: N` -> `slot: N` (slot 0 is allowed now: index 0 was reserved for can2mqtt's NMT state
  entity, a gateway-side entity that doesn't need an OD number once entities are identified by key).

## Compatibility

No compatibility with the current layout (`0x2000 + 16 * N` entities, node objects at `0x3001`, `0x3002`,
`0x3100`, `0x4000 + n`) is kept on the node.

- A node has either layout. `0x1018` revision 2 says "this layout" (revision 1: the current one). can2mqtt picks the
  layout per node at registration, as it picks the OTA path today, for as long as nodes on the current layout
  exist.
  - Note (to decide): `0x1018:03` is the hub's user option `canopen: revision_number:` (default 0), meant for the
    product's own revision (CiA 301: major in the high 16 bits, minor in the low), so users may already set it.
    Alternatives: probe an object only one layout has (`0x2000:03` / `0x2000:06` new, `0x3002` current), or a
    "layout version" sub in `0x2000`.
- Peer links work only between nodes on this layout (the TPDO request, remote states and command addresses all
  moved): nodes linked to each other are reflashed together.

## Implementation notes

- Codegen builds the messages with `aioesphomeapi.api_pb2` (ESPHome pins `aioesphomeapi` in `requirements.txt`, so it
  is in every ESPHome venv). It can lag `dev`'s `api.proto` by a field: such a field is just missing from the blob.
- The node has no protobuf code: the list is one flash array, and `0x2000:04` and the slices of `0x2100 + s` are
  offsets and lengths into it, computed at codegen (codegen serializes the messages, so it knows where each field's
  bytes are).
- DAM-MPDO: CANopenNode 4 has no MPDO support, so receiving them (`0x501..0x57F`) is the hub's raw frame listener
  (PR 2) plus a write through the OD API, and sending them a raw frame on the node's TPDO 7 COB-ID. Hence the
  deviations from CiA 301 in "DAM-MPDO" are ours to choose.
- EDS: codegen knows the node's whole OD (indices, subs, types, access, PDO mapping, which entity and field each
  entry is), so it writes an EDS (CiA 306) per node into the build directory, with names from the entity and the
  field (e.g. `0x2205` "Kitchen light: state", sub 3 "brightness"). Generic tools then show named, typed entries
  whatever the sub numbering. can2mqtt doesn't need it (it builds its view from the metadata list). Storing the EDS
  on the node (CiA 302's `0x1021` / `0x1022`) is a later option: the size (tens of KB even compressed) is the catch.

## Platform notes

The hub's OD API needs no change for the slices. Entries don't own their storage
(`ObjectDictionary::add_var()` / `add_record()` take a pointer and a length, `esphome/components/canopen/od.h`), and
a read without a handler is CANopenNode's `OD_readOriginal()`: a `memcpy()` from the pointer plus the transfer's
offset, `ODR_PARTIAL` while bytes remain. So a slice is a read-only sub with `data` = the list + offset and `size` =
the slice's length (`OdSub` in `od.py`), and an 8 KB list is a long variable the SDO block upload streams in chunks.
CANopenNode's OD has no data types: DOMAIN, OCTET_STRING and VISIBLE_STRING exist only in this document (and an EDS).
Without `ODA_STR` the SDO server indicates the exact size; a name of up to 4 bytes goes expedited.

- The list is a `const` array; the subs pointing into it get `(void *)` casts. Safe because they are read-only:
  CANopenNode writes through `OD_writeOriginal()` only after the attribute check. `od.py` should refuse a write
  attribute on such a sub.
- **Memory-mapped flash** (ESP32, RP2040, STM32 and nRF on Zephyr): plain pointers into the array, no handler.
- **ESP8266**: flash (`PROGMEM`) can only be read with aligned 32-bit accesses, so `OD_readOriginal()`'s `memcpy()`
  would crash, and without `PROGMEM` the list would sit in RAM (8 KB of about 80). The list is `PROGMEM`, and each
  entry with a slice gets a handler: an `OdObject` whose `od_read()` copies with `memcpy_P()` from `stream.data()` +
  `stream.offset()` (falling back to `read_original()` for its subs in RAM, e.g. the bitmap). Handlers are per index:
  one for `0x2000`, one per `0x2100 + s`, each about 16-18 bytes of RAM in the hub's table. CANopenNode's
  `CO_OVERRIDE_OD_READ_ORIGINAL` (`memcpy_P()` for every read) would avoid them but changes every read in the hub:
  not used.
- **Records cost RAM everywhere**, not the data: each record sub is an `OD_obj_record_t` in the hub's table (about 12
  bytes). A `0x2100 + s` record is about 60 bytes at `entity_info: basic` (sub 0 + 4 subs), 6 KB for 100 entities,
  and about 150 bytes for a light at `full` (12 subs), 15 KB for 100. A gateway doesn't need them (it reads the
  list), only peers and generic tools looking at one entity.
- **State and command records cost more** than `0x2100 + s`, and every exported entity has them: sub 0, the key and
  one sub per field in each. An `rgbww` light: about 10 state and 14 command fields, so about 28 subs, about 340
  bytes, plus the storage of the values. A sensor: about 6 subs, 72 bytes. With every non-internal entity exported
  by default, a node with many diagnostic entities spends most of this on them: on ESP8266, `exclude:` the ones
  nothing on the bus needs.
- So `entity_info:` sets how much of `0x2100 + s` exists: `basic` by default, `none` by default on ESP8266 (handlers
  on top of the records), `full` for diagnostics with a generic tool. Without the records the slot's states and
  commands (`0x2200 + s`, `0x2300 + s`, with the key at `0x2200 + s:01`) are unaffected, and a tool that needs an
  entity's metadata reads the list at `0x2000:01`.

## Open questions

1. Decided (2026-12-05): no toggle command. The light / switch command field `state` (`0x2300 + s:3` / `:2`)
   takes only 0 off, 1 on, as in the API; toggles read the remote state ("P2P node linking", "Actions"). A value 2
   = toggle (no remote state, no `tpdo:` on the target) can be added later as an extension.
2. Decided (2026-12-05): no sensor / binary sensor command (the current layout's, used to feed template sensors by
   `rpdo:`). A value from another node is a `platform: canopen_entities` entity, with a raw form for devices without
   an ESPHome YAML.
3. Decided (2026-12-05): an entity larger than one TPDO lists several, `tpdo: [2, 3]` (a number or a list, filled
   in sub-index order, see "TPDOs"). No automatic split, no per-field choice.
4. Out of scope (2026-12-05): how a client presents the node to Home Assistant (can2mqtt with MQTT discovery as now,
   a dedicated Home Assistant integration, a native API bridge) is the client's choice; the layout serves them all
   ("Goals").
5. **TODO**: mapping tables for the other domains, same rules: cover, number, alarm control panel first (today's set,
   needed by the actions), then button, text sensor, climate, fan, valve, lock...
6. Decided (2026-12-05): the OD writer is DAM-MPDO only (CiA 301's format, on the sender's TPDO 7 COB-ID, processed
   only in OPERATIONAL, see "DAM-MPDO"). The current frame format (on `0x500 + target`, any NMT state) and the
   `od_writer_mpdo` option are gone: only nodes on the current layout use them, and those can't link to this one.
7. **TODO**: sections still to write, so this file is complete on its own: identity and names (`0x1018` values, `0x1008`,
   `0x100A`); OTA (CiA 302-3 objects `0x1F50..0x1F57` and the download sequence).
8. **Later** (2026-12-05: not in the first version): runtime link check. Each node announces its TPDO layout hash (`0x2000:06`) and the keys of its pinned
   slots, e.g. as SAM-MPDOs on entering OPERATIONAL and on a TPDO request; a node linked to it compares them with
   what its build computed from the peer's YAML and ignores the peer on a mismatch (remote states unknown, no
   commands). No SDO: can2mqtt owns the default SDO channel.
9. Pending fields from an RPDO: CANopenNode writes every mapped object for each frame, and without `has_*` flags
   every write counts as "has". Is the "applied only when its value differs" rule ("RPDOs") per field (only the
   changed fields become pending, so a brightness change doesn't re-apply `state`) or per entity?
10. Decided (2026-12-05): the state TPDO after a successful command write goes out after the batched `perform()`,
    with the new values ("Applying commands").
11. Decided (2026-12-05): a field needed by two targets (a remote state and an `rpdo:` entry, or two `rpdo:`
    entries) gets a second RPDO on the same COB-ID ("RPDOs" in "P2P node linking"); today that fails validation.
    Relies on the hub's driver delivering a frame to every matching RX buffer.
