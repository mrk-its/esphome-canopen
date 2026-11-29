# Object Dictionary Layout

Each ESPHome entity exposed via CANOpen is mapped to CANOpen Object Dictionary (OD), the mapping is defined in `canopen_entities.entities` list in ESPHome config (yaml; `canopen.entities` on the old canopen-stack component, same layout):
```
canopen_entities:
  entities:
    - id: sensor1
      index: 2
    - id: switch2
      index: 4
```
OD Indices occupied by particular esphome entity are computed based on its `index` field (N) in above entity mapping:

 - Index = 0x2000 + N * 0x10 - Metadata of entity (details in the table below)
 - Index = 0x2001 + N * 0x10 - Array of states of entity (read only), number of states / their OD types depends on entity type.
 - Index = 0x2002 + N * 0x10 - Array of commands for entity (write only), number of commands / their OD types depend on entity type.

Additionally Entity Type of each entity is stored at `0x2001`, subindex N.

| Index             | SubIndex | Object Name             | Type   | Access | Description     |
|-------------------|----------|-------------------------|--------|:------:|-|
| 0x2001            | N        | Entity #N Type          | UINT32 | R      | bits 0..7: EntityTypeCode, bits 8..15: version, bits 16..23: capabilities (entity type specific) |
|||||||
| 0x2000 + 0x10 * N |          | Entity #N Metadata      |        |        | |
|                   | 0x01     | Name                    | String | R      | |
|                   | 0x02     | Device Class            | String | R      | present only if not empty |
|                   | 0x03     | Unit                    | String | R      | present only if not empty |
|                   | 0x04     | State Class             | String | R      | present only if not empty |
|                   | 0x07     | min_value               | REAL32 | R      | entity type specific |
|                   | 0x08     | max_value               | REAL32 | R      | entity type specific |
|                   | 0x09     | min                     | REAL32 | R      | numbers: the entity's own minimum |
|                   | 0x0A     | max                     | REAL32 | R      | numbers: the entity's own maximum |
|                   | 0x0B     | step                    | REAL32 | R      | numbers: the entity's own step |
|||||||
| 0x2001 + 0x10 * N |          | Entity #N States        |        |        | Number of states / their types depends on entity type |
|                   | 0x01     | State #1                |        | R      | |
|                   | 0x02     | State #2                |        | R      | |
|                   | K        | State #K                |        | R      | |
|||||||
| 0x2002 + 0x10 * N |          | Entity #N Commands      |        |        | Number of commands / their types depends on entity type |
|                   | 0x01     | Command #1              |        | W      | |
|                   | 0x02     | Command #2              |        | W      | |
|                   | K        | Command #K              |        | W      | |

REAL32 values in metadata are stored as raw IEEE 754 bits in UINT32 objects.

## Scaled values

Some states are transmitted as scaled integers. For a range `min..max` and integer type with maximal value `MAX` (255 for UINT8, 65535 for UINT16):

 - `wire = round((MAX - 1) * (value - min) / (max - min))`, clamped to `0..MAX-1`
 - `value = wire * (max - min) / (MAX - 1) + min`
 - `wire == MAX` means NaN (unknown)

Percentages (light brightness, cover position / tilt) use range `0.0..1.0` with UINT8, so `0..254` maps to `0%..100%` and `255` means unknown.

## Sensor
EntityTypeCode: 1

| Index             | SubIndex | Object Name             | Type   | Access | Description     |
|-------------------|----------|-------------------------|--------|:------:|-|
| 0x2001 + 0x10 * N | 0x01     | Sensor #N State         | REAL32 | R      | |
|||||||
| 0x2002 + 0x10 * N | 0x01     | Sensor #N Command       | REAL32 | W      | publishes given value as sensor state |

## Sensor8 / Sensor16
EntityTypeCode: 6 (Sensor8, `size: 1`), 7 (Sensor16, `size: 2`)

| Index             | SubIndex | Object Name             | Type   | Access | Description     |
|-------------------|----------|-------------------------|--------|:------:|-|
| 0x2000 + 0x10 * N | 0x07     | Sensor #N min_value     | REAL32 | R      | `min_value` from config, default 0 |
|                   | 0x08     | Sensor #N max_value     | REAL32 | R      | `max_value` from config, default 254 / 65534 |
|||||||
| 0x2001 + 0x10 * N | 0x01     | Sensor #N State         | UINT8 / UINT16 | R | [scaled](#scaled-values) to `min_value..max_value` |
|||||||
| 0x2002 + 0x10 * N | 0x01     | Sensor #N Command       | UINT8 / UINT16 | W | [scaled](#scaled-values), publishes given value as sensor state |

## Binary Sensor
EntityTypeCode: 2

| Index             | SubIndex | Object Name             | Type   | Access | Description     |
|-------------------|----------|-------------------------|--------|:------:|-----------------|
| 0x2001 + 0x10 * N | 0x01     | Binary Sensor #N State  | UINT8  | R      | 0 - off, 1 - on |
|||||||
| 0x2002 + 0x10 * N | 0x01     | Binary Sensor #N Command | UINT8 | W      | publishes given state: 0 - off, 1 - on |

## Switch
EntityTypeCode: 3

| Index             | SubIndex | Object Name             | Type   | Access | Description     |
|-------------------|----------|-------------------------|--------|:------:|-----------------|
| 0x2001 + 0x10 * N | 0x01     | Switch #N State         | UINT8  | R      | 0 - off, 1 - on |
|||||||
| 0x2002 + 0x10 * N | 0x01     | Switch #N Command       | UINT8  | W      | 0 - off, other - on |

## Cover
EntityTypeCode: 4, version: 1

Capabilities: bit 0 - supports position, bit 1 - supports tilt. Position / tilt objects are present only when supported, so subindices are assigned in order (e.g. tilt is at 0x02 if position is not supported).
Capabilities are determined at build time from the cover platform config (see [TPDO layout](#tpdo-layout)).

| Index             | SubIndex | Object Name             | Type   | Access | Description     |
|-------------------|----------|-------------------------|--------|:------:|-|
| 0x2001 + 0x10 * N | 0x01     | Cover #N State          | UINT8  | R      | 0 - open, 1 - opening, 2 - closed, 3 - closing |
|                   | 0x02     | Cover #N Position       | UINT8  | R      | [percentage](#scaled-values), 0 - closed |
|                   | 0x03     | Cover #N Tilt           | UINT8  | R      | [percentage](#scaled-values) |
|||||||
| 0x2002 + 0x10 * N | 0x01     | Cover #N Command        | UINT8  | W      | 0 - stop, 1 - open, 2 - close |
|                   | 0x02     | Cover #N SetPosition    | UINT8  | W      | [percentage](#scaled-values) |
|                   | 0x03     | Cover #N SetTilt        | UINT8  | W      | [percentage](#scaled-values) |

## Light
EntityTypeCode: 5, version: 1

Capabilities: bit 0 - on/off, bit 1 - brightness, bit 2 - color temperature. Brightness objects are present if brightness or color temperature is supported, color temperature objects only if color temperature is supported.
Capabilities are determined at build time from the light platform's color modes (see [TPDO layout](#tpdo-layout)): bit 0 if the `ON_OFF` mode is supported, bit 2 if any mode has color temperature or cold / warm white capability, otherwise bit 1 if any mode has brightness capability (e.g. `binary`: 1, `monochromatic`, `rgb`, `rgbw`: 2, `cwww`, `rgbww`, `rgbct`: 4). Bits 1 and 2 are never both set.

| Index             | SubIndex | Object Name             | Type   | Access | Description     |
|-------------------|----------|-------------------------|--------|:------:|-----------------|
| 0x2000 + 0x10 * N | 0x07     | Light #N min_mireds     | REAL32 | R      | color temperature only |
|                   | 0x08     | Light #N max_mireds     | REAL32 | R      | color temperature only |
|||||||
| 0x2001 + 0x10 * N | 0x01     | Light #N State          | UINT8  | R      | 0 - off, 1 - on |
|                   | 0x02     | Light #N Brightness     | UINT8  | R      | [percentage](#scaled-values) |
|                   | 0x03     | Light #N ColorTemp      | UINT8  | R      | mireds, [scaled](#scaled-values) to 100..1000 |
|||||||
| 0x2002 + 0x10 * N | 0x01     | Light #N Command        | UINT8  | W      | 0 - off, 1 - on |
|                   | 0x02     | Light #N SetBrightness  | UINT8  | W      | [percentage](#scaled-values) |
|                   | 0x03     | Light #N SetColorTemp   | UINT8  | W      | mireds, [scaled](#scaled-values) to 100..1000 |

## Number
EntityTypeCode: 8

| Index             | SubIndex | Object Name             | Type   | Access | Description     |
|-------------------|----------|-------------------------|--------|:------:|-|
| 0x2000 + 0x10 * N | 0x09     | Number #N min           | REAL32 | R      | the number's `min_value` (its traits) |
|                   | 0x0A     | Number #N max           | REAL32 | R      | the number's `max_value` (its traits) |
|                   | 0x0B     | Number #N step          | REAL32 | R      | the number's `step` (its traits) |
|||||||
| 0x2001 + 0x10 * N | 0x01     | Number #N State         | REAL32 | R      | |
|||||||
| 0x2002 + 0x10 * N | 0x01     | Number #N Command       | REAL32 | W      | sets the number through a call (its `control()` runs); values outside min..max are rejected |

## Number8 / Number16
EntityTypeCode: 9 (Number8, `size: 1`), 10 (Number16, `size: 2`)

| Index             | SubIndex | Object Name             | Type   | Access | Description     |
|-------------------|----------|-------------------------|--------|:------:|-|
| 0x2000 + 0x10 * N | 0x07     | Number #N min_value     | REAL32 | R      | `min_value` from config, default 0 |
|                   | 0x08     | Number #N max_value     | REAL32 | R      | `max_value` from config, default 254 / 65534 |
|                   | 0x09..0x0B | Number #N min, max, step | REAL32 | R    | the number's own limits, as for Number; 0x07 / 0x08 are only the range of the encoding |
|||||||
| 0x2001 + 0x10 * N | 0x01     | Number #N State         | UINT8 / UINT16 | R | [scaled](#scaled-values) to `min_value..max_value` |
|||||||
| 0x2002 + 0x10 * N | 0x01     | Number #N Command       | UINT8 / UINT16 | W | [scaled](#scaled-values), then as the Number command |

## Alarm Control Panel

EntityTypeCode: 16

| Index             | SubIndex | Object Name             | Type   | Access | Description     |
|-------------------|----------|-------------------------|--------|:------:|-----------------|
| 0x2001 + 0x10 * N | 0x01     | Alarm #N State          | UINT8  | R      | 0 - disarmed  |
|||||| 1 - armed_home |
|||||| 2 - armed_away |
|||||| 3 - armed_night |
|||||| 4 - armed_vacation |
|||||| 5 - armed_custom_bypass |
|||||| 6 - pending |
|||||| 7 - arming |
|||||| 8 - disarming |
|||||| 9 - triggered |
|||||||
| 0x2002 + 0x10 * N | 0x01     | Alarm #N Command        | UINT8  | W      | 0 - DISARM |
|||||| 1 - ARM_AWAY |
|||||| 2 - ARM_HOME |
|||||| 3 - ARM_NIGHT |
|||||| 4 - ARM_VACATION |
|||||| 5 - ARM_CUSTOM_BYPASS |
|||||| 127 - TRIGGER |

# PDO

## TPDO

States of entities with `tpdo` configured are mapped to TPDO with given number, in order of entity index and state subindex. TPDO COB-IDs:

| TPDO | COB-ID          |
|------|-----------------|
| 0..3 | standard, 0x180 / 0x280 / 0x380 / 0x480 + node_id |
| 4..7 | 0x200 / 0x300 / 0x400 / 0x500 + node_id |

### TPDO layout

The TPDO layout (which states an entity has and where they are in the TPDO) is computed at build time from the
YAML config (`components/canopen_entities/layout.py`): states of `template_entities` first, then entities by index, each
with its states in subindex order. A TPDO can carry at most 8 bytes.

Light / cover capabilities come from the platform config (e.g. `cwww`, `monochromatic`, `time_based`,
`template` with `has_position` / `tilt_action`). For platforms the component doesn't know, set them with the
entity's `caps` option. The C++ side uses these capabilities as given and only logs a warning if the entity's
traits differ.

At boot the node hashes its actual TPDO mapping and logs an error if it differs from the hash computed at
build time. The hash is readable in the OD:

| Index  | SubIndex | Object Name      | Type   | Access | Description |
|--------|----------|------------------|--------|:------:|-|
| 0x3002 | 0x01     | TPDO layout hash | UINT32 | R      | FNV-1a 32 of the TPDO mappings: for each TPDO 0..7 its entry count followed by its 0x1A00+n entries, as little-endian UINT32 |

## OTA

Present only with `ota: - platform: canopen_entities` (see [OTA over CAN](docs/ota.md)): the program download
objects of CiA 302-3, one program.

| Index  | SubIndex | Object Name               | Type   | Access | Description |
|--------|----------|---------------------------|--------|:------:|-|
| 0x1F50 | 0x01     | Program data              | DOMAIN | W      | the image, by SDO block download; only after a clear |
| 0x1F51 | 0x01     | Program control           | UINT8  | RW     | write: 0 stop, 1 start, 3 clear (only when stopped); read: 0 stopped, 1 running, 3 cleared |
| 0x1F56 | 0x01     | Program identification    | UINT32 | R      | CRC-32 (zlib's) of the received image, 0 until it is complete |
| 0x1F57 | 0x01     | Flash status              | UINT32 | R      | bit 0 in progress; bits 1..7 error (1 no valid program, 2 format unknown, 4 not cleared, 5 write error, 63 unspecified); bits 16..23 ESPHome's OTA response code |

Sub 0 of each holds 1. Until 2026-11 the OTA used `0x3000` (`:1` command, `:2` size, `:3` MD5, `:4` image data,
`:5` flags, bit 0 zlib); nodes on the old component (branch `main`) still do.

## Logs

Present only with `remote_logs:` in the node config (see [Remote logging over CAN](docs/remote-logs.md)).
The node is a plain SDO server here: it records log lines from boot at its default level (keeping the most recent
ones), the host polls for log data and may change the level while it polls; the node never sends unsolicited
frames.

| Index  | SubIndex | Object Name       | Type   | Access | Description |
|--------|----------|-------------------|--------|:------:|-|
| 0x3100 | 0x01     | Log Data          | DOMAIN | R      | buffered log lines (`\n`-terminated, with ESPHome's ANSI colors); an upload **consumes** what it returns |
|        | 0x02     | Log Pending       | UINT32 | R      | bytes currently buffered; reading it counts as keepalive |
|        | 0x03     | Log Level         | UINT8  | RW     | current recording level, 0 = off, 1..7 = ERROR, WARN, INFO, CONFIG, DEBUG, VERBOSE, VERY_VERBOSE; a write sets it (0: back to Log Default Level) and counts as keepalive |
|        | 0x04     | Log Dropped       | UINT32 | R      | lines evicted or dropped because the buffer was full, since boot |
|        | 0x05     | Log Default Level | UINT8  | R      | `remote_logs: level:`, the level the node records at from boot and returns to (0 = NONE) |
|        | 0x06     | Log Timeout       | UINT32 | R      | `remote_logs: timeout:` in ms, 0 = never |
|        | 0x07     | Log Block Size    | UINT8  | R      | SDO block size to request for Log Data block uploads, `remote_logs: block_size:` |

- Log Level: writing it never clears the buffer. The node records at Log Default Level from boot whether a host
  reads or not.
- Keepalive: a Log Pending read, a Log Data upload or a Log Level write. Without one for Log Timeout ms the node sets
  Log Level back to Log Default Level and gives up an upload in progress (its unread bytes stay for the next one).
- Log Data: the size in the upload response is a snapshot of Log Pending at the start of the upload, exactly that
  many bytes are sent and consumed; lines logged during the transfer stay for the next one. Uploading while the
  buffer is empty aborts (size 0), so read Log Pending first. An aborted or timed-out upload loses the bytes already
  sent. Block uploads must request Log Block Size: the node sends a block back to back (it must fit its TX queue) and caps
  larger requests at `sdo_block_transfer_size` silently.
- Overflow: the oldest whole lines are evicted to make room (never blocks); the next upload starts with
  `[W][canopen.logs]: <N> messages dropped` (also counted in Log Pending). An upload's snapshot is never evicted:
  during an upload the lines behind it are, and a line that doesn't fit beside the snapshot is dropped (with the
  lines behind the snapshot, so the gap is always at the start of the next upload).

## Remote state slots

Remote states a node reads (`platform: canopen_entities` entities, `platform: canopen` on the old component, toggle actions, see
[Linking nodes](docs/linking-nodes.md)) are received by RPDO into local objects outside the entity area, so
can2mqtt doesn't see them:

| Index      | SubIndex | Object Name         | Type                     | Access | Description |
|------------|----------|---------------------|--------------------------|:------:|-|
| 0x4000 + n | 0x01     | Remote state slot n | UINT8 / UINT16 / UINT32  | RW     | raw value of the remote state, as in the remote node's TPDO |

Slots are numbered at build time (sorted by remote node, entity and state); the build logs them.

## TPDO request

Sends TPDOs on request, so a node that starts doesn't have to wait for the next state change of the remote nodes it
listens to.

| Index  | SubIndex | Object Name  | Type  | Access | Description |
|--------|----------|--------------|-------|:------:|-|
| 0x3001 | 0x01     | TPDO request | UINT8 | W      | bit n: send TPDO n now; TPDOs without mapped objects send nothing |

A node writes it through the [OD writer](#od-writer) on every remote node it has RPDOs from, with the bits of those
TPDOs, one frame per remote node: 50..500 ms after becoming OPERATIONAL (the delay depends on its node id, so nodes
that boot together don't ask at once), and again when it sees a boot-up message (`0x700 + id`, data `0x00`) from one of
them. Nodes on the old component or with `od_writer: false` aren't asked. Older firmware without the object logs a
warning and sends nothing.

## OD writer

When `od_writer` is enabled (default), a node accepts remote OD writes on COB-IDs `0x500..0x57F` whose byte 0 addresses it. Every node listens on the whole range, which also holds the TPDO 7 COB-IDs, so TPDO 7 is reserved on every node using it. Writes go through the OD like an SDO download (handlers run), without a reply. Two formats are accepted, told apart by bit 7 of byte 0.

The sender (`send_od_write()`, the `canopen_entities.*` actions) uses the old format by default, on `0x500 + target_node_id`:

| Byte  | Content |
|-------|---------|
| 0     | target node_id |
| 1     | OD subindex |
| 2..3  | OD index (little endian) |
| 4..7  | value (little endian), 1..4 bytes, DLC 5..8 |

A successful write to an entity's command object also sends the matching state in its TPDO, even if nothing changed, so a sender with a stale copy of the state corrects it.

DAM-MPDO (CiA 301, destination address mode), sent with `od_writer_mpdo: true`, on the sender's own TPDO 7 COB-ID, `0x500 + sender_node_id` (that TPDO is reserved on the sender, and frames go out only while it is OPERATIONAL). Targets whose YAML is in the old component's format still get the old format, because they ignore this one:

| Byte  | Content |
|-------|---------|
| 0     | `0x80` + target node_id |
| 1..2  | OD index (little endian) |
| 3     | OD subindex |
| 4..7  | value (little endian), padded to 4 bytes, DLC always 8 |

A DAM-MPDO is processed only in NMT state OPERATIONAL. Unlike CiA 301, address 0 (all nodes) is ignored, because the same index is a different entity on each node, and a write to a missing object only logs a warning, without EMCY `0x8230`. The old format isn't affected by the NMT state.
