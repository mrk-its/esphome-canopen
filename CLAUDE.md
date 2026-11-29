# esphome-canopen

ESPHome external component `canopen_entities` (`components/canopen_entities`), exposing ESPHome entities over
CANopen, plus CAN OTA and remote logs. It sits on ESPHome's `canopen` hub (generic CiA 301 on CANopenNode, upstream
in ESPHome `dev` since PR 7, 2026-11-29, first release 2026.12.0; developed further in `../esphome`, branch
`canopen-full`). This repo no longer ships a copy of the hub (dropped 2026-11-29): on the esphomeplatformzephyr fork,
which has no hub yet, the configs take it from ESPHome dev (`external_components: source: github://esphome/esphome@dev,
components: [canopen]`, see "Platform notes"). The host side is
[can2mqtt](https://github.com/mrk-its/can2mqtt) (MQTT/Home Assistant bridge, also the OTA uploader).
OD layout for entities: see OBJECT_DICTIONARY.md.
The old component (on canopen-stack) is only on `main` (there as `components/canopen`; replaced on branch
`canopen_entities`, 2026-11-01); nodes still running it interoperate (same OD, `remote.py` reads their YAML).
User docs: README.md is the overview / quick start only; the option reference lives in `docs/configuration.md`,
`docs/linking-nodes.md`, `docs/ota.md`, `docs/remote-logs.md`, old -> new in `docs/migration.md`. Document new options
there. The hub's own options are documented in esphome-docs (`../esphome-docs`, branch `canopen-full`); the user
docs link its `canopen.mdx` on GitHub (esphome/esphome.io, `next`). Users load `canopen_entities` (and `canopen_buttons`)
from this repo; `canopen` is ESPHome's own, or from ESPHome dev on older releases / the fork.
Port to CANopenNode (replacing canopen-stack), in progress: plan and handoff state in `docs/canopennode.md`,
current step in `docs/device_api_canopennode.md` (step 1: `docs/minimal_canopennode.md`, done; step 3:
`docs/sdo_server_canopennode.md`). Upstream PRs 1-3 as built and tested: `docs/upstream_prs_1-3.md`. Hub PRs 7+
(generic CiA 301 for `canopen_entities`) are developed on branch `canopen-next` in `../esphome`
("Hub for the entity mapper" in `docs/canopennode.md`; PRs 7-12 (SDO server, OD API, own PDOs, store/restore,
loopback between local nodes, SDO block transfer) done).
Upstream PRs are being re-split (the old `canopen-1..4` branches are deleted, `docs/upstream_prs_1-3.md` is superseded): the hub
refactored by feature on branch `canopen-full` in `../esphome`, the file -> PR map, line counts and cutting
steps in `docs/canopennode.md`, "Upstream PRs" -> "SDO client only first" (the current split; "New split" holds the
refactor and the cutting steps); per-PR line counts with `scripts/pr_split_lines.py`.
Current split (2026-11-05, "SDO client only first", 8 PRs): PR 1 = the hub without `node_id` (the SDO client,
`sdo_read` / `sdo_write`), PR 2 raw frames + heartbeat / EMCY triggers, PR 3 the node core (`USE_CANOPEN_NODE`) +
loopback. PR 1 (esphome/esphome#22410, cut on `canopen-pr1-sdo-client`) is **merged upstream** (2026-11-24,
squash `206bb68485`); its docs PR esphome/esphome.io#8059 is merged too (2026-11-25, squash `d3f9241e3` on `next`). `canopen-full` in `../esphome` is rebuilt
on `upstream/dev` (`db3a477845`, PR 7's squash) as one commit "PR 8 (OTA) and CANopenNode 4.1.0-esphome.3 on top of PR 7
(to be split)" (`d9fdfe9e41`, 2026-11-29; `git diff upstream/dev canopen-full` = PR 8 + the 4.1.0-esphome.3 switch); the
history before is `canopen-full-backup7` (older: `-backup6` ... `-backup2`), both pushed. PR 2 (esphome/esphome#23266, cut on
`canopen-pr2-frames`) is **merged upstream** (2026-11-25, squash `29f8ea8e39`, identical to the cut head
`79dc2e5ede`); its docs PR esphome/esphome.io#8243 is merged too (2026-11-25, squash `67bb87134` on `next`, with a
paragraph by bdraco on the frame listener's callback and `context`). PR 3 (the node core + loopback,
esphome/esphome#23299, cut on `canopen-pr3-node`, head `9e7687e388`) is **merged upstream** (2026-11-26, squash
`e187cf0e5d`, same canopen tree as the cut head); its docs PR
esphome/esphome.io#8254 is merged too (2026-11-27, squash `b8edc4861` on `next`) (esphome-docs branch `canopen-pr3-node`, rebased on `next`; the pre-rebase branch is
`backup/canopen-pr3-node-pre-rebase`; the fork PR mrk-its/esphome-docs#1 is closed) (`docs/canopennode.md`,
"PR 3 as cut"). PR 4 (node monitoring + NMT master, plus the local frame queue and the heartbeat consumer only when
used) is **merged upstream** (2026-11-27, squash `738ccefc1c`, same canopen tree as the cut head): esphome/esphome#23327 (2026-11-26, `canopen-pr4-monitor-nmt`, rebased on `dev`
`6f7cd90870`, pushed to mrk-its; Copilot / esphbot review fixes on top, then bdraco's 5 commits (slot-list heartbeat clients, fixed reset grace; ported to `canopen-full`), head `17adee303b`, all review threads
(5 Copilot rounds) fixed or answered and resolved, esphbot approved, bdraco's hardware test passed with caveats (all
answered: 2 fixed, 1 documented, 1 kept, the queue compiled only with two or more nodes on a canbus); no builds / clang-tidy locally since the fixes); its docs PR esphome/esphome.io#8285 is **merged** too (2026-11-29, squash `c447afa51` on `next`; esphome-docs `canopen-pr4-monitor-nmt`
`29cf55e68`, rebased on `next` `b8edc4861`; opened 2026-11-27, linked in #23327's description; Copilot's 5 comments fixed)
(`docs/canopennode.md`, "PR 4 as cut", with the open steps). PR 5 (OD handler API + profile API, esphome/esphome#23440, cut on `canopen-pr5-od-profile`, head `29efc8a475` with
bdraco's commits) is **merged upstream** (2026-11-28, squash `6af9264c3e`, same canopen tree as the cut head); its
developer docs esphome/developers.esphome.io#382 (the hub's API page) are merged
(`docs/canopennode.md`, "PR 5 as cut"). PR 6 (own PDOs + store / restore, esphome/esphome#23460, cut on `canopen-pr6-pdo-storage`, head `1050d3680f` with
bdraco's 13 commits) is **merged upstream** (2026-11-29, squash `801d7d2dc3`, same canopen tree as the cut head); its
developer docs (the "PDOs" section of esphome/developers.esphome.io#382) are merged too ("PR 6 as cut"). PR 7 (SDO server block transfer, `sdo_block_size`, esphome/esphome#23502, cut on `canopen-pr7-sdo-block`,
head `72837b2239` with bdraco's commits) is **merged upstream** (2026-11-29, squash `db3a477845`, same canopen tree as the cut head);
its user docs esphome/esphome.io#8304 are merged too, the developer docs esphome/developers.esphome.io#387 still open ("PR 7 as cut").
The MCP2515 TX order fix esphome/esphome#23513 (bdraco's TXB2-down rework) is merged too. CANopenNode 4.1.0-esphome.3
(esphome-libs/CANopenNode#3: SDO buffer from the block size) is released and pinned on `canopen-full` (since `0b8c200851`), not upstream yet. The cut's history and test
results: `docs/canopennode.md`, "PR 1 as cut". Fixes go to `canopen-full` first, then into the open PR's cut. Before work in `../esphome` or `../esphome-docs`, read their AGENTS.md / CLAUDE.md
(conventions, `node script/lint.mjs` for the docs).
OTA on CiA 302-3 program download objects (`0x1F50`/`0x1F51`/`0x1F56`/`0x1F57`): `docs/canopen_ota.md`. Developed in
the hub on `canopen-full` (`ota: - platform: canopen`, PR 8 of the current split, `canopen_ota.md` "Upstream" calls it
PR 7, not upstream yet); since 2026-11-29 the same code is `canopen_entities`' own OTA platform
(`components/canopen_entities/ota/`, replacing the old `0x3000` OTA and miniz), until PR 8 is in ESPHome. can2mqtt
`dev` (0.2.13-b7 in the house) picks `0x3000` or 302-3 per node. The house's ESP32 nodes used the hub's version since
2026-11-22.

## Workflow
- Always do new features and fixes on a `feature/<short-name>` branch (created from the current branch,
  usually `dev`), never directly on `dev` or `main`.
- Exception: the CANopenNode port (`canopen_entities`) lives on branch `canopen_entities` (no
  `feature/` prefix, renamed from `feature/entity-mapper` 2026-11-01); its steps go straight onto it. The user docs
  load the component from `@canopen_entities` until it's merged.

## Layout
`components/canopen_entities/`:
- `__init__.py`: config schema and codegen, on top of the hub (`canopen_id`; hub hooks `canopen.request_pdos()`,
  `request_od()`, `enable_sdo_block()`, `register_node()`...). Entity metadata / states / commands at
  `0x2000 + 16 * N`, the ESPHome identity can2mqtt checks, the OD writer. OD generated in Python: `layout.od_records()`
  is every record `canopen_entities` adds (which subs, symbolic data refs, handlers); `add_od_records()` passes them
  to `od.add_od_record()`. New OD entries go into `od_records()` (C++ only adds a `*_ptr()` accessor), not into
  `setup()`. Which metadata strings exist is decided from the entity's config (`entity_meta_strings()`).
- `od.py`: the hub API of `docs/spec/hub_od_record.md` until the hub has it (then a re-export, then gone):
  `add_od_var` / `add_od_string` / `add_od_array` / `add_od_record`, `OdSub`, `OD_*`. Each call validates, records the
  index per hub (duplicates and the hub's fixed node entries fail at codegen), declares it with `request_od()` and
  emits the add right away; that runs after the hub's `set_table()` (a placeholder right after the hub's
  constructor), so before the hub's `setup()` without any setup priority. Used by the entities and remote logs
  (`0x3100`); the OTA platform still uses the old path (C++ adds, Python declares), kept in step with the hub's `ota/`.
  Tested through `test/external/canopen_od_probe` (`test_od_helper*`).
- `layout.py`: entity states and TPDO layout computed from YAML (single source of truth; C++ gets caps from
  codegen and checks the layout hash at boot, OD `0x3002:1`). ESPHome-free, tested by `test/test_layout.py`.
- `remote.py`: `remote_nodes` - loads another node's YAML (packages/substitutions/extend passes only, no
  validation; both formats: `canopen_entities:` and the old component's `canopen: entities:`) to resolve
  `rpdo: {node, entity}`, `platform: canopen_entities` entities and the `canopen_entities.<domain>.<action>` actions.
  Raw YAML values may be strings after substitution: coerce (`_normalize_node_config`, `layout.flag`).
  The passes run in a child process, `remote_loader.py` (`sys.executable -P`, the parent's `sys.path` as
  `PYTHONPATH`, JSON on stdout): in-process they leak into the local run's ESPHome globals (secret sets, packages'
  remote sources for `store_yaml`, merge warnings). Keep the loader self-contained (no package imports).
- Remote state slots: remote states read by `platform: canopen_entities` entities (`binary_sensor.py`, `sensor.py`,
  `text_sensor.py`, C++ in `remote_entities.*`) and toggle actions are collected from the full validated config
  (`remote_state_slots()`, entries marked with `CONF_REMOTE_STATE`), OD `0x4000+n:1`, filled by RPDO.
  Typed actions `canopen_entities.<domain>.<action>` (`_remote_action()`; `canopen.<domain>.<action>` on the old
  component and until 2026-11-01) -> `RemoteCommandAction` writes.
- `canopen_entities.cpp/.h`: `CANopenEntities` (the component), `MappedEntity` (one entity, the `OdObject` handler of
  its three records), remote state slots, the OD writer.
- `RemoteTarget` (Python in `__init__.py`, C++ in `canopen_entities.h`): the interface for components on top of
  canopen_entities that control remote entities (the actions, `canopen_buttons`): resolve / check a remote entity
  (`require_domain()`, `require_od_writer()`, `cmd()`), request remote state slots (`state_marker()`, slot number via
  `remote_state_slot()`), send commands (`send_command_()`) and read slots (`remote_state_()`). Keep it stable.
- `log_buffer.*` / `remote_logs.*`: remote logs, see "Remote logs".
- `ota/`: the `ota: - platform: canopen_entities` component, see "CAN OTA flow". `program_download.*` and
  `canopen_ota.h` are the hub's `ota/` of `canopen-full` in the `canopen_entities` namespace (log tag
  `canopen_entities.ota`): keep them in step with it (its unit test `tests/components/canopen/ota/` in `../esphome`
  covers the state machine) until PR 8 is upstream, then drop this platform for the hub's.
`components/canopen_buttons/`: wall buttons on top of canopen_entities' `RemoteTarget`; `lights:` = `LightButton`
(`light_button.*`): short press toggles, hold ramps the brightness (was `canopen_entities: light_buttons:` until
2026-11-21, that key now fails with a pointer); `covers:` = `CoverButton` (`cover_button.*`): open / close buttons,
the cover moves while held, last press wins, the stop goes out twice. New button kinds go here, not into
canopen_entities.
The hub (`canopen`) is ESPHome's (`../esphome`, branch `canopen-full` for work not upstream yet: OTA, the
CANopenNode 4.1.0-esphome.3 pin, esphome/esphome#23523). CANopenNode is pinned there (`CANOPENNODE_VERSION` in its
`__init__.py` and the CANopenNode line of `platformio.ini`, a release of esphome-libs/CANopenNode). Upstream `dev` pins
4.1.0-esphome.2: a fixed 900-byte SDO server buffer, so no cap on the remote logs upload block size there.

## CAN OTA flow
- CiA 302-3 program download, one program (`ota/program_download.h` has the object table): `0x1F50:1` program data
  (domain, SDO block download), `0x1F51:1` control (0 stop, 1 start, 3 clear), `0x1F56:1` CRC-32 of the received image,
  `0x1F57:1` flash status (bit 0 in progress, bits 1-7 the CiA error, bits 16-23 `OTAResponseTypes`).
- can2mqtt `program_download.py`: stop, clear, the image, check `0x1F57` and `0x1F56` against the file's CRC-32, start.
  The node gets no size and no MD5 (`backend->begin(0)`; every backend takes 0 as "unknown"), so the image check is the
  host's; uncompressed. can2mqtt keeps the `0x3000` path (`firmware_upload()`, MD5, zlib) for nodes on older firmware
  and the old component, chosen per node at registration (`0x1F51` present or not).
- `ProgramDownload` (`OdObject` on `0x1F50` / `0x1F51`): clear -> `backend_begin()`, every chunk -> `backend_write()`
  and the CRC, the last one (a domain's stream size is 0 until the last chunk: CANopenNode doesn't pass the client's
  indicated size) -> `PHASE_DOWNLOADED`. Start defers backend `end()` and the reboot to `loop()` (~1 s each) because
  on some platforms `backend->end()` reboots immediately and the SDO reply must go out first. A new transfer after a
  partial one needs stop + clear.
- The SDO block size the node announces is the hub's `sdo_block_size` (`DEFAULT_SDO_BLOCK_SIZE` 16 if unset). The node
  decides it, not can2mqtt (canopen-asyncio follows the server's blksize).
- Old `0x3000` OTA (until 2026-11-29, still on branch `main` / the old component): `:1` ctrl, `:2` size, `:3` MD5,
  `:4` image data, `:5` flags (bit 0 zlib); `OBJECT_DICTIONARY.md` "OTA".

## Remote logs
- Spec: `docs/can-logs-plan.md`. Host polls (Log Pending `0x3100:2`, then uploads Log Data `:1`), writes Log Level
  `:3` as level/keepalive. Flight recorder: the node records from boot at `remote_logs: level:` whether a host reads
  or not; a host's level returns to it on a `:3` write of 0 or after `timeout` without polls (the buffer is kept).
- `canopen_entities: remote_logs:` (the old component's options and OD). `log_buffer.*` is the ring buffer / level /
  keepalive logic without OD glue (host test `test/logs/log_buffer_test.cpp`), `remote_logs.*` the 0x3100 handler:
  the snapshot of `pending` is taken at the first read (`offset == 0`), reads copy at most the rest (CANopenNode asks
  for its free buffer space). Overflow evicts the oldest lines (never the snapshot of an upload in progress: the
  lines behind it, moved within the ring); the marker `[W][canopen.logs]: N messages dropped` is sent at the start of
  the next upload (`read()` prepends it, Log Pending counts it), so every gap must be at the front: see
  `cancel_upload_()` and the long-line case in `on_log()`. Tag filter uses `ESPHOME_strcmp_P` (tags in flash on ESP8266).
- No locking: log callbacks and SDO processing both run on the main loop. Nothing in `log_buffer.cpp` /
  `remote_logs.cpp` may log.
- Log upload block size: `remote_logs: block_size:` (default 3), advertised in `0x3100:7`, requested by can2mqtt (3 if
  `:7` is missing). Only a speed choice on the CANopenNode hub: its upload burst sends what the controller takes, a
  refused segment stays queued in CANopenNode and goes out with the next loop pass (canopen-stack lost it, hence the
  old "must fit the TX queue" rule). Exception: MCP2515 without esphome/esphome#23513 (3 frames in its TX buffers can
  reorder): 2. Capped by the hub's `sdo_block_size` since CANopenNode 4.1.0-esphome.3: the SDO buffer is one block
  (`sdo_block_size` * 7 + 2), and a larger upload block request gets "invalid block size" (no check in
  `canopen_entities` yet).
- Download block size (`sdo_block_size`): must fit the RX side; on an MCP2515 2 (two RX buffers, polled from the main
  loop, no interrupt pin).

## Platform notes
- Upstream ESPHome compatibility: the component must load on upstream ESPHome (ESP32/ESP8266 users) as well
  as the esphomeplatformzephyr fork. Fork-only APIs (e.g. `SWAP_METHOD_SCHEMA`,
  `esphome.components.zephyr.mcuboot`) are imported in `try/except ImportError` or lazily; use
  `getattr(CORE, "is_zephyr", False)` / `is_stm32`.
- The hub targets ESPHome `dev`, which the esphomeplatformzephyr fork lags behind (no `canopen` at all yet). Fork
  builds take the hub from ESPHome dev as an external component (only that directory; core, codegen, `canbus` etc.
  stay the fork's), so the fork's working tree in `../esphomeplatformzephyr` carries two uncommitted additions the hub
  needs (2026-11-25, until `dev` is merged into the fork): `CONF_HARDWARE_VERSION` in `esphome/components/const/__init__.py` (#23300) and
  `bool rx_capped() const { return false; }` in `esphome/components/canbus/canbus.h` (PR 1's `canbus` API). The zrodlana
  venv is an editable install of that tree. Keep them when switching branches there.
- `platform: zephyr` (esphomeplatformzephyr fork):
  - OTA needs `zephyr: advanced: bootloader: mcuboot` and a slot0/slot1 partition layout. The backend
    (`ota_backend_zephyr.cpp`) writes slot1, checks MD5 if one was set (the 302-3 OTA sets none),
    `boot_request_upgrade(BOOT_UPGRADE_TEST)`;
    `safe_mode` confirms the image after 60 s of uptime, otherwise MCUboot rolls back.
  - The OTA payload must be `.esphome/build/<node>/.west_build/zephyr/zephyr/zephyr.signed.bin`
    (starts with MCUboot magic `3d b8 f3 96`). `ota/program_download.cpp` rejects other images on the first chunk
    (`USE_OTA_MCUBOOT`).
  - `swap_method:` on the `canopen_entities` OTA platform is passed to `apply_swap_method()`.
  - The hub's `-DCO_CONFIG_*` flags only reach CANopenNode with esphomeplatformzephyr PR #196 (project build flags
    for converted libraries). Without it the library uses the port header's defaults while the app uses the
    configured values: mismatched struct layouts. Check with `compile_commands.json` that CANopenNode's sources and
    the hub get the same flags.
  - `zephyr_can` RX queue defaults to 8 frames: set `rx_buffer_size` (max 64) to at least the SDO block size.
  - `zephyr_can` software TX queue (`tx_buffer_size`, default 16; esphomeplatformzephyr branch
    `feature/zephyr-can-tx-queue`): without it only the 3 TX mailboxes hold outgoing frames (on the CANopenNode hub
    a refused frame waits in CANopenNode, so it only limits how much goes out per loop pass).

## Testing
- `pytest test/`: Python tests, plus `test/test_logs.py`, which builds `test/logs/log_buffer_test.cpp` against
  `components/canopen_entities/log_buffer.cpp` with stub headers (`test/logs/stubs/`) and runs it (ASan/UBSan if
  available). `test/test_canopen_entities.py` runs codegen / validation through the upstream venv with its own hub
  (`$ESPHOME_UPSTREAM_VENV`, `$ESPHOME_CANOPEN_HUB` for another hub, a components directory; skipped without the venv
  or a full hub in it: update `../esphome`). `test/remote_node.yaml`
  is a node in the old component's format, the fixture of `test_mapper_remote.py`. pytest is in the
  esphomeplatformzephyr venv and the upstream venv.
- The hub's own tests are in `../esphome`: `script/cpp_unit_test.py canopen`,
  `script/test_build_components.py -c canopen -t <target>` (see `docs/canopennode.md`), with the upstream venv; for a
  worktree, set `PYTHONPATH` to it (the venv's install points at the `../esphome` checkout).
- Upstream ESPHome venv: `../esphome/venv` (made by `script/setup` there): an editable install of the `../esphome`
  checkout, so it is upstream `dev` while that checkout is on `dev` (tracks `upstream/dev`; update with
  `git -C ../esphome pull`). Use it, not the esphomeplatformzephyr
  venv, to check upstream compatibility (the fork may carry APIs upstream doesn't have). Upstream PRs target `dev`,
  so the hub may use APIs newer than the last release (e.g. `canbus::send_data(..., data, len)`, in `dev` but not in
  2026.9.x).
- Build checks: `test/esp8266_mapper.yaml` (upstream venv, d1_mini + mcp2515), `test/stm32l4_canopen.yaml`,
  `test/stm32l4_biuro_switch.yaml`, `test/stm32l4_loopback.yaml` (fork venv, nucleo_l476rg, the hub from
  `github://esphome/esphome@dev`; for uncommitted hub changes point that entry at `../../esphome/esphome/components`).
- Config validation without building: `esphome config <yaml>`, against both upstream ESPHome (the venv above) and
  the esphomeplatformzephyr venv, when touching Python schema code.
- CI (`.github/workflows/test.yml`): pytest only (codegen tests skipped). No build job yet; it would need ESPHome
  `dev` (or 2026.12.0).

## Debugging CAN OTA
- Serial log 115200: `Received N kB (P%)` every KB; measure speed from its timestamps.
- At DEBUG, `canbus` logs every received frame. Over a 115200 UART that is slower than the frames arrive
  during block transfer (queue overflows). Set `logger: logs: canbus: INFO` (also `script`) on nodes doing OTA.
- A perfectly regular, very slow rate (e.g. 16.6 s/KB) independent of block size means frames are lost
  in every block and each loss costs a 2 s SDO timeout + retransmit (seen with block size 32/63 via the
  esp_usb_serial bridge, where only ~16 frames per burst got through). Block size 16 gave ~1.5 KB/s.
  can2mqtt logs `Will start retransmission` only at DEBUG, and reports HA progress only for fully acked blocks.
- `zephyr_can` `rx errors` bursts point at the physical bus (stub length, termination), not the node.
