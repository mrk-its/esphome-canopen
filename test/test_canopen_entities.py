"""Tests for components/canopen_entities (run: pytest test/).

Codegen and validation go through the ESPHome CLI of the upstream venv (`esphome compile --only-generate`,
`esphome config`), with the venv's own canopen hub (ESPHome dev), or another hub as a local external component
($ESPHOME_CANOPEN_HUB: a components directory with canopen/). Venv: $ESPHOME_UPSTREAM_VENV (default
../esphome/venv); the tests are skipped without it or without a full hub in it.
"""

import importlib.util
import json
import os
from pathlib import Path
import re
import shutil
import subprocess

import pytest
import yaml

REPO = Path(__file__).parent.parent
MAPPER = REPO / "components" / "canopen_entities"
VENV = Path(os.environ.get("ESPHOME_UPSTREAM_VENV", REPO.parent / "esphome" / "venv"))
# another hub (a components directory), or None: the venv's own
HUB = Path(os.environ["ESPHOME_CANOPEN_HUB"]) if os.environ.get("ESPHOME_CANOPEN_HUB") else None
ESPHOME = VENV / "bin" / "esphome"


def _venv_hub() -> Path | None:
    """The venv's esphome/components/canopen, if it has the full hub (request_pdos is from PR 6)."""
    python = VENV / "bin" / "python"
    if not python.is_file():
        return None
    code = "import esphome.components.canopen as c; print(c.__file__ if hasattr(c, 'request_pdos') else '')"
    result = subprocess.run([str(python), "-c", code], capture_output=True, text=True, check=False)
    path = result.stdout.strip()
    return Path(path).parent if result.returncode == 0 and path else None


HUB_DIR = HUB / "canopen" if HUB else _venv_hub()

_spec = importlib.util.spec_from_file_location("mapper_layout", MAPPER / "layout.py")
layout = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(layout)

needs_esphome = pytest.mark.skipif(
    not ESPHOME.is_file() or HUB_DIR is None or not (HUB_DIR / "__init__.py").is_file(),
    reason=f"needs {ESPHOME} with the full canopen hub (or $ESPHOME_CANOPEN_HUB)",
)

NODE_ID = 0x7D

HUB_SOURCE = f"""
  - source: {{type: local, path: {HUB}}}
    components: [canopen]""" if HUB else ""

BASE = f"""
external_components:{HUB_SOURCE}
  - source: {{type: local, path: {REPO / "components"}}}
    components: [canopen_entities, canopen_buttons]
esphome:
  name: mapper-test
esp8266:
  board: d1_mini
spi: {{clk_pin: GPIO14, mosi_pin: GPIO13, miso_pin: GPIO12}}
canbus:
  - {{platform: mcp2515, id: can_bus, cs_pin: GPIO15, can_id: 0, bit_rate: 125kbps}}
canopen:
  id: can_hub
  canbus_id: can_bus
  node_id: {NODE_ID}
output:
  - {{platform: template, id: out_float, type: float, write_action: []}}
sensor:
  - {{platform: template, id: temp, name: Temperature, unit_of_measurement: "°C", device_class: temperature}}
  - {{platform: template, id: level, name: Level}}
binary_sensor:
  - {{platform: template, id: door, name: Door, device_class: door}}
switch:
  - {{platform: template, id: relay, name: Relay, optimistic: true}}
number:
  - {{platform: template, id: setpoint, name: Setpoint, optimistic: true, min_value: 0, max_value: 100, step: 1}}
light:
  - {{platform: monochromatic, id: lamp, name: Lamp, output: out_float}}
cover:
  - {{platform: template, id: blind, name: Blind, optimistic: true, has_position: true}}
alarm_control_panel:
  - {{platform: template, id: home_alarm, name: Alarm}}
text_sensor:
  - {{platform: template, id: txt, name: Text}}
"""

# one entity of every domain, out of index order (codegen sorts)
ENTITIES = [
    {"id": "home_alarm", "index": 8, "tpdo": 5},
    {"id": "temp", "index": 1, "tpdo": 0},
    {"id": "level", "index": 2, "size": 1, "min_value": 0, "max_value": 100, "tpdo": 0},
    {"id": "door", "index": 3, "tpdo": 1},
    {"id": "relay", "index": 4, "tpdo": 1},
    {"id": "setpoint", "index": 5, "size": 2, "tpdo": {"number": 1}},
    {"id": "lamp", "index": 6, "tpdo": 2},
    {"id": "blind", "index": 7, "tpdo": 2},
]


def write_config(tmp_path: Path, entities: list, extra: dict | None = None, **options) -> Path:
    """BASE with the mapper (entities, options) and `extra` merged in (lists are extended)."""
    config = yaml.safe_load(BASE)
    config["canopen_entities"] = {"canopen_id": "can_hub", "entities": entities, **options}
    for key, value in (extra or {}).items():
        if isinstance(value, list):
            config[key] = config.get(key, []) + value
        else:
            config[key] = value
    path = tmp_path / "node.yaml"
    # JSON is YAML (flow style)
    path.write_text(json.dumps(config, indent=1), encoding="utf-8")
    return path


def run_esphome(tmp_path: Path, *args: str) -> subprocess.CompletedProcess:
    return subprocess.run(
        [str(ESPHOME), *args, "node.yaml"], cwd=tmp_path, capture_output=True, text=True, timeout=300, check=False
    )


def generate(tmp_path: Path, entities: list, extra: dict | None = None, **options) -> tuple[str, str]:
    """(main.cpp, defines.h) of the config."""
    write_config(tmp_path, entities, extra, **options)
    result = run_esphome(tmp_path, "compile", "--only-generate")
    assert result.returncode == 0, result.stdout + result.stderr
    src = tmp_path / ".esphome" / "build" / "mapper-test" / "src"
    return (src / "main.cpp").read_text(encoding="utf-8"), (src / "esphome" / "core" / "defines.h").read_text(
        encoding="utf-8"
    )


def config_error(tmp_path: Path, entities: list, extra: dict | None = None, **options) -> str:
    """The output of `esphome config` for an invalid config."""
    write_config(tmp_path, entities, extra, **options)
    result = run_esphome(tmp_path, "config")
    assert result.returncode != 0, "config unexpectedly valid"
    return result.stdout + result.stderr


@needs_esphome
def test_codegen(tmp_path):
    main_cpp, defines = generate(tmp_path, ENTITIES)
    hub = "can_hub->"
    mapper = re.search(r"(\w+)->set_layout_hash\(", main_cpp).group(1) + "->"

    # the ESPHome identity and version string can2mqtt checks; set after the hub's own defaults
    identity = f"{hub}set_identity(2778335477UL, 1809818073, 1, 0);"  # 0xA59A08F5, 0x6BDFA1D9, revision 1
    assert identity in main_cpp
    assert main_cpp.index(f"{hub}set_identity(0x00, 0x00, 0x00, 0x00);") < main_cpp.index(identity)
    assert re.search(
        rf'const char \*const version_str_{NODE_ID} = "node_id: 7d, ver: " ESPHOME_VERSION "\.\d{{8}}\.\d{{6}}";',
        main_cpp,
    )
    assert f"{hub}set_software_version(version_str_{NODE_ID} + 18);" in main_cpp

    # all 8 TPDOs, unused ones without mappings (disabled); states in subindex order, TPDO by TPDO
    mapping = [
        [(0x2011, 1, 32), (0x2021, 1, 8)],
        [(0x2031, 1, 8), (0x2041, 1, 8), (0x2051, 1, 16)],
        [(0x2061, 1, 8), (0x2061, 2, 8), (0x2071, 1, 8), (0x2071, 2, 8)],
        [],
        [],
        [(0x2081, 1, 8)],
        [],
        [],
    ]
    for tpdo, entries in enumerate(mapping):
        items = ", ".join(f"{{0x{index:04X}, {sub}, {bits}}}" for index, sub, bits in entries)
        cob_id = layout.tpdo_cob_id(tpdo, NODE_ID)
        assert f"{hub}configure_tpdo({tpdo}, {cob_id}, {{{items}}});" in main_cpp
    words = [[layout.co_link(index, sub, bits) for index, sub, bits in entries] for entries in mapping]
    assert f"{mapper}set_layout_hash({layout.layout_hash(words)});" in main_cpp

    # entities in index order, with the sizes, scales and caps
    calls = [
        "add_sensor(temp, 1, 4, 0.0f, 65534.0f)",
        "add_sensor(level, 2, 1, 0.0f, 100.0f)",
        "add_binary_sensor(door, 3)",
        "add_switch(relay, 4)",
        "add_number(setpoint, 5, 2, 0.0f, 65534.0f)",
        f"add_light(lamp, 6, {layout.LIGHT_CAP_BRIGHTNESS})",
        f"add_cover(blind, 7, {layout.COVER_CAP_POSITION})",
        "add_alarm(home_alarm, 8)",
    ]
    positions = [main_cpp.index(f"{mapper}{call};") for call in calls]
    assert positions == sorted(positions)
    # the entity StaticVector
    assert "#define CANOPEN_ENTITIES_ENTITIES 8" in defines
    # the hub's node id, the OD writer on by default
    assert f"{mapper}set_node_id({NODE_ID});" in main_cpp
    assert f"{mapper}enable_od_writer();" in main_cpp


@needs_esphome
def test_codegen_od_and_pdo_tables(tmp_path):
    """The hub's OD and PDO table, sized at codegen from request_od() / request_pdos()."""
    main_cpp, _ = generate(tmp_path, ENTITIES)
    # 8 TPDOs (can2mqtt reads all of them), no RPDOs
    assert re.search(r"can_hub->set_pdo_table\(\w+, 0, 8\);", main_cpp)
    # our OD entries: layout.od_records() through od.add_od_record(), which also sizes the OD from them
    var = re.search(r"(\w+)->set_layout_hash\(", main_cpp).group(1)
    records = dict(re.findall(r"can_hub->get_od\(\)\.add_record\(0x(\w+), \{(.*)\}\);", main_cpp))
    subs = {index: re.findall(r"\{(\d+), canopen::", record) for index, record in records.items()}
    # metadata: temp (sensor) name, device class, unit; level (1 byte sensor) min / max; setpoint (2 byte number)
    # min / max and its limits; relay only the name
    assert subs["2010"] == ["0", "1", "2", "3"]
    assert subs["2020"] == ["0", "1", "7", "8"]
    assert subs["2050"] == ["0", "1", "7", "8", "9", "10", "11"]
    assert subs["2040"] == ["0", "1"]
    assert f"can_hub->get_od().set_object(0x2050, &{var}->entity(4));" in main_cpp
    assert f"{{1, canopen::OD_READ | canopen::OD_TPDO, {var}->entity(4).state_ptr(0), 2}}" in records["2051"]
    # entity records: temp 8, level 8, door 7, relay 6, setpoint 11, lamp 8, blind 8, alarm 6 = 62 subs; plus
    # 0x2001 (9), 0x3002 (2), 0x3001 (2)
    mapper = (len(records), sum(map(len, subs.values())), main_cpp.count("can_hub->get_od().set_object("))
    assert mapper == (3 * 8 + 3, 62 + 9 + 2 + 2, 3 * 8 + 1)
    # the hub's own: 6 vars, 0x1018 / 0x1200 (8 subs); per TPDO a mapping array and a record of 5 subs
    vars_, arrays, records, record_subs, handlers = 6, 8, 2 + 8 + mapper[0], 8 + 8 * 5 + mapper[1], mapper[2]
    assert f"static canopen::OdTable<{vars_}, {arrays}, {records}, {record_subs}, {handlers}> " in main_cpp


@needs_esphome
def test_codegen_od_writer_off(tmp_path):
    """Without the OD writer TPDO 7 is free for entities."""
    main_cpp, _ = generate(tmp_path, [{"id": "temp", "index": 1, "tpdo": 7}], od_writer=False)
    assert "enable_od_writer()" not in main_cpp
    cob_id = layout.tpdo_cob_id(7, NODE_ID)
    assert f"can_hub->configure_tpdo(7, {cob_id}, {{{{0x2011, 1, 32}}}});" in main_cpp


@needs_esphome
def test_codegen_no_entities(tmp_path):
    main_cpp, defines = generate(tmp_path, [])
    for tpdo in range(layout.TPDO_COUNT):
        assert f"can_hub->configure_tpdo({tpdo}, {layout.tpdo_cob_id(tpdo, NODE_ID)}, {{}});" in main_cpp
    assert "->add_" not in main_cpp.split("set_layout_hash")[1]
    assert "#define CANOPEN_ENTITIES_ENTITIES 1" in defines


@needs_esphome
@pytest.mark.parametrize(
    "entities, message",
    [
        pytest.param(
            [{"id": "temp", "index": 3}, {"id": "door", "index": 3}], "index 3 is used twice", id="duplicate-index"
        ),
        pytest.param([{"id": "txt", "index": 1}], "is not supported", id="unsupported-domain"),
        pytest.param([{"id": "nothing", "index": 1}], "Couldn't find ID 'nothing'", id="unknown-id"),
        pytest.param([{"id": "temp", "index": 0}], "value must be at least 1", id="index-0"),
        pytest.param(
            [
                {"id": "temp", "index": 1, "tpdo": 0},
                {"id": "setpoint", "index": 2, "tpdo": 0},
                {"id": "door", "index": 3, "tpdo": 0},
            ],
            "TPDO 0 exceeds 8 bytes",
            id="tpdo-overflow",
        ),
        pytest.param(
            [{"id": "temp", "index": 1, "caps": ["position"]}],
            "'caps' is not supported for sensor entities",
            id="caps-on-sensor",
        ),
        pytest.param(
            [{"id": "lamp", "index": 1, "caps": ["sparkle"]}], "Unknown light capability 'sparkle'", id="unknown-cap"
        ),
        pytest.param(
            [{"id": "temp", "index": 1, "size": 3}], "Unknown value '3', valid options are '1', '2', '4'", id="size-3"
        ),
        pytest.param(
            [{"id": "temp", "index": 1, "tpdo": {"number": 7}}],
            "TPDO 7 is reserved for the OD writer (od_writer: false frees it)",
            id="tpdo-7-od-writer",
        ),
        pytest.param([{"id": "temp", "index": 1, "tpdo": 8}], "value must be at most 7", id="tpdo-8"),
    ],
)
def test_invalid(tmp_path, entities, message):
    assert message in config_error(tmp_path, entities)


# ---- links to other nodes (remote_nodes) ----

REMOTE_NODES = {
    # old component (canopen: entities), node 0x36, OD writer on
    "dimmer": str(REPO / "test" / "remote_node.yaml"),
    # canopen hub + canopen_entities, node 0x38, OD writer off
    "dimmer2": str(REPO / "test" / "mapper" / "remote_node_mapper.yaml"),
}


def remote_entity(platform: str, entity_id: str, node: str, entity: str, state: str | None = None) -> dict:
    conf = {"platform": "canopen_entities", "id": entity_id, "node": node, "entity": entity}
    if state is not None:
        conf["state"] = state
    return {platform: [conf]}


def button(*actions: dict) -> dict:
    return {"button": [{"platform": "template", "id": "btn", "name": "Btn", "on_press": list(actions)}]}


@needs_esphome
def test_codegen_remote(tmp_path):
    extra = {
        **remote_entity("binary_sensor", "hall_on", "dimmer", "light_hall"),
        **remote_entity("sensor", "table_brightness", "dimmer", "light_table", "brightness"),
        **remote_entity("text_sensor", "cover_text", "dimmer", "cover_hall"),
        **button(
            {"canopen_entities.light.toggle": {"node": "dimmer", "entity": "light_hall"}},
            {"canopen_entities.light.turn_on": {"node": "dimmer", "entity": "light_table", "brightness": "50%"}},
            {"canopen_entities.number.set": {"node": "dimmer", "entity": "setpoint", "value": 20}},
        ),
    }
    entities = [{"id": "relay", "index": 4, "tpdo": 1, "rpdo": [{"node": "dimmer", "entity": "relay"}]}]
    main_cpp, defines = generate(tmp_path, entities, extra, remote_nodes=REMOTE_NODES)
    mapper = re.search(r"(\w+)->set_layout_hash\(", main_cpp).group(1)

    # slots sorted by (node, entity, state): cover_hall.state, light_hall.state, light_table.brightness
    assert "#define CANOPEN_ENTITIES_REMOTE_SLOTS 3" in defines
    for n in range(3):
        assert f"{mapper}->add_remote_state({n}, 1);" in main_cpp
    assert f"cover_text->attach({mapper}, 0, 3, 1, 0.0f, 0.0f);" in main_cpp  # kind 3: cover state
    assert f"hall_on->attach({mapper}, 1, 0, 1, 0.0f, 0.0f);" in main_cpp
    assert f"table_brightness->attach({mapper}, 2, 1, 1, 0.0f, 0.0f);" in main_cpp

    # one RPDO per remote TPDO, the TPDO's full length: TPDO 0 (hall 3 B + table 2 B), TPDO 3 (6 B)
    cob0, cob3 = layout.tpdo_cob_id(0, 0x36), layout.tpdo_cob_id(3, 0x36)
    # hall.state -> slot 1, hall brightness / color_temp + table.state as one dummy, table.brightness -> slot 2
    assert f"can_hub->configure_rpdo(0, {cob0}, {{{{0x4001, 1, 8}}, {{0x0005, 0, 24}}, {{0x4002, 1, 8}}}});" in main_cpp
    # cover_hall.state (offset 0) -> slot 0; relay.state (offset 5) into our relay's command 1 (0x2002 + 16 * 4)
    assert f"can_hub->configure_rpdo(1, {cob3}, {{{{0x4000, 1, 8}}, {{0x0005, 0, 32}}, {{0x2042, 1, 8}}}});" in main_cpp

    # actions: the target, the writes (cmd, size, encoding, min, max, value); the toggle reads slot 1
    assert main_cpp.count("->set_target(54, 1);") == 1  # light_hall
    assert "get_remote_state(1); return s ? 0.0f : 1.0f;" in main_cpp
    def write(cmd: int, size: int, encoding: int, min_value: str, max_value: str, value: str) -> bool:
        """add_write(); constant values are generated as lambdas"""
        args = f"{cmd}, {size}, {encoding}, {min_value}, {max_value}, "
        return re.search(rf"->add_write\({re.escape(args)}\[\]\(\) -> float \{{\s*return {re.escape(value)};", main_cpp)

    # turn_on: brightness (cmd 1, percentage), then state 1 (brightness alone doesn't switch a light on)
    assert "->set_target(54, 2);" in main_cpp
    assert write(1, 1, 1, "0.0f", "0.0f", "0.5f") and write(0, 1, 0, "0.0f", "0.0f", "1")
    # number.set on a scaled UINT8 (10..30)
    assert "->set_target(54, 7);" in main_cpp and write(0, 1, 3, "10", "30", "20.0f")


@needs_esphome
def test_codegen_od_writer_mpdo(tmp_path: Path) -> None:
    """Off by default; the old component's nodes are marked for the old format, whatever the flag says."""
    source = (REPO / "test" / "mapper" / "remote_node_mapper.yaml").read_text()
    new_node = tmp_path / "new_node.yaml"
    new_node.write_text(source.replace("od_writer: false", "od_writer: true"))
    nodes = {"old": REMOTE_NODES["dimmer"], "new": str(new_node)}
    extra = button(
        {"canopen_entities.switch.turn_on": {"node": "old", "entity": "relay"}},
        {"canopen_entities.switch.turn_on": {"node": "new", "entity": "pump"}},
    )
    main_cpp, _ = generate(tmp_path, [], extra, remote_nodes=nodes)
    assert "enable_od_writer_mpdo()" not in main_cpp
    assert main_cpp.count("->set_old_format();") == 1
    main_cpp, _ = generate(tmp_path, [], extra, remote_nodes=nodes, od_writer_mpdo=True)
    assert "enable_od_writer_mpdo()" in main_cpp
    assert main_cpp.count("->set_old_format();") == 1
    # ...after the old node's target, not the new one's
    assert re.search(r"->set_target\(54, 8\);\s*\w+->set_old_format\(\);", main_cpp)


@needs_esphome
def test_codegen_tpdo_requests(tmp_path: Path) -> None:
    """The TPDOs we listen to, per node that can answer: not the old component, not with the OD writer off."""
    source = (REPO / "test" / "mapper" / "remote_node_mapper.yaml").read_text()
    new_node = tmp_path / "new_node.yaml"
    new_node.write_text(source.replace("od_writer: false", "od_writer: true"))
    off_node = tmp_path / "off_node.yaml"
    off_node.write_text(source.replace('dimmer_node_id: "0x38"', 'dimmer_node_id: "0x39"'))
    nodes = {"old": REMOTE_NODES["dimmer"], "new": str(new_node)}
    extra = {
        **remote_entity("binary_sensor", "hall_on", "new", "light_hall"),
        **remote_entity("sensor", "mudroom", "new", "light_mudroom"),
        **button({"canopen_entities.light.toggle": {"node": "old", "entity": "light_hall"}}),
    }
    main_cpp, defines = generate(tmp_path, [], extra, remote_nodes=nodes)
    assert re.findall(r"->add_tpdo_request\((\d+), (\d+)\);", main_cpp) == [("56", "3")]
    assert "#define CANOPEN_ENTITIES_TPDO_REQUESTS 1" in defines
    assert "#define USE_CANOPEN_HEARTBEAT" in defines  # the hub's heartbeat callback, for remote boot-ups

    # only nodes that can't answer: nothing to ask, nothing compiled
    extra = {
        **remote_entity("binary_sensor", "hall_on", "off", "light_hall"),
        **button({"canopen_entities.light.toggle": {"node": "old", "entity": "light_hall"}}),
    }
    main_cpp, defines = generate(tmp_path, [], extra, remote_nodes={"old": REMOTE_NODES["dimmer"], "off": str(off_node)})
    assert "add_tpdo_request" not in main_cpp
    assert "CANOPEN_ENTITIES_TPDO_REQUESTS" not in defines
    assert "USE_CANOPEN_HEARTBEAT" not in defines


@needs_esphome
def test_od_writer_mpdo_reserves_tpdo7(tmp_path: Path) -> None:
    message = "TPDO 7 is reserved for the commands of od_writer_mpdo"
    entities = [{"id": "temp", "index": 1, "tpdo": 7}]
    assert message in config_error(tmp_path, entities, od_writer=False, od_writer_mpdo=True)


@needs_esphome
def test_codegen_raw_rpdo(tmp_path: Path) -> None:
    entities = [
        # lamp (6): brightness (command 1) from byte 2 of node 0x40 TPDO 1, state from byte 0
        {"id": "lamp", "index": 6, "rpdo": [{"node_id": 0x40, "tpdo": 1, "offset": 2, "cmd": 1}, {"node_id": 0x40, "tpdo": 1, "offset": 0}]},
        # relay (4): byte 3 of a 5-byte TPDO 4 of node 0x41, and byte 1 of the old dimmer's TPDO 3 (6 B, known)
        {"id": "relay", "index": 4, "rpdo": [{"node_id": 0x41, "tpdo": 4, "offset": 3, "tpdo_size": 5}]},
        {"id": "door", "index": 3, "rpdo": [{"node_id": 0x36, "tpdo": 3, "offset": 1}, {"node": "dimmer", "entity": "relay"}]},
    ]
    main_cpp, _ = generate(tmp_path, entities, remote_nodes=REMOTE_NODES)
    rpdos = re.findall(r"can_hub->configure_rpdo\((\d+), (\d+), (.*?)\);", main_cpp)
    assert [(int(n), int(cob)) for n, cob, _ in rpdos] == [
        (0, layout.tpdo_cob_id(3, 0x36)),
        (1, layout.tpdo_cob_id(1, 0x40)),
        (2, layout.tpdo_cob_id(4, 0x41)),
    ]
    # door (3) state from byte 1 and from relay.state (byte 5), the TPDO's full 6 bytes
    assert rpdos[0][2] == "{{0x0005, 0, 8}, {0x2032, 1, 8}, {0x0005, 0, 24}, {0x2032, 1, 8}}"
    # no TPDO size: ends at byte 2
    assert rpdos[1][2] == "{{0x2062, 1, 8}, {0x0005, 0, 8}, {0x2062, 2, 8}}"
    assert rpdos[2][2] == "{{0x0005, 0, 24}, {0x2042, 1, 8}, {0x0005, 0, 8}}"


@needs_esphome
@pytest.mark.parametrize(
    "entities, message",
    [
        pytest.param(
            [{"id": "temp", "index": 1, "rpdo": [{"node_id": 0x40, "tpdo": 1, "offset": 0}]}],
            "node 0x40 TPDO 1 offset 0 is 1 B, but 'temp' command 0 (value) is 4 B",
            id="raw-size",
        ),
        pytest.param(
            [{"id": "relay", "index": 4, "rpdo": [{"node_id": 0x40, "tpdo": 1, "offset": 0, "cmd": 1}]}],
            "'relay' has no command 1",
            id="raw-cmd",
        ),
        pytest.param(
            [{"id": "relay", "index": 4, "rpdo": [{"node_id": 0x40, "tpdo": 1, "offset": 4, "tpdo_size": 4}]}],
            "offset 4 is outside a 4 B TPDO",
            id="raw-tpdo-size",
        ),
        pytest.param(
            [{"id": "relay", "index": 4, "rpdo": [{"node_id": 0x40, "tpdo": 8, "offset": 0}]}],
            "value must be at most 7",
            id="raw-tpdo-range",
        ),
        pytest.param(
            [
                {"id": "relay", "index": 4, "rpdo": [{"node_id": 0x40, "tpdo": 1, "offset": 2}]},
                {"id": "door", "index": 3, "rpdo": [{"node_id": 0x40, "tpdo": 1, "offset": 2}]},
            ],
            "node 0x40 TPDO 1 offset 2 (rpdo of 'door') overlaps node 0x40 TPDO 1 offset 2 (rpdo of 'relay')",
            id="raw-overlap",
        ),
    ],
)
def test_invalid_raw_rpdo(tmp_path: Path, entities: list, message: str) -> None:
    assert message in config_error(tmp_path, entities, remote_nodes=REMOTE_NODES)


@needs_esphome
@pytest.mark.parametrize(
    "entities, extra, message",
    [
        pytest.param(
            [],
            remote_entity("sensor", "x", "nowhere", "light_hall"),
            "Unknown node 'nowhere', add it to 'remote_nodes'",
            id="unknown-node",
        ),
        pytest.param(
            [],
            remote_entity("binary_sensor", "x", "dimmer", "temperature"),
            "binary_sensor can't show dimmer temperature.value (value), supported: bool",
            id="platform-kind",
        ),
        pytest.param(
            [],
            remote_entity("sensor", "x", "dimmer", "pump"),
            "dimmer entity 'pump' is not sent in any TPDO",
            id="remote-not-in-tpdo",
        ),
        pytest.param(
            [],
            button({"canopen_entities.cover.open": {"node": "dimmer", "entity": "light_hall"}}),
            "canopen_entities.cover.open: dimmer 'light_hall' is a light, expected cover",
            id="action-domain",
        ),
        pytest.param(
            [],
            button({"canopen_entities.light.turn_off": {"node": "dimmer2", "entity": "light_hall"}}),
            "canopen_entities.light.turn_off: dimmer2 has the OD writer off",
            id="action-od-writer-off",
        ),
        pytest.param(
            [{"id": "relay", "index": 4, "rpdo": [{"node": "dimmer", "entity": "temperature"}]}],
            {},
            "dimmer temperature.value is 4 B, but 'relay' command 0 (state) is 1 B",
            id="rpdo-size",
        ),
        pytest.param(
            [{"id": "relay", "index": 4, "rpdo": [{"node": "dimmer", "entity": "light_hall"}]}],
            remote_entity("binary_sensor", "x", "dimmer", "light_hall"),
            "dimmer light_hall.state (remote state slot 0) overlaps dimmer light_hall.state (rpdo of 'relay')",
            id="slot-and-rpdo",
        ),
    ],
)
def test_invalid_remote(tmp_path, entities, extra, message):
    assert message in config_error(tmp_path, entities, extra, remote_nodes=REMOTE_NODES)


def button_lights(*buttons: dict) -> dict:
    """`canopen_buttons: lights:` entries on the binary sensor `door` (BASE), as write_config() extra."""
    return {"canopen_buttons": {"lights": [{"button": "door", **b} for b in buttons]}}


@needs_esphome
def test_codegen_button_lights(tmp_path: Path) -> None:
    extra = button_lights(
        {"node": "dimmer", "entity": "light_hall"},
        {"node": "dimmer", "entity": "light_table", "hold_time": "1s", "ramp_time": "5s", "step_interval": "50ms",
         "min_brightness": "10%"},
    )
    main_cpp, defines = generate(tmp_path, [], extra, remote_nodes=REMOTE_NODES)
    mapper = re.search(r"(\w+)->set_layout_hash\(", main_cpp).group(1)
    assert "#define USE_CANOPEN_BUTTONS_LIGHTS" in defines
    # slots sorted by (node, entity, state): hall brightness, hall state, table brightness, table state
    assert "#define CANOPEN_ENTITIES_REMOTE_SLOTS 4" in defines
    assert main_cpp.count("->set_button(door);") == 2
    # node 0x36 on the old component: the old frame format; brightness is command 1
    assert f"->set_remote_target({mapper}, 54, 1, true);" in main_cpp
    assert f"->set_remote_target({mapper}, 54, 2, true);" in main_cpp
    assert main_cpp.count("->set_brightness_cmd(1);") == 2
    assert "->set_slots(1, 0);" in main_cpp and "->set_slots(3, 2);" in main_cpp
    # step = step_interval / ramp_time
    assert re.search(r"->set_timing\(400, 100, 0\.0333+\d*f, 0\.02f\);", main_cpp)
    assert re.search(r"->set_timing\(1000, 50, 0\.01f, 0\.1f\);", main_cpp)


@needs_esphome
@pytest.mark.parametrize(
    ("button", "message"),
    [
        pytest.param({"node": "nowhere", "entity": "light_hall"}, "Unknown node 'nowhere'", id="unknown-node"),
        pytest.param(
            {"node": "dimmer", "entity": "relay"},
            "canopen_buttons light: dimmer 'relay' is a switch, expected light",
            id="not-a-light",
        ),
        pytest.param(
            {"node": "dimmer2", "entity": "light_hall"},
            "canopen_buttons light: dimmer2 has the OD writer off",
            id="od-writer-off",
        ),
        pytest.param(
            {"node": "dimmer", "entity": "light_hall", "ramp_time": "50ms"},
            "'ramp_time' must be at least 'step_interval'",
            id="ramp-time",
        ),
    ],
)
def test_invalid_button_lights(tmp_path: Path, button: dict, message: str) -> None:
    output = config_error(tmp_path, [], button_lights(button), remote_nodes=REMOTE_NODES)
    assert message in output


def button_covers(*covers: dict) -> dict:
    """`canopen_buttons: covers:` entries, plus a second binary sensor `door2` for close_button."""
    return {
        "canopen_buttons": {"covers": list(covers)},
        "binary_sensor": [{"platform": "template", "id": "door2", "name": "Door 2"}],
    }


@needs_esphome
def test_codegen_button_covers(tmp_path: Path) -> None:
    extra = button_covers(
        {"node": "dimmer", "entity": "cover_hall", "open_button": "door", "close_button": "door2"},
        {"node": "dimmer", "entity": "cover_hall", "close_button": "door2"},
    )
    main_cpp, defines = generate(tmp_path, [], extra, remote_nodes=REMOTE_NODES)
    mapper = re.search(r"(\w+)->set_layout_hash\(", main_cpp).group(1)
    assert "#define USE_CANOPEN_BUTTONS_COVERS" in defines
    assert "USE_CANOPEN_BUTTONS_LIGHTS" not in defines
    # no remote state needed
    assert "CANOPEN_ENTITIES_REMOTE_SLOTS" not in defines
    # cover_hall: entity 5 of node 0x36 (old component: old frame format)
    assert main_cpp.count(f"->set_remote_target({mapper}, 54, 5, true);") == 2
    assert main_cpp.count("->set_open_button(door);") == 1
    assert main_cpp.count("->set_close_button(door2);") == 2


@needs_esphome
@pytest.mark.parametrize(
    ("cover", "message"),
    [
        pytest.param(
            {"node": "dimmer", "entity": "light_hall", "open_button": "door"},
            "canopen_buttons cover: dimmer 'light_hall' is a light, expected cover",
            id="not-a-cover",
        ),
        pytest.param(
            {"node": "dimmer", "entity": "cover_hall"},
            "Must contain at least one of open_button, close_button",
            id="no-buttons",
        ),
    ],
)
def test_invalid_button_covers(tmp_path: Path, cover: dict, message: str) -> None:
    output = config_error(tmp_path, [], button_covers(cover), remote_nodes=REMOTE_NODES)
    assert message in output


@needs_esphome
def test_light_buttons_moved(tmp_path: Path) -> None:
    """The old `canopen_entities: light_buttons:` points to canopen_buttons."""
    output = config_error(
        tmp_path, [], remote_nodes=REMOTE_NODES,
        light_buttons=[{"binary_sensor": "door", "node": "dimmer", "entity": "light_hall"}],
    )
    assert "'light_buttons' moved to the canopen_buttons component" in output


@needs_esphome
def test_codegen_remote_logs(tmp_path: Path) -> None:
    remote_logs = {"level": "DEBUG", "timeout": "never", "block_size": 8, "buffer_size": 1024}
    main_cpp, defines = generate(tmp_path, ENTITIES, {"logger": {}}, remote_logs=remote_logs)
    assert "#define USE_CANOPEN_ENTITIES_LOGS" in defines
    assert "#define CANOPEN_ENTITIES_LOG_BUFFER_SIZE 1024" in defines
    # block transfer for the uploads, the default download cap (the hub has no sdo_block_size)
    assert "#define CANOPEN_SDO_BLOCK_SIZE 16" in defines
    logs = re.search(r"new\((\w+)\) canopen_entities::RemoteLogs\(\);", main_cpp).group(1)
    assert f"{logs}->set_default_level(5);" in main_cpp  # DEBUG
    assert f"{logs}->set_timeout(" not in main_cpp  # never: 0
    assert f"{logs}->set_block_size(8);" in main_cpp
    # 0x3100 (od.add_od_record()), with RemoteLogs as its handler; the logger callback before App.setup()
    record = re.search(r"can_hub->get_od\(\)\.add_record\(0x3100, \{(.*)\}\);", main_cpp).group(1)
    assert re.findall(r"\{(\d+), canopen::", record) == [str(n) for n in range(8)]
    assert "{1, canopen::OD_READ, nullptr, 0}" in record
    assert f"{{3, canopen::OD_READ_WRITE, {logs}->level_ptr(), 1}}" in record
    assert f"can_hub->get_od().set_object(0x3100, {logs});" in main_cpp
    assert main_cpp.index("add_record(0x3100") < main_cpp.index(f"{logs}->start();")
    assert main_cpp.index(f"{logs}->start();") < main_cpp.index("App.setup();")

    main_cpp, _ = generate(tmp_path, ENTITIES, {"logger": {}}, remote_logs={})
    assert re.search(r"->set_default_level\(3\);", main_cpp)  # INFO
    assert re.search(r"->set_timeout\(30000\);", main_cpp)
    assert re.search(r"->set_block_size\(3\);", main_cpp)


@needs_esphome
@pytest.mark.parametrize(
    "extra, remote_logs, message",
    [
        pytest.param({}, {}, "'remote_logs' requires the 'logger' component", id="no-logger"),
        pytest.param({"logger": {}}, {"block_size": 128}, "value must be at most 127", id="block-size"),
        pytest.param({"logger": {}}, {"timeout": "100ms"}, "remote_logs", id="timeout-short"),
        pytest.param({"logger": {}}, {"level": "LOUD"}, "Unknown value 'LOUD'", id="level"),
    ],
)
def test_invalid_remote_logs(tmp_path: Path, extra: dict, remote_logs: dict, message: str) -> None:
    assert message in config_error(tmp_path, ENTITIES, extra, remote_logs=remote_logs)


@needs_esphome
def test_codegen_ota(tmp_path: Path) -> None:
    """`ota: - platform: canopen_entities`: the CiA 302-3 program download objects, SDO block transfer."""
    main_cpp, defines = generate(tmp_path, ENTITIES, {"ota": [{"platform": "canopen_entities"}]})
    ota = re.search(r"new\((\w+)\) canopen_entities::CANopenOTAComponent\(\);", main_cpp).group(1)
    assert f"{ota}->set_canopen(can_hub);" in main_cpp
    # block transfer with the default download cap (the hub has no sdo_block_size)
    assert "#define CANOPEN_SDO_BLOCK_SIZE 16" in defines
    # the four records (subs 0 and 1) and two handlers are in the OD, sized at codegen
    assert "#define USE_CANOPEN_OD_HANDLERS" in defines


@needs_esphome
def test_ota_once_per_hub(tmp_path: Path) -> None:
    """Each entry adds the same program download objects: one per canopen hub."""
    ota = [{"platform": "canopen_entities"}, {"platform": "canopen_entities", "id": "second_ota"}]
    message = "Only one 'ota: - platform: canopen_entities' per canopen component"
    assert message in config_error(tmp_path, ENTITIES, {"ota": ota})


@needs_esphome
def test_ota_client_only_hub(tmp_path: Path) -> None:
    """The program download objects are in the node's OD: a hub without node_id is refused."""
    path = write_config(tmp_path, [], {"ota": [{"platform": "canopen_entities"}]})
    config = json.loads(path.read_text(encoding="utf-8"))
    del config["canopen"]["node_id"]
    del config["canopen_entities"]
    path.write_text(json.dumps(config, indent=1), encoding="utf-8")
    result = run_esphome(tmp_path, "config")
    assert result.returncode != 0
    assert "ota canopen_entities needs a CANopen node: canopen can_hub has no node_id" in result.stdout + result.stderr


@needs_esphome
def test_partial_hub(tmp_path):
    """A hub without the later upstream PRs (here: PDOs and SDO block transfer removed from a copy) gives a clear
    error instead of an AttributeError."""
    hub = tmp_path / "hub"
    shutil.copytree(HUB_DIR, hub / "canopen", ignore=shutil.ignore_patterns("__pycache__"))
    init = hub / "canopen" / "__init__.py"
    source = init.read_text(encoding="utf-8")
    for old, new in (
        ("def request_pdos(", "def _no_request_pdos("),
        ("def enable_sdo_block(", "def _no_enable_sdo_block("),
        ("CONF_SDO_BLOCK_SIZE", "_NO_SDO_BLOCK_SIZE"),
    ):
        source = source.replace(old, new)
    init.write_text(source, encoding="utf-8")
    path = write_config(tmp_path, [{"id": "temp", "index": 1, "tpdo": 0}])
    config = json.loads(path.read_text(encoding="utf-8"))
    config["external_components"] = [e for e in config["external_components"] if e["components"] != ["canopen"]]
    config["external_components"].insert(0, {"source": {"type": "local", "path": str(hub)}, "components": ["canopen"]})
    path.write_text(json.dumps(config, indent=1), encoding="utf-8")
    result = run_esphome(tmp_path, "config")
    assert result.returncode != 0
    output = result.stdout + result.stderr
    assert "lacks request_pdos, enable_sdo_block, CONF_SDO_BLOCK_SIZE" in output
    assert "github://esphome/esphome@dev" in output


@needs_esphome
def test_client_only_hub(tmp_path: Path) -> None:
    """A hub without node_id is an SDO client only: no OD or PDOs for the entities."""
    path = write_config(tmp_path, [{"id": "temp", "index": 1, "tpdo": 0}])
    config = json.loads(path.read_text(encoding="utf-8"))
    del config["canopen"]["node_id"]
    path.write_text(json.dumps(config, indent=1), encoding="utf-8")
    result = run_esphome(tmp_path, "config")
    assert result.returncode != 0
    assert "canopen_entities needs a CANopen node: canopen can_hub has no node_id" in result.stdout + result.stderr


PROBE = {"source": {"type": "local", "path": str(REPO / "test" / "external")}, "components": ["canopen_od_probe"]}


@needs_esphome
def test_od_helper(tmp_path: Path) -> None:
    """od.py: entries emitted where they are added (after set_table()) and counted into the hub's OD."""
    probes = [{"index": 0x5000}, {"index": 0x5001, "kind": "var"}, {"index": 0x5002, "kind": "string"},
              {"index": 0x5003, "kind": "array"}]
    base, _ = generate(tmp_path, ENTITIES)
    main_cpp, _ = generate(tmp_path, ENTITIES, {"external_components": [PROBE], "canopen_od_probe": probes})
    assert "can_hub->get_od().add_record(0x5000, {{0, canopen::OD_READ, reinterpret_cast<uint8_t *>(" in main_cpp
    assert "{1, canopen::OD_READ | canopen::OD_TPDO, &od_probe_5000[1], 4}});" in main_cpp
    assert "can_hub->get_od().add_var(0x5001, canopen::OD_READ_WRITE, &od_probe_5001[1], 4);" in main_cpp
    assert 'can_hub->get_od().add_string(0x5002, "probe");' in main_cpp
    assert "can_hub->get_od().add_array(0x5003, canopen::OD_READ | canopen::OD_TPDO, " in main_cpp
    # after the table: the hub's placeholder right after its constructor
    assert main_cpp.index("get_od().set_table(") < main_cpp.index("add_record(0x5000")
    # counted: 2 vars (var, string), 1 array, 1 record of 2 subs more than without the probes
    table = r"static canopen::OdTable<(\d+), (\d+), (\d+), (\d+), (\d+)> "
    before = [int(n) for n in re.search(table, base).groups()]
    after = [int(n) for n in re.search(table, main_cpp).groups()]
    assert [a - b for a, b in zip(after, before)] == [2, 1, 1, 2, 0]


@needs_esphome
@pytest.mark.parametrize(
    "probes, remote_logs, message",
    [
        pytest.param([{"index": 0x3100}], {}, "OD 0x3100 of od_probe 3100 is already added by canopen_entities "
                     "remote_logs", id="duplicate-remote-logs"),
        pytest.param([{"index": 0x2010}], None, "OD 0x2010 of od_probe 2010 is already added by canopen_entities",
                     id="duplicate-entity"),
        pytest.param([{"index": 0x1018}], None, "OD 0x1018 of od_probe 1018 is already added by canopen",
                     id="duplicate-hub"),
        pytest.param([{"index": 0x5000}, {"index": 0x5000, "kind": "var"}], None, "is already added by od_probe 5000",
                     id="duplicate-probe"),
        pytest.param([{"index": 0x5000, "kind": "no_sub0"}], None, "sub 0 (1 byte, the highest subindex) is missing",
                     id="no-sub0"),
        pytest.param([{"index": 0x5000, "kind": "no_storage_no_handler"}], None,
                     "no storage needs size 0 and a handler", id="no-storage"),
        pytest.param([{"index": 0x5000, "kind": "pdo_size"}], None, "a PDO mappable entry has 1..4 bytes, not 8",
                     id="pdo-size"),
        pytest.param([{"index": 0x5000, "kind": "subs_order"}], None, "must be unique and ascending",
                     id="subs-order"),
    ],
)
def test_od_helper_invalid(tmp_path: Path, probes: list, remote_logs: dict | None, message: str) -> None:
    extra = {"external_components": [PROBE], "canopen_od_probe": probes}
    options = {}
    if remote_logs is not None:
        extra["logger"] = {}
        options["remote_logs"] = remote_logs
    write_config(tmp_path, ENTITIES, extra, **options)
    result = run_esphome(tmp_path, "compile", "--only-generate")
    assert result.returncode != 0
    assert message in result.stdout + result.stderr
