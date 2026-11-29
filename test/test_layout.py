"""Tests for components/canopen_entities/layout.py (run: pytest test/)."""

import importlib.util
from pathlib import Path

import pytest

_spec = importlib.util.spec_from_file_location(
    "canopen_layout",
    Path(__file__).parent.parent / "components" / "canopen_entities" / "layout.py",
)
layout = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(layout)


def light_sizes(platform, **conf):
    caps = layout.entity_caps(layout.DOMAIN_LIGHT, {"platform": platform, **conf})
    return caps, layout.entity_state_sizes(layout.DOMAIN_LIGHT, caps)


@pytest.mark.parametrize(
    "platform, conf, caps, sizes",
    [
        ("binary", {}, 1, [1]),
        ("monochromatic", {}, 2, [1, 1]),
        ("cwww", {}, 4, [1, 1, 1]),
        ("color_temperature", {}, 4, [1, 1, 1]),
        ("hbridge", {}, 4, [1, 1, 1]),
        ("rgb", {}, 2, [1, 1]),
        ("rgbw", {}, 2, [1, 1]),
        ("rgbw", {"color_interlock": True}, 2, [1, 1]),
        ("rgbww", {}, 4, [1, 1, 1]),
        ("rgbww", {"color_interlock": True}, 4, [1, 1, 1]),
        ("rgbct", {}, 4, [1, 1, 1]),
        ("rgbct", {"color_interlock": True}, 4, [1, 1, 1]),
    ],
)
def test_light_platforms(platform, conf, caps, sizes):
    assert light_sizes(platform, **conf) == (caps, sizes)


@pytest.mark.parametrize(
    "platform, conf, caps",
    [
        ("time_based", {}, 1),
        ("current_based", {}, 1),
        ("endstop", {}, 1),
        ("feedback", {}, 1),
        ("template", {}, 0),
        ("template", {"has_position": True}, 1),
        ("template", {"position_action": []}, 1),
        ("template", {"tilt_action": []}, 2),
        ("template", {"tilt_lambda": "..."}, 0),
        ("venetian_blinds", {}, 3),
    ],
)
def test_cover_platforms(platform, conf, caps):
    assert layout.entity_caps(layout.DOMAIN_COVER, {"platform": platform, **conf}) == caps
    assert len(layout.entity_state_sizes(layout.DOMAIN_COVER, caps)) == 1 + bin(caps).count("1")


def test_unknown_platform_requires_caps():
    with pytest.raises(layout.LayoutError, match="caps"):
        layout.entity_caps(layout.DOMAIN_LIGHT, {"platform": "neopixelbus"})
    caps = layout.entity_caps(
        layout.DOMAIN_LIGHT, {"platform": "neopixelbus"}, ["on_off", "brightness"]
    )
    assert caps == 3
    assert layout.entity_state_sizes(layout.DOMAIN_LIGHT, caps) == [1, 1]


def test_caps_override_validation():
    with pytest.raises(layout.LayoutError, match="Unknown light capability"):
        layout.entity_caps(layout.DOMAIN_LIGHT, {"platform": "cwww"}, ["tilt"])
    with pytest.raises(layout.LayoutError, match="not supported"):
        layout.entity_caps(layout.DOMAIN_SENSOR, {"platform": "tmp102"}, ["tilt"])


def test_sensor_sizes():
    assert layout.entity_state_sizes(layout.DOMAIN_SENSOR) == [4]
    assert layout.entity_state_sizes(layout.DOMAIN_SENSOR, size=2) == [2]
    assert layout.entity_state_sizes(layout.DOMAIN_NUMBER, size=1) == [1]
    with pytest.raises(layout.LayoutError):
        layout.entity_state_sizes(layout.DOMAIN_SENSOR, size=3)


def offsets(mapping, tpdo):
    """{(entity_od_index, sub): byte offset} of one TPDO."""
    result, offset = {}, 0
    for word in mapping[tpdo]:
        result[(word >> 16, (word >> 8) & 0xFF)] = offset
        offset += (word & 0xFF) // 8
    return result


def test_dimmer2_layout():
    """dimmer2: light1-2 monochromatic, light3-5 cwww, tmp102 sensor."""
    entities = [
        (1, 0, "monochromatic"),
        (2, 0, "monochromatic"),
        (3, 0, "cwww"),
        (4, 1, "cwww"),
        (5, 1, "cwww"),
    ]
    states = []
    for index, tpdo, platform in entities:
        _, sizes = light_sizes(platform)
        states += [(index, tpdo, size) for size in sizes]
    states += [(6, 2, size) for size in layout.entity_state_sizes(layout.DOMAIN_SENSOR)]
    mapping = layout.tpdo_mapping(states)

    # offsets used by stm32-can-node-6/8/9 (light1 @0, light2 @2) and node-7 style cwww pairs
    assert offsets(mapping, 0) == {
        (0x2011, 1): 0, (0x2011, 2): 1,
        (0x2021, 1): 2, (0x2021, 2): 3,
        (0x2031, 1): 4, (0x2031, 2): 5, (0x2031, 3): 6,
    }
    assert offsets(mapping, 1)[(0x2051, 1)] == 3
    assert mapping[2] == [layout.co_link(0x2061, 1, 32)]
    assert all(not entries for entries in mapping[3:])


def test_unmapped_states_keep_subindex():
    mapping = layout.tpdo_mapping([(1, -1, 1), (1, 0, 1)])
    assert mapping[0] == [layout.co_link(0x2011, 2, 8)]


def test_tpdo_overflow():
    with pytest.raises(layout.LayoutError, match="exceeds 8 bytes"):
        layout.tpdo_mapping([(1, 0, 4), (2, 0, 4), (3, 0, 1)])


def test_layout_hash():
    empty = [[] for _ in range(layout.TPDO_COUNT)]
    assert layout.layout_hash(empty) == layout.fnv1a_32(bytes(4 * layout.TPDO_COUNT))
    # FNV-1a 32 reference value
    assert layout.fnv1a_32(b"a") == 0xE40C292C
    one = layout.tpdo_mapping([(1, 0, 1)])
    other = layout.tpdo_mapping([(1, 1, 1)])
    assert layout.layout_hash(one) != layout.layout_hash(other)


def test_layout_table():
    states = [
        (1, 0, 1, "light1.state"),
        (1, 0, 1, "light1.brightness"),
        (2, -1, 1, "sw.state"),
        (3, 4, 4, "temp.value"),
    ]
    assert layout.layout_table(states, 0x36) == [
        "TPDO0 (COB-ID 0x1b6, 2 B): [0] light1.state, [1] light1.brightness",
        "TPDO4 (COB-ID 0x236, 4 B): [0..3] temp.value",
    ]
    # labels don't change the mapping
    assert layout.tpdo_mapping(states) == layout.tpdo_mapping([s[:3] for s in states])


@pytest.mark.parametrize(
    "domain, caps, size, kinds",
    [
        (layout.DOMAIN_LIGHT, 4, None, [("state", 1, "bool"), ("brightness", 1, "percentage"), ("color_temp", 1, "color_temp")]),
        (layout.DOMAIN_SWITCH, None, None, [("state", 1, "bool")]),
        (layout.DOMAIN_BINARY_SENSOR, None, None, [("state", 1, "bool")]),
        (layout.DOMAIN_COVER, 2, None, [("state", 1, "cover_state"), ("tilt", 1, "percentage")]),
        (layout.DOMAIN_ALARM, None, None, [("state", 1, "alarm_state")]),
        (layout.DOMAIN_SENSOR, None, None, [("value", 4, "value")]),
        (layout.DOMAIN_NUMBER, None, 2, [("value", 2, "value")]),
    ],
)
def test_state_kinds(domain, caps, size, kinds):
    assert layout.entity_state_kinds(domain, caps, size) == kinds
    assert layout.entity_states(domain, caps, size) == [(n, s) for n, s, _ in kinds]
    assert all(kind in layout.KIND_CODES for _, _, kind in kinds)


@pytest.mark.parametrize(
    "entity, meta",
    [
        # metadata: sub 0 + the strings that exist
        (layout.OdEntity(1, "binary_sensor", (1,)), [0, 1]),
        (layout.OdEntity(1, "sensor", (4,), strings=(1, 2, 3, 4)), [0, 1, 2, 3, 4]),
        # min / max for 1 / 2 byte values
        (layout.OdEntity(1, "sensor", (2,), size=2), [0, 1, 7, 8]),
        # number limits (min / max / step)
        (layout.OdEntity(1, "number", (4,)), [0, 1, 9, 10, 11]),
        (layout.OdEntity(1, "number", (1,), size=1), [0, 1, 7, 8, 9, 10, 11]),
        # the color temperature range of a light
        (layout.OdEntity(1, "light", (1, 1, 1), caps=7), [0, 1, 7, 8]),
        (layout.OdEntity(1, "light", (1, 1), caps=3), [0, 1]),
    ],
)
def test_entity_od_records(entity, meta):
    records = layout.entity_od_records(2, entity)
    assert [record.index for record in records] == [0x2010, 0x2011, 0x2012]
    assert all(record.handler == ("entity", 2) for record in records)
    assert [sub.sub for sub in records[0].subs] == meta
    # states and commands: sub 0 + one per state, same sizes
    states, commands = records[1].subs, records[2].subs
    assert [(sub.sub, sub.size) for sub in states] == [(0, 1)] + [(i + 1, n) for i, n in enumerate(entity.state_sizes)]
    assert [(sub.sub, sub.size) for sub in commands] == [(sub.sub, sub.size) for sub in states]
    assert states[1].attrs == (layout.OD_READ, layout.OD_TPDO)
    assert commands[1].attrs == (layout.OD_WRITE, layout.OD_RPDO)
    assert states[1].data == ("entity", 2, "state", 0)


def test_entity_meta_strings():
    assert layout.entity_meta_strings("switch", {}) == (1,)
    assert layout.entity_meta_strings("switch", {"device_class": "outlet"}) == (1, 2)
    # unit / state class: sensors only
    assert layout.entity_meta_strings("number", {"unit_of_measurement": "W", "state_class": "measurement"}) == (1,)
    sensor = {"device_class": "power", "unit_of_measurement": "W", "state_class": "measurement"}
    assert layout.entity_meta_strings("sensor", sensor) == (1, 2, 3, 4)
    assert layout.entity_meta_strings("sensor", {"unit_of_measurement": "", "state_class": ""}) == (1,)


def test_od_records():
    # the node's records only: 0x2001 (sub 0), 0x3002, 0x3001 (with a handler)
    records = layout.od_records([], [])
    assert [record.index for record in records] == [0x2001, 0x3002, 0x3001]
    assert layout.od_counts(records) == (3, 5, 1)
    # a switch at index 4 and two remote state slots (a record of 2 subs and a handler each)
    records = layout.od_records([layout.OdEntity(4, "switch", (1,))], [1, 2])
    assert [record.index for record in records] == [0x4000, 0x4001, 0x2040, 0x2041, 0x2042, 0x2001, 0x3002, 0x3001]
    assert records[1].subs[1] == layout.OdSub(1, (layout.OD_READ, layout.OD_RPDO), ("slot", 1, "value"), 2)
    # 0x2001: sub N = type of entity N
    assert records[5].subs[1] == layout.OdSub(4, (layout.OD_READ,), ("entity", 0, "type"), 4)
    # node: 5 + 1 (the switch's type); switch: metadata (sub 0, name), states, commands: 2 each; slots: 2 each
    assert layout.od_counts(records) == (3 + 3 + 2, 5 + 1 + (2 + 2 + 2) + 4, 1 + 3 + 2)
    # every index once (the hub's finalize() fails on a duplicate)
    assert len({record.index for record in records}) == len(records)
