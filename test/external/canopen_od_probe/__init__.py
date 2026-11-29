"""Codegen test of canopen_entities' od.py (the OD entry API of docs/spec/hub_od_record.md): adds one entry of
`kind` at `index`; the bad kinds must fail codegen. Generate only, no C++ behind it."""

import esphome.codegen as cg
from esphome.components import canopen
from esphome.components.canopen_entities import od
import esphome.config_validation as cv

DEPENDENCIES = ["canopen_entities"]
MULTI_CONF = True

KINDS = ["record", "var", "string", "array", "no_sub0", "no_storage_no_handler", "pdo_size", "subs_order"]

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(canopen.CONF_CANOPEN_ID): cv.use_id(canopen.CANopenComponent),
        cv.Required("index"): cv.hex_int,
        cv.Optional("kind", default="record"): cv.one_of(*KINDS),
    }
)


async def to_code(config):
    hub_id = config[canopen.CONF_CANOPEN_ID]
    index = config["index"]
    kind = config["kind"]
    name = f"od_probe_{index:04x}"
    cg.add_global(cg.RawStatement(f"static uint32_t {name}[4] = {{}};"))
    value = cg.RawExpression(f"&{name}[1]")
    count = cg.RawExpression(f"reinterpret_cast<uint8_t *>(&{name}[0])")
    owner = f"od_probe {index:04X}"
    if kind == "var":
        await od.add_od_var(hub_id, index, od.OD_READ_WRITE, value, 4, owner=owner)
    elif kind == "string":
        await od.add_od_string(hub_id, index, cg.RawExpression('"probe"'), owner=owner)
    elif kind == "array":
        await od.add_od_array(hub_id, index, od.OD_READ | od.OD_TPDO, count, value, 4, 3, owner=owner)
    else:
        subs = {
            "record": [od.OdSub(0, od.OD_READ, count, 1), od.OdSub(1, od.OD_READ | od.OD_TPDO, value, 4)],
            "no_sub0": [od.OdSub(1, od.OD_READ, value, 4)],
            "no_storage_no_handler": [od.OdSub(0, od.OD_READ, count, 1), od.OdSub(1, od.OD_READ, None, 0)],
            "pdo_size": [od.OdSub(0, od.OD_READ, count, 1), od.OdSub(1, od.OD_READ | od.OD_TPDO, value, 8)],
            "subs_order": [od.OdSub(0, od.OD_READ, count, 1), od.OdSub(2, od.OD_READ, value, 4),
                           od.OdSub(1, od.OD_READ, value, 4)],
        }[kind]
        await od.add_od_record(hub_id, index, subs, owner=owner)
