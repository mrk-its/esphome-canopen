"""OD entries declared in Python: the hub API of docs/spec/hub_od_record.md, until the hub has it.

Each add_od_*() call validates the entry, records it per hub (duplicate indexes fail at codegen), declares it to
the hub (canopen.request_od(), which sizes the hub's OD) and emits the C++ add right away. The emitted statements
run after the hub's set_table(): the hub puts that right after its constructor in main(), so before anything a
component emits after `await cg.get_variable(hub_id)`. So the entries and the OD size come from one description,
and no component needs a setup() priority for its OD entries.

Callers import from here, not from the hub: once the hub has the API, this module re-exports it (the try below),
and once every supported ESPHome has it, callers switch to `canopen.` and this module goes.
"""

from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

import esphome.codegen as cg
from esphome.components import canopen
from esphome.core import CORE, EsphomeError

try:
    from esphome.components.canopen import (  # noqa: F401 (re-exported)
        OD_READ,
        OD_READ_WRITE,
        OD_RPDO,
        OD_TPDO,
        OD_WRITE,
        OdSub,
        add_od_array,
        add_od_record,
        add_od_string,
        add_od_var,
    )

    HUB_API = True
except ImportError:
    HUB_API = False

if not HUB_API:

    class OdAttr:
        """OD attributes (canopen::OD_*), combined with |; str() is the C++ expression."""

        __slots__ = ("names",)

        def __init__(self, *names: str) -> None:
            self.names = tuple(dict.fromkeys(names))

        def __or__(self, other: "OdAttr") -> "OdAttr":
            return OdAttr(*self.names, *other.names)

        def __eq__(self, other: object) -> bool:
            return isinstance(other, OdAttr) and set(self.names) == set(other.names)

        def __hash__(self) -> int:
            return hash(frozenset(self.names))

        def __repr__(self) -> str:
            return " | ".join(self.names)

        def __str__(self) -> str:
            return " | ".join(f"canopen::{name}" for name in self.names)

        @property
        def pdo_mappable(self) -> bool:
            return "OD_TPDO" in self.names or "OD_RPDO" in self.names

    OD_READ = OdAttr("OD_READ")
    OD_WRITE = OdAttr("OD_WRITE")
    OD_READ_WRITE = OdAttr("OD_READ_WRITE")
    OD_TPDO = OdAttr("OD_TPDO")
    OD_RPDO = OdAttr("OD_RPDO")

    @dataclass(frozen=True)
    class OdSub:
        """One sub of a record: `data` a pointer expression, or None for a domain its handler serves (size 0)."""

        sub: int
        attr: OdAttr
        data: Any
        size: int

    _DATA_KEY = "canopen_entities_od"

    def _hub_indexes(hub_id: Any) -> dict[int, str]:
        """index -> owner of this hub's entries; starts with the hub's own fixed entries (those of a node)."""
        registry = CORE.data.setdefault(_DATA_KEY, {})
        key = str(hub_id)
        if key not in registry:
            indexes = {}
            path = CORE.config.get_path_for_id(hub_id)[:-1]
            hub = CORE.config.get_config_for_path(path)
            if canopen.CONF_NODE_ID in hub:
                for index in (
                    0x1000,
                    0x1001,
                    0x1008,
                    0x100A,
                    0x1014,
                    0x1017,
                    0x1018,
                    0x1200,
                ):
                    indexes[index] = "canopen"
                if "hardware_version" in hub:
                    indexes[0x1009] = "canopen"
            registry[key] = indexes
        return registry[key]

    def _owner(owner: str | None, handler: Any) -> str:
        if owner is not None:
            return owner
        return str(handler) if handler is not None else "unknown"

    def _claim(hub_id: Any, index: int, owner: str) -> None:
        if not 0x0001 <= index <= 0xFFFF:
            raise EsphomeError(f"OD 0x{index:04X} of {owner}: index out of range")
        indexes = _hub_indexes(hub_id)
        if (other := indexes.get(index)) is not None:
            raise EsphomeError(
                f"OD 0x{index:04X} of {owner} is already added by {other} (canopen {hub_id})"
            )
        indexes[index] = owner

    def _check_data(
        where: str, attr: OdAttr, data: Any, size: int, handler: Any
    ) -> None:
        if data is None:
            if size != 0 or handler is None:
                raise EsphomeError(f"{where}: no storage needs size 0 and a handler")
        elif size <= 0:
            raise EsphomeError(f"{where}: size {size}")
        if attr.pdo_mappable and not 1 <= size <= 4:
            raise EsphomeError(
                f"{where}: a PDO mappable entry has 1..4 bytes, not {size}"
            )

    def _ptr(data: Any) -> str:
        return "nullptr" if data is None else str(data)

    def _index(index: int) -> cg.RawExpression:
        return cg.RawExpression(f"0x{index:04X}")

    async def _emit(
        hub_id: Any, index: int, add: str, args: list, handler: Any
    ) -> None:
        hub = await cg.get_variable(hub_id)
        od = hub.get_od()
        cg.add(getattr(od, add)(_index(index), *args))
        if handler is not None:
            cg.add(od.set_object(_index(index), handler))

    async def add_od_var(
        hub_id: Any,
        index: int,
        attr: OdAttr,
        data: Any,
        size: int,
        *,
        handler: Any = None,
        owner: str | None = None,
    ) -> None:
        """A VAR at index (sub 0): ObjectDictionary::add_var()."""
        owner = _owner(owner, handler)
        _check_data(f"OD 0x{index:04X} of {owner}", attr, data, size, handler)
        _claim(hub_id, index, owner)
        canopen.request_od(hub_id, vars=1, handlers=int(handler is not None))
        await _emit(
            hub_id,
            index,
            "add_var",
            [cg.RawExpression(str(attr)), cg.RawExpression(_ptr(data)), size],
            handler,
        )

    async def add_od_string(
        hub_id: Any, index: int, text: Any, *, owner: str | None = None
    ) -> None:
        """A read-only VISIBLE_STRING VAR (`text`: a const char * that outlives the hub): add_string()."""
        owner = _owner(owner, None)
        _claim(hub_id, index, owner)
        canopen.request_od(hub_id, vars=1)
        await _emit(hub_id, index, "add_string", [text], None)

    async def add_od_array(
        hub_id: Any,
        index: int,
        attr: OdAttr,
        count: Any,
        data: Any,
        elem_size: int,
        n: int,
        *,
        count_attr: OdAttr = OD_READ,
        handler: Any = None,
        owner: str | None = None,
    ) -> None:
        """An ARRAY: sub 0 = *count (a uint8_t pointer), subs 1..n elements of elem_size bytes at data: add_array()."""
        owner = _owner(owner, handler)
        where = f"OD 0x{index:04X} of {owner}"
        if not 1 <= n <= 254:
            raise EsphomeError(f"{where}: {n} elements")
        _check_data(where, attr, data, elem_size, handler)
        _claim(hub_id, index, owner)
        canopen.request_od(hub_id, arrays=1, handlers=int(handler is not None))
        args = [
            cg.RawExpression(str(attr)),
            cg.RawExpression(_ptr(count)),
            cg.RawExpression(_ptr(data)),
            elem_size,
            n,
            cg.RawExpression(str(count_attr)),
        ]
        await _emit(hub_id, index, "add_array", args, handler)

    async def add_od_record(
        hub_id: Any,
        index: int,
        subs: Sequence[OdSub],
        *,
        handler: Any = None,
        owner: str | None = None,
    ) -> None:
        """A RECORD: sub 0 (the highest subindex, 1 byte) and the others, unique and ascending: add_record()."""
        owner = _owner(owner, handler)
        where = f"OD 0x{index:04X} of {owner}"
        numbers = [sub.sub for sub in subs]
        if not subs or len(subs) > 255:
            raise EsphomeError(f"{where}: {len(subs)} subs")
        if numbers != sorted(set(numbers)) or not 0 <= numbers[0] or numbers[-1] > 254:
            raise EsphomeError(
                f"{where}: subs {numbers} must be unique and ascending, 0..254"
            )
        if numbers[0] != 0 or subs[0].size != 1:
            raise EsphomeError(
                f"{where}: sub 0 (1 byte, the highest subindex) is missing"
            )
        for sub in subs:
            _check_data(
                f"{where}, sub {sub.sub}", sub.attr, sub.data, sub.size, handler
            )
        _claim(hub_id, index, owner)
        canopen.request_od(
            hub_id, records=1, record_subs=len(subs), handlers=int(handler is not None)
        )
        items = ", ".join(
            f"{{{sub.sub}, {sub.attr}, {_ptr(sub.data)}, {sub.size}}}" for sub in subs
        )
        await _emit(
            hub_id, index, "add_record", [cg.RawExpression(f"{{{items}}}")], handler
        )
