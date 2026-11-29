# Hub API: OD entries declared in Python

Status: design (2026-11-29), not in the hub yet. Implemented in this repo as `components/canopen_entities/od.py`
(2026-11-30), used by `canopen_entities`' entities and remote logs; it re-exports the hub's API once that exists. It follows bdraco's suggestion: generate the OD in Python, so the
entries and the size of the hub's OD come from the same description and can't drift. `canopen_entities` already does
this on today's hub, on its own (`f25cf25`, "Today" below). This spec moves the mechanism into the hub (`canopen`,
ESPHome), so every component gets it and the hand-written `request_od()` counts can go away over time.

## Today

The hub has one object dictionary per hub (`CANopenComponent::get_od()`, `od.h`), sized at codegen: an `OdTable<VARS,
ARRAYS, RECORDS, RECORD_SUBS, HANDLERS>` in static storage. Entries are added at runtime, before the hub's `setup()`
calls `finalize()`, by:

| Who | Entries | Declared with |
| --- | --- | --- |
| the hub itself (`add_*_od_()` in `canopen.cpp`, `device_info.cpp`, `pdo.cpp`, ...) | `0x1000`-`0x1A07`, `0x1280` | `_own_od()`: constants like `_NODE_OD_VARS = 6`, mirroring the C++ by hand |
| remote logs (`RemoteLogs::set_canopen()`, called from codegen) | `0x3100` | `request_od(records=1, record_subs=8, handlers=1)` |
| `canopen_entities` OTA platform (`ProgramDownload`) | `0x1F50` / `0x1F51` / `0x1F56` / `0x1F57` | `request_od(records=4, record_subs=8, handlers=2)` |
| `canopen_entities` | `0x2000 + 16 * N` (+1, +2), `0x2001`, `0x3001`, `0x3002`, `0x4000 + n` | `layout.od_counts(layout.od_records(...))` |

Each row except the last describes its entries twice: once in C++ (the `add_*()` calls), once as numbers in Python.
Nothing ties the two together. Too few declared: the add fails, `finalize()` fails, the node has no OD (logged at
boot). Too many: wasted table space, silently. A duplicate index between two components: `finalize()` fails at boot.

`canopen_entities` (since `f25cf25`) has one description: `layout.od_records()` lists every record (subs with
symbolic data references, handlers). Codegen turns it into a capture-less lambda of `add_record()` / `set_object()`
calls (`set_od_builder()`, run by `setup()`) and `layout.od_counts()` of the same list goes to `request_od()`.
This spec is that pattern made generic and owned by the hub.

### When codegen statements run

The hub's `to_code` emits a placeholder statement right after the hub's constructor (`cg.add(table_setup :=
cg.RawStatement(""))`, `__init__.py`). `_final_build_flags()` (a `CoroPriority.FINAL` job) fills in its text, the
`set_table()` / `set_pdo_table()` calls, once all counts are known. So in `main()`, `set_table()` runs right after the
hub is constructed, before any statement a component emits after `await cg.get_variable(hub_id)`. That's why remote
logs can add `0x3100` from `set_canopen()`, a codegen call. It's also why the API below can emit each entry at the
point where it's called: no FINAL job, no builder function, no setup priority.

## Python API (`esphome/components/canopen/__init__.py`)

```python
from esphome.components import canopen

# attributes, combined with |; emitted as canopen::OD_READ etc.
canopen.OD_READ, canopen.OD_WRITE, canopen.OD_READ_WRITE, canopen.OD_TPDO, canopen.OD_RPDO


@dataclass(frozen=True)
class OdSub:
    sub: int                       # 0..254
    attr: OdAttr
    data: Expression | None        # pointer expression, None: no storage (a domain the handler serves)
    size: int                      # bytes; 0 with data=None


async def add_od_var(hub_id, index, attr, data, size, *, handler=None, owner=None) -> None
async def add_od_string(hub_id, index, text, *, owner=None) -> None
async def add_od_array(hub_id, index, attr, count, data, elem_size, n, *, count_attr=OD_READ, handler=None,
                       owner=None) -> None
async def add_od_record(hub_id, index, subs: Sequence[OdSub], *, handler=None, owner=None) -> None
```

- `hub_id`: the hub's ID (what components already hold as `config[CONF_CANOPEN_ID]`).
- `data`, `count`, `text`, `handler`: C++ expressions (`MockObj`), typically from the component's Pvariable:
  `var.state_ptr(0)`, `cg.RawExpression(f"&{var}->level_")`, `var`. The OD stores pointers only. The values are read
  and written when the OD is accessed, after the hub's `setup()`, so they may be set later in `main()` or in the
  component's `setup()`.
- `handler`: an `OdObject` subclass (`od_handler.h`) as the entry's handler: `set_object(index, handler)`.
- `owner`: a label for error messages (default: the calling component's domain, from the ID of `handler` or the
  first data expression's base if it has one, else `"unknown"`).

Each call:

1. validates the entry (below) and records it in a per-hub registry, `CANopenData.od_entries: dict[str, dict[int,
   OdEntry]]` (hub id -> index -> entry with its owner);
2. adds its counts to the hub's `OdCounts` (the same totals `request_od()` adds to: vars / arrays / records /
   record subs / handlers);
3. emits the C++ right away: `cg.add(hub.get_od().add_record(index, {...}))` and, with a handler,
   `cg.add(hub.get_od().set_object(index, handler))`.

`_final_build_flags()` doesn't change: it sizes the table from `_own_od()` + `request_od()` totals + the entries
counted here, and defines `USE_CANOPEN_OD_HANDLERS` when any handler is declared (already the rule for
`request_od(handlers=...)`).

### Generated C++

```cpp
can_hub->get_od().add_record(0x3100, {{0, canopen::OD_READ, &remote_logs->highest_, 1},
                                      {1, canopen::OD_READ, nullptr, 0},
                                      {2, canopen::OD_READ, &remote_logs->pending_, 4}, ...});
can_hub->get_od().set_object(0x3100, remote_logs);
```

No new C++ API: `add_var()`, `add_array()`, `add_record()`, `add_string()` and `set_object()` exist since PRs 3 / 5.
The calls run in `main()` before `App.setup()`, so before the hub's `setup()` by construction; the "before the hub's
setup(), priority above `HARDWARE - 1`" rule in `canopen.h` only applies to the old path.

### Validation (at codegen, `EsphomeError` naming the owner(s))

- `index` 0x0001..0xFFFF, not yet in this hub's registry, and not one of the hub's own indexes for this config (the
  same feature switches `_own_od()` reads: `0x1000`/`01`/`08`/`0A`/`14`/`17`, `0x1009` with `hardware_version`,
  `0x1018`, `0x1200`, `0x1280` with the SDO client, `0x1016` with node monitoring, `0x1010`/`0x1011` with PDO
  storage, `0x1400`+ / `0x1600`+ / `0x1800`+ / `0x1A00`+ for the reserved PDOs): "OD 0x3100 of remote_logs is already
  added by canopen_entities". Entries added on the old path (C++ with `request_od()`) are invisible here; they still
  fail at boot.
- the hub has a node id, unless the entry is for the client-only OD (nothing is today): `require_node_id()`.
- records: at least one sub, subs unique and ascending, sub 0 present with size 1 (CANopenNode reads the highest
  subindex there), at most 255 subs.
- `data=None` only with `size=0` and a `handler` (the handler serves the domain); `size` 1..4 for `OD_TPDO` /
  `OD_RPDO` subs (PDO mappable).
- arrays: `n` 1..254.

### Errors at runtime

Unchanged: an add after `finalize()` is logged and ignored, `finalize()` fails on a full table (can't happen for
entries declared here) or a duplicate index (only old-path entries now).

## Compatibility and transition

- `request_od()` stays: it's public API since 2026.12.0, and components may keep adding entries from C++. Both
  paths are summed into the same table. Mark it as the old path in its docstring; deprecate once nothing in ESPHome
  uses it.
- External components that must also load on an ESPHome without the new API (`canopen_entities` on 2026.12.x, the
  esphomeplatformzephyr fork taking the hub from `dev`) check with `hasattr(canopen, "add_od_record")` and fall back
  to their current path. For `canopen_entities` that's `set_od_builder()`, kept until the oldest supported ESPHome
  has the API.
- The `HUB_REQUIRED` check in `canopen_entities/__init__.py` doesn't list the new functions (they're optional).

## Migration

1. **Hub PR** (developed on `canopen-full` in `../esphome`, cut later, see `docs/canopennode.md`): the API, the
   registry, the validation, codegen tests in `tests/components/canopen/` (a component test with a record, a
   handler, a duplicate index), the developer docs (developers.esphome.io, the hub's API page: "OD entries", next to
   the `request_od()` text). No C++ changes, so the C++ unit tests (`script/cpp_unit_test.py canopen`) stay as they
   are.
2. **`canopen_entities`**: `od_builder()` becomes a loop of `add_od_record()` calls over `layout.od_records()`, with
   `_od_ref()` producing expressions on `var` instead of `self` (`var.entity(4).state_ptr(0)`). They're emitted after
   the `add_*()` calls, so `entity(pos)` refers to a constructed `MappedEntity` (the records go after the entity loop,
   as now). `set_od_builder()` / `od_builder_` stay as the fallback (above). `request_od()` and `layout.od_counts()`
   go away on the new path (`od_counts()` stays for the fallback and the tests).
3. **Remote logs**: `set_canopen()` loses the `add_record()` / `set_object()`; codegen calls `add_od_record(hub_id,
   0x3100, [...], handler=var)`. The data pointers need public `*_ptr()` accessors, like `MappedEntity`'s (members
   stay protected).
4. **OTA platform** (`ota/program_download.cpp`): the same, for `0x1F50` / `0x1F51` (with handlers) and `0x1F56` /
   `0x1F57`. Has to stay in step with the hub's `ota/` on `canopen-full` (PR 8), so it changes there first.
5. **The hub's own entries** (optional, later): `_own_od()`'s constants are the last hand-kept counts. Moving the
   `add_*_od_()` functions to Python needs accessors for the hub's members and has runtime parts (`0x1009` is
   config-known; `set_device_info_defaults_()` fills the strings before `add_string()`). Worth it only if those
   counts actually drift; until then `_own_od()` is also what reserves the hub's indexes for the duplicate check.

## Examples

`canopen_entities`, step 2 (`layout.od_records()` unchanged):

```python
for record in layout.od_records(od_entities, slot_sizes):
    await canopen.add_od_record(
        config[canopen.CONF_CANOPEN_ID],
        record.index,
        [canopen.OdSub(s.sub, _od_attr(s.attrs), _od_ref(var, s.data) if s.data else None, s.size)
         for s in record.subs],
        handler=_od_ref(var, record.handler) if record.handler else None,
        owner="canopen_entities",
    )
```

Remote logs, step 3:

```python
await canopen.add_od_record(
    canopen_id,
    0x3100,
    [
        canopen.OdSub(0, canopen.OD_READ, var.highest_ptr(), 1),
        canopen.OdSub(1, canopen.OD_READ, None, 0),  # Log Data, served by the handler
        canopen.OdSub(2, canopen.OD_READ, var.pending_ptr(), 4),
        canopen.OdSub(3, canopen.OD_READ_WRITE, var.level_ptr(), 1),
        canopen.OdSub(4, canopen.OD_READ, var.dropped_ptr(), 4),
        canopen.OdSub(5, canopen.OD_READ, var.default_level_ptr(), 1),
        canopen.OdSub(6, canopen.OD_READ, var.timeout_ptr(), 4),
        canopen.OdSub(7, canopen.OD_READ, var.block_size_ptr(), 1),
    ],
    handler=var,
)
```

## Open questions

- **Tables in flash.** Pvariables built with `new` are placement constructed in static storage on ESPHome `dev`
  (`cpp_generator.Pvariable()`, `static_pointer_address()`; `core/app_lists.py` builds PROGMEM tables of such
  addresses). Data pointers into them are link-time constants, so the hub could emit each hub's CANopenNode tables
  (`OD_entry_t`, `OD_obj_record_t`, ...) as const data instead of filling the RAM `OdTable` at runtime. Blockers:
  `OD_entry_t::extension` is set at runtime (`attach_handlers_()`), the entries must be sorted (Python can do that),
  and the hub's own entries would have to be declared in Python too (step 5). A later step, not this API; but the API
  shouldn't preclude it: entries declared here carry everything such a table needs.
- **Code size.** Each `add_record()` call with an initializer list builds its sub array on the stack, the same cost as
  today's C++ adds and the `canopen_entities` builder. If it matters, the hub can emit one static array of
  `RecordSub` per hub and loop over it (still one statement per record in the registry).
- **Names.** `add_od_record()` vs `od_record()`; `OdSub` vs reusing C++'s `RecordSub` name.
- **Sync or async.** The functions only need the hub's `MockObj` (`await cg.get_variable(hub_id)`); taking the hub
  expression instead (`add_od_record(hub, hub_id, ...)`) would make them plain functions.
