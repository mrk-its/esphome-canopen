"""`ota: - platform: canopen_entities`: CAN OTA through OD 0x3000 (can2mqtt's firmware upload).

Needs SDO block transfer in the hub: the hub's `sdo_block_size`, or DEFAULT_SDO_BLOCK_SIZE when it isn't set.
"""

import logging

import esphome.codegen as cg
from esphome.components import canopen
from esphome.components.ota import BASE_OTA_SCHEMA, OTAComponent, ota_to_code
import esphome.config_validation as cv
from esphome.const import CONF_DISABLED, CONF_ID
from esphome.core import CORE
import esphome.final_validate as fv
from esphome.types import ConfigType

from .. import enable_sdo_block, ns

CODEOWNERS = ["@mrk-its"]
DEPENDENCIES = ["canopen"]

_LOGGER = logging.getLogger(__name__)

CONF_REBOOT = "reboot"

# MCUboot swap method (platform: zephyr of the esphomeplatformzephyr fork only)
try:
    from esphome.components.ota import SWAP_METHOD_SCHEMA
except ImportError:
    SWAP_METHOD_SCHEMA = {}

CanopenOTAComponent = ns.class_("CanopenOTAComponent", OTAComponent)


def _is_zephyr() -> bool:
    """Zephyr builds of the fork: `using_toolchain_zephyr`, or `using_zephyr_rtos` / `is_zephyr` on older branches."""
    return any(getattr(CORE, name, False) for name in ("using_toolchain_zephyr", "using_zephyr_rtos", "is_zephyr"))


def _mcuboot():
    """The fork's swap method helpers: exported by `esphome.components.zephyr` (framework-zephyr branch), or in
    `esphome.components.zephyr.mcuboot` (older branches). Deferred: esphome.components.zephyr is heavy."""
    try:
        from esphome.components.zephyr import apply_swap_method, validate_swap_method
    except ImportError:
        from esphome.components.zephyr.mcuboot import apply_swap_method, validate_swap_method
    return validate_swap_method, apply_swap_method


def _validate_swap_method(config: ConfigType) -> ConfigType:
    if not SWAP_METHOD_SCHEMA:
        return config
    return _mcuboot()[0](config)


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(CanopenOTAComponent),
            cv.GenerateID(canopen.CONF_CANOPEN_ID): cv.use_id(canopen.CANopenComponent),
            # reboot into the new image after the update
            cv.Optional(CONF_REBOOT, default=True): cv.boolean,
            **SWAP_METHOD_SCHEMA,
        }
    )
    .extend(BASE_OTA_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA),
    _validate_swap_method,
)


def _final_validate(config: ConfigType) -> ConfigType:
    """On Zephyr the backend installs a test upgrade, which MCUboot keeps only once the image is confirmed, and
    safe_mode is what confirms it (after a good boot): without it every update is rolled back at the next reset."""
    safe_mode = fv.full_config.get().get("safe_mode") or {}
    if _is_zephyr() and safe_mode.get(CONF_DISABLED, False):
        _LOGGER.warning(
            "ota canopen_entities: 'safe_mode: disabled: true' leaves updated images unconfirmed, "
            "MCUboot rolls them back at the next reset; enable safe_mode"
        )
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


def _compression() -> bool:
    """zlib (miniz) inflate needs ~43 KB of heap: not on stm32 / zephyr."""
    return not (_is_zephyr() or getattr(CORE, "is_stm32", False))


def FILTER_SOURCE_FILES() -> list[str]:
    """miniz only with compression (it doesn't build on zephyr: no utime())."""
    return [] if _compression() else ["miniz.c"]


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await ota_to_code(var, config)
    await cg.register_component(var, config)

    hub = await cg.get_variable(config[canopen.CONF_CANOPEN_ID])
    enable_sdo_block(config[canopen.CONF_CANOPEN_ID])
    # 0x3000 (CanopenOTAComponent::set_canopen()): sub 0 and subs 1..5, with a handler
    canopen.request_od(
        config[canopen.CONF_CANOPEN_ID], records=1, record_subs=6, handlers=1
    )
    if _compression():
        cg.add_define("OTA_COMPRESSION")
    cg.add(var.set_canopen(hub))
    if not config[CONF_REBOOT]:
        cg.add(var.set_reboot(False))

    if SWAP_METHOD_SCHEMA and _is_zephyr():
        _mcuboot()[1](config)
