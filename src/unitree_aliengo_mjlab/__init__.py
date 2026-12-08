from pathlib import Path
from typing import TYPE_CHECKING, Any

ALIENGO_SRC_PATH = Path(__file__).parent

if TYPE_CHECKING:
    from unitree_aliengo_mjlab.unitree_aliengo.aliengo_constants import ALIENGO_ACTION_SCALE as ALIENGO_ACTION_SCALE
    from unitree_aliengo_mjlab.unitree_aliengo.aliengo_constants import get_aliengo_robot_cfg as get_aliengo_robot_cfg


def __getattr__(name: str) -> Any:
    # Load action scale and robot cfg lazily to fix a possible circular import.
    # Importing mjlab imports every registered mjlab task package, and those may import
    # this package which results in a circular import if unitree_aliengo_mjlab imported before mjlab.
    if name in ("ALIENGO_ACTION_SCALE", "get_aliengo_robot_cfg"):
        import mjlab  # noqa: F401

        from unitree_aliengo_mjlab.unitree_aliengo import aliengo_constants

        return getattr(aliengo_constants, name)

    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
