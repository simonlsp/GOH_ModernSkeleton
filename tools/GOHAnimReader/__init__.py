"""GOH (.anm / EANM) animation file reader, writer, interpolator, and IK input adapter."""

from .goh_anim import (
    COORD_SPACE_BLENDER,
    COORD_SPACE_LEGACY_GOH,
    COORD_SPACE_Z_UP_RH,
    GOHAnim,
)
from .goh_skeleton_defs import (
    GOH_PARENT_DICT_CONSTRUCTION,
    GOH_PARENT_DICT_MODIFICATION,
    get_direct_children_in_construction_ske,
    is_parent_in_modification_ske,
)
from .ik_adapter import (
    ANM_BONE_ALIASES,
    GOHRestReference,
    GOHToIKAdapter,
    extract_ik_sequence_from_anm,
)

__all__ = [
    "ANM_BONE_ALIASES",
    "COORD_SPACE_BLENDER",
    "COORD_SPACE_LEGACY_GOH",
    "COORD_SPACE_Z_UP_RH",
    "GOHAnim",
    "GOHRestReference",
    "GOHToIKAdapter",
    "GOH_PARENT_DICT_CONSTRUCTION",
    "GOH_PARENT_DICT_MODIFICATION",
    "extract_ik_sequence_from_anm",
    "get_direct_children_in_construction_ske",
    "is_parent_in_modification_ske",
]
