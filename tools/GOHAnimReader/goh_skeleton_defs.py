"""GOH skeleton hierarchy tables reused from SL_GOH_SKE_Lib.py."""

from typing import Iterable

GOH_PARENT_DICT_CONSTRUCTION: dict[str, str] = {
    "BODY": "BASIS",

    "FOOT1L": "BODY",
    "FOOT2L": "FOOT1L",
    "BONE06": "FOOT2L",
    "FOOT3L": "FOOT2L",
    "BONE07": "FOOT3L",

    "FOOT1R": "BODY",
    "FOOT2R": "FOOT1R",
    "BONE03": "FOOT2R",
    "FOOT3R": "FOOT2R",
    "BONE05": "FOOT3R",

    "IK_LEFTRIGHT": "BODY",
    "IK_UPDOWN": "IK_LEFTRIGHT",
    "HEAD": "IK_UPDOWN",
    "VISOR": "HEAD",

    "CLAVICLE_RIGHT": "IK_UPDOWN",
    "HAND1R": "CLAVICLE_RIGHT",
    "HAND2R": "HAND1R",
    "HAND3R": "HAND2R",
    "RIGHT_HAND": "HAND2R",
    "HAND_ROT1R": "HAND2R",
    "PALM1R": "HAND_ROT1R",
    "PALM2R": "PALM1R",
    "PALM3R": "PALM2R",
    "PALM2R_HIDE": "PALM1R",
    "PALM3R_HIDE": "PALM2R_HIDE",
    "PALM4R_HIDE": "PALM3R_HIDE",

    "CLAVICLE_LEFT": "IK_UPDOWN",
    "HAND1L": "CLAVICLE_LEFT",
    "HAND2L": "HAND1L",
    "HAND3L": "HAND2L",
    "LEFT_HAND": "HAND2L",
    "HAND_ROT1L": "HAND2L",
    "PALM1L": "HAND_ROT1L",
    "PALM2L": "PALM1L",
    "PALM3L": "PALM2L",
    "PALM2L_HIDE": "PALM1L",
    "PALM3L_HIDE": "PALM2L_HIDE",
    "PALM4L_HIDE": "PALM3L_HIDE",

    "IK CHAIN01": "BASIS",
    "IK CHAIN02": "BASIS",
    "IK CHAIN03": "BASIS",
    "IK CHAIN04": "BASIS",
    "IK CHAIN05": "BASIS",
    "IK CHAIN06": "BASIS",

    "PALM_IK_HOLDER_LEFT02": "BASIS",
    "PALM_IK_HOLDER_LEFT01": "PALM_IK_HOLDER_LEFT02",
    "PALM_IK_HOLDER_LEFT": "PALM_IK_HOLDER_LEFT01",
    "IK CHAIN08": "PALM_IK_HOLDER_LEFT",

    "PALM_IK_HOLDER_RIGHT02": "BASIS",
    "PALM_IK_HOLDER_RIGHT01": "PALM_IK_HOLDER_RIGHT02",
    "PALM_IK_HOLDER_RIGHT": "PALM_IK_HOLDER_RIGHT01",
    "IK CHAIN07": "PALM_IK_HOLDER_RIGHT",

    "PLACEMENT": "BODY",
    "GUN_BACK": "IK_UPDOWN",
    "FORESIGHT2ROT": "BASIS",

    "GAN_BODY": "BASIS",

    "GAN_FOOT1L": "GAN_BODY",
    "GAN_FOOT2L": "GAN_FOOT1L",
    "GAN_BONE06": "GAN_FOOT2L",
    "GAN_FOOT3L": "GAN_FOOT2L",
    "GAN_BONE07": "GAN_FOOT3L",

    "GAN_FOOT1R": "GAN_BODY",
    "GAN_FOOT2R": "GAN_FOOT1R",
    "GAN_BONE03": "GAN_FOOT2R",
    "GAN_FOOT3R": "GAN_FOOT2R",
    "GAN_BONE05": "GAN_FOOT3R",

    "GAN_IK_LEFTRIGHT": "GAN_BODY",
    "GAN_IK_UPDOWN": "GAN_IK_LEFTRIGHT",
    "GAN_HEAD": "GAN_IK_UPDOWN",
    "GAN_VISOR": "GAN_HEAD",

    "GAN_CLAVICLE_RIGHT": "GAN_IK_UPDOWN",
    "GAN_HAND1R": "GAN_CLAVICLE_RIGHT",
    "GAN_HAND2R": "GAN_HAND1R",
    "GAN_HAND3R": "GAN_HAND2R",
    "GAN_RIGHT_HAND": "GAN_HAND2R",
    "GAN_HAND_ROT1R": "GAN_HAND2R",
    "GAN_PALM1R": "GAN_HAND_ROT1R",
    "GAN_PALM2R": "GAN_PALM1R",
    "GAN_PALM3R": "GAN_PALM2R",
    "GAN_PALM2R_HIDE": "GAN_PALM1R",
    "GAN_PALM3R_HIDE": "GAN_PALM2R_HIDE",
    "GAN_PALM4R_HIDE": "GAN_PALM3R_HIDE",

    "GAN_CLAVICLE_LEFT": "GAN_IK_UPDOWN",
    "GAN_HAND1L": "GAN_CLAVICLE_LEFT",
    "GAN_HAND2L": "GAN_HAND1L",
    "GAN_HAND3L": "GAN_HAND2L",
    "GAN_LEFT_HAND": "GAN_HAND2L",
    "GAN_HAND_ROT1L": "GAN_HAND2L",
    "GAN_PALM1L": "GAN_HAND_ROT1L",
    "GAN_PALM2L": "GAN_PALM1L",
    "GAN_PALM3L": "GAN_PALM2L",
    "GAN_PALM2L_HIDE": "GAN_PALM1L",
    "GAN_PALM3L_HIDE": "GAN_PALM2L_HIDE",
    "GAN_PALM4L_HIDE": "GAN_PALM3L_HIDE",

    "GAN_IK CHAIN01": "BASIS",
    "GAN_IK CHAIN02": "BASIS",
    "GAN_IK CHAIN03": "BASIS",
    "GAN_IK CHAIN04": "BASIS",
    "GAN_IK CHAIN05": "BASIS",
    "GAN_IK CHAIN06": "BASIS",

    "GAN_PALM_IK_HOLDER_LEFT02": "BASIS",
    "GAN_PALM_IK_HOLDER_LEFT01": "GAN_PALM_IK_HOLDER_LEFT02",
    "GAN_PALM_IK_HOLDER_LEFT": "GAN_PALM_IK_HOLDER_LEFT01",
    "GAN_IK CHAIN08": "GAN_PALM_IK_HOLDER_LEFT",

    "GAN_PALM_IK_HOLDER_RIGHT02": "BASIS",
    "GAN_PALM_IK_HOLDER_RIGHT01": "GAN_PALM_IK_HOLDER_RIGHT02",
    "GAN_PALM_IK_HOLDER_RIGHT": "GAN_PALM_IK_HOLDER_RIGHT01",
    "GAN_IK CHAIN07": "GAN_PALM_IK_HOLDER_RIGHT",

    "GAN_PLACEMENT": "GAN_BODY",
    "GAN_GUN_BACK": "GAN_IK_UPDOWN",
    "GAN_FORESIGHT2ROT": "BASIS",
}

GOH_PARENT_DICT_MODIFICATION: dict[str, str] = {
    **GOH_PARENT_DICT_CONSTRUCTION,
    "IK CHAIN01": "FOOT3R",
    "IK CHAIN02": "FOOT3R",
    "IK CHAIN03": "FOOT3L",
    "IK CHAIN04": "FOOT3L",
    "IK CHAIN05": "HAND3R",
    "IK CHAIN06": "HAND3L",
    "PALM_IK_HOLDER_LEFT02": "HAND2L",
    "PALM_IK_HOLDER_LEFT01": "HAND3L",
    "PALM_IK_HOLDER_LEFT": "HAND3L",
    "IK CHAIN08": "HAND3L",
    "PALM_IK_HOLDER_RIGHT02": "HAND2R",
    "PALM_IK_HOLDER_RIGHT01": "HAND3R",
    "PALM_IK_HOLDER_RIGHT": "HAND3R",
    "IK CHAIN07": "HAND3R",
    "GAN_IK CHAIN01": "GAN_FOOT3R",
    "GAN_IK CHAIN02": "GAN_FOOT3R",
    "GAN_IK CHAIN03": "GAN_FOOT3L",
    "GAN_IK CHAIN04": "GAN_FOOT3L",
    "GAN_IK CHAIN05": "GAN_HAND3R",
    "GAN_IK CHAIN06": "GAN_HAND3L",
    "GAN_PALM_IK_HOLDER_LEFT02": "GAN_HAND2L",
    "GAN_PALM_IK_HOLDER_LEFT01": "GAN_HAND3L",
    "GAN_PALM_IK_HOLDER_LEFT": "GAN_HAND3L",
    "GAN_IK CHAIN08": "GAN_HAND3L",
    "GAN_PALM_IK_HOLDER_RIGHT02": "GAN_HAND2R",
    "GAN_PALM_IK_HOLDER_RIGHT01": "GAN_HAND3R",
    "GAN_PALM_IK_HOLDER_RIGHT": "GAN_HAND3R",
    "GAN_IK CHAIN07": "GAN_HAND3R",
}


def is_parent_in_modification_ske(bone_name_child: str, bone_name_parent: str) -> bool:
    """Return True if bone_name_parent is an ancestor of bone_name_child in GOH modification tree."""
    cur = bone_name_child.upper()
    target = bone_name_parent.upper()
    while cur in GOH_PARENT_DICT_MODIFICATION:
        cur = GOH_PARENT_DICT_MODIFICATION[cur]
        if cur == target:
            return True
    return False


def get_direct_children_in_construction_ske(
    all_bone_names: Iterable[str],
    parent_bone_names: Iterable[str],
) -> list[str]:
    """Return uppercase bone names in all_bone_names whose construction parent is in parent_bone_names."""
    parent_set = {p.upper() for p in parent_bone_names}
    children: list[str] = []
    for name in all_bone_names:
        up = name.upper()
        if up in GOH_PARENT_DICT_CONSTRUCTION and GOH_PARENT_DICT_CONSTRUCTION[up] in parent_set:
            children.append(up)
    return children
