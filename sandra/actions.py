from enum import Enum


class LongitudinalAction(Enum):
    ACCELERATE = "accelerate"
    DECELERATE = "decelerate"
    KEEP = "keep"
    STOP = "stop"
    UNKNOWN = "unknown"


class LateralAction(Enum):
    CHANGE_LEFT = "left"
    CHANGE_RIGHT = "right"
    FOLLOW_LANE = "follow_lane"
    UNKNOWN = "unknown"


class StripLateralAction(Enum):
    """Lateral actions on a strip map (lane-less traffic, C1).

    KEEP_STRIPS keeps the ego vehicle within the strips it occupies, SHIFT_*_k
    moves that strip set by k strips (k <= SanDRAConfiguration.max_shift_k),
    ENTER_GAP moves into the nearest free lateral gap. The sets are computed
    by sandra.utility.road_network.EgoStripNetwork."""

    KEEP_STRIPS = "keep_strips"
    SHIFT_LEFT_1 = "shift_left_1"
    SHIFT_LEFT_2 = "shift_left_2"
    SHIFT_LEFT_3 = "shift_left_3"
    SHIFT_RIGHT_1 = "shift_right_1"
    SHIFT_RIGHT_2 = "shift_right_2"
    SHIFT_RIGHT_3 = "shift_right_3"
    ENTER_GAP = "enter_gap"

    @property
    def shift(self) -> int:
        """Signed strip shift (left positive); 0 for KEEP_STRIPS and ENTER_GAP."""
        if self.name.startswith("SHIFT_"):
            k = int(self.name.rsplit("_", 1)[1])
            return k if "LEFT" in self.name else -k
        return 0

    @classmethod
    def shifts(cls, max_k: int) -> list:
        """Shift actions with k <= max_k, left first."""
        return [a for a in cls if a.shift and abs(a.shift) <= max_k]


Action = tuple[LongitudinalAction, LateralAction]
