import enum
from abc import ABC, abstractmethod
from enum import Enum
from typing import Union, List

from sandra.actions import LongitudinalAction, LateralAction, StripLateralAction


class ActionLTL(Enum):
    ACCELERATE = "G (a > {A_LIM})"
    DECELERATE = "G (a < -{A_LIM})"
    KEEP = "G (a <= {A_LIM} & a >= -{A_LIM})"
    STOP = "FG (InStandstill)"

    CHANGE_LEFT = "FG (InLeftAdjacentLane)"
    CHANGE_RIGHT = "FG (InRightAdjacentLane)"
    FOLLOW_LANE = "G (InCurrentLane)"

    # strip actions (lane-less traffic); the placeholders are replaced by
    # InLanelet disjunctions of the strip sets of EgoStripNetwork
    KEEP_STRIPS = "G (InStripsCurrent)"
    SHIFT_LEFT_1 = "FG (InStripsLeft1)"
    SHIFT_LEFT_2 = "FG (InStripsLeft2)"
    SHIFT_LEFT_3 = "FG (InStripsLeft3)"
    SHIFT_RIGHT_1 = "FG (InStripsRight1)"
    SHIFT_RIGHT_2 = "FG (InStripsRight2)"
    SHIFT_RIGHT_3 = "FG (InStripsRight3)"
    ENTER_GAP = "FG (InGap)"

    @classmethod
    def from_action(cls, action: Union["LongitudinalAction", "LateralAction", "StripLateralAction"]) -> str:
        """Obtains LTL formula from the given action"""
        try:
            return f"LTL {cls[action.name].value}"
        except KeyError:
            raise ValueError(f"No LTL mapping for action: {action}")


class VerificationStatus(enum.Enum):
    SAFE = "safe"
    UNSAFE = "unsafe"


class VerifierBase(ABC):
    def __init__(self):
        pass

    @abstractmethod
    def verify(
        self,
        actions: List[Union[LongitudinalAction, LateralAction]],
        visualization=False,
    ) -> VerificationStatus:
        pass


class DummyVerifier(VerifierBase):
    def verify(
        self,
        actions: List[Union[LongitudinalAction, LateralAction]],
        visualization=False,
    ) -> VerificationStatus:
        return VerificationStatus.SAFE
