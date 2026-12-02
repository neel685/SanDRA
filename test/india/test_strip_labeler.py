"""Tests of StripTrajectoryLabeler on synthetic trajectories (Phase 6, C5)."""

import types

import numpy as np
from commonroad.geometry.shape import Rectangle
from commonroad.prediction.prediction import TrajectoryPrediction
from commonroad.scenario.obstacle import DynamicObstacle, ObstacleType
from commonroad.scenario.state import InitialState, KSState
from commonroad.scenario.trajectory import Trajectory

from sandra.actions import LateralAction, LongitudinalAction as L, StripLateralAction as S
from sandra.config import SanDRAConfiguration
from sandra.india.road import StraightRoad, StripLayout
from sandra.labeler import StripTrajectoryLabeler
from sandra.utility.road_network import EgoStripNetwork

DT = 0.2


def _vehicle(y, v=8.0, a=0.0, dy=0.0, steps=15, width=2.0):
    """Car from x = 40 at lateral position y; moves dy sideways (linearly) over the trajectory."""
    states, x, speed = [], 40.0, v
    for k in range(1, steps + 1):
        speed = max(speed + a * DT, 0.0)
        x += speed * DT
        states.append(KSState(time_step=k, position=np.array([x, y + dy * k / steps]), velocity=speed,
                              orientation=0.0, steering_angle=0.0))
    initial = InitialState(time_step=0, position=np.array([40.0, y]), orientation=0.0, velocity=v,
                           acceleration=a, yaw_rate=0.0, slip_angle=0.0)
    shape = Rectangle(5.0, width)
    return DynamicObstacle(1, ObstacleType.CAR, shape, initial,
                           TrajectoryPrediction(Trajectory(1, states), shape))


def _label(y, horizon=15, max_shift_k=2, **kwargs):
    vehicle = _vehicle(y, **kwargs)
    lanelets = StripLayout(StraightRoad(width=8.0, length=200.0), 8).lanelet_network()
    net = EgoStripNetwork.from_scenario(lanelets, vehicle.initial_state, 5.0, 2.0, [], max_shift_k=max_shift_k,
                                        containment=True)
    labeler = StripTrajectoryLabeler(SanDRAConfiguration(), types.SimpleNamespace(dt=DT), horizon=horizon)
    return labeler, vehicle, net


def test_straight_and_small_moves_keep_the_strips():
    labeler, vehicle, net = _label(3.5)  # footprint 2.5-4.5: strips 3-5
    assert net.occupied == [3, 4, 5]
    assert labeler.label(vehicle, net) == [[L.KEEP, S.KEEP_STRIPS]]
    labeler, vehicle, net = _label(3.5, dy=0.4)  # stays within strips 3-5
    assert labeler.lateral_label(vehicle, net) == S.KEEP_STRIPS


def test_shifts_by_the_final_strips():
    labeler, vehicle, net = _label(3.5, dy=1.0)  # ends at 3.5-5.5: strips 4-6
    assert labeler.lateral_label(vehicle, net) == S.SHIFT_LEFT_1
    labeler, vehicle, net = _label(3.5, dy=2.0)  # ends at 4.5-6.5: strips 5-7
    assert labeler.satisfied_strip_actions(vehicle, net)[0] == S.SHIFT_LEFT_2
    labeler, vehicle, net = _label(3.5, dy=-1.0)
    assert labeler.lateral_label(vehicle, net) == S.SHIFT_RIGHT_1


def test_only_the_horizon_counts():
    # moves 2 m over 15 steps: 1.07 m after 8 steps (footprint 3.57-5.57: strips 4-6),
    # 0.4 m after 3 (2.9-4.9: still strips 3-5)
    labeler, vehicle, net = _label(3.5, dy=2.0, horizon=8)
    assert labeler.lateral_label(vehicle, net) == S.SHIFT_LEFT_1
    labeler, vehicle, net = _label(3.5, dy=2.0, horizon=3)
    assert labeler.lateral_label(vehicle, net) == S.KEEP_STRIPS


def test_unknown_when_between_strip_sets():
    labeler, vehicle, net = _label(3.5, dy=3.4, max_shift_k=2)  # beyond any available shift
    assert labeler.lateral_label(vehicle, net) == LateralAction.UNKNOWN


def test_longitudinal_label_over_the_horizon():
    assert _label(3.5, a=1.0)[0].longitudinal_label(_label(3.5, a=1.0)[1]) == L.ACCELERATE
    labeler, vehicle, _ = _label(3.5, a=-1.0)
    assert labeler.longitudinal_label(vehicle) == L.DECELERATE
    labeler, vehicle, _ = _label(3.5, v=2.0, a=-2.0)
    assert labeler.longitudinal_label(vehicle) == L.STOP
    speeds = [s.velocity for s in vehicle.prediction.trajectory.state_list]
    labeler.longitudinal_label(vehicle)
    assert [s.velocity for s in vehicle.prediction.trajectory.state_list] == speeds  # not changed
