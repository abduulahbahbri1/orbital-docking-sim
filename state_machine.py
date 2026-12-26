from dataclasses import dataclass
from enum import Enum

class MissionState(str, Enum):
IDLE = "IDLE"
APPROACH = "APPROACH"
DOCKING = "DOCKING"
SEPARATION = "SEPARATION"
ABORT = "ABORT"

@dataclass
class SafetyConfig:
min_power_for_sep: float = 20.0
min_fuel_for_dock: float = 5.0
max_docking_speed: float = 0.5
dock_distance_threshold: float = 1.0

def decide_next_state(
current: MissionState,
distance: float,
rel_speed: float,
fuel: float,
power: float,
comms_ok: bool,
cfg: SafetyConfig = SafetyConfig(),
) -> tuple[MissionState, str]:
"""Deterministic safety-gated state machine for orbital docking."""
if not comms_ok and current in (MissionState.APPROACH, MissionState.DOCKING):
return MissionState.ABORT, "comms_lost_during_maneuver"

if fuel <= 0.0 and current != MissionState.IDLE:
    return MissionState.ABORT, "fuel_depleted"

if current == MissionState.IDLE:
    if distance > cfg.dock_distance_threshold:
        return MissionState.APPROACH, "start_approach"
    return MissionState.IDLE, "holding"

if current == MissionState.APPROACH:
    if distance <= cfg.dock_distance_threshold:
        if rel_speed <= cfg.max_docking_speed and fuel >= cfg.min_fuel_for_dock:
            return MissionState.DOCKING, "enter_docking_corridor"
        return MissionState.ABORT, "approach_speed_or_fuel_violation"
    return MissionState.APPROACH, "closing_in"

if current == MissionState.DOCKING:
    if rel_speed > cfg.max_docking_speed:
        return MissionState.ABORT, "docking_speed_exceeded"
    if distance <= 0.15:
        if power >= cfg.min_power_for_sep and comms_ok:
            return MissionState.SEPARATION, "dock_complete_ready_for_sep"
        return MissionState.DOCKING, "hold_docked_waiting_safety"
    return MissionState.DOCKING, "final_alignment"

if current == MissionState.SEPARATION:
    if power < cfg.min_power_for_sep or not comms_ok:
        return MissionState.ABORT, "separation_safety_interlock_failed"
    return MissionState.SEPARATION, "separation_nominal"

return MissionState.ABORT, "abort_latched"
