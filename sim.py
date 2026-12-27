from dataclasses import dataclass
import math

from physics import SimState, step_physics
from state_machine import MissionState, SafetyConfig, decide_next_state

@dataclass
class StepLog:
step: int
state: MissionState
reason: str
distance: float
rel_speed: float
fuel: float
power: float

def run_simulation(
initial_state: SimState,
steps: int = 120,
dt: float = 0.5,
thrust_gain: float = 0.35,
cfg: SafetyConfig = SafetyConfig(),
) -> list[StepLog]:
state = initial_state
mission_state = MissionState.IDLE
logs: list[StepLog] = []

for i in range(steps):
    dx = -state.x
    dy = -state.y
    dist = math.hypot(dx, dy)
    rel_speed = math.hypot(state.vx, state.vy)

    mission_state, reason = decide_next_state(
        current=mission_state,
        distance=dist,
        rel_speed=rel_speed,
        fuel=state.fuel,
        power=state.power,
        comms_ok=state.comms_ok,
        cfg=cfg,
    )

    if mission_state in (MissionState.APPROACH, MissionState.DOCKING) and dist > 1e-6:
        ux, uy = dx / dist, dy / dist
        desired_vx = ux * (0.25 if mission_state == MissionState.DOCKING else 0.8)
        desired_vy = uy * (0.25 if mission_state == MissionState.DOCKING else 0.8)
        thrust_x = (desired_vx - state.vx) * thrust_gain
        thrust_y = (desired_vy - state.vy) * thrust_gain
    elif mission_state == MissionState.SEPARATION and dist > 1e-6:
        ux, uy = -dx / dist, -dy / dist
        thrust_x, thrust_y = ux * 0.4, uy * 0.4
    else:
        thrust_x = -state.vx * 0.5
        thrust_y = -state.vy * 0.5

    state, new_dist = step_physics(state, thrust_x, thrust_y, dt)
    new_speed = math.hypot(state.vx, state.vy)

    logs.append(
        StepLog(
            step=i,
            state=mission_state,
            reason=reason,
            distance=new_dist,
            rel_speed=new_speed,
            fuel=state.fuel,
            power=state.power,
        )
    )

    if mission_state == MissionState.ABORT:
        break

return logs
