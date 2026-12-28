from dataclasses import dataclass
import math

@dataclass
class SimState:
x: float
y: float
vx: float
vy: float
fuel: float
power: float
comms_ok: bool = True

def step_physics(
state: SimState,
thrust_x: float,
thrust_y: float,
dt: float,
target_x: float = 0.0,
target_y: float = 0.0,
mu: float = 1.0,
) -> tuple[SimState, float]:
"""Advance orbital/relative motion by dt seconds and return (new_state, distance)."""
dx = target_x - state.x
dy = target_y - state.y
r2 = max(dx * dx + dy * dy, 1e-6)
r = math.sqrt(r2)

gx = mu * dx / (r2 * r)
gy = mu * dy / (r2 * r)

thrust_mag = math.hypot(thrust_x, thrust_y)
fuel_used = min(state.fuel, thrust_mag * dt * 0.05)
effective_scale = 1.0 if state.fuel > 0 else 0.0

ax = gx + thrust_x * effective_scale
ay = gy + thrust_y * effective_scale

vx = state.vx + ax * dt
vy = state.vy + ay * dt
x = state.x + vx * dt
y = state.y + vy * dt

new_state = SimState(
    x=x,
    y=y,
    vx=vx,
    vy=vy,
    fuel=max(0.0, state.fuel - fuel_used),
    power=state.power,
    comms_ok=state.comms_ok,
)
new_dist = math.hypot(target_x - x, target_y - y)
return new_state, new_dist
