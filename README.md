Orbital Docking Simulator
Modular Tier-1 Python simulation for autonomous orbital rendezvous, docking, and safety-gated mission control.
Architecture
physics.py: SimState dataclass and step_physics() for relative orbital motion, gravity, thrust scaling, and fuel depletion.
state_machine.py: Deterministic MissionState enum (IDLE, APPROACH, DOCKING, SEPARATION, ABORT), SafetyConfig, and decide_next_state() interlocks.
sim.py: StepLog and run_simulation() orchestrating closed-loop guidance, physics stepping, telemetry logging, and abort latching.
Safety & Verification
Enforces communication-loss aborts during active maneuvers, fuel-depletion latches, docking speed/fuel gates, and separation power interlocks.

Disclaimer
Educational Tier-1 simulation prototype for architectural review; not intended for flight hardware or real-world orbital operations.
