"""Simplified rocket descent physics (simulation only).

State:
    h      altitude above the landing pad [m], h >= 0
    vz     vertical velocity [m/s], positive up
    theta  attitude angle from vertical [rad]
    omega  angular rate [rad/s]

Forces / torques modelled:
    gravity          -m*g
    thrust           T along the body axis; vertical component
                     T*cos(theta).  Gimbaling the engine by angle
                     ``delta`` produces a restoring/steering torque
                     approx. T * lever_arm * sin(delta).
    drag             -k * vz * |vz|   (quadratic, vertical only)
    wind             a vertical gust acceleration and a torque
                     disturbance, supplied by the caller.

This is deliberately a 1D-plus-attitude model: no horizontal
translation, no thrust lag, no flexible-body modes, constant mass.
It is a learning simulation, not flight software and not a model of
any real vehicle.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

GRAVITY = 9.81  # m/s^2


@dataclass
class RocketParams:
    mass_kg: float = 50.0
    inertia_kg_m2: float = 120.0
    lever_arm_m: float = 1.2        # gimbal pivot to centre of mass
    drag_k: float = 0.35            # quadratic drag coefficient
    max_thrust_n: float = 1400.0    # ~2.85 x hover thrust (m*g = 490 N)
    angular_damping: float = 18.0   # N*m per rad/s


@dataclass
class RocketState:
    h: float = 120.0
    vz: float = -18.0
    theta: float = 0.08
    omega: float = 0.0

    @property
    def landed(self) -> bool:
        return self.h <= 0.0


def step_physics(
    state: RocketState,
    thrust_n: float,
    gimbal_rad: float,
    dt: float,
    params: RocketParams | None = None,
    wind_accel_m_s2: float = 0.0,
    wind_torque_nm: float = 0.0,
) -> RocketState:
    """Advance the state by one timestep (semi-implicit Euler).

    Semi-implicit (symplectic) Euler updates velocity first and then
    uses the *new* velocity to update position; it is more stable
    than explicit Euler for oscillatory systems at the same dt.
    """
    if dt <= 0:
        raise ValueError("dt must be positive")
    p = params or RocketParams()
    thrust = max(0.0, min(p.max_thrust_n, thrust_n))

    # Vertical dynamics.
    drag_force = -p.drag_k * state.vz * abs(state.vz)
    az = (thrust * math.cos(state.theta)
          - p.mass_kg * GRAVITY
          + drag_force) / p.mass_kg + wind_accel_m_s2
    vz_new = state.vz + az * dt
    h_new = state.h + vz_new * dt

    # Attitude dynamics: gimbal torque + wind torque - damping.
    # Sign convention: positive gimbal produces positive torque.
    # The attitude PID therefore commands a negative gimbal when
    # theta is positive (see simulation.py).
    torque = (thrust * p.lever_arm_m * math.sin(gimbal_rad)
              + wind_torque_nm
              - p.angular_damping * state.omega)
    alpha = torque / p.inertia_kg_m2
    omega_new = state.omega + alpha * dt
    theta_new = state.theta + omega_new * dt

    if h_new <= 0.0:
        h_new = 0.0
    return replace(state, h=h_new, vz=vz_new,
                   theta=theta_new, omega=omega_new)


def desired_descent_rate(h: float) -> float:
    """Target vertical velocity [m/s] as a function of altitude.

    A guidance profile: descend fast when high, slow down as the pad
    approaches, and arrive at about -0.8 m/s.  The vertical PID
    tracks this profile rather than a single fixed setpoint, which
    is how real landing guidance is usually structured.
    """
    return -min(14.0, max(0.8, 0.22 * max(h, 0.0)))
