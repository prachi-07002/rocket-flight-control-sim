"""Fault-monitor state machine: NOMINAL -> DEGRADED -> ABORT/SAFE.

Design rules worth being able to defend:

* Escalation is one-way within a flight.  Once DEGRADED you do not
  silently return to NOMINAL, and ABORT/SAFE is terminal.  Real
  flight software is conservative in exactly this way: a fault that
  "went away" may be intermittent.
* Thresholds come in pairs: a warning level (DEGRADED -- keep flying,
  trust the healthy sensor, limit descent rate) and a hard level
  (ABORT/SAFE -- stop trusting the descent profile, command a slow
  controlled descent on the healthiest available estimate).
* Every transition records the time and the reason, so a post-flight
  log can answer "when did it degrade, and why?" -- that is what
  makes fault-detection delay measurable.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class Mode(Enum):
    NOMINAL = 0
    DEGRADED = 1
    ABORT_SAFE = 2


@dataclass
class FaultThresholds:
    # Altitude-sensor disagreement |barometer - radar| [m]
    disagreement_warn_m: float = 6.0
    disagreement_abort_m: float = 18.0
    # Motor temperature [deg C]
    temp_warn_c: float = 90.0
    temp_abort_c: float = 115.0
    # Battery voltage [V] (low is bad)
    battery_warn_v: float = 22.0
    battery_abort_v: float = 19.5
    # Attitude magnitude [rad]  (~20 deg / ~35 deg)
    attitude_warn_rad: float = 0.35
    attitude_abort_rad: float = 0.61
    # Descent speed magnitude [m/s] when below 30 m
    descent_warn_m_s: float = 9.0
    descent_abort_m_s: float = 14.0


@dataclass
class FaultMonitor:
    thresholds: FaultThresholds = field(default_factory=FaultThresholds)
    mode: Mode = Mode.NOMINAL
    transitions: list[tuple[float, Mode, str]] = field(default_factory=list)

    def _escalate(self, t: float, new_mode: Mode, reason: str) -> Mode:
        if new_mode.value > self.mode.value:
            self.mode = new_mode
            self.transitions.append((t, new_mode, reason))
        return self.mode

    def update(
        self,
        t: float,
        *,
        alt_baro_m: float,
        alt_radar_m: float,
        motor_temp_c: float,
        battery_v: float,
        theta_rad: float,
        vz_m_s: float,
        h_m: float,
    ) -> Mode:
        th = self.thresholds
        disagreement = abs(alt_baro_m - alt_radar_m)

        # Hard (ABORT/SAFE) checks first.
        if disagreement > th.disagreement_abort_m:
            return self._escalate(t, Mode.ABORT_SAFE,
                                  f"sensor disagreement {disagreement:.1f} m")
        if motor_temp_c > th.temp_abort_c:
            return self._escalate(t, Mode.ABORT_SAFE,
                                  f"motor overtemp {motor_temp_c:.0f} C")
        if battery_v < th.battery_abort_v:
            return self._escalate(t, Mode.ABORT_SAFE,
                                  f"battery low {battery_v:.1f} V")
        if abs(theta_rad) > th.attitude_abort_rad:
            return self._escalate(t, Mode.ABORT_SAFE,
                                  f"attitude {theta_rad:.2f} rad")
        if h_m < 30.0 and vz_m_s < -th.descent_abort_m_s:
            return self._escalate(t, Mode.ABORT_SAFE,
                                  f"descent {vz_m_s:.1f} m/s below 30 m")

        # Warning (DEGRADED) checks.
        if disagreement > th.disagreement_warn_m:
            return self._escalate(t, Mode.DEGRADED,
                                  f"sensor disagreement {disagreement:.1f} m")
        if motor_temp_c > th.temp_warn_c:
            return self._escalate(t, Mode.DEGRADED,
                                  f"motor temp {motor_temp_c:.0f} C")
        if battery_v < th.battery_warn_v:
            return self._escalate(t, Mode.DEGRADED,
                                  f"battery {battery_v:.1f} V")
        if abs(theta_rad) > th.attitude_warn_rad:
            return self._escalate(t, Mode.DEGRADED,
                                  f"attitude {theta_rad:.2f} rad")
        if h_m < 30.0 and vz_m_s < -th.descent_warn_m_s:
            return self._escalate(t, Mode.DEGRADED,
                                  f"descent {vz_m_s:.1f} m/s below 30 m")
        return self.mode
