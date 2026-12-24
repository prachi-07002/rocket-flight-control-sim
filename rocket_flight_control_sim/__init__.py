"""Rocket flight control & telemetry fault monitor (simulation).

A learning simulation built December 2026: PID descent/attitude
control, noisy sensors with a simple estimator, CRC-framed
telemetry, a fault-monitor state machine, and seeded Monte Carlo
evaluation.  No real hardware, no real flight software, no
affiliation with any launch provider.
"""

from .fault_monitor import FaultMonitor, FaultThresholds, Mode
from .physics import RocketParams, RocketState, desired_descent_rate, step_physics
from .pid import PIDController
from .simulation import FAULTS, SimConfig, SimResult, run_monte_carlo, run_simulation
from .telemetry import (TelemetryPacket, TelemetryReceiver, crc16_ccitt,
                        decode_packet, encode_packet)

__all__ = [
    "FAULTS", "FaultMonitor", "FaultThresholds", "Mode",
    "PIDController", "RocketParams", "RocketState", "SimConfig",
    "SimResult", "TelemetryPacket", "TelemetryReceiver",
    "crc16_ccitt", "decode_packet", "desired_descent_rate",
    "encode_packet", "run_monte_carlo", "run_simulation",
    "step_physics",
]
