"""A small, readable PID controller.

PID = Proportional + Integral + Derivative.  Given an error
``error = setpoint - measurement`` the output is

    u = Kp * error + Ki * integral(error dt) + Kd * d(error)/dt

Two practical details matter in flight code and are implemented here:

* Output clamping -- an actuator (engine throttle, gimbal) has hard
  limits, so the output is clamped to ``[output_min, output_max]``.
* Anti-windup -- while the output is saturated, the integral term is
  not allowed to keep growing.  Without this, the integral "winds up"
  during saturation and causes a large overshoot when the error
  finally changes sign.
"""

from __future__ import annotations


class PIDController:
    """Discrete PID controller with output clamp and anti-windup."""

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        output_min: float = -float("inf"),
        output_max: float = float("inf"),
        integral_limit: float | None = None,
    ) -> None:
        if output_min > output_max:
            raise ValueError("output_min must be <= output_max")
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min = output_min
        self.output_max = output_max
        self.integral_limit = integral_limit
        self._integral = 0.0
        self._prev_error: float | None = None

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = None

    @property
    def integral(self) -> float:
        return self._integral

    def update(self, error: float, dt: float) -> float:
        """Return the control output for ``error`` over timestep ``dt``."""
        if dt <= 0:
            raise ValueError("dt must be positive")

        derivative = 0.0
        if self._prev_error is not None:
            derivative = (error - self._prev_error) / dt

        # Tentative integral; committed only if it does not push an
        # already-saturated output further into saturation.
        new_integral = self._integral + error * dt
        if self.integral_limit is not None:
            new_integral = max(-self.integral_limit,
                               min(self.integral_limit, new_integral))

        output = (self.kp * error
                  + self.ki * new_integral
                  + self.kd * derivative)
        clamped = max(self.output_min, min(self.output_max, output))

        saturated_high = output > self.output_max and error > 0
        saturated_low = output < self.output_min and error < 0
        if not (saturated_high or saturated_low):
            self._integral = new_integral
        # If saturated, keep the old integral (anti-windup) and
        # recompute the output with it so the returned value is
        # consistent with the stored state.
        else:
            output = (self.kp * error
                      + self.ki * self._integral
                      + self.kd * derivative)
            clamped = max(self.output_min, min(self.output_max, output))

        self._prev_error = error
        return clamped
