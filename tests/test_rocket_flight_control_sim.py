"""Tests: PID, physics, CRC/telemetry, fault monitor, simulation, MC.

Run from the project root:  python3 -m unittest discover -s tests -v
"""

import math
import unittest

from rocket_flight_control_sim import (
    FaultMonitor, Mode, PIDController, RocketState, SimConfig,
    TelemetryPacket, TelemetryReceiver, crc16_ccitt, decode_packet,
    desired_descent_rate, encode_packet, run_monte_carlo,
    run_simulation, step_physics,
)


def healthy_kwargs(**over):
    kw = dict(alt_baro_m=50.0, alt_radar_m=50.2, motor_temp_c=50.0,
              battery_v=24.0, theta_rad=0.02, vz_m_s=-5.0, h_m=50.0)
    kw.update(over)
    return kw


class TestPID(unittest.TestCase):
    def test_proportional_only(self):
        pid = PIDController(kp=2.0, ki=0.0, kd=0.0)
        self.assertAlmostEqual(pid.update(3.0, 0.1), 6.0)

    def test_output_clamped(self):
        pid = PIDController(kp=100.0, ki=0.0, kd=0.0,
                            output_min=-1.0, output_max=1.0)
        self.assertEqual(pid.update(10.0, 0.1), 1.0)
        self.assertEqual(pid.update(-10.0, 0.1), -1.0)

    def test_anti_windup_stops_integral_growth_when_saturated(self):
        pid = PIDController(kp=0.0, ki=1.0, kd=0.0,
                            output_min=-1.0, output_max=1.0)
        for _ in range(100):
            pid.update(10.0, 0.1)     # deeply saturated the whole time
        self.assertLess(pid.integral, 2.0)

    def test_derivative_responds_to_error_change(self):
        pid = PIDController(kp=0.0, ki=0.0, kd=1.0)
        self.assertEqual(pid.update(0.0, 0.1), 0.0)   # no history yet
        self.assertAlmostEqual(pid.update(1.0, 0.1), 10.0)

    def test_rejects_nonpositive_dt(self):
        pid = PIDController(1.0, 0.0, 0.0)
        with self.assertRaises(ValueError):
            pid.update(1.0, 0.0)


class TestPhysics(unittest.TestCase):
    def test_hover_thrust_holds_altitude(self):
        state = RocketState(h=50.0, vz=0.0, theta=0.0, omega=0.0)
        hover = 50.0 * 9.81
        for _ in range(50):
            state = step_physics(state, hover, 0.0, 0.02)
        self.assertAlmostEqual(state.h, 50.0, delta=0.5)
        self.assertAlmostEqual(state.vz, 0.0, delta=0.5)

    def test_no_thrust_falls(self):
        state = RocketState(h=50.0, vz=0.0, theta=0.0, omega=0.0)
        state = step_physics(state, 0.0, 0.0, 0.1)
        self.assertLess(state.vz, -0.8)       # gravity, minus a little drag
        self.assertLess(state.h, 50.0)

    def test_gimbal_torque_sign(self):
        state = RocketState(h=50.0, vz=0.0, theta=0.0, omega=0.0)
        pos = step_physics(state, 800.0, 0.1, 0.02)
        neg = step_physics(state, 800.0, -0.1, 0.02)
        self.assertGreater(pos.omega, 0.0)
        self.assertLess(neg.omega, 0.0)

    def test_altitude_never_negative(self):
        state = RocketState(h=0.1, vz=-20.0, theta=0.0, omega=0.0)
        state = step_physics(state, 0.0, 0.0, 0.1)
        self.assertEqual(state.h, 0.0)
        self.assertTrue(state.landed)

    def test_descent_profile_slows_near_ground(self):
        self.assertLess(desired_descent_rate(120.0),
                        desired_descent_rate(10.0))
        self.assertAlmostEqual(desired_descent_rate(0.0), -0.8)


class TestTelemetry(unittest.TestCase):
    def packet(self, seq=7):
        return TelemetryPacket(seq=seq, t_ms=1234, h=42.5, vz=-3.25,
                               theta=0.05, battery_v=24.1,
                               motor_temp_c=55.0, mode=1)

    def test_crc_known_vector(self):
        # CRC-16/CCITT-FALSE check value for ASCII "123456789".
        self.assertEqual(crc16_ccitt(b"123456789"), 0x29B1)

    def test_round_trip(self):
        pkt = decode_packet(encode_packet(self.packet()))
        self.assertIsNotNone(pkt)
        self.assertEqual(pkt.seq, 7)
        self.assertAlmostEqual(pkt.h, 42.5, places=4)
        self.assertEqual(pkt.mode, 1)

    def test_corrupt_packet_rejected(self):
        frame = bytearray(encode_packet(self.packet()))
        frame[10] ^= 0xFF
        self.assertIsNone(decode_packet(bytes(frame)))

    def test_truncated_packet_rejected(self):
        frame = encode_packet(self.packet())
        self.assertIsNone(decode_packet(frame[:5]))

    def test_receiver_counts_drops_and_corruption(self):
        rx = TelemetryReceiver()
        rx.receive(encode_packet(self.packet(seq=0)))
        rx.receive(encode_packet(self.packet(seq=3)))   # 1,2 dropped
        bad = bytearray(encode_packet(self.packet(seq=4)))
        bad[8] ^= 0x01
        rx.receive(bytes(bad))
        self.assertEqual(rx.received, 2)
        self.assertEqual(rx.dropped, 2)
        self.assertEqual(rx.corrupt, 1)


class TestFaultMonitor(unittest.TestCase):
    def test_healthy_stays_nominal(self):
        mon = FaultMonitor()
        self.assertIs(mon.update(0.0, **healthy_kwargs()), Mode.NOMINAL)
        self.assertEqual(mon.transitions, [])

    def test_disagreement_degrades_then_aborts(self):
        mon = FaultMonitor()
        self.assertIs(mon.update(1.0, **healthy_kwargs(alt_baro_m=58.0)),
                      Mode.DEGRADED)
        self.assertIs(mon.update(2.0, **healthy_kwargs(alt_baro_m=80.0)),
                      Mode.ABORT_SAFE)
        self.assertEqual(len(mon.transitions), 2)

    def test_escalation_is_one_way(self):
        mon = FaultMonitor()
        mon.update(1.0, **healthy_kwargs(motor_temp_c=130.0))
        self.assertIs(mon.mode, Mode.ABORT_SAFE)
        # Healthy again afterwards: still ABORT/SAFE, by design.
        self.assertIs(mon.update(2.0, **healthy_kwargs()), Mode.ABORT_SAFE)

    def test_low_battery_and_attitude_thresholds(self):
        mon = FaultMonitor()
        self.assertIs(mon.update(0.0, **healthy_kwargs(battery_v=21.0)),
                      Mode.DEGRADED)
        mon2 = FaultMonitor()
        self.assertIs(mon2.update(0.0, **healthy_kwargs(theta_rad=0.8)),
                      Mode.ABORT_SAFE)


class TestSimulation(unittest.TestCase):
    def test_nominal_landing_succeeds_without_false_alarm(self):
        r = run_simulation(SimConfig(seed=42))
        self.assertTrue(r.landed)
        self.assertTrue(r.success)
        self.assertIs(r.final_mode, Mode.NOMINAL)
        self.assertLessEqual(abs(r.touchdown_vz_m_s), 2.5)
        self.assertLessEqual(abs(math.degrees(r.touchdown_theta_rad)), 10.0)

    def test_baro_bias_detected_immediately(self):
        r = run_simulation(SimConfig(seed=42, fault="baro_bias"))
        self.assertIs(r.final_mode, Mode.ABORT_SAFE)
        self.assertIsNotNone(r.fault_detection_delay_s)
        self.assertLess(r.fault_detection_delay_s, 0.1)

    def test_packet_loss_visible_in_telemetry_stats(self):
        nominal = run_simulation(SimConfig(seed=42))
        lossy = run_simulation(SimConfig(seed=42, fault="packet_loss"))
        self.assertGreater(lossy.telemetry_dropped,
                           nominal.telemetry_dropped + 20)
        self.assertGreater(lossy.telemetry_corrupt, 0)
        self.assertTrue(lossy.success)   # telemetry loss != flight loss

    def test_unknown_fault_rejected(self):
        with self.assertRaises(ValueError):
            run_simulation(SimConfig(fault="explode"))

    def test_monte_carlo_deterministic(self):
        a = run_monte_carlo(n=12, seed=99)
        b = run_monte_carlo(n=12, seed=99)
        self.assertEqual(a["success_rate"], b["success_rate"])
        self.assertAlmostEqual(a["touchdown_vz_abs_mean"],
                               b["touchdown_vz_abs_mean"], places=9)

    def test_monte_carlo_nominal_mostly_succeeds(self):
        mc = run_monte_carlo(n=40, seed=1234)
        self.assertGreaterEqual(mc["success_rate"], 0.9)
        self.assertEqual(mc["false_alarm_rate"], 0.0)


if __name__ == "__main__":
    unittest.main()
