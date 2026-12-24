"""Demo: one nominal landing, every fault scenario, Monte Carlo.

Run:  python3 demo.py
Simulation only -- simplified physics, no real hardware.
"""

import math
import time

from rocket_flight_control_sim import (FAULTS, SimConfig, run_monte_carlo,
                                       run_simulation)


def show(label, r):
    trans = "; ".join(f"{t:.1f}s->{m.name} ({why})"
                      for t, m, why in r.transitions) or "none"
    print(f"{label:<16} landed={r.landed!s:<5} success={r.success!s:<5} "
          f"t={r.flight_time_s:5.1f}s  td_vz={r.touchdown_vz_m_s:+.2f} m/s  "
          f"td_theta={math.degrees(r.touchdown_theta_rad):+.1f} deg  "
          f"mode={r.final_mode.name}")
    print(f"{'':<16} transitions: {trans}")
    if r.fault_detection_delay_s is not None:
        print(f"{'':<16} fault detection delay: "
              f"{r.fault_detection_delay_s:.2f} s")
    print(f"{'':<16} telemetry sent={r.telemetry_sent} "
          f"received={r.telemetry_received} dropped={r.telemetry_dropped} "
          f"corrupt_rejected={r.telemetry_corrupt}")


def main():
    start = time.time()
    print("Rocket Flight Control & Telemetry Fault Monitor (simulation)")
    print("=" * 72)
    print("\n1) Nominal landing (seed 42)")
    show("nominal", run_simulation(SimConfig(seed=42)))

    print("\n2) Fault injection (fault starts at t=4.0 s, seed 42)")
    for fault in FAULTS:
        if fault == "none":
            continue
        show(fault, run_simulation(SimConfig(seed=42, fault=fault)))

    print("\n3) Monte Carlo, nominal (200 seeded runs)")
    mc = run_monte_carlo(n=200, seed=1234, fault="none")
    print(f"  landing success rate      : {mc['success_rate']:.1%} "
          f"({int(mc['success_rate'] * mc['n'])}/{mc['n']})")
    print(f"  touchdown |vz| mean / p95 : "
          f"{mc['touchdown_vz_abs_mean']:.2f} / "
          f"{mc['touchdown_vz_abs_p95']:.2f} m/s")
    print(f"  touchdown |theta| mean/p95: "
          f"{mc['touchdown_theta_abs_deg_mean']:.1f} / "
          f"{mc['touchdown_theta_abs_deg_p95']:.1f} deg")
    print(f"  mean flight time          : {mc['mean_flight_time_s']:.1f} s")
    print(f"  false alarm rate          : {mc['false_alarm_rate']:.1%}")

    print("\n4) Monte Carlo, barometer bias fault (100 seeded runs)")
    mc_f = run_monte_carlo(n=100, seed=777, fault="baro_bias")
    print(f"  fault detected            : {mc_f['fault_detected_rate']:.1%}")
    print(f"  mean detection delay      : "
          f"{mc_f['mean_detection_delay_s']:.2f} s")
    print(f"  landing success rate      : {mc_f['success_rate']:.1%}")

    print(f"\nDemo wall time: {time.time() - start:.1f} s")


if __name__ == "__main__":
    main()
