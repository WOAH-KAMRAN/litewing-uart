"""
Optical flow scaling sanity check (LiteWing / Crazyflie protocol via cflib).

This script logs:
  - motion.deltaX, motion.deltaY, motion.squal
  - stateEstimate.x, stateEstimate.y, stateEstimate.z

Workflow:
  1) Power the drone, place it on a flat surface with good texture.
  2) Run the script and wait for "READY".
  3) Press ENTER to capture the start state.
  4) Slide the drone a measured distance (e.g. exactly 0.50 m) in a straight line.
  5) Press ENTER again to capture the end state.
  6) The script prints delta position from the EKF and basic flow stats.

If EKF delta position is off by a constant factor, the optical flow camera model
constants in firmware (kalman_core.c) likely need tuning (FOV/thetapix).
"""

import time
from dataclasses import dataclass

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie


# LiteWing WiFi-CRTP UDP port is 2390 (see components/drivers/general/wifi/wifi_esp32.c)
DRONE_URI = "udp://192.168.43.42:2390"
LOG_PERIOD_MS = 10  # 100 Hz log stream (helps capture flow "spikes")


@dataclass
class Sample:
    t: float = 0.0
    dx: int = 0
    dy: int = 0
    squal: int = 0
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


class Latest:
    def __init__(self) -> None:
        self.sample = Sample()
        self.count = 0
        self.squal_sum = 0
        self.dx_sum = 0
        self.dy_sum = 0

    def update(self, data: dict) -> None:
        self.count += 1
        dx = int(data.get("motion.deltaX", 0))
        dy = int(data.get("motion.deltaY", 0))
        motion = int(data.get("motion.motion", 0))
        outliers = int(data.get("motion.outlierCount", 0))
        squal = int(data.get("motion.squal", 0))
        x = float(data.get("stateEstimate.x", 0.0))
        y = float(data.get("stateEstimate.y", 0.0))
        z = float(data.get("stateEstimate.z", 0.0))

        self.sample = Sample(
            t=time.time(),
            dx=dx,
            dy=dy,
            squal=squal,
            x=x,
            y=y,
            z=z,
        )

        self.squal_sum += squal
        self.dx_sum += dx
        self.dy_sum += dy

        # Print a small heartbeat at ~5Hz to see if frames are coming in
        if (self.count % max(1, int(200 / LOG_PERIOD_MS))) == 0:
            print(
                f"live: x={x:+.3f} y={y:+.3f} z={z:.3f} | "
                f"dx={dx:+d} dy={dy:+d} motion=0x{motion:02X} squal={squal} outliers={outliers}"
            )


def main() -> None:
    cflib.crtp.init_drivers(enable_debug_driver=False)
    latest = Latest()

    with SyncCrazyflie(DRONE_URI, cf=Crazyflie(rw_cache="./cache")) as scf:
        cf = scf.cf

        lg = LogConfig(name="FlowScale", period_in_ms=LOG_PERIOD_MS)
        for name, t in [
            ("motion.deltaX", "int16_t"),
            ("motion.deltaY", "int16_t"),
            ("motion.motion", "uint8_t"),
            ("motion.outlierCount", "uint8_t"),
            ("motion.squal", "uint8_t"),
            ("stateEstimate.x", "float"),
            ("stateEstimate.y", "float"),
            ("stateEstimate.z", "float"),
        ]:
            lg.add_variable(name, t)

        def cb(_ts: int, data: dict, _lg: LogConfig) -> None:
            latest.update(data)

        lg.data_received_cb.add_callback(cb)
        cf.log.add_config(lg)
        lg.start()

        # Warmup a bit so stateEstimate is valid
        print("Warming up logs...")
        time.sleep(1.0)
        print("READY. Press ENTER to capture START.")
        input()
        start = latest.sample
        start_stats = (latest.count, latest.dx_sum, latest.dy_sum, latest.squal_sum)

        print(
            f"START: x={start.x:.3f} y={start.y:.3f} z={start.z:.3f} | "
            f"dx={start.dx} dy={start.dy} squal={start.squal}"
        )
        print("Now slide the drone a measured distance. Press ENTER to capture END.")
        input()

        end = latest.sample
        end_stats = (latest.count, latest.dx_sum, latest.dy_sum, latest.squal_sum)

        lg.stop()

    # Compute deltas
    dx_pos = end.x - start.x
    dy_pos = end.y - start.y
    dz_pos = end.z - start.z

    # Compute flow stats between captures (approx, since we used cumulative counters)
    n0, dx0, dy0, sq0 = start_stats
    n1, dx1, dy1, sq1 = end_stats
    dn = max(1, n1 - n0)
    sum_dx = dx1 - dx0
    sum_dy = dy1 - dy0
    avg_squal = (sq1 - sq0) / dn

    print("\n=== RESULT ===")
    print(f"EKF Δpos:  dx={dx_pos:.3f} m, dy={dy_pos:.3f} m, dz={dz_pos:.3f} m")
    print(f"Flow sums over window: ΣdeltaX={sum_dx}, ΣdeltaY={sum_dy}, avg squal={avg_squal:.1f}, samples={dn}")
    print("\nNotes:")
    print("- If you slide +0.50 m along one axis, EKF Δpos should be close to +0.50 m on that axis.")
    print("- If the sign is flipped, swap axis/sign in flowdeck_v1v2.c (accpx/accpy mapping).")
    print("- If the magnitude is consistently off, tune thetapix/Npix in kalman_core.c (optics model).")


if __name__ == "__main__":
    main()

