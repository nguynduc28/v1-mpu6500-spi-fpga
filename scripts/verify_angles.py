"""Golden-reference mathematical verification for Topic V1 (CORDIC + Complementary Filter)."""
import csv
import math
import sys
from pathlib import Path


def wrap_deg(angle: float) -> float:
    while angle > 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


def main() -> int:
    csv_path = Path("sim/logs/sim_angles.csv")
    if not csv_path.exists():
        print(f"ERROR: {csv_path} not found", file=sys.stderr)
        return 1

    roll_state = 0.0
    pitch_state = 0.0
    initialized = False
    max_roll_err = 0.0
    max_pitch_err = 0.0
    row_count = 0

    with csv_path.open("r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            row_count += 1
            ax = int(row["ax"])
            ay = int(row["ay"])
            az = int(row["az"])
            gx = int(row["gx"])
            gy = int(row["gy"])
            filter_en = int(row["filter_en"])
            alpha_sel = int(row["alpha_sel"])
            rtl_roll = int(row["roll_q9_7"]) / 128.0
            rtl_pitch = int(row["pitch_q9_7"]) / 128.0

            roll_acc = math.degrees(math.atan2(ay, az))
            yz_mag = math.hypot(ay, az)
            pitch_acc = math.degrees(math.atan2(-ax, yz_mag))

            shift_map = {0: 4, 1: 5, 2: 6, 3: 7}
            alpha_inv = 1 << shift_map.get(alpha_sel, 5)

            if not initialized or filter_en == 0:
                roll_state = roll_acc
                pitch_state = pitch_acc
                initialized = True
            else:
                dt = 0.01
                roll_pred = wrap_deg(roll_state + (gx / 131.0) * dt)
                pitch_pred = wrap_deg(pitch_state + (gy / 131.0) * dt)
                roll_err_step = wrap_deg(roll_acc - roll_pred)
                pitch_err_step = wrap_deg(pitch_acc - pitch_pred)
                roll_state = wrap_deg(roll_pred + roll_err_step / alpha_inv)
                pitch_state = wrap_deg(pitch_pred + pitch_err_step / alpha_inv)

            r_err = abs(wrap_deg(rtl_roll - roll_state))
            p_err = abs(wrap_deg(rtl_pitch - pitch_state))
            max_roll_err = max(max_roll_err, r_err)
            max_pitch_err = max(max_pitch_err, p_err)

    print(f"Verified {row_count} samples against IEEE-754 floating-point golden reference:")
    print(f"  Max |Roll  RTL - Float| = {max_roll_err:.4f} deg")
    print(f"  Max |Pitch RTL - Float| = {max_pitch_err:.4f} deg")

    if row_count == 0 or max_roll_err > 0.25 or max_pitch_err > 0.25:
        print("FAIL: Angle mismatch exceeded 0.25 deg!")
        return 1
    print("GOLDEN VERIFICATION: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
