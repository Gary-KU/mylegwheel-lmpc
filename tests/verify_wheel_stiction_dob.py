"""Verify 32.5 mm wheel radius, per-wheel momentum DOB, and ParkingStiction compensation."""

from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]

STICTION_TEST_C = r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "wheel_leg_config.h"
#include "parking_stiction.h"

int main(void) {
    assert(fabsf(WHEEL_RADIUS_M - 0.0325f) < 1e-6f);

    ParkingStiction st = {0};
    ParkingStictionSample sample = {
        .angle_rad = 1.0f,
        .speed_rad_s = 0.0f,
        .actual_iq_a = 0.0f,
        .tick_ms = 100U,
        .frame_count = 1U,
    };

    /* Stalled wheel with meaningful base torque should ramp up assist in torque direction. */
    float boost = 0.0f;
    for (unsigned step = 0U; step < 15U; ++step) {
        sample.tick_ms += 2U;
        sample.frame_count += 1U;
        boost = ParkingStiction_Update(&st, &sample, 0.010f, 0.130f, 0.020f, 2U);
    }
    assert(boost > 0.005f && boost <= PARK_STICTION_MAX_NM + 1e-6f);

    /* Once wheel breaks free and moves, assist must drop to zero. */
    sample.tick_ms += 2U;
    sample.frame_count += 1U;
    sample.angle_rad += 0.010f;
    sample.speed_rad_s = 0.30f;
    for (unsigned step = 0U; step < 15U; ++step) {
        sample.tick_ms += 2U;
        sample.frame_count += 1U;
        boost = ParkingStiction_Update(&st, &sample, 0.010f, 0.130f, 0.020f, 2U);
    }
    assert(fabsf(boost) < 1e-6f);

    /* Stalled wheel held past PARK_STICTION_BOOST_MS must exhaust and fade back to zero. */
    st = (ParkingStiction){0};
    sample.angle_rad = 2.0f;
    sample.speed_rad_s = 0.0f;
    sample.tick_ms = 500U;
    float peak = 0.0f;
    for (unsigned step = 0U; step < 80U; ++step) {
        sample.tick_ms += 2U;
        sample.frame_count += 1U;
        boost = ParkingStiction_Update(&st, &sample, -0.010f, -0.130f, 0.020f, 2U);
        if (boost < peak) peak = boost;
    }
    assert(peak < -0.005f);
    assert(fabsf(boost) < 1e-6f);
    printf("PASS: ParkingStiction unit checks (32.5 mm wheel)\n");
    return 0;
}
"""

DOB_TEST_C = r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "wheel_leg_config.h"

int main(void) {
    assert(BALANCE_WHEEL_DOB_ENABLE == 1U);
    assert(fabsf(BALANCE_WHEEL_DOB_BW_RAD_S - 12.0f) < 1e-6f);
    assert(fabsf(BALANCE_WHEEL_DOB_INERTIA_KG_M2 - 0.0008f) < 1e-7f);
    assert(fabsf(BALANCE_WHEEL_DOB_LIMIT_NM - 0.015f) < 1e-7f);
    assert(fabsf(BALANCE_WHEEL_DOB_GAIN - 0.85f) < 1e-6f);

    /* Simulate independent per-wheel momentum DOB with left wheel stuck under 0.020 Nm load. */
    float z[2] = {0.0f, 0.0f};
    float dob_side[2] = {0.0f, 0.0f};
    const float dt = 0.002f;
    const float g = BALANCE_WHEEL_DOB_BW_RAD_S;
    const float alpha = -expm1f(-g * dt);
    const float applied[2] = {0.020f, 0.0f};
    const float speed[2] = {0.0f, 0.0f};

    for (unsigned step = 0U; step < 400U; ++step) {
        for (unsigned side = 0U; side < 2U; ++side) {
            const float momentum = g * BALANCE_WHEEL_DOB_INERTIA_KG_M2 * speed[side];
            float z_next = z[side] + alpha * ((applied[side] + momentum) - z[side]);
            float dist = z_next - momentum;
            if (dist > BALANCE_WHEEL_DOB_LIMIT_NM) dist = BALANCE_WHEEL_DOB_LIMIT_NM;
            if (dist < -BALANCE_WHEEL_DOB_LIMIT_NM) dist = -BALANCE_WHEEL_DOB_LIMIT_NM;
            z[side] = dist + momentum;
            dob_side[side] = BALANCE_WHEEL_DOB_GAIN * dist;
        }
    }
    const float expected_cap = BALANCE_WHEEL_DOB_GAIN * BALANCE_WHEEL_DOB_LIMIT_NM;
    assert(fabsf(dob_side[0] - expected_cap) < 1e-4f);
    assert(fabsf(dob_side[1]) < 1e-6f);
    printf("PASS: per-wheel momentum DOB unit checks (cap=%.5f Nm)\n", expected_cap);
    return 0;
}
"""


def run_c(code: str, defines: list[str]) -> None:
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "test.c"
        exe = Path(tmp) / "test.exe"
        src.write_text(code, encoding="utf-8")
        cmd = [
            "gcc",
            "-std=c99",
            "-O2",
            "-Wall",
            "-Wextra",
            f"-I{ROOT / 'App/Tasks/Inc'}",
            f"-I{ROOT / 'Control/WheelLeg/Inc'}",
            *defines,
            str(src),
            "-lm",
            "-o",
            str(exe),
        ]
        subprocess.run(cmd, check=True)
        subprocess.run([str(exe)], check=True)


def main() -> None:
    run_c(STICTION_TEST_C, ["-DBALANCE_WHEEL_DOB_ENABLE=0"])
    run_c(DOB_TEST_C, ["-DBALANCE_WHEEL_DOB_ENABLE=1"])
    print("PASS: verify_wheel_stiction_dob")


if __name__ == "__main__":
    main()
