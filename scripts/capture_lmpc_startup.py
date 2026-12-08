"""Read stopped H723_LMPC startup, parking and motor-current traces via CMSIS-DAP."""
import argparse
import csv
from datetime import datetime
from pathlib import Path
import re
import struct
import subprocess

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build" / "keil"
STARTUP = struct.Struct("<4I26f8h2I7f")
CURRENT = struct.Struct("<2I36f12H")
PARKING = struct.Struct("<2I12f2hf")
ARM = struct.Struct("<3I2f")
ARM_COLUMNS = ("valid", "tick_ms", "quiet_ms", "left_rim_m_s", "right_rim_m_s")
PARKING_COLUMNS = (
    "tick_ms", "flags", "theta_rad", "theta_rate_rad_s", "travel_m", "velocity_m_s",
    "phi_rad", "phi_rate_rad_s", "position_error_m", "wheel_requested_nm",
    "wheel_applied_nm", "leg_tp_nm", "parking_lean_rad", "parking_filtered_speed_m_s",
    "legacy_left_mv", "legacy_right_mv", "length_m",
)
NODES = (1, 2, 3, 5, 6, 7)
STATE = ("theta_rad", "theta_rate_rad_s", "travel_m", "velocity_m_s",
         "phi_rad", "phi_rate_rad_s")
STARTUP_COLUMNS = (
    "tick_ms", "active", "phase", "fault", *STATE,
    *("ref_" + column for column in STATE),
    "leg_l_rad", "leg_r_rad", "leg_ref_l_rad", "leg_ref_r_rad", "common_tp_nm",
    "local_tp_l_nm", "local_tp_r_nm", "sync_tp_l_nm", "sync_tp_r_nm",
    "support_l_n", "support_r_n", "length_l_m", "length_r_m", "wheel_nm",
    *(f"legacy_mv_{node}" for node in range(1, 9)),
    "ready_mask", "control_mode", "mpc_blend", "raw_wheel_l_rad_s", "raw_wheel_r_rad_s",
    *(f"joint_request_{node}_nm" for node in (1, 2, 5, 6)),
)
CURRENT_COLUMNS = (
    "tick_ms", "active_mask",
    *(f"{field}_{node}" for field in ("requested_iq_a", "actual_iq_a", "iq_ref_a",
                                    "id_a", "vd_v", "vq_v") for node in NODES),
    *(f"page{page}_age_ms_{node}" for node in NODES for page in (0, 1)),
)


def image_words(firmware_dir):
    wanted = (0x08000000, 0x08002000, 0x0801A000, 0x0802A000)
    data = {}
    upper = 0
    for line in (firmware_dir / "H723_LMPC.hex").read_text().splitlines():
        record = bytes.fromhex(line[1:])
        if record[3] == 4:
            upper = int.from_bytes(record[4:6], "big") << 16
        elif record[3] == 0:
            base = upper + int.from_bytes(record[1:3], "big")
            data.update((base + i, b) for i, b in enumerate(record[4:-1]))
    return [(a, int.from_bytes(bytes(data[a + i] for i in range(4)), "little")) for a in wanted]


def unpack_rows(log, label, decoder):
    rows = {}
    for line in log.splitlines():
        if line.startswith(label + " "):
            _, index, offset, *words = line.split()
            row = rows.setdefault(int(index), [])
            if int(offset) != len(row):
                raise RuntimeError(f"Incomplete {label} row {index}")
            row.extend(int(word, 0) for word in words)
    return [decoder.unpack(struct.pack(f"<{len(words)}I", *words)) for words in rows.values()]


def capture(firmware_dir):
    link_map = (firmware_dir / "listings" / "H723_LMPC.map").read_text()
    def address(symbol, optional=False):
        match = re.search(rf"^    {symbol}\s+(0x[0-9a-f]+)\s+Data\b", link_map, re.M)
        if not match and optional:
            return None
        if not match:
            raise RuntimeError(f"Missing map symbol {symbol}")
        return int(match[1], 16)

    startup = address("g_lmpc_startup_trace")
    current = address("g_motor_foc_dq_trace")
    control = address("g_robot_control")
    parking = address("g_balance_trace")
    arm = address("g_lmpc_motion_arm", optional=True)
    arm_read = f"set arm [read_memory {arm:#x} 32 {ARM.size // 4}]" if arm else ""
    arm_check = (f'if {{[read_memory {arm:#x} 32 {ARM.size // 4}] ne $arm}} '
                 '{error "Drive arming changed during capture"}\n'
                 'echo [linsert $arm 0 ARM 0 0]') if arm else ""
    out = firmware_dir.resolve() / datetime.now().strftime("startup-capture-%Y%m%d-%H%M%S")
    out.mkdir()
    checks = "\n".join(f'if {{[word {a:#x}] != {v:#x}}} {{error "Wrong firmware on board"}}'
                       for a, v in image_words(firmware_dir))
    cfg = f"""init
poll off
proc word {{a}} {{return [lindex [read_memory $a 32 1] 0]}}
proc row {{tag i a words}} {{
 for {{set k 0}} {{$k < $words}} {{incr k 6}} {{
  set n [expr {{$words-$k < 6 ? $words-$k : 6}}]
  echo [linsert [read_memory [expr {{$a+4*$k}}] 32 $n] 0 $tag $i $k]
 }}
}}
{checks}
if {{[word {control:#x}] != 0}} {{error "Stop via CH5 before capture"}}
set start [read_memory {startup:#x} 32 4]
set dq [read_memory {current:#x} 32 3]
set parking [read_memory {parking:#x} 32 3]
if {{[lindex $parking 0]>=512 || [lindex $parking 1]>512}} {{error "Invalid parking trace header"}}
echo [linsert $parking 0 PARKING_INFO]
{arm_read}
echo [linsert $start 0 STARTUP_INFO]
echo [linsert $dq 0 CURRENT_INFO]
if {{[lindex $start 0]>128 || [lindex $dq 1]>128}} {{error "Invalid trace lengths"}}
for {{set i 0}} {{$i<[lindex $start 0]}} {{incr i}} {{
 row STARTUP $i [expr {{{startup}+16+{STARTUP.size}*($i+1)}}] {STARTUP.size // 4}
}}
if {{[lindex $start 2]}} {{row FAULT 0 {startup+16:#x} {STARTUP.size // 4}}}
for {{set i 0}} {{$i<[lindex $dq 1]}} {{incr i}} {{
 set slot [expr {{([lindex $dq 0]+128-[lindex $dq 1]+$i)%128}}]
 row CURRENT $i [expr {{{current}+12+{CURRENT.size}*$slot}}] {CURRENT.size // 4}
}}
for {{set i 0}} {{$i<[lindex $parking 1]}} {{incr i}} {{
 set slot [expr {{([lindex $parking 0]+512-[lindex $parking 1]+$i)%512}}]
 row PARKING $i [expr {{{parking}+12+{PARKING.size}*$slot}}] {PARKING.size // 4}
}}
if {{[word {control:#x}] || [read_memory {parking:#x} 32 3] ne $parking ||
     [read_memory {startup:#x} 32 4] ne $start ||
     [read_memory {current:#x} 32 3] ne $dq}} {{error "Trace changed during capture"}}
{arm_check}
echo CAPTURE_OK
shutdown
"""
    cfg_path = out / "read.cfg"
    cfg_path.write_text(cfg, encoding="ascii")
    command = ["openocd", "-f", "interface/cmsis-dap.cfg",
               "-c", "cmsis_dap_backend hid", "-c", "transport select swd",
               "-f", "target/stm32h7x.cfg", "-c", "adapter speed 500", "-f", str(cfg_path)]
    run = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, timeout=150)
    log = out / "read.log"
    log.write_text(run.stdout, encoding="utf-8")
    if run.returncode or "CAPTURE_OK" not in run.stdout or re.search(r"^Error", run.stdout, re.M):
        raise RuntimeError(f"Capture failed. See {log}")
    for label, filename, spec, columns in (
        ("STARTUP", "startup.csv", STARTUP, STARTUP_COLUMNS),
        ("FAULT", "fault.csv", STARTUP, STARTUP_COLUMNS),
        ("CURRENT", "iq.csv", CURRENT, CURRENT_COLUMNS),
        ("PARKING", "parking.csv", PARKING, PARKING_COLUMNS),
        ("ARM", "arm.csv", ARM, ARM_COLUMNS),
    ):
        if label == "ARM" and arm is None:
            continue
        rows = unpack_rows(run.stdout, label, spec)
        with (out / filename).open("w", encoding="utf-8", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(columns)
            writer.writerows(rows)
        print(f"{filename}: {len(rows)} rows")
    print(out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--firmware-dir", type=Path, default=BUILD,
                        help="Directory containing the HEX and listings for the firmware on the board.")
    capture(parser.parse_args().firmware_dir)
