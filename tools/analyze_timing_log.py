import csv
import sys
from pathlib import Path

# STM32 system clock.
# Your current clock configuration is 96 MHz assuming the usual
# 8 MHz HSE bypass clock.
DWT_CLOCK_HZ = 96_000_000

UINT32_MOD = 2**32


def u32_delta(new, old):
    """
    Unsigned 32-bit subtraction.
    Correct across DWT CYCCNT wraparound.
    """
    return (new - old) & 0xFFFFFFFF


def cycles_to_us(cycles):
    return (cycles * 1_000_000.0) / DWT_CLOCK_HZ


def load_log(filename):
    rows = []

    with open(filename, "r", newline="") as f:
        lines = f.readlines()

    header_index = None

    for i, line in enumerate(lines):
        if line.startswith(
            "cycle,sync_req,sync_tx,x1_rx,x2_rx,x1_pos,x2_pos,flags"
        ):
            header_index = i
            break

    if header_index is None:
        raise ValueError("Could not find timing-log CSV header.")

    reader = csv.DictReader(lines[header_index:])

    for row in reader:
        if row["cycle"].startswith("LOG_END"):
            break

        try:
            rows.append(
                {
                    "cycle": int(row["cycle"]),
                    "sync_req": int(row["sync_req"]),
                    "sync_tx": int(row["sync_tx"]),
                    "x1_rx": int(row["x1_rx"]),
                    "x2_rx": int(row["x2_rx"]),
                    "x1_pos": int(row["x1_pos"]),
                    "x2_pos": int(row["x2_pos"]),
                    "flags": int(row["flags"]),
                    "target_valid_mask": int(row.get("target_valid_mask") or 0),
                    "x_target": int(row["x_target"]) if int(row.get("target_valid_mask") or 0) & 1 else None,
                    "z_target": int(row["z_target"]) if int(row.get("target_valid_mask") or 0) & 2 else None,
                }
            )
        except (ValueError, TypeError):
            continue

    return rows


def mean(values):
    if not values:
        return 0.0
    return sum(values) / len(values)


def percentile(values, p):
    if not values:
        return 0.0

    values = sorted(values)

    index = (len(values) - 1) * p
    lower = int(index)
    upper = min(lower + 1, len(values) - 1)

    fraction = index - lower

    return (
        values[lower] * (1.0 - fraction)
        + values[upper] * fraction
    )


def print_stats(name, values, unit="us"):
    if not values:
        print(f"{name}: no data")
        return

    print(
        f"{name}: "
        f"min={min(values):.3f} {unit}, "
        f"avg={mean(values):.3f} {unit}, "
        f"p99={percentile(values, 0.99):.3f} {unit}, "
        f"max={max(values):.3f} {unit}"
    )


def analyze(rows):
    if len(rows) < 2:
        print("Not enough records to analyze.")
        return

    periods_us = []
    sync_tx_us = []
    x1_delay_us = []
    x2_delay_us = []
    skew_us = []
    position_diff = []

    missing_cycles = 0

    previous = rows[0]

    for row in rows:
        sync_tx_us.append(
            cycles_to_us(
                u32_delta(
                    row["sync_tx"],
                    row["sync_req"]
                )
            )
        )

        x1_delay_us.append(
            cycles_to_us(
                u32_delta(
                    row["x1_rx"],
                    row["sync_req"]
                )
            )
        )

        x2_delay_us.append(
            cycles_to_us(
                u32_delta(
                    row["x2_rx"],
                    row["sync_req"]
                )
            )
        )

        # Signed X2-X1 arrival skew.
        raw_skew = u32_delta(
            row["x2_rx"],
            row["x1_rx"]
        )

        if raw_skew >= 0x80000000:
            raw_skew -= UINT32_MOD

        skew_us.append(
            cycles_to_us(raw_skew)
        )

        position_diff.append(
            row["x2_pos"] - row["x1_pos"]
        )

        if row is not rows[0]:
            period_cycles = u32_delta(
                row["sync_req"],
                previous["sync_req"]
            )

            periods_us.append(
                cycles_to_us(period_cycles)
            )

            cycle_gap = (
                row["cycle"]
                - previous["cycle"]
            )

            if cycle_gap > 1:
                missing_cycles += cycle_gap - 1

        previous = row

    print()
    print("======================================")
    print(" STM32 CANopen Stage 2b Timing Results")
    print("======================================")
    print()

    print(f"Records:        {len(rows)}")
    print(f"First cycle:    {rows[0]['cycle']}")
    print(f"Last cycle:     {rows[-1]['cycle']}")
    print(f"Missing cycles: {missing_cycles}")
    print()

    print_stats(
        "SYNC period",
        periods_us
    )

    if periods_us:
        nominal_period = mean(periods_us)

        jitter = [
            period - nominal_period
            for period in periods_us
        ]

        abs_jitter = [
            abs(value)
            for value in jitter
        ]

        print(
            f"SYNC nominal measured period: "
            f"{nominal_period:.3f} us"
        )

        print_stats(
            "SYNC absolute jitter",
            abs_jitter
        )

    print()

    print_stats(
        "SYNC request -> TX complete",
        sync_tx_us
    )

    print_stats(
        "SYNC -> X1 TPDO2",
        x1_delay_us
    )

    print_stats(
        "SYNC -> X2 TPDO2",
        x2_delay_us
    )

    print_stats(
        "X2-X1 TPDO2 skew",
        skew_us
    )

    print()

    if position_diff:
        print(
            "Position difference X2-X1: "
            f"min={min(position_diff)}, "
            f"avg={mean(position_diff):.2f}, "
            f"max={max(position_diff)} counts"
        )

    flagged = sum(
        1 for row in rows
        if row["flags"] != 0
    )

    print(
        f"Entries with flags: {flagged}"
    )

    print()
    print("Analysis complete.")


def main():
    if len(sys.argv) != 2:
        print(
            "Usage: python3 analyze_timing_log.py "
            "<timing_log.txt>"
        )
        sys.exit(1)

    filename = Path(sys.argv[1])

    if not filename.exists():
        print(f"File not found: {filename}")
        sys.exit(1)

    rows = load_log(filename)

    analyze(rows)


if __name__ == "__main__":
    main()
