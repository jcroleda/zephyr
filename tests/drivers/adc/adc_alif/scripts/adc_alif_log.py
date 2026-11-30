#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices, Inc.
# SPDX-License-Identifier: Apache-2.0

"""Capture and parse the console output of the Alif ADC test suites.

The suites in tests/drivers/adc/adc_alif print CSV records (ADCREG,
ADCSAMPLE and ADCRATE lines) between the ztest messages. This script
reads them from a saved log or from the serial port of the board, writes one
CSV file per record type, decodes the register fields and summarizes the
results.

With --interactive, it asks for the voltage measured on each input that was
sampled, for example with a multimeter, and reports the error of the ADC
results against it.

Examples:
    adc_alif_log.py --port /dev/ttyACM0 --out results
    adc_alif_log.py --log twister-out/.../handler.log --out results --interactive
"""

from __future__ import annotations

import argparse
import csv
import re
import statistics
import sys
import time
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path

# Register fields as (msb, lsb, name), from the HRM register descriptions
INTR_FIELDS = [(3, 3, "CMPB"), (2, 2, "CMPA"), (1, 1, "DONE1"), (0, 0, "DONE0")]

REG_FIELDS: dict[str, list[tuple[int, int, str]]] = {
    "START_SRC": [(7, 7, "ENA"), (6, 6, "START"), (5, 0, "START_SRC")],
    "COMP_THRESH_A": [(31, 0, "THRESHOLD")],
    "COMP_THRESH_B": [(31, 0, "THRESHOLD")],
    "CLK_DIVISOR": [(9, 0, "CLK_DIVISOR")],
    "INTERRUPT": INTR_FIELDS,
    "INTERRUPT_MASK": INTR_FIELDS,
    "SAMPLE_WIDTH": [(16, 16, "SAMPLE_HOLD"), (15, 0, "SAMPLE_WIDTH")],
    "AVG_NUM": [(31, 0, "AVG_NUM")],
    "SHIFT_CONTROL": [(16, 16, "SHIFT_DIR"), (3, 0, "SHIFT_CONTROL")],
    "CONTROL": [
        (17, 16, "INT_CTRL"),
        (2, 2, "SAMPLE_INT_CLEAR"),
        (1, 1, "ACTIVE"),
        (0, 0, "START"),
    ],
    "SEQUENCER_CTRL": [(16, 16, "MODE"), (15, 12, "SEQUENCER_INIT"), (8, 0, "MASKED")],
    "REG1": [
        (31, 24, "AMUX_CONT"),
        (5, 5, "VCM_RDIV_EN"),
        (4, 3, "COMPARATOR_BIAS"),
        (2, 2, "COMPARATOR_EN"),
        (1, 1, "DIFFERENTIAL_EN"),
        (0, 0, "TEST_EN"),
    ],
    "ADC_SEL": [(3, 0, "SAMPLE_REG_NUM")],
    "PERIPH": [
        (22, 20, "ADC24_BIAS"),
        (15, 13, "ADC24_OUTPUT_RATE"),
        (12, 12, "ADC24_EN"),
        (3, 1, "PGA_GAIN"),
        (0, 0, "PGA_EN"),
    ],
    # Bits 14:10 are reserved in the HRM; the Alif SDK writes 0x10 to them
    "ADC_VREF": [(15, 15, "ADC_VREF_BUF_EN"), (14, 10, "RESERVED_14_10")],
    "CMP_REG2": [(9, 6, "LDO_TRIM"), (4, 1, "BANDGAP_TRIM")],
    "VBAT_ANA_REG2": [(23, 22, "ANA_EN")],
    "LOADED_SAMPLE_REGS": [(8, 0, "LOADED")],
}

RECORD_COLUMNS = {
    "ADCREG": ["tag", "adc", "register", "offset", "value"],
    "ADCSAMPLE": [
        "tag",
        "adc",
        "channel",
        "pin",
        "differential",
        "gain",
        "resolution",
        "raw",
        "mv",
    ],
    "ADCRATE": ["tag", "adc", "mode", "channels", "results", "elapsed_us", "results_per_s"],
}

RECORD_RE = re.compile(r"(ADCREG|ADCSAMPLE|ADCRATE),(\S*)")
ZTEST_RE = re.compile(r"^\s*(PASS|FAIL|SKIP) - (\S+)")
SUITE_END_RE = re.compile(r"PROJECT EXECUTION (SUCCESSFUL|FAILED)")


@dataclass
class Log:
    """Records and test results found in a console log."""

    records: dict[str, list[dict[str, str]]] = field(default_factory=lambda: defaultdict(list))
    results: list[tuple[str, str]] = field(default_factory=list)
    finished: str | None = None


def decode(register: str, value: int) -> str:
    """Return the fields of a register value as NAME=value pairs."""
    fields = REG_FIELDS.get(register)
    if fields is None:
        return ""

    parts = []
    for msb, lsb, name in fields:
        width = msb - lsb + 1
        val = (value >> lsb) & ((1 << width) - 1)
        parts.append(f"{name}={val:#x}" if width > 4 else f"{name}={val}")
    return " ".join(parts)


def parse_lines(lines: list[str]) -> Log:
    """Extract the CSV records and the ztest results from console lines."""
    log = Log()

    for line in lines:
        line = line.rstrip("\r\n")

        match = RECORD_RE.search(line)
        if match is not None:
            kind = match.group(1)
            values = match.group(2).split(",")
            columns = RECORD_COLUMNS[kind]
            if len(values) == len(columns):
                log.records[kind].append(dict(zip(columns, values, strict=True)))
            continue

        match = ZTEST_RE.match(line)
        if match is not None:
            log.results.append((match.group(1), match.group(2)))
            continue

        match = SUITE_END_RE.search(line)
        if match is not None:
            log.finished = match.group(1)

    return log


def capture_serial(port: str, baud: int, duration: float, raw_path: Path | None) -> list[str]:
    """Read console lines from a serial port until the tests end or time runs out."""
    try:
        import serial  # pylint: disable=import-outside-toplevel
    except ImportError:
        sys.exit("pyserial is required for --port: pip install pyserial")

    lines: list[str] = []
    end = time.monotonic() + duration
    print(f"Reading {port} for up to {duration:.0f} s; reset the board to start the tests")

    with serial.Serial(port, baud, timeout=0.5) as ser:
        while time.monotonic() < end:
            line = ser.readline().decode("utf-8", errors="replace")
            if not line:
                continue
            lines.append(line)
            if SUITE_END_RE.search(line):
                break

    if raw_path is not None:
        raw_path.write_text("".join(lines), encoding="utf-8")

    return lines


def write_csvs(log: Log, out: Path) -> None:
    """Write one CSV file per record type, with the decoded register fields."""
    out.mkdir(parents=True, exist_ok=True)

    for kind, columns in RECORD_COLUMNS.items():
        rows = log.records.get(kind, [])
        if not rows:
            continue

        header = columns + (["fields"] if kind == "ADCREG" else [])
        path = out / f"{kind.lower()}.csv"
        with path.open("w", newline="", encoding="utf-8") as fh:
            writer = csv.DictWriter(fh, fieldnames=header)
            writer.writeheader()
            for row in rows:
                if kind == "ADCREG":
                    row = dict(row, fields=decode(row["register"], int(row["value"], 16)))
                writer.writerow(row)
        print(f"Wrote {len(rows)} records to {path}")


def print_results(log: Log) -> None:
    """Print the ztest results."""
    counts: dict[str, int] = defaultdict(int)
    for status, _ in log.results:
        counts[status] += 1

    print(
        f"\nTests: {counts['PASS']} passed, {counts['FAIL']} failed, "
        f"{counts['SKIP']} skipped ({log.finished or 'no end of run seen'})"
    )
    for status, name in log.results:
        if status != "PASS":
            print(f"  {status} {name}")


def print_registers(log: Log, tags: list[str]) -> None:
    """Print the decoded registers of the snapshots with the given tags."""
    for row in log.records.get("ADCREG", []):
        if not any(re.fullmatch(t, row["tag"]) for t in tags):
            continue
        value = int(row["value"], 16)
        print(
            f"  {row['tag']:<24} {row['adc']:<7} {row['register']:<18} {value:#010x}  "
            f"{decode(row['register'], value)}"
        )


@dataclass
class SampleGroup:
    """Results of one input with one configuration."""

    adc: str
    channel: str
    pin: str
    differential: bool
    gain: str
    resolution: str
    raw: list[int] = field(default_factory=list)
    mv: list[int] = field(default_factory=list)


def group_samples(log: Log) -> list[SampleGroup]:
    """Group the ADCSAMPLE records by ADC, channel, mode, gain and resolution."""
    groups: dict[tuple[str, str, str, str, str], SampleGroup] = {}

    for row in log.records.get("ADCSAMPLE", []):
        key = (row["adc"], row["channel"], row["differential"], row["gain"], row["resolution"])
        group = groups.setdefault(
            key,
            SampleGroup(
                row["adc"],
                row["channel"],
                row["pin"],
                row["differential"] == "1",
                row["gain"],
                row["resolution"],
            ),
        )
        group.raw.append(int(row["raw"]))
        if row["mv"]:
            group.mv.append(int(row["mv"]))

    return list(groups.values())


def print_samples(groups: list[SampleGroup]) -> None:
    """Print statistics of each sample group."""
    print("\nSamples:")
    print(
        f"  {'adc':<7} {'ch':>2} {'pin':<10} {'mode':<4} {'gain':>4} {'bits':>4} {'n':>4} "
        f"{'mean':>11} {'min':>11} {'max':>11} {'stdev':>9} {'mV':>7}"
    )
    for g in groups:
        stdev = statistics.pstdev(g.raw) if len(g.raw) > 1 else 0.0
        mv = f"{statistics.mean(g.mv):.1f}" if g.mv else "-"
        print(
            f"  {g.adc:<7} {g.channel:>2} {g.pin:<10} {'diff' if g.differential else 'se':<4} "
            f"{g.gain:>4} {g.resolution:>4} {len(g.raw):>4} {statistics.mean(g.raw):>11.1f} "
            f"{min(g.raw):>11} "
            f"{max(g.raw):>11} {stdev:>9.1f} {mv:>7}"
        )


def print_rates(log: Log) -> None:
    """Print the throughput records."""
    rows = log.records.get("ADCRATE", [])
    if not rows:
        return

    print("\nThroughput:")
    for r in rows:
        print(
            f"  {r['adc']:<7} {r['mode']:<12} channels {r['channels']:<6} "
            f"{int(r['results_per_s']):>10} results/s"
        )


def ask_voltages(groups: list[SampleGroup], out: Path | None) -> None:
    """Ask for the measured voltage of each input and report the ADC error."""
    rows = []
    print("\nEnter the voltage measured on each input in mV, or press Enter to skip.")
    print("Differential inputs: the voltage of the + pin minus the - pin.")

    seen: set[tuple[str, str, bool]] = set()
    for g in groups:
        key = (g.adc, g.pin, g.differential)
        if key in seen or g.pin in ("-", "TSENS"):
            continue
        seen.add(key)

        answer = input(
            f"  {g.adc} ch{g.channel} {g.pin} ({'diff' if g.differential else 'se'}"
            f", {statistics.mean(g.raw):.1f} raw at {g.resolution} bits): "
        ).strip()
        if not answer:
            continue
        try:
            measured = float(answer)
        except ValueError:
            print("    not a number, skipped")
            continue

        mean_raw = statistics.mean(g.raw)
        row = {
            "adc": g.adc,
            "channel": g.channel,
            "pin": g.pin,
            "differential": int(g.differential),
            "gain": g.gain,
            "resolution": g.resolution,
            "measured_mv": measured,
            "mean_raw": f"{mean_raw:.2f}",
        }

        if g.mv:
            error = statistics.mean(g.mv) - measured
            row.update(adc_mv=f"{statistics.mean(g.mv):.2f}", error_mv=f"{error:.2f}")
            print(f"    ADC {statistics.mean(g.mv):.1f} mV, error {error:+.1f} mV")
        elif mean_raw != 0:
            # No reference voltage is reported for the ADC24
            uv_per_lsb = measured * 1000.0 / mean_raw
            row.update(uv_per_lsb=f"{uv_per_lsb:.4f}")
            print(f"    {uv_per_lsb:.4f} uV per LSB")
        rows.append(row)

    if rows and out is not None:
        path = out / "accuracy.csv"
        header = [
            "adc",
            "channel",
            "pin",
            "differential",
            "gain",
            "resolution",
            "measured_mv",
            "mean_raw",
            "adc_mv",
            "error_mv",
            "uv_per_lsb",
        ]
        with path.open("w", newline="", encoding="utf-8") as fh:
            writer = csv.DictWriter(fh, fieldnames=header)
            writer.writeheader()
            writer.writerows(rows)
        print(f"Wrote {len(rows)} measurements to {path}")


def main() -> int:
    """Entry point."""
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
        allow_abbrev=False,
    )
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--log", type=Path, help="saved console log")
    source.add_argument("--port", help="serial port of the board console")
    parser.add_argument("--baud", type=int, default=115200, help="baud rate (default 115200)")
    parser.add_argument(
        "--duration",
        type=float,
        default=900.0,
        help="maximum capture time in seconds (default 900)",
    )
    parser.add_argument("--out", type=Path, help="directory for the CSV files")
    parser.add_argument(
        "--registers",
        nargs="*",
        metavar="TAG",
        default=None,
        help="print the decoded registers of the snapshots whose tag matches "
        "one of these regular expressions (default: init)",
    )
    parser.add_argument(
        "--interactive",
        action="store_true",
        help="ask for measured input voltages and report the ADC error",
    )
    args = parser.parse_args()

    if args.log is not None:
        lines = args.log.read_text(encoding="utf-8", errors="replace").splitlines()
    else:
        raw = None
        if args.out is not None:
            args.out.mkdir(parents=True, exist_ok=True)
            raw = args.out / "console.log"
        lines = capture_serial(args.port, args.baud, args.duration, raw)

    log = parse_lines(lines)
    if args.out is not None:
        write_csvs(log, args.out)

    print_results(log)

    tags = args.registers if args.registers is not None else ["init"]
    if tags and log.records.get("ADCREG"):
        print("\nRegisters:")
        print_registers(log, tags)

    groups = group_samples(log)
    if groups:
        print_samples(groups)
    print_rates(log)

    if args.interactive and groups:
        ask_voltages(groups, args.out)

    return 1 if any(status == "FAIL" for status, _ in log.results) else 0


if __name__ == "__main__":
    sys.exit(main())
