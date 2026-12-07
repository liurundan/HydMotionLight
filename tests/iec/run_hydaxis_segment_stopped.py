#!/usr/bin/env python3
"""Compile the current FB_HydAxis into a deterministic 1 ms offline scan test."""

import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile


FIXTURES = Path(__file__).resolve().parent
IEC = FIXTURES.parents[1] / "iec"
SCENARIOS = range(1, 37)
LOW_SCAN_RACE = 20


def st_source(path):
    # Older matiec releases only accept IEC block comments. Keep line numbers.
    return re.sub(r"//[^\n]*", "", path.read_text(encoding="utf-8"))


def real_initializers(source):
    return re.sub(r"(\bREAL\s*:=\s*)([0-9]+)(?=;)", r"\1\2.0", source)


def matiec_axis(source, sole_source):
    # The source dialect permits a final END_IF without its statement terminator.
    source = re.sub(r"(?m)^(\s*END_IF)[ \t]*$(?=\nEND_FUNCTION\b)", r"\1;", source)
    methods = r"Set(?:VelocityToFlowGain|PidType|Parameter|CylinderConfig|ToggleMechanism|PumpConfig)"
    # matiec has no METHOD syntax. Parameter writes are irrelevant when HYD
    # replies are scripted. Model successful toggle configuration for step 1.
    source = re.sub(
        rf"(?ms)^([ \t]*METHOD PUBLIC {methods}\b.*?END_METHOD)[ \t]*$",
        lambda match: "\n" * match[1].count("\n"),
        source,
    )
    source = re.sub(
        rf"(?m)^([ \t]*){methods}\([^\n]*\);[ \t]*$",
        r"\1fbHYD_WriteParameter(AXISID := siAxisId, EXECUTE := TRUE);",
        source,
    )
    source = re.sub(
        r"(?m)\bbConfig := SetToggleMechanism\([^\n]*\);", "bConfig := TRUE;", source
    )
    # Express the production dialect's implicit conversions in IEC notation.
    source = real_initializers(source)
    source = re.sub(r"\biDir := uiDir;", "iDir := UINT_TO_SINT(uiDir);", source)
    source = source.replace(", 1700, 50, stHydAxisRef.iMechanismType", ", 1700.0, 50.0, stHydAxisRef.iMechanismType")
    source = source.replace("LIMIT(5, rFlowPercent, 100)", "LIMIT(5.0, rFlowPercent, 100.0)")
    source = source.replace("ACT_FLOW := 0,", "ACT_FLOW := 0.0,")
    source = re.sub(r"\bdwAlarmID := (wFBErrorID|fb\w+\.ERRORID);", r"dwAlarmID := WORD_TO_DWORD(\1);", source)
    if sole_source:
        # Compile the deployment-specific variant from the same FB source.
        source, declarations = re.subn(
            r"(?im)(\bcSoleAxisCommandSource\s*:\s*BOOL\s*:=\s*)(?:FALSE|TRUE)(\s*;)",
            r"\g<1>TRUE\2",
            source,
        )
        if declarations != 1:
            raise ValueError("Expected exactly one cSoleAxisCommandSource declaration")
    return source


def compiler_library(iec2c, supplied):
    if supplied:
        candidates = (supplied,)
    else:
        executable_dir = Path(iec2c).resolve().parent
        prefix = executable_dir.parent
        candidates = (
            executable_dir / "lib",
            prefix / "lib",
            prefix / "share" / "matiec",
            prefix / "share" / "matiec" / "lib",
        )
    for candidate in candidates:
        if (candidate / "ieclib.txt").is_file() and (candidate / "C/iec_std_lib.h").is_file():
            return candidate.resolve()
    raise ValueError("Set --matiec-lib to the directory containing ieclib.txt and C/iec_std_lib.h")


def build_scan(directory, args, iec2c, lib, sole_source):
    source = directory / "scan.st"
    source.write_text(
        "\n".join(
            (
                real_initializers(st_source(IEC / "ST_HydAxisRef.st")),
                st_source(FIXTURES / "HydAxisScanStubs.st"),
                matiec_axis(st_source(args.axis_source), sole_source),
                st_source(FIXTURES / "PRG_HydAxisSegmentStoppedTest.st"),
                st_source(FIXTURES / "HydAxisScanConfig.st"),
            )
        ),
        encoding="utf-8",
    )
    subprocess.run([iec2c, "-I", str(lib), str(source)], cwd=directory, check=True, stdout=subprocess.DEVNULL)
    # The generated resource includes POUS.c itself.
    generated = [str(path) for path in sorted(directory.glob("*.c")) if path.name != "POUS.c"]
    executable = directory / "scan"
    subprocess.run(
        [
            args.cc, "-std=gnu99", "-Werror=format", "-I", str(lib / "C"), "-I", str(directory),
            *generated, str(FIXTURES / "hydaxis_scan_main.c"), "-lm", "-o", str(executable),
        ],
        cwd=directory,
        check=True,
    )
    return executable


def run_scan(executable, scenario, sole_source, traces):
    result = subprocess.run(
        [str(executable), str(scenario), str(int(sole_source))],
        capture_output=True,
        text=True,
        timeout=10,
    )
    lines = result.stdout.splitlines()
    traces.extend(lines[1:] if traces else lines)
    if result.returncode:
        print("\n".join(lines), file=sys.stderr)
        print(result.stderr, end="", file=sys.stderr)
    else:
        print(f"Scenario {scenario} passed ({len(lines) - 1} scans, sole axis source={int(sole_source)})")
    return result.returncode == 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--iec2c", default=os.environ.get("MATIEC_IEC2C", "iec2c"),
                        help="matiec compiler executable")
    parser.add_argument("--matiec-lib", type=Path, default=os.environ.get("MATIEC_LIB"),
                        help="matiec directory containing ieclib.txt and C/iec_std_lib.h")
    parser.add_argument("--cc", default=os.environ.get("CC", "cc"), help="host C compiler")
    parser.add_argument("--axis-source", type=Path, default=IEC / "FB_HydAxis.st",
                        help="FB source for regression comparisons (default: production ST)")
    parser.add_argument("--scenario", type=int, choices=SCENARIOS, metavar=f"1-{SCENARIOS.stop - 1}")
    parser.add_argument("--sole-axis-source", action="store_true", help="run the single-source variant")
    parser.add_argument("--trace", type=Path, help="write a CSV of the executed scans")
    args = parser.parse_args()

    traces = []
    try:
        iec2c = shutil.which(args.iec2c)
        if iec2c is None:
            raise ValueError("matiec's iec2c executable was not found. Specify --iec2c or add it to PATH")
        cc = shutil.which(args.cc)
        if cc is None:
            raise ValueError("Host C compiler was not found. Specify --cc or add it to PATH")
        iec2c = str(Path(iec2c).resolve())
        args.cc = str(Path(cc).resolve())
        lib = compiler_library(iec2c, args.matiec_lib)
        scenarios = SCENARIOS
        if args.scenario is not None:
            scenarios = (args.scenario,)
        elif args.sole_axis_source:
            scenarios = (LOW_SCAN_RACE,)
        variants = [(args.sole_axis_source, scenarios)]
        if args.scenario is None and not args.sole_axis_source:
            variants.append((True, (LOW_SCAN_RACE,)))
        for sole_source, scenarios in variants:
            with tempfile.TemporaryDirectory(prefix="hydaxis-scan-") as directory:
                executable = build_scan(Path(directory), args, iec2c, lib, sole_source)
                for scenario in scenarios:
                    if not run_scan(executable, scenario, sole_source, traces):
                        return 1
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        print(error, file=sys.stderr)
        return 1
    finally:
        if args.trace and traces:
            args.trace.parent.mkdir(parents=True, exist_ok=True)
            args.trace.write_text("\n".join(traces) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
