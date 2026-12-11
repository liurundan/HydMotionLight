#!/usr/bin/env python3
"""Run FB_HydAxis with XML IEC adapters and the host HydroMotionLib."""

import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET


HARNESS = Path(__file__).resolve().parent
ROOT = HARNESS.parents[2]
sys.dont_write_bytecode = True
sys.path.insert(0, str(HARNESS.parent))
from run_hydaxis_segment_stopped import compiler_library, matiec_axis, real_initializers, st_source


def inline_methods(source):
    # matiec cannot compile methods. Inline their real writes into the scan body.
    # These methods have only scalar inputs, initialized locals and BOOL returns.
    declarations = []
    methods = {}

    def remove_method(match):
        name, code = match.groups()
        groups = {}
        for section, decls in re.findall(r"(?s)\b(VAR_INPUT|VAR)\s+(.*?)\s+END_VAR", code):
            groups[section] = dict(re.findall(r"(\w+)\s*:\s*(.*?);", decls))
        result = f"offline{name}Result"
        declarations.append(f"    {result} : BOOL;")
        body = re.sub(r"(?s)\b(?:VAR_INPUT|VAR)\s+.*?\s+END_VAR", "", code).strip()
        # Turn early method returns into blocks without exiting the FB scan.
        early_return = rf"IF NOT {name} THEN\s*RETURN;\s*END_IF;"
        body = re.sub(early_return + r"\s*$", "", body)
        body, branches = re.subn(early_return, f"IF {result} THEN", body)
        body += "\nEND_IF;" * branches
        body = re.sub(rf"\b{name}\b", result, body)
        for local, declaration in groups.get("VAR", {}).items():
            value = declaration.split(":=", 1)[1].strip()
            body = re.sub(rf"\b{local}\b", lambda _: f"({value})", body)
        if name == "SetToggleMechanism":
            body = re.sub(r"(\b(?:LR|LF|LPF|LPK|LD|HF|HM|DC|SM|XHANDOFF)\s*:=\s*)(-?\d+)\b",
                          r"\g<1>\2.0", body)
        methods[name] = groups["VAR_INPUT"], body, result
        return ""

    source = re.sub(r"(?ms)^[ \t]*METHOD PUBLIC (\w+)\s*:\s*BOOL\s+(.*?)END_METHOD[ \t]*$",
                    remove_method, source)
    for name, (parameters, body, result) in methods.items():
        def inline_call(match):
            indent, destination, arguments = match.groups()
            actuals = [argument.strip() for argument in arguments.split(",")]
            if len(actuals) != len(parameters):
                raise ValueError(f"Unexpected number of arguments in {name}")
            expanded = body
            for (parameter, iec_type), actual in zip(parameters.items(), actuals):
                if iec_type == "REAL" and re.fullmatch(r"-?\d+", actual):
                    actual += ".0"
                expanded = re.sub(rf"\b{parameter}\b", lambda _: f"({actual})", expanded)
            if destination:
                expanded += f"\n{destination} := {result};"
            return "\n".join(indent + line.strip() for line in expanded.splitlines())

        call = rf"(?m)^([ \t]*)(?:(\w+)\s*:=\s*)?{name}\(([^\n]*)\);"
        source = re.sub(call, inline_call, source)
        if re.search(rf"\b{name}\s*\(", source):
            raise ValueError(f"Unsupported call to {name} in FB_HydAxis")
    marker = "    iStep : INT;"
    if source.count(marker) != 1:
        raise ValueError("Expected one declaration of FB_HydAxis.iStep")
    return source.replace(marker, "\n".join(declarations + [marker]))


def xml_adapters(names):
    project = ET.parse(ROOT / "pousHydMotion.xml")
    for node in project.getroot().iter():
        node.tag = node.tag.rsplit("}", 1)[-1]

    source = []
    layouts = {}
    sections = {"inputVars": "VAR_INPUT", "outputVars": "VAR_OUTPUT", "localVars": "VAR"}
    for pou in project.findall(".//pou"):
        name = pou.attrib["name"]
        if name.upper() not in names:
            continue
        source.append(f"FUNCTION_BLOCK {name}")
        layout = layouts[name.upper()] = ["EN", "ENO"]
        for group in pou.find("interface"):
            variables = group.findall("variable")
            if not variables:
                continue
            source.append(sections[group.tag])
            for variable in variables:
                field = variable.attrib["name"]
                iec_type = variable.find("type")[0].tag
                initial = variable.find("initialValue/simpleValue")
                declaration = f"    {field} : {iec_type}"
                if initial is not None:
                    declaration += " := " + initial.attrib["value"]
                source.append(declaration + ";")
                layout.append(field.upper())
            source.append("END_VAR")
        body = "".join(pou.find("body").itertext()).strip()
        if not body.startswith("{{"):
            raise ValueError(f"{name} has no C adapter")
        source += [body, "END_FUNCTION_BLOCK"]
    if layouts.keys() != names:
        raise ValueError(f"Missing XML adapters: {sorted(names - layouts.keys())}")
    return "\n".join(source), layouts


def check_layouts(work, cc, lib, layouts):
    # Compile the same layout probe against both declarations. Keeping them
    # in separate translation units avoids collisions between IEC type names.
    def run_probe(header, includes):
        lines = ['#include <stdio.h>', '#include <stddef.h>', f'#include "{header}"', "int main(void) {"]
        for name, fields in layouts.items():
            lines.append(f'printf("{name} %zu\\n", sizeof({name}));')
            for field in fields:
                lines.append(f'printf("{field} %zu %zu\\n", offsetof({name}, {field}), '
                             f'sizeof((({name} *)0)->{field}));')
        probe = work / "layout.c"
        probe.write_text("\n".join(lines + ["return 0;", "}"]) + "\n", encoding="utf-8")
        cmd = [cc, "-O2", "-std=gnu99", *(f"-I{path}" for path in includes), str(probe), "-o", "layout"]
        subprocess.run(cmd, cwd=work, check=True)
        return subprocess.check_output([str(work / "layout")], text=True).splitlines()

    iec = run_probe("POUS.h", [lib / "C"])
    native = run_probe("motion_interface.h", [ROOT / "include", ROOT / "include/matiec/lib/C"])
    if iec != native:
        for from_iec, from_c in zip(iec, native):
            if from_iec != from_c:
                print(f"IEC layout: {from_iec}; native layout: {from_c}", file=sys.stderr)
        raise ValueError("IEC and C ABI layouts differ")
    print(f"{len(iec)} IEC and C ABI layout checks for {len(layouts)} adapters passed", flush=True)


def build(work, args, iec2c, cc, lib):
    axis = matiec_axis(inline_methods(st_source(args.axis_source)))
    axis = re.sub(r"\bENABLE := 1\b", "ENABLE := TRUE", axis)
    reference = real_initializers(st_source(ROOT / "iec/ST_HydAxisRef.st"))
    reference = re.sub(r"\bBOOL := 0\b", "BOOL := FALSE", reference)
    driver = st_source(HARNESS / "HydAxisRealScan.st")
    names = {name.upper() for name in re.findall(r":\s*(HYD_\w+)\s*;", axis + "\n" + driver)}
    adapters, layouts = xml_adapters(names)
    scan = work / "scan.st"
    scan.write_text("\n".join((reference, real_initializers(adapters), axis, driver)), encoding="utf-8")
    subprocess.run([iec2c, "-I", str(lib), str(scan)], cwd=work, check=True,
                   stdout=subprocess.DEVNULL)
    check_layouts(work, cc, lib, layouts)
    executable = work / "scan"
    subprocess.run(
        [cc, "-O2", "-std=gnu99", "-Werror=format", f"-I{lib / 'C'}", f"-I{work}", "-include", "POUS.h",
         str(HARNESS / "hydaxis_real_core_main.c"), "POUS.c", str(args.core_library), "-lm",
         "-o", str(executable)],
        cwd=work, check=True,
    )
    return executable


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--iec2c", default=os.environ.get("MATIEC_IEC2C", "iec2c"))
    parser.add_argument("--matiec-lib", type=Path, default=os.environ.get("MATIEC_LIB"))
    parser.add_argument("--cc", default=os.environ.get("CC", "cc"))
    parser.add_argument("--core-library", type=Path, required=True)
    parser.add_argument("--axis-source", type=Path, default=ROOT / "iec/FB_HydAxis.st")
    parser.add_argument("--traces", type=Path, help="write one CSV per case")
    args = parser.parse_args()
    args.core_library = args.core_library.resolve()

    try:
        iec2c = shutil.which(args.iec2c)
        cc = shutil.which(args.cc)
        if not iec2c or not cc:
            raise ValueError("matiec's iec2c and a host C compiler are required")
        iec2c = str(Path(iec2c).resolve())
        cc = str(Path(cc).resolve())
        lib = compiler_library(iec2c, args.matiec_lib)
        with tempfile.TemporaryDirectory(prefix="hydaxis-real-core-") as directory:
            executable = build(Path(directory), args, iec2c, cc, lib)
            failed = False
            for case in ("natural", "stop", "race-low", "race-busy", "idle-stop"):
                result = subprocess.run([str(executable), case], capture_output=True, text=True, timeout=10)
                if args.traces:
                    args.traces.mkdir(parents=True, exist_ok=True)
                    (args.traces / f"{case}.csv").write_text(result.stdout, encoding="utf-8")
                if result.stderr:
                    print(result.stderr, end="", file=sys.stderr)
                if result.returncode:
                    print("\n".join(result.stdout.splitlines()[-20:]), file=sys.stderr)
                    failed = True
            return int(failed)
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        print(error, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
