#!/usr/bin/env python3
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "check_interface_layout_consistency.py"
XML = ROOT / "pousHydMotion.xml"
HEADER = ROOT / "include" / "motion_interface.h"
BAD_XML = ROOT / "tests" / "fixtures" / "pous_layout_bad.xml"
PLC_SOURCE = ROOT / "tests" / "plcdemo" / "POUS.c"
PLC_HEADER = ROOT / "tests" / "plcdemo" / "POUS.h"


def local_name(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def run_check(xml_path: Path, header_path: Path) -> subprocess.CompletedProcess:
    return subprocess.run(
        [sys.executable, str(SCRIPT), "--xml", str(xml_path), "--header", str(header_path)],
        capture_output=True,
        text=True,
    )


def main() -> int:
    if not SCRIPT.exists():
        print(f"missing script: {SCRIPT}")
        return 1

    good = run_check(XML, HEADER)
    if good.returncode != 0:
        print("expected repository interface layout check to pass")
        print(good.stdout)
        print(good.stderr)
        return 1

    generated = run_check(XML, PLC_HEADER)
    if generated.returncode != 0:
        print("expected generated-equivalent interface layout check to pass")
        print(generated.stdout)
        print(generated.stderr)
        return 1

    bad = run_check(BAD_XML, HEADER)
    if bad.returncode == 0:
        print("expected bad fixture layout check to fail")
        return 1

    if "HYD_Stop" not in bad.stdout and "HYD_Stop" not in bad.stderr:
        print("expected failing output to mention HYD_Stop mismatch")
        print(bad.stdout)
        print(bad.stderr)
        return 1

    plc_source = PLC_SOURCE.read_text(encoding="utf-8")
    plc_header = PLC_HEADER.read_text(encoding="utf-8")
    xml_source = XML.read_text(encoding="utf-8")
    c_header = HEADER.read_text(encoding="utf-8")

    required_pous = {
        "HYD_ConfigureToggleMechanism": "HYD_CONFIGURETOGGLEMECHANISM",
        "HYD_ReadToggleMechanism": "HYD_READTOGGLEMECHANISM",
        "HYD_ReadMaxTemplateVelocity": "HYD_READMAXTEMPLATEVELOCITY",
        "HYD_ReadDebug": "HYD_READDEBUG",
    }
    for pou_name, c_name in required_pous.items():
        if f'<pou name="{pou_name}"' not in xml_source:
            print(f"expected XML POU {pou_name}")
            return 1
        if c_name not in c_header or c_name not in plc_header:
            print(f"expected C and generated-equivalent layouts for {c_name}")
            return 1

    contabs_pou = next(
        (pou for pou in ET.parse(XML).getroot().iter()
         if local_name(pou.tag) == "pou" and
         pou.attrib.get("name") == "HYD_MoveContinuousAbsolute"),
        None,
    )
    if contabs_pou is None:
        print("expected XML POU HYD_MoveContinuousAbsolute")
        return 1
    contabs_xml = [
        variable.attrib.get("name").upper()
        for variable in contabs_pou.iter()
        if local_name(variable.tag) == "variable"
    ]
    header_start = c_header.find("// FUNCTION_BLOCK HYD_MoveContinuousAbsolute")
    header_end = c_header.find("} HYD_MOVECONTINUOUSABSOLUTE;", header_start)
    if header_start < 0 or header_end < 0:
        print("expected C layout for HYD_MOVECONTINUOUSABSOLUTE")
        return 1
    contabs_c = [
        name for name in re.findall(
            r"__DECLARE_VAR\(\s*\w+\s*,\s*(\w+)\s*\)",
            c_header[header_start:header_end])
        if name not in ("EN", "ENO")
    ]
    if contabs_xml != contabs_c:
        print(f"HYD_MoveContinuousAbsolute XML {contabs_xml} != C {contabs_c}")
        return 1
    if ("PUMPFLOWPERCENT" not in contabs_xml or
            contabs_xml.index("PUMPFLOWPERCENT") != contabs_xml.index("PRESSURELIMIT") + 1):
        print("expected PUMPFLOWPERCENT right after PRESSURELIMIT")
        return 1

    debug_pou = next(
        (pou for pou in ET.parse(XML).getroot().iter()
         if local_name(pou.tag) == "pou" and
         pou.attrib.get("name") == "HYD_ReadDebug"),
        None,
    )
    if debug_pou is None:
        print("expected XML POU HYD_ReadDebug")
        return 1
    debug_fields = [
        variable.attrib.get("name")
        for variable in debug_pou.iter()
        if local_name(variable.tag) == "variable"
    ]
    expected_debug_fields = [
        "ENABLE", "VALID", "BUSY", "ERROR", "ERRORID",
        "VALUE0", "VALUE1", "VALUE2", "VALUE3",
        "VALUE4", "VALUE5", "VALUE6", "VALUE7",
    ]
    if debug_fields != expected_debug_fields:
        print(f"HYD_ReadDebug XML fields {debug_fields} != {expected_debug_fields}")
        return 1
    if "__mcl_cmd_ReadDebug(HYD_READDEBUG*);" not in xml_source:
        print("expected HYD_ReadDebug XML body adapter declaration")
        return 1
    debug_init_start = plc_source.find("void HYD_READDEBUG_init__")
    debug_init_end = plc_source.find("// Code part", debug_init_start)
    if debug_init_start < 0 or debug_init_end < 0:
        print("expected generated HYD_READDEBUG initializer")
        return 1
    debug_init = plc_source[debug_init_start:debug_init_end]
    for field in ("VALID", "BUSY", "ERROR", "ERRORID", *[f"VALUE{i}" for i in range(8)]):
        if field not in debug_init:
            print(f"expected generated HYD_READDEBUG initializer for {field}")
            return 1
    if "__mcl_cmd_ReadDebug(HYD_READDEBUG*);" not in plc_source:
        print("expected generated HYD_READDEBUG adapter call")
        return 1

    create_start = plc_source.find("void HYD_CREATEMOTION_init__")
    create_end = plc_source.find("// Code part", create_start)
    if create_start < 0 or create_end < 0:
        print("expected generated HYD_CREATEMOTION initializer")
        return 1
    create_init = plc_source[create_start:create_end]
    for field in (
        "MECHANISM_TYPE",
        "_RESERVED_AXIS",
        "_RESERVED_SLOT",
        "_VALIDATION_TOKEN",
        "_CREATE_ACTIVE",
        "_FRAMEWORK_GENERATION",
    ):
        if field not in create_init:
            print(f"expected generated HYD_CREATEMOTION initializer for {field}")
            return 1
    for sentinel in (
        "_RESERVED_AXIS,-1",
        "_RESERVED_SLOT,255",
        "_VALIDATION_TOKEN,255",
    ):
        if sentinel not in create_init:
            print(f"expected generated CreateMotion sentinel {sentinel}")
            return 1

    configure_start = plc_source.find("void HYD_CONFIGURETOGGLEMECHANISM_init__")
    configure_end = plc_source.find("// Code part", configure_start)
    if configure_start < 0 or configure_end < 0:
        print("expected generated HYD_CONFIGURETOGGLEMECHANISM initializer")
        return 1
    configure_init = plc_source[configure_start:configure_end]
    for field in (
        "DONE", "BUSY", "ERROR", "ERRORID", "CONFIG_VERSION",
        "VALIDATION_TOKEN", "ACTIVE", "CONFIG_AXIS", "_FRAMEWORK_GENERATION",
    ):
        if field not in configure_init:
            print(f"expected generated configure initializer for {field}")
            return 1
    for sentinel in ("VALIDATION_TOKEN,255", "CONFIG_AXIS,-1"):
        if sentinel not in configure_init:
            print(f"expected generated configure sentinel {sentinel}")
            return 1

    read_start = plc_source.find("void HYD_READTOGGLEMECHANISM_init__")
    read_end = plc_source.find("// Code part", read_start)
    if read_start < 0 or read_end < 0:
        print("expected generated HYD_READTOGGLEMECHANISM initializer")
        return 1
    read_init = plc_source[read_start:read_end]
    for field in ("VALID", "USING_DEFAULTS", "CONFIG_VERSION", "ERROR", "ERRORID"):
        if field not in read_init:
            print(f"expected generated read initializer for {field}")
            return 1

    init_start = plc_source.find("void HYD_READSTATUS_init__")
    init_end = plc_source.find("// Code part", init_start)
    if init_start < 0 or init_end < 0:
        print("expected generated HYD_READSTATUS initializer")
        return 1
    if "PRESSURECONTROLLERAPPLIED" not in plc_source[init_start:init_end]:
        print("expected generated HYD_READSTATUS initializer to clear PRESSURECONTROLLERAPPLIED")
        return 1
    for field in (
        "MECHANISMTYPE",
        "ACTUATORDIRECTION",
        "ACTUATORPOSITION",
        "ACTUATORVELOCITYCOMMAND",
        "VELOCITYRATIO",
        "MECHANISMCONFIGVERSION",
    ):
        if field not in plc_source[init_start:init_end]:
            print(f"expected generated HYD_READSTATUS initializer to clear {field}")
            return 1

    status_pou = next(
        (pou for pou in ET.parse(XML).getroot().iter()
         if local_name(pou.tag) == "pou" and
         pou.attrib.get("name") == "HYD_ReadStatus"),
        None,
    )
    if status_pou is None:
        print("expected XML POU HYD_ReadStatus")
        return 1
    status_outputs = [
        variable.attrib.get("name")
        for section in status_pou.iter()
        if local_name(section.tag) == "outputVars"
        for variable in section
        if local_name(variable.tag) == "variable"
    ]
    expected_status_outputs = {
        "PRESSUREREFERENCE": "REAL",
        "FLOWREFERENCE": "REAL",
        "VELOCITYREFERENCE": "REAL",
        "COMMANDID": "UDINT",
        "COMMANDKIND": "INT",
    }
    expected_tail = list(expected_status_outputs)
    if status_outputs[-len(expected_tail):] != expected_tail:
        print(f"HYD_ReadStatus expected trailing outputs {expected_tail}, got {status_outputs}")
        return 1
    for field, iec_type in expected_status_outputs.items():
        variable = next(
            (variable for variable in status_pou.iter()
             if local_name(variable.tag) == "variable" and
             variable.attrib.get("name") == field),
            None,
        )
        if variable is None or not any(local_name(child.tag) == iec_type for child in variable.iter()):
            print(f"expected HYD_ReadStatus {field} to be {iec_type} in XML")
            return 1
        if f"data__->{field},0,retain" not in plc_source[init_start:init_end]:
            print(f"expected generated HYD_READSTATUS initializer to clear {field}")
            return 1

    pressure_pou = next(
        (pou for pou in ET.parse(XML).getroot().iter()
         if local_name(pou.tag) == "pou" and
         pou.attrib.get("name") == "HYD_PressureHandle"),
        None,
    )
    if pressure_pou is None:
        print("expected XML POU HYD_PressureHandle")
        return 1
    flow_percent = next(
        (variable for variable in pressure_pou.iter()
         if local_name(variable.tag) == "variable" and
         variable.attrib.get("name") == "FLOWLIMITPERCENT"),
        None,
    )
    if flow_percent is None:
        print("expected HYD_PressureHandle FLOWLIMITPERCENT input")
        return 1
    initial_value = next(
        (value for value in flow_percent.iter()
         if local_name(value.tag) == "simpleValue"),
        None,
    )
    if initial_value is None or initial_value.attrib.get("value") != "100":
        print("expected FLOWLIMITPERCENT XML initial value 100")
        return 1

    pressure_init = plc_source[plc_source.find("void HYD_PRESSUREHANDLE_init__"):]
    pressure_init = pressure_init[:pressure_init.find("// Code part")]
    if "FLOWLIMITPERCENT,100" not in pressure_init:
        print("expected generated FLOWLIMITPERCENT initializer 100")
        return 1

    print("interface layout consistency tests passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
