#!/usr/bin/env python3
"""Contract checks for the time-based FB_HydAxis boundary."""
from pathlib import Path
import re
import unittest

SOURCE = (Path(__file__).resolve().parents[1] / "iec" / "FB_HydAxis.st").read_text(encoding="utf-8")
# 保留 CRLF 的原始文本，用于整行精确比对
SOURCE_RAW = (Path(__file__).resolve().parents[1] / "iec" / "FB_HydAxis.st").read_bytes().decode("utf-8")
STRUCT_SOURCE = (Path(__file__).resolve().parents[1] / "iec" / "ST_HydAxisRef.st").read_text(encoding="utf-8")


class HydAxisTimeContractTest(unittest.TestCase):
    def test_iec_passes_times_without_physical_slope_calculation(self):
        self.assertNotIn("CalcPresRampRate", SOURCE)
        self.assertNotIn("rPresLastCycle", SOURCE)
        self.assertNotIn("rPressureRampRate", SOURCE)
        self.assertNotIn("rMaxSpeed/UINT_TO_REAL(uiAcc)", SOURCE)
        self.assertNotIn("rMaxSpeed/UINT_TO_REAL(uiDec)", SOURCE)
        self.assertIn("ACCELERATION := UINT_TO_REAL(uiAcc)", SOURCE)
        self.assertIn("DECELERATION := UINT_TO_REAL(uiDec)", SOURCE)
        self.assertIn("PRESSURERAMPRATE := UINT_TO_REAL(uiPressureAccTime)", SOURCE)

    def test_fixed_cycle_and_outputs_are_explicit(self):
        self.assertIn("rCycleTimeMs : REAL := 1.0", SOURCE)
        self.assertIn("rCycle := rCycle + rCycleTimeMs * 0.001", SOURCE)
        self.assertIn("bPositionReached : BOOL", SOURCE)
        self.assertIn("bPositionReached := fbMoveContAbs.PositionReached", SOURCE)

    def test_emergency_stop_does_not_use_legacy_large_time(self):
        self.assertNotIn("DECELERATION := 99999.0", SOURCE)
        self.assertIn("rEmergencyStopTimeMs : REAL := 100.0", SOURCE)

    def test_stop_precedes_start_during_same_mode_restart(self):
        self.assertRegex(
            SOURCE,
            r"(?s)100,\s*105:\s*//[^\n]*\n"
            r"\s*IF rTrigEStop\.Q THEN.*?"
            r"ELSIF rTrigStop\.Q THEN\s*"
            r"bRestartPending := FALSE;\s*"
            r"bCmdExecute := uiPrevSentMode <> 0;\s*"
            r"iStep := 200;.*?"
            r"ELSIF iStep = 105 THEN\s*bCmdExecute := FALSE;.*?"
            r"ELSIF bRestartPending THEN",
        )

    def test_fresh_start_is_processed_before_pending_restart(self):
        running = SOURCE.split("      100, 105:", 1)[1].split("      200:", 1)[0]
        self.assertRegex(
            running,
            r"(?s)ELSIF iStep = 105 THEN.*?"
            r"ELSIF rTrigStart\.Q AND uiMode >= 1 AND uiMode <= 3 THEN\s*"
            r"uiStartMode := uiMode;\s*"
            r"IF uiMode = uiActiveMode THEN\s*"
            r"bRestartPending := TRUE;\s*iStep := 105;.*?"
            r"ELSIF bRestartPending THEN\s*bCmdExecute := TRUE;",
        )

    def test_accepting_motion_preserves_a_freshly_queued_same_mode_restart(self):
        self.assertRegex(
            SOURCE,
            r"IF bMotionAccepted THEN\s*"
            r"bRestartPending := \(iStep = 105\);",
        )
        self.assertRegex(
            SOURCE,
            r"IF bScaleOk THEN\s*uiActiveMode := uiStartMode;\s*bCmdExecute := TRUE;\s*"
            r"IF iStep <> 105 THEN\s*iStep := 100;",
        )

    def test_pending_restart_reuses_scale_sampled_on_external_start(self):
        self.assertNotIn("uiStartMode := uiActiveMode;", SOURCE)
        self.assertRegex(
            SOURCE,
            r"IF uiStartMode <> 0 THEN\s*bScaleOk := TRUE;\s*"
            r"bFlowPctSeg := bFlowPctMode AND iMechBaseClass = 1 AND uiStartMode = 1;",
        )

    def test_losing_start_cannot_change_motion_scale(self):
        self.assertRegex(SOURCE, r"IF uiStartMode <> 0 THEN\s+bScaleOk := TRUE;")

    def test_motion_execute_uses_actual_mode_and_scan_history(self):
        for block, mode in (("fbMoveContAbs", 1), ("fbMoveVel", 2), ("fbPresHdl", 3)):
            with self.subTest(block=block):
                self.assertRegex(SOURCE, rf"{block}\([^;]*EXECUTE := uiSentMode = {mode},")
        self.assertRegex(
            SOURCE,
            r"bMoveRising := \(uiSentMode = 1\) AND \(uiPrevSentMode <> 1\);",
        )
        self.assertRegex(SOURCE, r"uiPrevSentMode := uiSentMode;\s*END_FUNCTION_BLOCK")

    def test_segment_stopped_is_appended_to_axis_outputs(self):
        axis = SOURCE.split("FUNCTION_BLOCK FB_HydAxis\n", 1)[1]
        outputs = axis.split("VAR_OUTPUT", 1)[1].split("END_VAR", 1)[0]
        self.assertRegex(
            outputs, r"dwAlarmID\s*:\s*DWORD\s*;\s*bSegmentStopped\s*:\s*BOOL\s*:=\s*FALSE\s*;\s*$",
        )

    def test_new_motion_replaces_the_latched_position_segment_only_on_acceptance(self):
        for block, mode in (("fbMoveContAbs", 1), ("fbMoveVel", 2), ("fbPresHdl", 3)):
            with self.subTest(block=block):
                self.assertRegex(
                    SOURCE, rf"{mode}: bMotionAccepted := {block}\.Busy AND NOT {block}\.Error;",
                )
        self.assertRegex(
            SOURCE,
            r"(?s)IF bMotionAccepted THEN[^;]*;\s*"
            r"bPositionOwned := bMoveRising;\s*"
            r"bZeroEndOwned := bPositionOwned AND \(ABS\(rEndVel\) <= 0\.001\);\s*"
            r"bStoppedLatched := FALSE;",
        )

    def test_natural_completion_requires_the_accepted_move_and_both_inner_results(self):
        result = re.search(r"bNaturalComplete := ([^;]+);", SOURCE)
        self.assertIsNotNone(result)
        checks = re.split(r"\s+AND\s+", result.group(1))
        for check in (
            "bAxisOK", "bPositionOwned", "bZeroEndOwned", "NOT bStoppedLatched", "(uiSentMode = 1)",
            "fbMoveContAbs.PositionReached", "fbMoveContAbs.InEndVelocity",
            "NOT fbMoveContAbs.Busy", "NOT fbMoveContAbs.CommandAborted", "NOT fbMoveContAbs.Error",
        ):
            with self.subTest(check=check):
                self.assertIn(check, checks)
        self.assertLess(SOURCE.index("fbMoveContAbs(\n"), result.start())
        self.assertLess(SOURCE.index("fbHYD_ReadStatus("), result.start())

    def test_observed_takeover_clears_the_previous_position_result(self):
        self.assertRegex(
            SOURCE,
            r"(?s)OR \(\(iStep <> 200\) AND fbMoveContAbs\.CommandAborted\)"
            r"\s+OR \(bStoppedLatched AND bAxisOK AND \(iAxisState <> cAxisFinished\)\) THEN"
            r"\s+bPositionOwned := FALSE;\s+bZeroEndOwned := FALSE;\s+bStoppedLatched := FALSE;",
        )

    def test_segment_stopped_requires_a_finished_axis_ready_for_another_start(self):
        self.assertRegex(
            SOURCE,
            r"bAxisOK := fbHYD_ReadStatus\.Valid AND \(iAxisState <> cAxisFault\) AND NOT bAlarm;",
        )
        self.assertRegex(
            SOURCE,
            r"bSegmentStopped := bStoppedLatched AND bAxisOK AND \(iAxisState = cAxisFinished\)"
            r"\s+AND NOT bRestartPending\s+AND \(\(iStep = 10\) OR \(iStep = 100\)\);",
        )

    def test_toggle_flow_percent_mode_contract(self):
        # spec 2026-11-18 §4.4
        self.assertIn("bFlowPctMode : BOOL := TRUE", SOURCE)
        self.assertIn("bFlowPctSeg : BOOL", SOURCE)
        self.assertIn("rToggleVelCap : REAL := 700.0", SOURCE)
        self.assertIn("rPumpFlowPct := LIMIT(0.0, UINT_TO_REAL(uiSpd)*0.1, 100.0)", SOURCE)
        self.assertIn("PUMPFLOWPERCENT := rPumpFlowPct", SOURCE)
        # 目标点标尺：XFROM = XTO = rPos
        self.assertIn("XFROM := SEL(bFlowPctSeg, stHydAxisRef.rActPosition, rPos)", SOURCE)
        # PressureHandle 仍用带 5% 下限的 rFlowPercent
        self.assertIn("FLOWLIMITPERCENT:=rFlowPercent", SOURCE)
        self.assertIn("rFlowPercent := LIMIT(5, rFlowPercent, 100)", SOURCE)
        # MoveVelocity 不受百分比模式影响：fbMoveVel 仍用旧标尺 rVel
        self.assertIn("rVelContAbs := SEL(rPumpFlowPct > 0.0, 0.0, rToggleVelCap)", SOURCE)
        self.assertIn("rVelContAbs := rVel;", SOURCE)
        self.assertIn("VELOCITY := rVelContAbs", SOURCE)
        self.assertIn("CONTINUOUSUPDATE := TRUE, VELOCITY := rVel,", SOURCE)
        self.assertNotIn("rVel := SEL(", SOURCE)
        # 终审 I3：百分比模式终点速度不超过本段流量（否则 INENDVELOCITY 永不置位）
        self.assertIn(
            "  rEndVel := UINT_TO_REAL(SEL(bFlowPctSeg, uiEndSpd, MIN(uiEndSpd, uiSpd)))"
            "*0.1*0.01*rMaxSpeed;  //终点速度（百分比模式不超过本段流量）\r\n",
            SOURCE_RAW,
        )
        self.assertNotIn("rEndVel := UINT_TO_REAL(uiEndSpd)*0.1*0.01*rMaxSpeed;", SOURCE)

    def test_pressure_2dof_parameters_contract(self):
        # spec 2026-11-23 §7
        for number, field in (
            (34, "rPressureKsys"),
            (37, "rPressureKq"),
            (38, "rPressureBrakeTimeMs"),
            (39, "rPumpRippleOrder"),
            (11, "rPressureKp"),
            (14, "rPressureKi"),
        ):
            self.assertIn(f"IF stHydAxisRef.{field} > 0.0 THEN", SOURCE)
            self.assertIn(f"SetParameter({number}, stHydAxisRef.{field});", SOURCE)

    def test_pressure_push_notch_parameters_contract(self):
        # spec 2026-12-05 §4.3：0 = 不写，保持库默认关闭
        for number, field in ((43, "rPressureNotchHz"), (44, "rPressurePushMinBar")):
            self.assertIn(f"IF stHydAxisRef.{field} > 0.0 THEN", SOURCE)
            self.assertIn(f"SetParameter({number}, stHydAxisRef.{field});", SOURCE)
            self.assertIn(f"  {field}", STRUCT_SOURCE)


if __name__ == "__main__":
    unittest.main()
