EDITS = [("""              IF stHydAxisRef.rPressurePushMinBar > 0.0 THEN
                SetParameter(44, stHydAxisRef.rPressurePushMinBar);
              END_IF;
""", """              IF stHydAxisRef.rPressurePushMinBar > 0.0 THEN
                SetParameter(44, stHydAxisRef.rPressurePushMinBar);
              END_IF;
              // 压力段运动流量前馈（docs/data_deg/bug3/105_PI低压模保提速方案.md）：45 运动判定阈值 mm/s，
              // 目标压力 < 参数 44 且轴沿运动方向运动时补流到本段流量上限；0 = 不写，保持库默认关闭
              IF stHydAxisRef.rPressureMotionMinVel > 0.0 THEN
                SetParameter(45, stHydAxisRef.rPressureMotionMinVel);
              END_IF;
""")]
