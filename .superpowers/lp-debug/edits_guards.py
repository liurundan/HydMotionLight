EDITS = [("""     * +32: 推进状态与反馈陷波（pushRate + 陷波 24 B；pushActive 主机布局 +4）。 */
    assert(sizeof(HYD_MotionControlFB) <= 3480U);
""", """     * +32: 推进状态与反馈陷波（pushRate + 陷波 24 B；pushActive 主机布局 +4）。
     * +16: 压力段运动流量前馈（参数 45、份额 s、位置变化率与上一拍位置）。 */
    assert(sizeof(HYD_MotionControlFB) <= 3496U);
""")]
