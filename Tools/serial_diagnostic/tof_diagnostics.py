"""只读中前 ToF 出数证据；原始状态不等同于串口或 I2C 错误。"""
TOF_DIAGNOSTIC_PARAMS = {
    0x0060: "API/初始化/有效性/最近恢复原因",
    0x0061: "观测及接受的硬件序号/ready/最后 API 错误",
    0x0062: "本次初始化后成功读取结果次数",
    0x0063: "本次初始化后重复序号次数",
    0x0064: "累计启动尝试次数",
    0x0065: "最大轮询间隔 ms",
    0x0066: "距启动/最近新量测的年龄 ms",
    0x0067: "诊断快照时间 ms",
}


def tof_report(values, telemetry):
    lines = ["JINGFANG 中前 ToF 只读诊断",
             "各参数独立读取，可能跨快照；结果/重复计数在每次初始化时归零。",
             "先比较启动次数判断是否同一轮；不要跨重启直接相减计数。"]
    for pid, name in TOF_DIAGNOSTIC_PARAMS.items():
        value = values.get(pid)
        if value is None or value == 0xFFFFFFFF:
            text = "未知/未收到（固件不支持、快照读取失败或查询超时）"
        elif pid == 0x0060:
            reason = {0: "尚无", 1: "150ms无新结果", 2: "连续API读取错误"}.get((value >> 18) & 3, "未知")
            text = (f"0x{value:08X} API={value & 255} 连续错误={(value >> 8) & 255} "
                    f"初始化={(value >> 16) & 1} 有效={(value >> 17) & 1} 最近恢复={reason}")
        elif pid == 0x0061:
            error = (value >> 24) & 255
            error = error - 256 if error >= 128 else error
            text = (f"0x{value:08X} 观测序号={value & 255} 接受序号={(value >> 8) & 255} "
                    f"ready={(value >> 16) & 1} 已接受首帧={(value >> 17) & 1} API原码={error}")
        else:
            text = str(value)
        lines.append(f"0x{pid:04X} {name}: {text}")
    lines.append(f"最新 0x83 原始字段: {telemetry!r}")
    lines.append("重复计数增长表示收到同一硬件序号；ready=0表示本次未就绪；轮询间隔大表示任务未及时轮询。")
    return "\n".join(lines)
