# -*- coding: utf-8 -*-
"""验证 pid_analysis: JustFloat 解码 + 阶跃指标。不需要硬件/Qt。"""
import struct
import numpy as np

from pid_analysis import (TAIL, CH, FrameTimeline, is_protocol_reply,
                          decode_justfloat, analyze_step, suggest,
                          analyze_drive_window, describe_response, recommend_pid,
                          C_TAR_ANG, C_ACT_ANG, C_TAR_SPD, C_ACT_SPD, C_CUR, C_ERR)


def encode_frame(vals):
    return struct.pack("<%df" % len(vals), *vals) + TAIL


def synth():
    """合成一段带20%超调 + 稳态抖动的阶跃响应, 返回逐帧 float 列表。"""
    rng = np.random.default_rng(0)
    fs = 200.0
    n = int(5.0 * fs)
    t = np.arange(n) / fs
    tstep = 1.0
    A = 100.0
    a, b = 6.0, 12.0
    ta = np.zeros(n)
    act = np.zeros(n)
    for k in range(n):
        if t[k] >= tstep:
            tp = t[k] - tstep
            env = np.exp(-a * tp)
            act[k] = A * (1.0 - env * (np.cos(b * tp) + (a / b) * np.sin(b * tp)))
            ta[k] = A
        else:
            act[k] = 0.0
            ta[k] = 0.0
    # 稳态抖动(到位后)
    jit = 0.15 * np.sin(2 * np.pi * 4.0 * t) + 0.05 * rng.standard_normal(n)
    act = act + jit

    frames = []
    for k in range(n):
        frames.append((ta[k], act[k], 0.0, 0.0, 0.0, ta[k] - act[k]))
    return t, ta, act, frames


def main():
    # 0) 串口一次 read() 可能批量返回多帧；时间轴仍必须逐帧递增 5ms。
    timeline = FrameTimeline(sample_period=0.005)
    t_batch_1 = timeline.take(3)
    t_batch_2 = timeline.take(2)
    assert np.allclose(t_batch_1 + t_batch_2,
                       [0.000, 0.005, 0.010, 0.015, 0.020]), \
        "批量解帧导致时间戳重复"
    assert is_protocol_reply("OK D")
    assert is_protocol_reply("PIDTUNE READY")
    assert not is_protocol_reply("DP"), "二进制遥测被误报成ASCII回执"
    print("[OK] 200Hz时间轴与ASCII回执过滤")

    t, ta, act, frames = synth()

    bad_act = act.copy()
    bad_act[-1] = np.nan
    assert analyze_step(t, ta, bad_act) is None, "NaN遥测不应进入波形诊断"

    tn = np.arange(700) / 200.0
    target_n = np.where(tn >= 0.5, 100.0, 0.0)
    no_motion = np.zeros_like(tn)
    no_response = analyze_step(tn, target_n, no_motion)
    assert no_response["tracking_state"] == "no_response"
    blocked = recommend_pid(no_response, (25.0, 0.001, 0.3),
                            (8.3, 0.25, 0.38))
    assert blocked["blocked"] is True and blocked["primary_loop"] is None
    assert "未跟随" in suggest(no_response, (25.0, 0.001, 0.3),
                               (8.3, 0.25, 0.38))

    tm = np.arange(1000) / 200.0
    target_m = np.where(tm >= 0.5, 100.0, 0.0)
    actual_m = np.where(tm >= 0.5,
                        100.0 * (1.0 - np.exp(-(tm - 0.5) / 2.0)), 0.0)
    moving = analyze_step(tm, target_m, actual_m)
    assert moving["tracking_state"] == "moving"
    moving_rec = recommend_pid(moving, (25.0, 0.001, 0.3),
                               (8.3, 0.25, 0.38))
    assert moving_rec["blocked"] is True
    assert moving_rec["angle"][0] == 25.0, "单调慢响应不应被误判为振荡并降低Kp"

    actual_o = np.where(tn >= 0.5, 95.0, 0.0)
    offset = analyze_step(tn, target_n, actual_o)
    assert offset["tracking_state"] == "steady_offset"
    offset_rec = recommend_pid(offset, (25.0, 0.001, 0.3),
                               (8.3, 0.25, 0.38))
    assert offset_rec["blocked"] is True
    assert offset_rec["angle"][1] == 0.001, "单次位置波形不应自动增加积分"

    # 阶跃后不足2秒时不能把瞬态误当稳态，更不能据此推荐PID。
    assert analyze_step(t[:500], ta[:500], act[:500]) is None, \
        "观察时间不足却提前生成了阶跃指标"

    # 持续振荡直到观测末尾时，必须报告“尚未整定”，不能给出假的整定时间。
    tu = np.arange(700) / 200.0
    target_u = np.where(tu >= 0.5, 100.0, 0.0)
    actual_u = np.where(tu >= 0.5,
                        100.0 + 20.0 * np.sin(2 * np.pi * 4 * (tu - 0.5)),
                        0.0)
    unsettled = analyze_step(tu, target_u, actual_u)
    assert unsettled is not None and unsettled["settled"] is False
    assert np.isnan(unsettled["settle"]), "持续振荡却给出了整定时间"
    assert unsettled["crossing_count"] >= 6
    assert 3.5 <= unsettled["oscillation_hz"] <= 4.5

    # 2Hz振荡在不同窗口相位下都应保持“振荡中”，不能一会儿变成普通未整定。
    for end_time in (2.51, 2.65, 2.80, 3.00, 3.30):
        t2 = np.arange(int(end_time * 200.0)) / 200.0
        target_2hz = np.where(t2 >= 0.5, 100.0, 0.0)
        actual_2hz = np.where(
            t2 >= 0.5,
            100.0 + 20.0 * np.sin(2 * np.pi * 2.0 * (t2 - 0.5)),
            0.0)
        wave_2hz = analyze_step(t2, target_2hz, actual_2hz)
        assert wave_2hz["tracking_state"] == "oscillating"
        assert 1.8 <= wave_2hz["oscillation_hz"] <= 2.2

    # 大幅未衰减波动时，只给一轮保守值：先降角度Kp，绝不自动增益。
    severe = dict(unsettled)
    severe.update(amp=1244.89, overshoot=5.0, ss_err=-130.27,
                  jitter_pp=1307.11, jitter_rms=309.678,
                  speed_saturation=0.0, current_saturation=0.0,
                  speed_tracking_nrmse=0.10,
                  target_speed_reversals=6, actual_speed_reversals=6,
                  drive_data_available=True)
    rec = recommend_pid(severe, (25.0, 0.001, 0.3), (8.3, 0.25, 0.38))
    assert rec["primary_loop"] == "A"
    assert rec["angle"] == (22.5, 0.001, 0.3)
    assert rec["speed"] == (8.3, 0.25, 0.38)
    assert 0.25 <= rec["test_mm"] <= 0.35
    description = describe_response(severe)
    assert "超调轻微" in description
    assert "末窗波动严重" in description
    assert "未收敛振荡" in description
    assert "尚未整定" in description
    report = suggest(severe, (25.0, 0.001, 0.3), (8.3, 0.25, 0.38))
    assert "下一轮参考 A：P=22.5000 I=0.0010 D=0.3000" in report
    assert "建议小阶跃：D 0.25 mm" in report
    assert "不会自动下发" in report

    inner = dict(severe)
    inner.update(speed_tracking_nrmse=0.50,
                 target_speed_reversals=0, actual_speed_reversals=6)
    inner_rec = recommend_pid(inner, (25.0, 0.001, 0.3),
                              (8.3, 0.25, 0.38))
    assert inner_rec["primary_loop"] == "S"
    assert inner_rec["angle"] == (25.0, 0.001, 0.3)
    assert inner_rec["speed"] == (7.47, 0.25, 0.38)
    anti_phase = dict(severe)
    anti_phase.update(speed_tracking_nrmse=1.4,
                      target_speed_reversals=6, actual_speed_reversals=6)
    anti_rec = recommend_pid(anti_phase, (25.0, 0.001, 0.3),
                             (8.3, 0.25, 0.38))
    assert anti_rec["blocked"] is True, "速度严重失真时不能误判为角度环问题"
    high_kp = recommend_pid(severe, (100.0, 0.001, 0.3),
                            (8.3, 0.25, 0.38))
    assert high_kp["test_mm"] <= 0.05, "高Kp时不能强制推荐0.25mm阶跃"
    high_speed_kp = recommend_pid(severe, (25.0, 0.001, 0.3),
                                  (20.0, 0.25, 0.38))
    assert high_speed_kp["test_mm"] <= 0.10, \
        "建议阶跃还应给速度环电流指令留出余量"
    saturated_slow = dict(severe)
    saturated_slow.update(tracking_state="settled", settled=True, rise=0.8,
                          overshoot=0.0, jitter_pp=0.0, jitter_rms=0.0,
                          speed_saturation=0.5, current_saturation=0.0,
                          target_speed_reversals=0, actual_speed_reversals=0)
    saturated_rec = recommend_pid(saturated_slow, (25.0, 0.001, 0.3),
                                  (8.3, 0.25, 0.38))
    assert saturated_rec["angle"][0] <= 25.0, "限幅数据不能用于增加Kp"

    # 目标速度/电流长期贴限幅时，报告必须阻止把大阶跃当成精调依据。
    drive = analyze_drive_window(np.arange(500) / 200.0,
                                 np.full(500, 1000.0),
                                 np.full(500, 900.0),
                                 np.full(500, 10000.0), 0.0)
    assert drive["speed_saturation"] > 0.99
    assert drive["current_saturation"] > 0.99
    saturated = dict(severe)
    saturated.update(drive)
    assert "速度限幅" in suggest(saturated, (25.0, 0.001, 0.3),
                                 (8.3, 0.25, 0.38))

    td = np.arange(2000) / 200.0
    early_sat = np.where(td < 0.5, 1000.0, 0.0)
    diluted = analyze_drive_window(td, early_sat, early_sat, early_sat * 10.0, 0.0)
    assert diluted["speed_saturation"] > 0.20, "静止尾段不应稀释最初的速度限幅"
    assert diluted["drive_data_available"] is True

    # 1) 编码 -> 随机分块喂入 -> 解码, 比对
    stream = bytearray()
    for f in frames:
        stream += encode_frame(f)
    # 故意在数据流前面加垃圾, 并打乱分块
    stream = bytearray(b"\x11\x22\x33") + stream
    acc = bytearray()
    out = []
    i = 0
    rng = np.random.default_rng(1)
    while i < len(stream):
        step = int(rng.integers(1, 40))
        acc += stream[i:i + step]
        i += step
        out.extend(decode_justfloat(acc))
    assert len(out) == len(frames), "帧数不符: %d vs %d" % (len(out), len(frames))
    for a, b in zip(out, frames):
        assert all(abs(x - y) < 1e-5 for x, y in zip(a, b)), "解码数值不符"
    print("[OK] JustFloat 解码: %d 帧全部正确(含垃圾字节/随机分块)" % len(out))

    # 2) 指标
    tt = [k / 200.0 for k in range(len(frames))]
    m = analyze_step(tt, ta, act)
    assert m is not None, "没检测到阶跃"
    print("[OK] 检测到阶跃 @ %.2fs 目标=%.1f 起=%.2f 幅值=%.1f" % (m["t"], m["target"], m["y0"], m["amp"]))
    print("     上升=%.1fms 超调=%.1f%% 整定=%.0fms 稳态误差=%.2f 抖动峰峰=%.2f RMS=%.3f"
          % (m["rise"] * 1000, m["overshoot"], m["settle"] * 1000, m["ss_err"], m["jitter_pp"], m["jitter_rms"]))
    # 理论超调 ~20.8%
    assert 15.0 < m["overshoot"] < 27.0, "超调识别异常: %.1f" % m["overshoot"]
    assert 0.02 < m["rise"] < 0.20, "上升时间异常: %.3f" % m["rise"]
    assert m["jitter_pp"] > 0.2, "稳态抖动未识别: %.3f" % m["jitter_pp"]
    assert abs(m["ss_err"]) < 1.0, "稳态误差异常: %.3f" % m["ss_err"]

    print("[OK] 指标在合理范围")
    print("\n--- 建议输出 ---")
    print(suggest(m))


def test_pid_analysis_end_to_end():
    """让 pytest 也能发现并执行与直接运行脚本相同的完整回归。"""
    main()


if __name__ == "__main__":
    main()
