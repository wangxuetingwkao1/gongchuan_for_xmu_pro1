"""底盘CSV列与同步检查；不把不同Q回读时刻的值冒充同帧轮速。"""
import time

WHEELS = ['agv_w%d_%s' % (i, key) for i in range(4) for key in ('t', 'a')]
CORE = ['base_body_right', 'base_body_front', 'base_body_turn'] + WHEELS
# 蓝牙仅12通道：底盘指令、八路轮速及Case仍必须在同一帧。
FAST = CORE + ['eye_step']
# 放置与暂存P3的低速参数随CSV保存，轮速同步检查仍只针对CORE。
P3_DRIVE = ['eye_place_yaw_share', 'eye_place_lat_min', 'eye_place_yaw_min', 'eye_place_turn_first']
FIELDS = ['eye_step', 'eye_paused', 'eye_state_ms',
          'base_body_right', 'base_body_front', 'base_body_turn',
          'loc_x', 'loc_y', 'loc_yaw', 'arm_ext_now', 'arm_lift_now', 'arm_yaw_now',
          'eye_ext_error', 'eye_lift_error', 'eye_yaw_error'] + WHEELS + P3_DRIVE + [
          'eye_station', 'eye_substep', 'eye_block', 'eye_block_actual', 'eye_block_limit',
          'eye_place_yaw_mode', 'eye_place_yaw_error', 'eye_du', 'eye_dv']
HEADER = ['t'] + FIELDS + ['sample_valid', 'core_age_ms', 'core_skew_ms', 'telemetry_received_mono'] + [n+'_age_ms' for n in FIELDS]


def sample(values, times, elapsed):
    now = time.monotonic()
    stamps = [times.get(n) for n in CORE]
    complete = all(n in values for n in CORE) and all(s is not None for s in stamps)
    skew = (max(stamps)-min(stamps))*1000 if complete else None
    age = max(0, now-min(stamps))*1000 if complete else None
    valid = complete and skew < 0.001 and age < 500
    # 失配/陈旧行将核心数值留空，同时保留帧龄，不能参与目标-实际误差统计。
    row = ['%.4f' % elapsed] + [values.get(n, '') if valid or n not in CORE else '' for n in FIELDS]
    row += [int(valid), '' if age is None else round(age, 3),
            '' if skew is None else round(skew, 3), stamps[0] if valid else '']
    row += [round(max(0, now-times[n])*1000, 3) if n in times else '' for n in FIELDS]
    return row, stamps[0] if valid else None
