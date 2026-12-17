"""只解释板端实际卡点；不发送命令，不改变状态机。"""
# 固件进入251时复用三列高速卡点字段，不占用额外的USB遥测通道。
ARM_FAULT_FIELDS = ('arm_fault_id', 'arm_fault_age_ms', 'arm_fault_case', 'arm_fault_reason')


def _arm_fault(values):
    group, motor = divmod(int(values.get('eye_block', 0)), 10)
    reason = {6: '反馈超过100ms', 7: '反馈不足3帧', 8: '上电零位未建立'}.get(group)
    if not reason or motor not in (5, 6, 7):
        return None, None
    return motor, reason


def arm_fault_row(values):
    if values.get('eye_step') != 251 or values.get('eye_error') != 20:
        return ('',) * 4
    motor, reason = _arm_fault(values)
    if not motor or any(k not in values for k in ('eye_block_actual', 'eye_block_limit')):
        return ('',) * 4
    return motor, round(values['eye_block_actual'], 3), int(values['eye_block_limit']), reason


def grab_condition_text(values):
    step = int(values.get('eye_step', -1))
    if step == 250:
        return '已停止，不执行跟随；需要复位后重新启动。'
    rejected = step == 0 and not values.get('eye_active')
    if values.get('eye_error') == 20 and (step == 251 or rejected):
        title = '拒绝启动（错误20）' if rejected else '故障Case251（20）'
        motor, reason = _arm_fault(values)
        if not motor:
            return title + '，机构反馈异常，尚无故障轴记录。'
        if not rejected and 'eye_block_limit' in values:
            title += '，原 Case%d' % values['eye_block_limit']
        axis = {5:'升降', 6:'伸缩', 7:'云台'}[motor]
        if reason == '反馈超过100ms':
            reason = '反馈超时，已超过100ms'
        detail = '%s，卡点%d。%s ID%d %s' % (title, values['eye_block'], axis, motor, reason)
        age = values.get('eye_block_actual')
        if age is not None:
            detail += '，未收到反馈' if age < 0 else '，帧龄 %.3f ms' % age
        check = '检查上电零位' if reason == '上电零位未建立' else '检查CAN反馈和供电'
        return detail + '。' + check + ('，恢复后再启动。' if rejected else '，恢复后复位。')
    if step == 251:
        return '已锁定在故障Case251，错误%s；后续帧不会恢复动作，需先复位。' % values.get('eye_error', '--')
    if rejected and values.get('eye_station') == 3 and values.get('eye_error') == 35:
        return '抓回拒绝启动（错误35）。检查B7和2号预定位伸出是否达到8674设定值，1号和3号是否达到8670设定值，再核对8669和8675、机构行程及抓回参数。'
    if not values.get('eye_active'):
        return '本站未启动。'
    code = values.get('eye_block')
    if code is None:
        return '当前固件缺少明确卡点字段；先看顶部实际Case和等待号，不以选中的参数页判断。'
    code = int(code)
    a, b = values.get('eye_block_actual', 0), values.get('eye_block_limit', 0)
    if code == 120:return 'B7实际或回找所需半径%.2f mm，已达行程上限%.2f mm。检查进站位置与2号物块。' % (a,b)
    if code == 121:return 'B1伸缩到限，Y仍差%+.2f mm，允许±%.2f mm。底盘不补，请核对B7对中位置。' % (a,b)
    if code == 122:return 'B7等首图，回本轮放2号时的记录点找。还差%.2f mm，允许%.2f mm。' % (a,b)
    if code == 123:return 'B7停车等中间物块新图（job0/type3）。只在首图前且有本轮参考点才会回找。'
    if code == 124:return 'B7底盘对中2号物块，X误差%+.2f mm，Y误差%+.2f mm。' % (a,b)
    if code == 125:return 'B0等本件观察姿态到位，云台实际%.2f°，目标%.2f°，暂不采用视觉帧。' % (a,b)
    if code == 126:return 'B7中间物块入窗，已确认%.0f/%.0f张新图。确认后发0x43，不计件。' % (a,b)
    if code == 127:return 'B1本件入窗，已确认%.0f/%.0f张新图。' % (a,b)
    if code == 128:return '抓回避碰参数无效。检查地面环号、伸缩限位、8669转角、8675转前伸出、8670侧环伸出和8674中环伸出。'
    if code == 129:
        ring = 2 if step == 7 else int(values.get('eye_ring',0))
        label = {1:'地面1号环（8670）', 2:'地面2号环（8674）', 3:'地面3号环（8670）'}.get(ring,'本环')
        return '抓回%s不下降，目标与实测伸出中较小值%.2f mm，至少需要%.2f mm。底盘不补。' % (label,a,b)
    if code == 130:return '抓回转云台前等伸出。实测%.2f mm，至少需要%.2f mm。检查8675转前最低伸出和8669转角。' % (a,b)
    if code == 36:return '伸缩端点，底盘申请补位%.1f mm/s（正前负后），限速%.1f。' % (a,b)
    if code == 37:return '底盘前后限位，当前或请求X %.2fmm，限制后目标X %.2fmm。' % (a,b)
    if code == 90:return '放置P0等三环新参考：位图%.0f/%.0f（1=环1、2=环2、4=环3）；此时不取料。' % (a,b)
    if code == 91:return 'P3底盘对环，距目标XY还差%.2fmm，允许%.2fmm。' % (a,b)
    if code in (92, 131):
        source = '首件视觉相对yaw' if values.get('eye_place_yaw_mode') == 1 else '定位航向'
        if code == 131:
            return 'P3近环暂停平移，先回正。%s偏差%.2f°，回到≤%.2f°或距目标超过32 mm后按新图补XY。' % (source,a,b)
        reason = 'P3停平移，先纠航再用新图复查XY。' if step == 3 else '放置等待航向合格。'
        return '%s%s还差%.2f°，允许≤%.2f°。' % (reason,source,a,b)
    if code == 93:return 'P3放置XY与当前采用的航向均入窗，已确认%.0f/%.0f张新图。' % (a,b)
    if code == 94:return 'P3等本件有效环图（当前标签%.0f，目标环%.0f）；检查站/件号/帧龄。' % (a,b)
    if code == 95:
        if values.get('loc_valid') == 0:
            return 'P3全场定位无效，等定位恢复后再采用新环图。'
        if 'arm_yaw_now' in values and 'arm_work_yaw' in values and abs(values['arm_yaw_now']-values['arm_work_yaw']) >= .6:
            return 'P3等云台转正，实际%.2f°，目标%.2f°，误差需小于0.6°。当前图只记录。' % (values['arm_yaw_now'],values['arm_work_yaw'])
        return 'P3等观察姿态到位，伸缩当前%.2f mm，目标%.2f mm。检查升降、伸缩和云台。' % (a,b)
    if code == 99:return 'P3丢图小退找环：已退%.2f / %.2fmm，见环立即恢复对准；本次只退一次。' % (a,b)
    if code == 98:return 'P3圆环贴边：允许底盘纠偏并确认下降。距目标%.2fmm，窗口%.2fmm；贴边图入窗也计确认。' % (a,b)
    if code == 96:return 'P4先伸出：当前%.2f / 目标%.2fmm；到位才下降。' % (a,b)
    if code == 97:return 'P4保持伸出下降，当前%.2f mm，目标%.2f mm。三轴到位才松爪。' % (a,b)
    if code == 70:return '放料前底盘离记录车位%.2f mm，允许%.2f mm。' % (a,b)
    if code == 71:return '放料前底盘航向误差%+.2f度，允许%.2f度。' % (a,b)
    if code == 60:return 'G1 等实际观察高度到位：当前%.1f，目标%.1f mm' % (a,b)
    if code in (61,62):return '%s %s误差%+.1f mm，当前门槛±%.1f mm；%s' % ('G3低位' if step==3 else 'G1高位','X横移' if code==61 else 'Y伸缩',a,b,'未进窗不能闭爪，抓取不等yaw' if step==3 else '未进窗不能下降')
    if code in (63,64):return '旧版帧间%s变化%.1f mm，门槛%.1f mm（新版已停用）' % ('X' if code==63 else 'Y',a,b)
    if code == 38:return '高位已记录 %.0f/%.0f 张入窗图，容忍中间一张出窗；当前图须入窗才下降，不看底盘yaw。' % (a,b)
    if code == 39:return '相对速度%.1f mm/s，需≤%.1f，继续跟随。' % (a,b)
    if code == 40:return '前移无进展，本站禁止再向前。实测变化%.2fmm，不足%.1fmm。' % (a,b)
    if code == 41:return '伸缩%.2fmm已接近端点%.2fmm，前后补偿关闭，等物块转回。' % (a,b)
    if code == 42:return '暂停下降，仍跟随。最大偏差%.2fmm，要求≤%.2fmm。' % (a,b)
    if code == 43:return '重新看到物块，等下一帧确认相对速度再下降。'
    if code == 45:return '高位退车补伸，实际 %.2f mm，至少 %.2f mm。等实测退车和伸出到位后重新数两帧。' % (a,b)
    if code == 46:return '已到后限，高位等待。伸出 %.2f mm，最小 %.2f mm，不能继续后退。' % (a,b)
    if code == 47:return '前后补偿未启用，伸出 %.2f mm，最小 %.2f mm。填好前后行程、开启补偿并重启本站。' % (a,b)
    if code == 48:return '最小伸出 %.2f mm 超过伸缩上限 %.2f mm，请调小。' % (a,b)
    if code == 49:return '暂停下降，实际伸出 %.2f mm，补到 %.2f mm 再继续。' % (a,b)
    if code == 44:return '单帧漏检，暂停XY，高位保留确认进度 %.0f/%.0f，等本件新图。' % (a,b)
    if code == 50:return '码垛S0：底盘XY还差%.2fmm，要求≤%.2fmm；未进入S1。' % (a,b)
    if code == 51:return '码垛S0靠近目标，先停平移纠航。航向还差%.2f°，允许≤%.2f°。单测保持启动航向，自动用本站路线角。航向合格后复查XY。' % (a,b)
    if code == 52:return '码垛S0的XY和航向均入窗，已确认%.0f/%.0f张新图。确认后进入S1取料。' % (a,b)
    if code == 53:return '码垛S0等待当前底块的有效新图或有效定位，已停平移。'
    if code in (1, 11):
        return ('本轮还没有采用过有效身份的圆心帧，尚不能跟物块。' if code == 1 else
                '本轮还没有采用过物块帧，尚不能跟随；检查站号、件号、type和槽号。')
    labels = {2:'圆心',3:'圆心',4:'圆心',5:'圆心',6:'圆心',12:'物块',13:'物块',14:'物块',15:'物块',16:'物块'}
    if code in labels:
        name=labels[code]; reason=code if code<10 else code-10
        if reason == 2:return '%s缓存属于上一轮，等待本轮新帧。' % name
        if reason == 3:return '%s帧标记“不可见”，有坐标也不会用于运动。' % name
        if reason == 4:return '%s被视觉标记“贴边截断”，暂停运动。' % name
        if reason == 5:return '%s被视觉标记“同色多个”，暂停运动。' % name
        if reason == 6:return '%s有效图已过期：%.1fms > %.1fms。屏上XY只是最后坐标，不能据此下降/闭爪；等本件新有效图，不是PID不到位。' % (name,a,b)
    if code == 7:return '圆心帧早于本Case；等待进入本Case之后的新圆心。'
    if code == 21:return '尚未开始跟物块：圆心XY还差%.2fmm，要求≤%.2fmm。' % (a,b)
    if code == 22:return '航向尚未到位：差%.2f°，要求小于%.2f°。' % (a,b)
    if code == 23:return '圆心位置和航向已满足；稳定新帧%.0f/%.0f，尚未完成圆心确认。' % (a,b)
    if code == 24:return ('圆心已完成；正在等本件有效物块新帧，已确认%.0f/%.0f帧。' if step == 1 else '位置已进入抓取窗口，连续稳定新帧%.0f/%.0f，暂不进入下一步。') % (a,b)
    if code == 25:return '圆心已完成，底盘尚未回到记录位置：还差%.2fmm，要求小于%.2fmm。' % (a,b)
    if code == 26:return '当前物块帧已经用过，等待下一张新图再修正目标。'
    if code == 27:return 'G3低位跟随：实际高度还差%.2fmm，允许%.2fmm；高度与当前图低位XY到位即闭爪。' % (a,b)
    if code == 28:return '跟随在执行，但伸缩还差%.2fmm，要求小于%.2fmm，暂不闭爪。' % (a,b)
    if code == 32:return '升降仍在运动：%.0frpm，要求小于%.0frpm，暂不进入下一步。' % (a,b)
    if code == 33:return '伸缩实际%.2fmm越过允许边界%.2fmm，暂不闭爪。' % (a,b)
    if code == 35:return '固定抓取时伸缩仍在运动：%.0frpm，要求小于%.0frpm。' % (a,b)
    if code == 30:return '全场定位无效，圆心逼近暂停。'
    if code == 31 and int(values.get('eye_station',0)) == 3 and step == 7:
        return 'B7中心对中（job0），相机X误差%.2f mm，Y误差%.2f mm。对中0x43不计抓回件数。' % (a,b)
    if code == 31 and int(values.get('eye_station',0)) == 3 and step == 1:
        return 'B1云台修X，伸缩修Y。相机X误差%+.2f mm，Y误差%+.2f mm，底盘不补。' % (a,b)
    if code == 31:
        text=('物块跟随已执行；X误差%.2fmm，Y误差%.2fmm。' if step in (2,3) else '本帧继续跟随；相机X误差%.2fmm，Y误差%.2fmm。') % (a,b)
        if 'arm_ext_now' in values and 'eye_ext_error' in values:
            current=values['arm_ext_now'];text+=' 伸缩%.2f→%.2fmm。' % (current,current+values['eye_ext_error'])
        if all(n in values for n in ('base_body_right','base_body_front')):
            text+=' 底盘右/前速度%.1f/%.1fmm/s。' % (values['base_body_right'],values['base_body_front'])
        return text
    wait=int(values.get('eye_wait',0))
    return {100:'还在回初始姿态，尚未开始跟物块。',101:'观察姿态还未完成机构到位确认。',
            113:'第三件在车盘开20度放下，再抬最高并开140度。',114:'抬升收缩到位后发0x2C入槽复核。',119:'B7等中心物块job0/type3，label为任务码中物理2号环对应槽。对中只发一次43，不计抓回件数。',118:'抓回放料收尾：先抬最高，料盘转避碰角，再回工作角和伸缩0，回位完成才发43。',115:'等待匹配0x37；失败回工作位重抓本件，超时保持。',117:'复核失败，云台回工作观察位；不换件/槽位，回位后等本件新坐标继续抓。',116:'已完成上一件，等待下一件job切换，禁止重复抓取。',107:'高位已确认，下降继续跟随；高度与当前图低位XY到位立即闭爪，漏图暂停不抬升。',108:'伸缩还未到当前目标。',109:'已闭爪，正在等夹紧保持时间。',
            110:'底盘原位停车，机构回车盘放料。',111:'已抓稳，正在抬高。',112:'G1高位跟随，三张有效图内两张入窗且当前入窗，不等yaw。'}.get(wait,'本步执行或正在切换。')
