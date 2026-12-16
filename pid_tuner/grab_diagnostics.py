"""只解释板端实际卡点；不发送命令，不改变状态机。"""
# 固件进入251时复用三列高速卡点字段，不占用额外的USB遥测通道。
ARM_FAULT_FIELDS = ('arm_fault_id', 'arm_fault_age_ms', 'arm_fault_case', 'arm_fault_reason')


def arm_fault_row(values):
    if values.get('eye_step') != 251 or values.get('eye_error') != 20:
        return ('',) * 4
    code = int(values.get('eye_block', 0))
    group, motor = divmod(code, 10)
    reason = {6: '反馈超过100ms', 7: '反馈不足3帧', 8: '上电零位未建立'}.get(group)
    if not reason or motor not in (5, 6, 7) or any(k not in values for k in ('eye_block_actual', 'eye_block_limit')):
        return ('',) * 4
    return motor, round(values['eye_block_actual'], 3), int(values['eye_block_limit']), reason


def grab_condition_text(values):
    step = int(values.get('eye_step', -1))
    if step == 250:
        return '已停止，不执行跟随；需要复位后重新启动。'
    if step == 251 and values.get('eye_error') == 20:
        motor, age, case, cause = arm_fault_row(values)
        if not motor:
            return '故障Case251（20），机构反馈异常，尚无故障轴记录。'
        axis = {5:'升降', 6:'伸缩', 7:'云台'}[motor]
        age_text = '未收到反馈' if age < 0 else '帧龄 %.3f ms' % age
        return '故障Case251（20），原 Case%d，%s ID%d，%s，%s。排除故障后复位。' % (case,axis,motor,cause,age_text)
    if step == 251:
        return '已锁定在故障Case251，错误%s；后续帧不会恢复动作，需先复位。' % values.get('eye_error', '--')
    if not values.get('eye_active'):
        return '尚未启动抓取。'
    code = values.get('eye_block')
    if code is None:
        return '当前固件缺少明确卡点字段；先看顶部实际Case和等待号，不以选中的参数页判断。'
    code = int(code)
    a, b = values.get('eye_block_actual', 0), values.get('eye_block_limit', 0)
    if code == 36:return '伸缩端点，底盘申请补位%.1f mm/s（正前负后），限速%.1f。' % (a,b)
    if code == 37:return '底盘前后限位，当前或请求X %.2fmm，限制后目标X %.2fmm。' % (a,b)
    if code == 70:return '放料前底盘离记录车位%.2f mm，允许%.2f mm。' % (a,b)
    if code == 71:return '放料前底盘航向误差%+.2f度，允许%.2f度。' % (a,b)
    if code == 60:return 'G1 等观察高度和速度稳定：当前%.1f，目标%.1f mm' % (a,b)
    if code in (61,62):return 'G1 %s误差%+.1f mm，需进入±%.1f mm' % ('X横移' if code==61 else 'Y伸缩',a,b)
    if code in (63,64):return '旧版帧间%s变化%.1f mm，门槛%.1f mm（新版已停用）' % ('X' if code==63 else 'Y',a,b)
    if code == 38:return '高位已入窗 %.0f/%.0f 帧，不要求底盘yaw到位或帧间坐标静止。' % (a,b)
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
    if code == 51:return '码垛S0：XY已入窗并停止平移，全场定位到0°还差%.2f°，要求≤%.2f°。' % (a,b)
    if code == 52:return '码垛S0：XY/航向已入窗，已停车确认新帧%.0f/%.0f；满足后进入S1。' % (a,b)
    if code == 53:return '码垛S0：等待本Case有效底块新帧或有效定位；已停止底盘。'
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
        if reason == 6:return '%s帧已过期：%.3fms，允许最多%.3fms。' % (name,a,b)
    if code == 7:return '圆心帧早于本Case；等待进入本Case之后的新圆心。'
    if code == 21:return '尚未开始跟物块：圆心XY还差%.2fmm，要求≤%.2fmm。' % (a,b)
    if code == 22:return '航向尚未到位：差%.2f°，要求小于%.2f°。' % (a,b)
    if code == 23:return '圆心位置和航向已满足；稳定新帧%.0f/%.0f，尚未完成圆心确认。' % (a,b)
    if code == 24:return ('圆心已完成；正在等本件有效物块新帧，已确认%.0f/%.0f帧。' if step == 1 else '位置已进入抓取窗口，连续稳定新帧%.0f/%.0f，暂不进入下一步。') % (a,b)
    if code == 25:return '圆心已完成，底盘尚未回到记录位置：还差%.2fmm，要求小于%.2fmm。' % (a,b)
    if code == 26:return '当前物块帧已经用过，等待下一张新图再修正目标。'
    if code == 27:return '下降还差%.2fmm，允许%.2fmm；不等电机低速或底盘到位。' % (a,b)
    if code == 28:return '跟随在执行，但伸缩还差%.2fmm，要求小于%.2fmm，暂不闭爪。' % (a,b)
    if code == 32:return '升降仍在运动：%.0frpm，要求小于%.0frpm，暂不进入下一步。' % (a,b)
    if code == 33:return '伸缩实际%.2fmm越过允许边界%.2fmm，暂不闭爪。' % (a,b)
    if code == 35:return '固定抓取时伸缩仍在运动：%.0frpm，要求小于%.0frpm。' % (a,b)
    if code == 30:return '全场定位无效，圆心逼近暂停。'
    if code == 31:
        text=('物块跟随已执行；X误差%.2fmm，Y误差%.2fmm。' if step in (2,3) else '本帧继续跟随；相机X误差%.2fmm，Y误差%.2fmm。') % (a,b)
        if 'arm_ext_now' in values and 'eye_ext_error' in values:
            current=values['arm_ext_now'];text+=' 伸缩%.2f→%.2fmm。' % (current,current+values['eye_ext_error'])
        if all(n in values for n in ('base_body_right','base_body_front')):
            text+=' 底盘右/前速度%.1f/%.1fmm/s。' % (values['base_body_right'],values['base_body_front'])
        return text
    wait=int(values.get('eye_wait',0))
    return {100:'还在回初始姿态，尚未开始跟物块。',101:'观察姿态还未完成机构到位确认。',
            113:'第三件在车盘开20度放下，再抬最高并开140度。',114:'抬升收缩到位后发0x2C入槽复核。',118:'抓回放料收尾：先抬最高，料盘转避碰角，再回工作角和伸缩0，回位完成才发43。',115:'等待匹配0x37；失败回工作位重抓本件，超时保持。',117:'复核失败，云台回工作观察位；不换件/槽位，回位后等本件新坐标继续抓。',116:'已完成上一件，等待下一件job切换，禁止重复抓取。',107:'边下降边跟随；到抓取高度后等有效新图进低位XY窗口。',108:'伸缩还未到当前目标。',109:'已闭爪，正在等夹紧保持时间。',
            110:'底盘原位停车，机构回车盘放料。',111:'已抓稳，正在抬高。',112:'G1高位跟随，等两张入窗且帧间变化合格的新图。'}.get(wait,'本步执行或正在切换。')
