"""Offline Qt check for always-visible Case pause/reset controls and hold payloads."""
import os
from pathlib import Path
import sys

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'pid_tuner'))
from PyQt5 import QtWidgets
import dbg_panel
import action_tuner

app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
host = dbg_panel.Main()
workspace = action_tuner.configure_action_window(host)
app.processEvents()
assert not workspace.freeze_start.isHidden(), '到所选Case先暂停 checkbox must be visible'
buttons = {b.text() for b in workspace.findChildren(QtWidgets.QPushButton)}
assert {'当前Case', '所选Case', '继续/取消', '复位进度'} <= buttons
captured = []
workspace.eye_write = lambda values, note='': captured.append((list(values), note))
workspace.kind.setCurrentIndex(workspace.kind.findData(1))
workspace.rebuild()
row = next(i for i in range(workspace.steps.rowCount())
           if int(workspace.steps.item(i, 0).text()) == 3)
workspace.steps.selectRow(row)
captured.clear()
workspace.freeze_start.setChecked(True)
workspace.start_batch()
values = dict(captured[-1][0])
assert values.get('eye_station') == 1 and values.get('eye_cmd') == 1
assert values.get('eye_hold_case') == 4, (row, captured[-1])
captured.clear()
workspace.hold_selected()
values = dict(captured[-1][0])
assert values == {'eye_hold_case': 4}, captured[-1]
captured.clear()
workspace.freeze_start.setChecked(False)
workspace.start_batch()
values = dict(captured[-1][0])
assert values.get('eye_hold_case') == 0
# Case0 must be representable (0 is "off", so stored value is N+1).
row0 = next(i for i in range(workspace.steps.rowCount())
            if int(workspace.steps.item(i, 0).text()) == 0)
workspace.steps.selectRow(row0)
workspace.freeze_start.setChecked(True)
captured.clear()
workspace.start_batch()
assert dict(captured[-1][0]).get('eye_hold_case') == 1
captured.clear()
workspace.eye_continue()
assert dict(captured[-1][0]) == {'eye_cmd': 5}
captured.clear()
workspace.eye_reset()
assert dict(captured[-1][0]) == {'eye_cmd': 3}
# 状态显示：冻结点由 new eye_hold_case 字段驱动，不再依赖旧 hold_case。
workspace.eye_status.setText('')
workspace._update_eye_status(dict(eye_active=1, eye_station=1, eye_step=3, eye_substep=0,
                                 eye_hold_case=4, eye_wait=0), 0)
assert 'Case暂停' in workspace.eye_status.text() and 'Case3' in workspace.eye_status.text()
puts = 'PASS panel case pause: visible controls, freeze-start payload, selected step/Case0 encoding, clear/reset payload, status'
print(puts)
