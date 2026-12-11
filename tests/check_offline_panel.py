"""真实Qt面板与实际C仿真进程联动，禁止打开任何物理串口。"""
import os
os.environ['QT_QPA_PLATFORM']='offscreen'
from pathlib import Path
import sys,time,traceback
from unittest.mock import patch
from PyQt5 import QtCore,QtGui,QtWidgets as W
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'pid_tuner'))
import dbg_panel
from mission_panel import configure_mission_window

app=W.QApplication([]);app.setStyle('Fusion')
font_id=QtGui.QFontDatabase.addApplicationFont(r'C:\Windows\Fonts\msyh.ttc')
families=QtGui.QFontDatabase.applicationFontFamilies(font_id)
if families:app.setFont(QtGui.QFont(families[0],10))
errors=[]
def report_error(kind,value,tb):
    errors.append(''.join(traceback.format_exception(kind,value,tb)))
    sys.__excepthook__(kind,value,tb)
sys.excepthook=report_error

def until(condition,timeout=8):
    deadline=time.monotonic()+timeout
    while not condition() and time.monotonic()<deadline:
        app.processEvents();time.sleep(.002)
        assert not errors,errors
    assert condition(),ui.logbox.toPlainText()[-2500:]

with patch.object(dbg_panel.serial,'Serial',side_effect=AssertionError('Offline mode must not open a serial port')) as serial_open:
    ui=dbg_panel.Main();workspace=configure_mission_window(ui)
    ui.show();controls=ui.simulation_controls;controls.enter()
    until(lambda:getattr(ui,'simulation_mode',False) and ui.setup_panel.complete_snapshot)
    until(lambda:controls.loader.isFinished())
    engine=controls.link.engine
    assert ui.parameters_loaded and len(ui.table)>250
    assert float(ui.setup_panel.table.item(0,1).text())>1000
    assert '离线仿真' in ui.windowTitle()
    # Visible heartbeat/table controls use the normal handshake in simulation too.
    ui.btn_ping.click()
    ui.btn_pull.click()
    until(lambda:ui.parameters_loaded and not ui.q_loading and not ui.setup_panel.operation_busy)
    assert engine.get('mis_phase') == 0 and engine.get('act_kind') == 0
    assert not next(b for b in ui.findChildren(W.QPushButton) if b.text().startswith('写回源码')).isEnabled()
    # Source write is also refused if called without using the disabled button.
    before=(ROOT/'USER/agv_navigation.c').read_bytes();ui.setup_panel.save_source()
    assert (ROOT/'USER/agv_navigation.c').read_bytes()==before
    workspace.start_points()
    until(lambda:engine.get('mis_nav_running')==1 and max(map(abs,engine.data['wheels']))>100)
    until(lambda:ui.mission_values.get('mis_nav_running')==1)
    workspace.start_batch(4)
    assert '请先停止H' in ui.logbox.toPlainText()
    assert engine.get('act_kind')==0
    controls.checks[0].setChecked(False)
    until(lambda:engine.get('mis_wait')==12)
    workspace.motion_diagnostics.tick()
    assert '定位' in workspace.motion_diagnostics.summary.text()
    controls.checks[0].setChecked(True)
    until(lambda:engine.get('mis_nav_point')==2 and not engine.get('mis_nav_running'))
    workspace.motion_diagnostics.tick()
    assert '下一跑点' in workspace.motion_diagnostics.summary.text()
    # The editable table changes only simulated RAM.
    ui.tabs.setCurrentIndex(1);editor=ui.setup_panel.route_editor
    assert editor.points.rowCount()==11 and not any(editor.points.isRowHidden(row) for row in range(11))
    editor.points.selectRow(2);editor.points.item(2,1).setText('160')
    editor.apply_jobs([('point',2)])
    until(lambda:not ui.setup_panel.operation_busy)
    assert engine.sim_route(2,0)==160
    assert (ROOT/'USER/agv_navigation.c').read_bytes()==before
    # 使用预设继续验证两批视觉流程。
    controls.preset.setCurrentIndex(1);controls.load_preset()
    until(lambda:not ui.setup_panel.operation_busy)
    # Entire two-batch run through the real panel start transaction and virtual vision.
    controls.speed.setCurrentIndex(3);workspace.start_full_flow()
    until(lambda:engine.get('mis_phase')==3,25)
    assert engine.sim_count(0)==8 and engine.sim_count(1)==24,engine.data['counts']
    assert ui.observe_panel.vision_rows and ui.observe_panel.state_rows
    assert not any('解析失败' in line for line in ui.log_lines),ui.log_lines[-30:]
    ui.tabs.setCurrentWidget(controls);app.processEvents()
    (ROOT/'pid_tuner/simulation/preview.png').parent.mkdir(exist_ok=True)
    ui.grab().save(str(ROOT/'pid_tuner/simulation/preview.png'))
    ui.tabs.setCurrentIndex(0);app.processEvents()
    ui.grab().save(str(ROOT/'pid_tuner/simulation/run_preview.png'))
    controls.leave()
    assert ui.link is None and not ui.parameters_loaded and not ui.simulation_mode
    assert serial_open.call_count==0
    ui.close();app.processEvents()
assert not errors,errors
print('PASS: zero physical serial opens; automatic offline route/parameter preview; nonzero wheel output; busy/GPS gates; simulated-only edits; GUI full8-station24-piece run; DS/EV records; safe exit.')
