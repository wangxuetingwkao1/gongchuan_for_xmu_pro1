"""专用面板启动、手动信号、主表过渡点编辑与隐藏控件/事件循环负载。"""
from pathlib import Path
import csv
import tempfile
import time
from unittest.mock import patch

fixture=Path(__file__).with_name('check_setup_panel.py')
ns={'__file__':str(fixture)}
exec(compile(fixture.read_text(encoding='utf-8').split('before=len(sent);panel.read_all();')[0],str(fixture),'exec'),ns)
ui,panel,board,sent=(ns[n] for n in ('ui','panel','board','sent'))
until,idle,app=ns['until'],ns['idle'],ns['app']
QtCore,QtWidgets=ns['QtCore'],ns['QtWidgets']
import dbg_panel
from mission_panel import configure_mission_window
from agv_setup_panel import write_source

workspace=configure_mission_window(ui)
with patch.object(dbg_panel,'Param',side_effect=AssertionError('Hidden generic parameter widget created')):
    start=time.perf_counter()
    ui.fill_params()
    elapsed=time.perf_counter()-start
assert not ui.tab and not ui._qpending
assert len(ui.sel)==43
assert {'nav_stage','nav_conflict','field_warn_only','mis_rx_x','loc_x'} <= {ui.id2name[i] for i in ui.sel}
panel.read_all()
until(lambda:panel.complete_snapshot and idle())
assert len(panel.config['points'])==11

for prefix,value in [('手动发0x39',1),('手动发0x43',3)]:
    button=next(b for b in workspace.findChildren(QtWidgets.QPushButton) if b.text().startswith(prefix))
    button.click()
    until(idle)
    assert board.values['test_send_resp']==value
workspace.start_full_flow()
until(idle)
assert board.values['test_send_resp']==4
assert not hasattr(workspace,'boundary_mode')
assert not any(line.startswith(('W 2223 ', 'W 2403 ')) for line in sent)
assert '冲突' not in panel.config_progress.text()
# A points-only file keeps the current area's measured map data. Neither a
# disabled map nor a point inside a marked rectangle affects the route check.
from agv_setup_panel import blank_config, validate_config
from mission_panel import RUN_POINT_IDS, check_route
measured = blank_config()
measured['rectangles'][1] = dict(bounds=[-100, 100, -100, 100], ready=1)
measured['settings']['field_margin_mm'] = 20
points_only = blank_config()
for i in RUN_POINT_IDS:
    points_only['points'][i-1]['ready'] = 1
assert not check_route(points_only, RUN_POINT_IDS)
del points_only['rectangles'], points_only['settings']
loaded = validate_config(points_only, measured)
assert loaded['rectangles'] == measured['rectangles'] and loaded['settings']['field_margin_mm'] == 20
assert not check_route(loaded, RUN_POINT_IDS)
loaded['points'][0]['ready'] = 0
assert [issue['point'] for issue in check_route(loaded, RUN_POINT_IDS)] == [1]

editor=panel.route_editor
table=editor.points
assert table.rowCount()==11 and table.item(2,0).text().startswith("3 ") and table.item(6,0).text().startswith("7 ")
assert not table.item(2,3).flags() & QtCore.Qt.ItemIsEditable
table.item(3,3).setText('179')
table.selectRow(3)
editor.apply_selected();until(idle)

table.selectRow(2)
table.item(2,1).setText('95.5')
table.item(2,2).setText('-1060')
table.item(2,9).setCheckState(QtCore.Qt.Checked)
editor.apply_selected();until(idle)
assert board.config['points'][2]['target']==[95.5,-1060,179]
assert board.config['points'][2]['ready']==1
assert not editor.dirty('point',2)
table.item(6,1).setText('88')
table.item(6,9).setCheckState(QtCore.Qt.Unchecked)
editor.apply_changes();until(idle)
assert board.config['points'][6]['target'][0]==88
assert board.config['points'][6]['ready']==0

out=Path(tempfile.mkdtemp(prefix='agv-transition-source-'))/'agv_navigation.c'
out.write_bytes((ns['D']/'USER/agv_navigation.c').read_bytes())
write_source(panel.config,out)
text=out.read_text(encoding='utf-8')
assert 'raw_exit_1 = {95.5f, -1060.0f, 179.0f}' in text
assert 'raw_exit_1_route = {NAV_YX, 1U}' in text

# Capture goes to the selected transition and keeps the coarse target's yaw.
table.selectRow(6)
board.values.update(loc_x=77,loc_y=88)
ui.mission_values.update(loc_x=77,loc_y=88,mis_loc_age_ms=0,act_kind=0,mis_nav_running=0,base_rel_active=0)
ui.value_times['loc_x']=time.monotonic()
panel.point_command(3);until(idle)
assert board.config['points'][6]['target']==[77,88,180]
assert board.config['points'][2]['target']==[95.5,-1060,179]

# New numbering must never write to an older debug firmware.
board.values['route_snapshot_version']=4
before=len(sent);panel.point_command(3);until(idle)
assert not any(line.startswith('W ') for line in sent[before:])
board.values['route_snapshot_version']=5

# Deliver1000 telemetry samples/sec while checking that the Qt event loop keeps running.
ui.show()
app.processEvents()
times=[]
count=[0]
def burst():
    times.append(time.perf_counter())
    for _ in range(10):
        values={'loc_x':count[0],'loc_y':-100,'loc_yaw':0,'mis_phase':1}
        ui.on_frames([values.get(ui.id2name[i],0) for i in ui.sel])
        count[0]+=1
    if count[0]>=1000:timer.stop()
timer=QtCore.QTimer()
timer.timeout.connect(burst)
timer.start(10)
until(lambda:count[0]>=1000,5)
assert max(b-a for a,b in zip(times,times[1:])) < .25
assert ui.mission_values['loc_x']==999 and not ui.plotbuf
assert '999' in ui.live_pose.text() or ui.mission_values['loc_x']==999
print('PASS: task table setup%.3fs, zero hidden parameter widgets; 1000Hz samples maxQt gap%.3fs; visible39/43, map-independent route and atomic transition apply/source persistence' %
      (elapsed,max(b-a for a,b in zip(times,times[1:]))))
ui.link=None
ui.close()
app.processEvents()
