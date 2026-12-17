"""实际相对移动按钮命令：参数顺序、单轴清零及无旧200mm限制。"""
import os,sys
from pathlib import Path
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'pid_tuner'))
from PyQt5 import QtWidgets
import dbg_panel,action_tuner
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
host=dbg_panel.Main();workspace=action_tuner.configure_action_window(host)
host.table={v['id']:v for v in action_tuner.local_catalog().values()}
panel=host.setup_panel
panel.begin_operation=lambda:True
real_transact=panel.transact
sent=[]
def capture(commands,done):
    sent.extend(commands)
    if commands==panel.queries(['base_rel_axes_version']):
        panel.cache['base_rel_axes_version']=6
        done()
panel.transact=capture
panel.relative_inputs['base_rel_dx'].setValue(6000)
panel.relative_inputs['base_rel_dy'].setValue(-50)
panel.relative_inputs['base_rel_speed'].setValue(200)
assert not hasattr(panel,'relative_unmapped')
panel.start_relative()
assert 'W 2386 ' not in repr(sent), sent
assert '6000' in repr(sent) and 'W 2387 1' in repr(sent),sent
sent.clear();panel.start_relative('base_rel_dy')
assert any('W 2380 0' in str(command)for command in sent),sent
assert any('W 2381 -50' in str(command)for command in sent),sent
# Exercise the real ACK-driven preparation transaction without a serial port.
panel.transact=real_transact
wire=[];host.send=lambda command: wire.append(command) or True
byid={item['id']:item['name'] for item in host.table.values()}
def finish_commands(cal_state=0, loc_ready=0, axes_version=6):
    for _ in range(80):
        command=panel.pending
        if command is None:return
        if command.startswith('Q '):
            ident=int(command[2:]);name=byid[ident]
            value=axes_version if name=='base_rel_axes_version' else cal_state if name=='cal_state' else loc_ready if name in ('loc_valid','loc_zeroed') else 1 if name=='loc_result' and loc_ready else 0
            panel.on_wire('V %d %d'%(ident,value))
        elif command=='CE 0':panel.on_wire('OK CAL 0')
        elif command.startswith('W '):panel.on_wire('OK W')
        else:raise AssertionError(command)
    raise AssertionError('transaction did not finish')
panel.start_relative();finish_commands(axes_version=1)
assert panel.transaction_error is not None and not any(command.startswith('W ') for command in wire),wire
wire.clear();panel.start_relative();finish_commands(axes_version=4)
assert panel.transaction_error is not None and not any(command.startswith('W ') for command in wire),wire
wire.clear();panel.start_relative();finish_commands(axes_version=5)
assert panel.transaction_error is not None and not any(command.startswith('W ') for command in wire),wire
wire.clear();panel.start_relative();finish_commands(axes_version=6)
assert any(command.startswith('W 2387 1') for command in wire),wire
wire.clear()
panel.prepare_relative();finish_commands()
assert 'CE 0' in wire and any(command.startswith('W 9000 5') for command in wire),wire
assert not any(command.startswith(('MC ', 'MS ', 'W 2387 1')) for command in wire)
assert panel.transaction_error is None
wire.clear();panel.prepare_relative();finish_commands(cal_state=1)
assert 'CE 0' not in wire and panel.transaction_error is not None
wire.clear();panel.operation_busy=False;panel.set_relative_origin(1);finish_commands(loc_ready=1)
assert any(command.startswith('W 8034 1') for command in wire),wire
assert panel.transaction_error is None
assert not any(command.startswith(('MC ','MS ','W 2387 1')) for command in wire)
wire.clear();panel.set_relative_origin(2);finish_commands(cal_state=1)
assert not any(command.startswith('W 8034 ') for command in wire)
assert panel.transaction_error is not None
wire.clear();panel.operation_busy=False;panel.set_relative_origin(1);finish_commands(loc_ready=0)
assert panel.transaction_error is not None and '定位起点未建立' in panel.transaction_error
panel.operation_busy=False
host.mission_values.update(base_rel_state=4,base_rel_block=1,loc_valid=0,loc_zeroed=0,loc_age_ms=999)
panel.tick()
assert '采集模式未退出' in panel.relative_status.text()
assert '已设起点 0' in panel.relative_status.text()
assert host.ser is None;host.close();app.processEvents()
print('PASS actual relative panel: large finite values submitted, start command present, single-axis clears other deltas; idle calibration handoff with real ACKs, active calibration preserved, exact blocker display; no serial opened')
