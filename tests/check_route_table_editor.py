"""Exercise actual editable cells and verify the exact rows/groups written to the mock board."""
from pathlib import Path
import copy

test = Path(__file__).with_name('check_setup_panel.py')
namespace = {'__file__': str(test)}
prefix = test.read_text(encoding='utf-8').split('before=len(sent);panel.read_all();')[0]
exec(compile(prefix, str(test), 'exec'), namespace)
ui, panel, board, sent = (namespace[n] for n in ('ui','panel','board','sent'))
until, idle = namespace['until'], namespace['idle']
QtCore, QtWidgets = namespace['QtCore'], namespace['QtWidgets']
panel.read_all();until(lambda:panel.complete_snapshot and idle())
editor=panel.route_editor

def writes_since(before):
    return [(ui.table[int(s.split()[1])]['name'],float(s.split()[2])) for s in sent[before:] if s.startswith('W ')]

def cell(row,col,text):
    panel.table.item(row,col).setText(str(text))

# Local edits update the draft, auto-enable the edited group, and send no commands.
before=len(sent)
for col,value in [(1,123.125),(2,-345.5),(3,90)]:cell(0,col,value)
editor.points.cellWidget(0,4).setCurrentIndex(1)
cell(1,1,222)
assert not writes_since(before)
assert panel.config['points'][0]['ready']==1 and panel.config['points'][0]['order']==1
assert editor.dirty('point',0) and editor.dirty('point',1)
assert panel.table.item(0,12).text()=='待应用'
other=copy.deepcopy(board.config['points'][1])
editor.tabs.setCurrentIndex(0);panel.table.selectRow(0)
before=len(sent);editor.apply_selected();until(idle)
assert board.config['points'][0]==panel.config['points'][0]
assert board.config['points'][1]==other and panel.config['points'][1]['target'][0]==222
assert not editor.dirty('point',0) and editor.dirty('point',1)
writes=writes_since(before)
assert all(v==1 for name,v in writes if name=='nav_edit_point')
assert not any(name in ('mis_reset','mis_stop','mis_next','field_guard_enabled') for name,v in writes)

# Applying all changes now sends only row 2 and its changed target group.
before=len(sent);editor.apply_changes();until(idle)
writes=writes_since(before)
assert {v for name,v in writes if name=='nav_edit_point'}=={2}
assert {v for name,v in writes if name=='nav_edit_kind'}=={0}
assert not editor.dirty('point',1) and board.config['points'][1]['target'][0]==222

# An invalid cell remains visible and blocks its row; another valid row remains applicable.
cell(2,1,'nan');panel.table.selectRow(2)
before=len(sent);editor.apply_selected();assert not writes_since(before) and not panel.operation_busy
assert panel.table.item(2,1).text()=='nan'
cell(0,2,-300);panel.table.selectRow(0)
editor.apply_selected();until(idle)
assert panel.table.item(2,1).text()=='nan' and board.config['points'][0]['target'][1]==-300
cell(2,1,333);editor.apply_changes();until(idle)
assert not editor.invalid and board.config['points'][2]['target'][0]==333

# Explicit group disabling must survive the firmware's op=2 auto-ready behaviour.
panel.table.item(0,9).setCheckState(QtCore.Qt.Unchecked)
panel.table.selectRow(0);editor.apply_selected();until(idle)
assert board.config['points'][0]['ready']==0 and not editor.dirty('point',0)

# The auxiliary tables are directly editable and apply only their selected row/parameter.
editor.tabs.setCurrentIndex(1)
for col,value in enumerate([-150,2250,-2250,150],1):editor.rects.item(0,col).setText(str(value))
editor.rects.item(0,5).setCheckState(QtCore.Qt.Checked)
editor.rects.selectRow(0)
before=len(sent);editor.apply_selected();until(idle)
assert board.config['rectangles'][0]['bounds']==[-150,2250,-2250,150]
assert not any(name.startswith('nav_edit') for name,v in writes_since(before))
editor.tabs.setCurrentIndex(2);editor.settings.selectRow(4)
editor.settings.item(4,1).setText('0.4')
before=len(sent);editor.apply_selected();until(idle)
assert writes_since(before)==[('field_lookahead_s',0.4)]
assert panel.config['settings']['field_lookahead_s']==.4 and not editor.dirty('setting',4)
editor.settings.item(4,1).setText('0')
before=len(sent);editor.apply_selected();assert not writes_since(before)
editor.settings.item(4,1).setText('0.3');editor.apply_selected();until(idle)

# Capturing one group preserves another draft group without enabling that unwritten group on the board.
editor.tabs.setCurrentIndex(0);panel.table.selectRow(4)
panel.kind.setCurrentIndex(0)
panel.point_command(3);until(idle)
assert board.config['points'][4]['ready']==1 and board.config['points'][4]['end']==[0,0]
assert panel.config['points'][4]['ready']==1 and panel.config['points'][4]['end']==[0,0]
assert not editor.dirty('point',4)
editor.apply_selected();until(idle)
assert board.config['points'][4]['ready']==1 and board.config['points'][4]['end']==[0,0]

# Motion blocks configuration writes, and a board-side edit rejection cannot be labelled applied.
editor.tabs.setCurrentIndex(0);panel.table.selectRow(0);cell(0,1,150)
ui.mission_values['mis_nav_running']=1
before=len(sent);editor.apply_selected();assert not writes_since(before)
ui.mission_values['mis_nav_running']=0
original_edit=board.edit
def reject(name,op):
    prefix=name[:-4]
    board.values[prefix+'_seq']+=1;board.values[prefix+'_result']=2
board.edit=reject
editor.apply_selected();until(idle)
assert editor.dirty('point',0) and not panel.complete_snapshot and panel.table.isEnabled()
board.edit=original_edit

ui.link=None;ui.close();namespace['app'].processEvents()
print('PASS: direct coordinate/yaw/order/ready edits; drafts preserved; selected-row and changed-group writes; dirty-only batch; ready-bit restoration; editable boundaries/settings; NaN/busy/rejected-write handling; no task reset.')
