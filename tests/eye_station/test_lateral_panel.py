import os,sys,csv,re,time,tempfile
from pathlib import Path
os.environ['QT_QPA_PLATFORM']='offscreen'
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'pid_tuner'))
from PyQt5 import QtWidgets as W
import dbg_panel, action_tuner, lateral_panel as lat
app=W.QApplication([])
h=dbg_panel.Main()
w=action_tuner.configure_action_window(h)
l=w.lateral
class Link:
    def close(self):pass
h.link=Link()
h.parameters_loaded=True
txt=(root/'USER/eye_debug_table.inc').read_text(encoding='utf-8-sig')
table={int(i):n for i,n in re.findall(r'\((84[89]\d|85[0-3]\d),"(lat_\w+)"',txt)}
assert len(table)==53 and table[8534]=="lat_slew_mix"
table[8520]='manual_takeover'
for key in lat.STREAM:
    if key not in table.values():table[len(table)]=key
h.table={i:dict(id=i,name=n) for i,n in table.items()}
h.id2name=table
sent=[]
h.send=sent.append
h.bluetooth_mode=lambda:False
h.fill_params=lambda:setattr(h,'sel',[w.panel.ident(n) for n in h.telemetry_names if n in table.values()])
l.run(2);assert not sent
l.mode.setCurrentIndex(1)
l.sync(True)
ram={'lat_version':5,**{n:e.value() for n,e in l.edits.items()}}
while w.panel.pending:
    q=sent[-1].split();name=table[int(q[1])]
    if q[0]=='W':ram[name]=float(q[2]);w.panel.on_wire('OK W')
    else:w.panel.on_wire('V %s %s'%(q[1],ram[name]))
assert l.confirmed() and ram['lat_mode']==1
for i in (1,2,3):
    l.run(i);assert sent[-1].startswith('W 8520 1');w.panel.on_wire('OK W')
    assert sent[-1].startswith('W 8481 '+str(i));w.panel.on_wire('OK W')
l.stop();assert sent[-1].startswith('W 8481 4')
l.mode.setCurrentIndex(2)
assert not l.ff_box.isHidden() and l.edits['lat_fp'].isHidden()
assert l.values()['lat_ka1']==4 and l.values()['lat_ka2']==4 and 'lat_fp' not in l.values()
l.edits['lat_kv4'].setValue(.05)
l.edits['lat_speed'].setValue(800)
assert '277.1' in l.speed_hint.text()
l.edits['lat_distance'].setValue(1800)
assert '800.0' in l.speed_hint.text()
l.sync(True)
while w.panel.pending:
    q=sent[-1].split();name=table[int(q[1])]
    if q[0]=='W':
        assert name in l.values()
        ram[name]=float(q[2]);w.panel.on_wire('OK W')
    else:w.panel.on_wire('V %s %s'%(q[1],ram[name]))
assert ram['lat_speed']==800 and ram['lat_distance']==1800
assert l.confirmed() and ram['lat_mode']==2 and ram['lat_ka1']==4 and ram['lat_kv4']==.05
with tempfile.TemporaryDirectory() as d:
    lat.__file__=str(Path(d)/'panel.py')
    l.toggle();path=Path(l.file.name)
    for t in [10,10,20,30]:
        fr=[t]+[0]*(len(lat.STREAM)-1)
        fr[lat.STREAM.index('lat_phase')]=1
        fr[lat.STREAM.index('lat_running_mode')]=2
        fr[lat.STREAM.index('base_body_right')]=-620
        fr[lat.STREAM.index('lat_pid1')]=700
        fr[lat.STREAM.index('lat_out1')]=940
        l.sample(fr,time.monotonic())
    l.close_csv();rows=list(csv.DictReader(path.open(encoding='utf-8-sig')))
    assert len(rows)==3 and rows[2]['lat_ms']=='30' and rows[0]['lat_mode']=='2'
    assert '240 / 0 / 0 / 0' in l.log_path.text()
    assert '620.0 mm/s' in l.log_path.text()
    assert rows[0]['lat_ff_applied1']=='240' and float(rows[0]['lat_ka1'])==4 and float(rows[0]['lat_kv4'])==.05
    l.mode.setCurrentIndex(3)
    assert not l.share_box.isHidden() and not l.ff_box.isHidden()
    assert l.values()['lat_sway_p']==3.5 and l.values()['lat_sway_d']==.18
    assert l.values()['lat_low_p']==4 and l.values()['lat_low_d']==.25
    assert l.values()['lat_slew_mix']==.75
    l.edits['lat_slew_mix'].setValue(.55)
    assert l.values()['lat_yaw_share']==.8 and 'lat_ratio' not in l.values()
    l.sync(True)
    while w.panel.pending:
        q=sent[-1].split();name=table[int(q[1])]
        if q[0]=='W':ram[name]=float(q[2]);w.panel.on_wire('OK W')
        else:w.panel.on_wire('V %s %s'%(q[1],ram[name]))
    assert ram['lat_slew_mix']==.55
    assert l.confirmed() and ram['lat_mode']==3 and ram['lat_yaw_share']==.8
    count = len(sent)
    l.low_compare.click()
    reference = l.values()
    assert reference['lat_speed']==100 and reference['lat_distance']==1800
    assert reference['lat_ka1']==4 and reference['lat_ka2']==0 and reference['lat_yaw_share']==.8
    l.low_trial.click()
    assert l.values()==dict(reference,lat_ka2=4)
    assert len(sent)==count and l.verified is None
    for button, expected in [(l.low_compare,0), (l.low_trial,4)]:
        button.click()
        l.sync(True)
        while w.panel.pending:
            q=sent[-1].split()
            name=table[int(q[1])]
            if q[0]=='W':
                ram[name]=float(q[2])
                w.panel.on_wire('OK W')
            else:
                w.panel.on_wire('V %s %s'%(q[1],ram[name]))
        assert l.confirmed() and ram['lat_ka2']==expected
        l.toggle()
        trial_path=Path(l.file.name)
        l.sample(fr,time.monotonic())
        l.close_csv()
        with trial_path.open(encoding='utf-8-sig') as stream:
            trial=next(csv.DictReader(stream))
        for name, value in dict(reference,lat_ka2=expected).items():
            assert float(trial[name])==value
    l.mode.setCurrentIndex(1)
    assert not (set(lat.SWAY_FIELDS) & set(l.values()))
    assert 'lat_yaw_share' not in l.values() and 'lat_ratio' in l.values()
    l.verified=None
    w.panel.toggle_relative_csv()
    assert l.file and l.relative_only and len(lat.STREAM)==43
    w.panel.toggle_relative_csv()
    w.guarded_command('JD 1')
    assert sent[-1].startswith('W 8520 1')
    w.panel.on_wire('ERR STOP');assert 'JD 1' not in sent
assert not h.chassis_csv_active
print('通过：Qt 参数事务、左右往返、停止、43通道逐帧记录、普通相对页、停止锁')
