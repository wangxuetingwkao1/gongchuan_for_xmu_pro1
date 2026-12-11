"""Navigation subpanel; shares the existing serial worker, never opens a second COM handle."""
import json
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

def open_route(panel):
    win=tk.Toplevel(panel);win.title('路径执行 / 实测18节点 / 原0x23粗移');win.geometry('1120x780')
    top=ttk.Frame(win);top.pack(fill='x',padx=12,pady=10)
    def owner(value):panel.write('route_owner_request',value);panel.write('route_owner_cmd',1)
    for text,fn in [('面板控制',lambda:owner(2)),('交给视觉',lambda:owner(1)),('停止 H',lambda:panel.send('H',urgent=True)),('复位本站+清停止',panel.reset_station),('暂停路径',lambda:panel.write('route_cmd',3)),('继续路径',lambda:panel.write('route_cmd',4)),('向视觉发布点表',lambda:panel.write('route_cmd',6))]:ttk.Button(top,text=text,command=fn).pack(side='left')
    status=ttk.Label(win,font=('Microsoft YaHei UI',13));status.pack(fill='x',padx=12)
    ttk.Label(win,text='上位机规划，下位机只执行。新18节点未采集时拒绝运动；原0x21仍使用旧跑点表和XY顺序。').pack(anchor='w',padx=12,pady=6)
    pathbar=ttk.LabelFrame(win,text='面板路径：节点用空格分隔，最多8个；同一路径号不重复执行');pathbar.pack(fill='x',padx=12,pady=6)
    number=ttk.Entry(pathbar,width=6);number.insert(0,'1');number.pack(side='left',padx=8)
    path=ttk.Entry(pathbar,width=38,font=('Consolas',14));path.insert(0,'14 1 16');path.pack(side='left')
    auto=tk.IntVar(value=int(panel.values.get('route_auto_work',1)))
    ttk.Checkbutton(pathbar,text='到站自动作业（取消即只跑点）',variable=auto,command=lambda:panel.write('route_auto_work',auto.get())).pack(side='left',padx=10)
    batch=ttk.Combobox(pathbar,values=['1','2'],width=4,state='readonly');batch.set(str(int(panel.values.get('route_batch',1))));batch.pack(side='left')
    def start():
        try:ns=[int(x) for x in path.get().replace(',',' ').split()];ident=int(number.get())
        except ValueError:return
        if not 1<=len(ns)<=8 or not all(1<=x<=18 for x in ns) or not 1<=ident<=255:
            messagebox.showerror('输入错误','节点1~18，最多8个；路径号1~255。');return
        if panel.values.get('route_owner',2)!=2:messagebox.showinfo('控制权','先切到面板控制再试跑。');return
        panel.write('route_panel_id',ident);panel.write('route_panel_count',len(ns));panel.write('route_batch',int(batch.get()));panel.write('route_auto_work',auto.get())
        for i,n in enumerate(ns,1):panel.write(f'route_panel_node_{i}',n)
        panel.write('route_cmd',1)
        number.delete(0,'end');number.insert(0,str(ident%255+1))
    ttk.Button(pathbar,text='执行路径',command=start).pack(side='left',padx=8)
    edit=ttk.LabelFrame(win,text='实测地图编辑：同一个统一坐标系；保存只写RAM，另导出JSON');edit.pack(fill='x',padx=12,pady=8)
    node=ttk.Combobox(edit,values=list(range(1,19)),width=5,state='readonly');node.set('1');node.pack(side='left',padx=6)
    entries={}
    for field in ['x','y','yaw']:
        ttk.Label(edit,text=field).pack(side='left');e=ttk.Entry(edit,width=12,font=('Consolas',13));e.pack(side='left',padx=4);entries[field]=e
    ready=tk.IntVar(value=0);ttk.Checkbutton(edit,text='已核对实测',variable=ready).pack(side='left')
    def editcmd(cmd):panel.write('route_edit_node',int(node.get()));panel.write('route_edit_cmd',cmd)
    def read():
        editcmd(1)
        def later():
            for key,e in entries.items():e.delete(0,'end');e.insert(0,str(panel.values.get('route_edit_'+key,'')))
            ready.set(int(panel.values.get('route_edit_ready',0)))
        win.after(800,later)
    def save():
        try:values={k:float(e.get()) for k,e in entries.items()}
        except ValueError:return
        panel.write('route_edit_node',int(node.get()))
        for k,v in values.items():panel.write('route_edit_'+k,v)
        panel.write('route_edit_ready',ready.get());panel.write('route_edit_cmd',2)
    ttk.Button(edit,text='读取选中',command=read).pack(side='left')
    ttk.Button(edit,text='采当前位置',command=lambda:editcmd(3)).pack(side='left')
    ttk.Button(edit,text='保存选中',command=save).pack(side='left')
    legacy=ttk.Combobox(edit,values=list(range(1,12)),width=4,state='readonly');legacy.set('1');legacy.pack(side='left',padx=8)
    def old():panel.write('route_import_point',int(legacy.get()));editcmd(4)
    ttk.Button(edit,text='复制旧跑点',command=old).pack(side='left')
    tree=ttk.Treeview(win,columns=('node','name','x','y','yaw','ready'),show='headings',height=15)
    for key,label in [('node','节点号'),('name','节点用途'),('x','X mm'),('y','Y mm'),('yaw','Yaw deg'),('ready','实测有效')]:tree.heading(key,text=label);tree.column(key,width=150)
    for i in range(1,19):tree.insert('','end',iid=str(i),values=(i,f'R{i}' if i<=13 else {14:'启停1',15:'启停2',16:'原料',17:'粗加工',18:'暂存'}[i],'—','—','—','—'))
    tree.pack(fill='both',expand=True,padx=12,pady=8)
    def select(_=None):
        if tree.selection():node.set(tree.selection()[0]);read()
    tree.bind('<<TreeviewSelect>>',select)
    buttons=ttk.Frame(win);buttons.pack(fill='x',padx=12)
    from panel import BYNAME
    def refresh():
        for i in range(1,19):
            for key in ['x','y','yaw','ready']:panel.send(f"Q {BYNAME[f'route_node_{i}_{key}']['id']}")
    def export():
        data=[]
        for i in range(1,19):
            keys=[f'route_node_{i}_{k}' for k in ['x','y','yaw','ready']]
            if not all(k in panel.values for k in keys):messagebox.showinfo('需要回读','先读取全部节点，收齐后再导出。');return
            data.append(dict(node=i,**{k:panel.values[f'route_node_{i}_{k}'] for k in ['x','y','yaw','ready']}))
        filename=filedialog.asksaveasfilename(defaultextension='.json')
        if filename:Path(filename).write_text(json.dumps({'version':1,'nodes':data},ensure_ascii=False,indent=2),'utf8')
    def load():
        if panel.values.get('route_busy',0) or panel.values.get('eye_active',0):messagebox.showinfo('运行中','停车并复位后导入。');return
        filename=filedialog.askopenfilename(filetypes=[('JSON','*.json')])
        if not filename:return
        try:
            data=json.loads(Path(filename).read_text('utf8'))['nodes']
            assert len(data)==18 and {int(r['node']) for r in data}==set(range(1,19))
            for row in data:
                assert abs(float(row['x']))<=32767 and abs(float(row['y']))<=32767 and abs(float(row['yaw']))<=180 and int(row['ready']) in (0,1)
        except Exception as e:messagebox.showerror('文件错误',str(e));return
        for row in data:
            panel.write('route_edit_node',row['node'])
            for key in ['x','y','yaw','ready']:panel.write('route_edit_'+key,row[key])
            panel.write('route_edit_cmd',2)
        panel.after(3000,refresh)
    for text,fn in [('读取全部18节点',refresh),('导出地图JSON',export),('导入地图到RAM',load),('查看0x23参数',lambda:panel.filter.set('ring_shift')),('注入当前0x23测试',lambda:panel.write('ring_shift_test_cmd',1))]:ttk.Button(buttons,text=text,command=fn).pack(side='left')
    ttk.Label(win,text='原0x23：仍从ring_shift_test_dx/dy/time/id及test_cmd入口测试；反馈只发0x24，不发0x39或0x43。').pack(anchor='w',padx=12,pady=8)
    def update():
        if not win.winfo_exists():return
        status.configure(text='  '.join(f'{k}={panel.values.get(k,"—")}' for k in ['route_owner','route_state','route_error','route_node_now','route_node_next']))
        for i in range(1,19):
            for k in ['x','y','yaw','ready']:tree.set(str(i),k,panel.values.get(f'route_node_{i}_{k}','—'))
        win.after(400,update)
    update()
