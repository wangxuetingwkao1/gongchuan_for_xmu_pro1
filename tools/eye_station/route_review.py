"""从两个现场表生成两张独立的地图，按实际XY/YX顺序画折点。"""
import json,re
from pathlib import Path
root=Path(__file__).resolve().parents[2]
html='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>两区跑点图</title><style>body{max-width:1200px;margin:auto;padding:16px;font:16px system-ui;color:#15364d}section{display:flex;align-items:center;flex-wrap:wrap;border-top:2px solid teal}svg,table{flex:1 1 460px;max-width:100%}td,th{padding:8px;text-align:right;border-bottom:1px solid #bfd5de}td:nth-child(2){text-align:left}text{font:bold 15px system-ui}h2{color:#08796b}b{color:#b43718}@media print{section{break-inside:avoid}}</style><h1>两区各 11 个点 · X / Y 为 mm，yaw 为度</h1>地图向下 +X，向右 +Y。蓝色第一轮、橙色第二轮、紫色返程。数字是点号，短黑箭头是车头。起点按 (0,0,0°) 画，不计入11点。'''
names='扫码 原料① 过渡① 粗加工① 暂存 原料② 过渡② 粗加工② 码垛 返程过渡 返回'.split()
for area in (1,2):
    points=json.loads((root/f'pid_tuner/onsite_route_area{area}.json').read_text(encoding='utf-8-sig'))['points']
    src=(root/'USER'/('agv_navigation.c' if area==1 else 'agv_route_profiles.c')).read_text(encoding='utf-8-sig')
    data=re.findall(r'volatile Action_Pose \w+ = \{([^}]+)\};.*?\{NAV_(XY|YX),',src,re.S) if area==1 else re.findall(r'\{\{([^}]+)\},\{NAV_(XY|YX),',src)
    assert len(data)==len(points)==11
    svg='<svg viewBox="0 0 600 600"><defs><path id="head" d="M0 0V-18 M-4 -12L0 -18L4 -12" stroke="#17384a" stroke-width="2" fill="none"/></defs>'
    def xy(x,y):return 60+y*.225, (511 if area==1 else 62)+x*.225
    x,y=xy(0,0);marks=f'<text x="{x-43}" y="{y-7}">起</text><circle cx="{x}" cy="{y}" r="5"/>'
    if area==1:
        for a in (-1850,-1000):
            for b in (250,1100):
                u,v=xy(a,b);svg+=f'<rect x="{u}" y="{v}" width="168.75" height="168.75" fill="#edf1f3"/>'
    table='<table><tr><th>点</th><th>位置</th><th>X</th><th>Y</th><th>到站yaw</th><th>途中角度 / 前进或倒车</th></tr>'
    drive={5:'90°倒 → 180°前',6:'0°倒 → 90°前',9:'90°倒 → 180°前',10:'0°倒 → 90°前' if area==1 else '0°前 → 90°倒',11:'90°前 → 0°倒' if area==1 else '90°前 → 0°前'}
    for i,(p,(coords,order)) in enumerate(zip(points,data),1):
        a,b,yaw=p['target'];assert [float(k.strip().rstrip('f')) for k in coords.split(',')]==p['target'] and p['order']==int(order=='YX')
        u,v=xy(a,b);c='#1265af' if i<=5 else '#ca5708' if i<=9 else '#743bb3'
        bend=(x,v) if order=='XY' else (u,y)
        svg+=f'<path d="M{x} {y} L{bend[0]} {bend[1]} L{u} {v}" stroke="{c}" stroke-width="2.4" fill="none"/>'
        dx,dy=((-19,-28) if i<=5 else (19,30))
        if i in (1,10,11):dx,dy=(18,-18)
        marks+=f'<use href="#head" transform="translate({u},{v}) rotate({-yaw})"/><circle cx="{u}" cy="{v}" r="4" fill="{c}"/><line x1="{u}" y1="{v}" x2="{u+dx}" y2="{v+dy}" stroke="{c}"/><circle cx="{u+dx}" cy="{v+dy}" r="14" fill="{c}"/><text x="{u+dx}" y="{v+dy+5}" text-anchor="middle" fill="white">{i}</text>'
        table+=f'<tr><td>{i}</td><td>{names[i-1]}</td><td>{a:.3f}</td><td>{b:.3f}</td><td>{yaw:g}°</td><td>{drive.get(i,"—")}</td></tr>';x,y=u,v
    html+=f'<h2>启停区 {area} · 11 点</h2><section>'+svg+marks+'</svg>'+table+'</table></section>'
    html+=('区1沿−X前进，灰色旧估算区只作参考，几何检查默认关闭。' if area==1 else '区2沿+X倒车，区2未设置有效禁区。')+'扫码均顺时针转90°至−90°，前进到扫码Y，车尾朝−Y。'
html+='<p>箭头是到站姿态。途中角度按默认点表推算，180°与−180°等价。5、6、9、10、11号目标强制转向后纵向行驶。实际偏位时按剩余方向调整。— 表示沿用原策略。</p>'
(root.parent/'两区跑点图.html').write_text(html,encoding='utf-8')
