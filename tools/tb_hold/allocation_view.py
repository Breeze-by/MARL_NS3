"""Build the offline assignment viewer from audited rows and the actual policy input grids."""
import base64
from io import BytesIO
import json

import numpy as np
from PIL import Image

from .allocation import RESULTS, ROBOTS, RUNS, SIDES, rows


DIRECTORY = RESULTS/'tb-allocation'


def grid(path):
    with np.load(path) as trace:
        cells = trace['received_shared_cells']
        x,y = trace['received_origin']
        res = float(trace['received_resolution'])
    # OccupancyGrid row zero is the lowest world y. PNG row zero is at the top.
    pixels = np.flipud(np.where(cells<0,0,np.where(cells==0,1,2))).astype('uint8')
    image = Image.fromarray(pixels)
    image.putpalette([217,226,233, 255,255,255, 40,57,74])
    buf = BytesIO()
    image.save(buf,format='PNG',bits=2)
    return [round(float(x),6),round(float(y),6),res,image.width,image.height,
            base64.b64encode(buf.getvalue()).decode('ascii')]


def number(value):
    return float(value) if value else None


def build():
    frames,images,indices = {},[],{}
    for prefix in ('','history-'):
        for r in rows(DIRECTORY/(prefix+'robots.csv')):
            arm,block = r['arm'],r['block']
            pair = frames.setdefault(arm,{}).setdefault(block,dict(
                seed=r['physics_seed'],orders=[r[k] for k in SIDES],steps={}))
            step = pair['steps'].setdefault(r['decision_id'],dict(
                g=float(r['g']),pre=r['pre']=='True',sides=[{},{}],changes=[]))
            step['changes'].append([r['sent_changed']=='True',number(r['target_shift_m'])])
            for side,record in zip(SIDES,step['sides']):
                d = {k[len(side)+1:]:v for k,v in r.items() if k.startswith(side+'_')}
                if not record:
                    path = RUNS/r[side]/d['case']/'controller/policy-trace'/d['trace']
                    if path not in indices:
                        indices[path] = len(images)
                        images.append(grid(path))
                    record.update(map=indices[path],stamp=float(d['map_stamp_g']),age=float(d['map_age_s']),
                                  g=float(d['g']),line=d['line'],trace=d['trace'],cars=[])
                if ROBOTS[len(record['cars'])]!=r['robot'] or pair['orders']!=[r[k] for k in SIDES]:
                    raise ValueError(f'Unmatched trace at {arm} {block}')
                def point(field):
                    if d[field+'_x']:
                        return [float(d[field+'_x']),float(d[field+'_y'])]
                record['cars'].append(dict(p=point('pose'),yaw=number(d['yaw']),state=d['state'],
                    held=point('held'),raw=d['raw'],rawPoint=point('raw'),
                    intent=d['intent'],target=point('intent'),sent=point('sent'),accepted=d['accepted'],
                    uuid=d['uuid'],request=number(d['request_g']),response=number(d['response_g'])))
    for blocks in frames.values():
        for pair in blocks.values():
            pair['steps'] = list(pair['steps'].values())
            xs,ys = [],[]
            for step in pair['steps']:
                for side in step['sides']:
                    x,y,res,w,h,_ = images[side['map']]
                    xs.extend((x,x+w*res))
                    ys.extend((y,y+h*res))
                    for car in side['cars']:
                        for point in (car['p'],car['held'],car['target']):
                            if point:
                                xs.append(point[0])
                                ys.append(point[1])
            pair['extent'] = [min(xs),min(ys),max(xs),max(ys)]
    return dict(arms=frames,images=images)


PAGE = r'''<!doctype html>
<html lang="zh-CN"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>三车探索 · 逐拍分配对照</title>
<style>
*{box-sizing:border-box}
:root{--ink:#152d42;--muted:#52697d;--line:#d4dfe6;--teal:#006e69;--bg:#f2f6f8}
body{margin:0;background:var(--bg);color:var(--ink);font:14px/1.5 "Noto Sans CJK SC","Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
main{max-width:1370px;margin:auto;padding:22px 3.2% 42px}
h1,h2,p{margin:0} h1{font-size:clamp(23px,2vw,30px);line-height:1.32}h2{font-size:18px;line-height:1.4}
header,.flex,.panelHead,.bar,.meta{display:flex;gap:12px;align-items:center}
header,.panelHead,.meta{justify-content:space-between}
header{margin-bottom:16px;flex-wrap:wrap}.sub{color:var(--muted);margin-top:5px}
.count{color:var(--teal);font-weight:700;font-size:15px}
.box,article{background:white;border:1px solid var(--line);border-radius:13px}
.box{padding:14px 18px}.bar{flex-wrap:wrap}
button,select{font:inherit;font-weight:600;cursor:pointer;border-radius:7px;border:1px solid #b8c9d4;background:white;color:var(--ink);padding:7px 12px;min-height:37px}
button:hover:not(:disabled),select:hover{border-color:var(--teal);background:#eefaf8}
button:focus-visible,select:focus-visible,input:focus-visible,summary:focus-visible{outline:3px solid #309bfb;outline-offset:2px}
button:disabled{opacity:.4;cursor:default}button.pressed,#jump:not(:disabled){background:var(--teal);border-color:var(--teal);color:white}
label{color:var(--muted);display:flex;align-items:center;gap:7px}select{max-width:100%}
#seed{font-size:13px;color:var(--muted)}#focus{margin-left:auto;gap:4px}#focus button{min-width:34px;padding:4px 9px}
.timeline{display:grid;grid-template-columns:auto minmax(140px,1fr) auto;gap:18px;align-items:center;border-top:1px solid #e2e9ee;margin-top:12px;padding-top:12px}
#when{min-width:104px}#when b{font-size:22px;line-height:1.1;color:var(--teal)}#when small{display:block;color:var(--muted)}
#ticks{display:flex;justify-content:space-between;margin:0 8px 2px}
#ticks span{width:7px;height:7px;border-radius:50%;background:#c2d0d8}#ticks .diff{background:#d76c21}#ticks .now{outline:2px solid var(--ink);outline-offset:2px}
input[type=range]{width:100%;margin:0;accent-color:var(--teal);cursor:pointer}
.nav{gap:6px}.nav button{white-space:nowrap}
.meta{margin:12px 2px;flex-wrap:wrap;gap:4px 14px}.meta b{color:#814016}#remark,.legend,footer,details{font-size:13px;color:var(--muted)}
#panels{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:16px}
article{overflow:hidden}.panelHead{padding:12px 16px;flex-wrap:wrap;gap:6px}
.tag{font-weight:600;color:var(--teal);font-size:12px;letter-spacing:.04em}
.panelHead aside{text-align:right;color:var(--muted);font-size:12px}
.panelHead aside strong{font-size:15px;color:var(--ink);display:block}
svg{display:block;width:100%;background:#eef3f6;border-block:1px solid var(--line)}
.cars{padding:4px 15px}.car{display:grid;align-items:center;grid-template-columns:27px minmax(82px,.84fr) minmax(130px,1fr) auto;gap:8px;min-height:43px;padding:5px 0}
.car+.car{border-top:1px solid #e6edf1}.car strong{font-size:14px}.id{display:inline-flex;justify-content:center;align-items:center;border-radius:50%;color:white;width:23px;height:23px;font-weight:bold}
.car code{font:13px ui-monospace,Consolas,monospace}.difftext{color:#914711;font-weight:600}.dim{color:var(--muted)}
.legend{display:flex;justify-content:center;align-items:center;flex-wrap:wrap;gap:6px 17px;margin:13px 0}
.legend i{display:inline-block;width:12px;height:12px;vertical-align:-1px;border:1px solid #a6b8c6;border-radius:2px;margin-right:4px}
details{background:white;padding:10px 15px;border:1px solid var(--line);border-radius:9px;margin:12px 0}
summary{cursor:pointer;color:var(--ink);font-weight:bold}details p{margin-top:7px;overflow-wrap:anywhere}
.evidence{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:20px}
@media(max-width:960px){.timeline{gap:10px}.car{grid-template-columns:23px 1fr auto}.car .delta{grid-column:2/-1}.car code{font-size:12px}#focus{margin-left:0}}
@media(max-width:740px){main{padding:14px 10px}.box{padding:12px}.bar{gap:8px}.bar label{flex-wrap:wrap}#panels,.evidence{grid-template-columns:1fr}.timeline{grid-template-columns:auto 1fr}.nav{grid-column:1/-1;justify-content:space-between}.panelHead aside{text-align:left}.car{gap:4px}.evidence{gap:4px}}
</style></head>
<body><main>
<header><div><h1>三辆车，下一拍去哪？</h1>
<p class="sub">每 5 仿真秒分配一次。虚线连接观测位置和目标，不能当作实际行驶路线。</p></div>
<div class="count" id="count"></div></header>
<section class="box" aria-label="对照条件与决策时刻">
<div class="bar">
<label>条件<select id="arm"></select></label><label>区组<select id="block"></select></label>
<span id="seed"></span><div id="focus" class="flex" role="group" aria-label="突出显示车辆"></div>
</div>
<div class="timeline"><div id="when"></div><div><input type="range" id="step" min="0" aria-label="共同决策拍"><div id="ticks"></div></div>
<div class="flex nav"><button id="prev">← 上一拍</button><button id="jump">首个派单差异</button><button id="next">下一拍 →</button></div></div>
</section>
<div class="meta"><div id="change" aria-live="polite"></div><span id="remark"></span></div>
<section id="panels"><article id="left"></article><article id="right"></article></section>
<div class="legend"><span>● 车号及朝向</span><span>◆ 新目标</span><span>◎ 沿用目标</span>
<span><i style="background:#fff"></i>已知空闲</span><span><i style="background:#28394a"></i>占据</span>
<span><i style="background:#d9e2e9"></i>未知</span><span>橙色刻度表示新派单有差异</span></div>
<details><summary>查看本拍的原始意图、接纳时间和审计位置</summary><div id="evidence" class="evidence"></div></details>
<footer><p id="context"></p>
<p>两侧使用同一坐标范围。底图来自各自决策时实收的融合图，图龄按最早输入的源时刻计算。坐标以米计，保留至毫米。目标差是同车两侧新目标的直线距离。</p>
<p>仅展示双方都存在的决策拍。新派单按车号和坐标逐项比对，KEEP 沿用原任务，WAIT 等待，均不计为新单。不同选点本身无法证明通信改变了任务表现。</p></footer>
</main>
<script id="records" type="application/json">__RECORDS__</script>
<script>__SCRIPT__</script></body></html>'''


SCRIPT = r'''
'use strict';
const $ = id => document.getElementById(id);
const {arms, images} = JSON.parse($('records').textContent);
const rooms = {w:'宽门房间',x:'交叉走廊',z:'折线挡墙',p:'侧龛柱廊'};
const colors=['#1067b2','#b44210','#7e3bab'];
const titles = {
    'map:5':['常规 Wi-Fi','上行地图额外等待 5 秒'],
    'load:240':['常规 Wi-Fi','同频拥塞 240 Mb/s'],
    burst:['常规 Wi-Fi','遮挡 0.8 秒'],
    roam:['双 AP 不切换','双 AP 分车切换'],
    nominal_repeat:['常规 Wi-Fi · 地图批次','常规 Wi-Fi · 无线批次'],
    ...Object.fromEntries([1,2,3,4,5].map(i=>['d'+i,['D0 本地网关',`固定延时 ${(i/10).toFixed(2)} 秒`]])),
    j1:['固定 0.30 秒','抖动 0.30 ± 0.10 秒'],j2:['固定 0.30 秒','抖动 0.30 ± 0.20 秒'],
    l1:['固定 0.30 秒','0.30 秒 + 丢帧 10%'],l2:['固定 0.30 秒','0.30 秒 + 丢帧 30%'],
    good:['D0 本地网关','常规 Wi-Fi'],poor:['D0 本地网关','同频竞争 Wi-Fi'],weak:['D0 本地网关','额外衰减 Wi-Fi']
};
const labels = {NEW:'新目标',KEEP:'沿用',WAIT:'等待'};
const point = p => p ? `(${p[0].toFixed(3)}, ${p[1].toFixed(3)})` : '—';
const clock = t => t==null ? '无记录' : 'G'+Number(t.toFixed(3));
const changed = s => s.changes.some(c=>c[0]);
let arm,block,pair,pos,focusCar=0;

function layer(step,side) {
    const data=step.sides[side], [x,y,res,w,h,url]=images[data.map];
    const [x0,y0,x1,y1]=pair.extent;
    const k=Math.min(576/(x1-x0),330/(y1-y0));
    const X = v => 310+(v-(x0+x1)/2)*k;
    const Y = v => 179-(v-(y0+y1)/2)*k;
    const sx=X(x),sy=Y(y+h*res);
    let plot=`<svg viewBox="0 0 620 368" role="img" aria-label="${titles[arm][side]}的实收地图和分车目标">
        <image href="data:image/png;base64,${url}" x="${sx}" y="${sy}" width="${w*res*k}" height="${h*res*k}" preserveAspectRatio="none" style="image-rendering:pixelated"/>`;
    for(let i=Math.ceil(x0/2)*2;i<=x1;i+=2)
        plot+=`<text x="${X(i)}" y="361" text-anchor="middle" font-size="12" fill="#52697d">${i}</text>`;
    for(let i=Math.ceil(y0/2)*2;i<=y1;i+=2)
        plot+=`<text x="${X(x0)-8}" y="${Y(i)+4}" text-anchor="end" font-size="12" fill="#52697d">${i}</text>`;
    plot+=`<g fill="#52697d" font-size="13"><text x="17" y="22">+Y ↑</text><text x="548" y="360">+X →</text>
        <path d="M18 330v6h${k}v-6" stroke="#52697d" stroke-width="2" fill="none"/><text x="18" y="322">1 m</text></g>`;
    const markers=[];
    data.cars.forEach((c,i)=>{
        if(!c.p) return;
        const a=X(c.p[0]),b=Y(c.p[1]),color=colors[i];
        const opacity=focusCar && focusCar!==i+1 ? .15 : 1;
        const target=c.sent || (c.intent==='KEEP' ? c.held : null);
        if(target){
            const u=X(target[0]),v=Y(target[1]),angle=Math.atan2(v-b,u-a);
            const cross=`M${a} ${b} L${u} ${v}`;
            plot+=`<g opacity="${opacity}" stroke-linecap="round"><path d="${cross}" stroke="white" stroke-width="5" opacity=".75"/>
                <path d="${cross}" stroke="${color}" stroke-width="2.6" stroke-dasharray="${c.sent?'7 5':'2 5'}"/>
                <g transform="translate(${u} ${v})" stroke="white" stroke-width="2">
                ${c.sent?`<path fill="${color}" d="M0 -9L9 0L0 9L-9 0Z"/>`:`<circle r="6" stroke="${color}" stroke-width="3" fill="white"/>`}
                </g>`;
            if(Math.hypot(u-a,v-b)>45)
                plot+=`<g transform="translate(${(u+a)/2} ${(v+b)/2}) rotate(${angle*180/Math.PI})">
                  <path d="M-5 -5L5 0L-5 5Z" fill="${color}" stroke="white"/></g>`;
            plot+='</g>';
        }
        markers.push(`<g transform="translate(${a} ${b})" opacity="${opacity}">
          <title>${i+1} 号车 ${point(c.p)} · ${labels[c.intent]} ${point(target)}</title>
          <path d="M7 -5L17 0L7 5Z" transform="rotate(${-c.yaw*180/Math.PI})" fill="${color}" stroke="white" stroke-width="1.5"/>
          <circle r="10.2" fill="${color}" stroke="white" stroke-width="2"/>
          <text y="4.5" fill="white" font-size="13" font-weight="700" text-anchor="middle">${i+1}</text></g>`);
    });
    return plot+markers.join('')+'</svg>';
}

function status(c){
    if(c.intent==='KEEP')return '沿用 KEEP';
    if(c.intent==='WAIT')return '等待 WAIT';
    if(!c.sent)return '选中 · 未发';
    return c.accepted==='True'?'新发 · 已接纳':c.accepted==='False'?'新发 · 被拒':'新发 · 无回执';
}

function render(){
    const steps=pair.steps, step=steps[pos], first=steps.findIndex(changed);
    $('step').max=steps.length-1;
    $('step').value=pos;
    $('step').setAttribute('aria-valuetext',clock(step.g));
    $('ticks').innerHTML=steps.map((s,i)=>`<span class="${changed(s)?'diff':''} ${pos===i?'now':''}"></span>`).join('');
    $('when').innerHTML=`<b>${clock(step.g)}</b><small>第 ${pos+1} / ${steps.length} 拍</small>`;
    $('prev').disabled=!pos;
    $('next').disabled=pos===steps.length-1;
    $('jump').disabled=first===-1;
    $('seed').textContent=`物理种子 ${pair.seed}`;
    const list=step.changes.flatMap(([diff,d],i)=>diff?[i+1]:[]);
    const text=list.length?`${list.join('、')} 号车的新派单有差异`:'本拍新派单一致';
    $('change').innerHTML=`<b>${text}</b>　${first<0?'共同拍内未见差异':`首次差异在 ${clock(steps[first].g)}`}${step.pre?' · 本拍在干预前':''}`;
    $('remark').textContent=arm==='nominal_repeat'?'跨批次重复参照 · 非随机对照':
        arm==='roam'?'遮挡起点依次为 G27、G32、G37':arm==='burst'?'遮挡时段为 G25.50 至 G26.30':
        arm==='map:5'?'从 G20 起只推迟上行本地地图':arm==='load:240'?'从 G20 起加入同频竞争':'历史批次 · 保留原时效保护';
    $('context').textContent=arm==='nominal_repeat'?'两批使用相同策略、地图和种子，均无额外等待。用于观察自然波动，不能直接从处理效应中扣除。':
       ['map:5','load:240','burst','roam'].includes(arm)?'本组沿用最后实收信息，保留原时间戳。':'历史组保持当时的时效保护，与最新批次分开解释。';
    $('evidence').innerHTML='';
    step.sides.forEach((s,side)=>{
        const cells=s.cars.map((c,i)=>{
            const [different,delta]=step.changes[i];
            const label=delta==null?(different?'派单车变化':''):delta===0?'目标一致':`目标差 ${delta.toFixed(3)} m`;
            const target=c.sent || (c.intent==='KEEP'?c.held:c.target);
            return `<div class="car"><span class="id" style="background:${colors[i]}">${i+1}</span>
                 <strong>${status(c)}</strong><code>${point(target)}</code>
                 <span class="delta ${different?'difftext':'dim'}">${label}</span></div>`;
        }).join('');
        $(side?'right':'left').innerHTML=`<div class="panelHead"><div><div class="tag">${side?'比较':'对照'}　${pair.orders[side]}</div>
           <h2>${titles[arm][side]}</h2></div><aside><strong>图龄 ${s.age.toFixed(2)} 秒</strong>源时刻 ${clock(s.stamp)}</aside></div>
           ${layer(step,side)}<div class="cars">${cells}</div>`;
        const details=s.cars.map((c,i)=>`<p><b>${i+1} 号车</b>　位置 ${point(c.p)} · ${c.state==='idle'?'空闲':'执行中'}<br>
             原始意图 ${labels[c.raw]} ${point(c.rawPoint)}<br>准入结果 ${labels[c.intent]} ${point(c.target)}
             ${c.sent?`<br>请求 ${clock(c.request)} · 回执 ${clock(c.response)}<br>UUID ${c.uuid}`:''}</p>`).join('');
        $('evidence').innerHTML+=`<div><p>${pair.orders[side]} · policy-trace/${s.trace}<br>allocation-events.jsonl 第 ${s.line} 行</p>${details}</div>`;
    });
}

function selectPair(key,stepG){
    block=key;
    $('block').value=key;
    pair=arms[arm][key];
    pos=stepG==null ? Math.max(0,pair.steps.findIndex(changed)) : pair.steps.findIndex(s=>s.g===stepG);
    render();
}

function selectArm(key,initialBlock,initialG){
    arm=key;
    $('arm').value=arm;
    const blocks=Object.keys(arms[arm]).sort((a,b)=>a.localeCompare(b,'en',{numeric:true}));
    $('block').replaceChildren(...blocks.map(b=>new Option(rooms[b[0]]+' '+b,b)));
    selectPair(initialBlock || (blocks.includes(block)?block:blocks[0]),initialG);
}

const groups=[
    ['最新配对 · 使用最后实收观测',['map:5','load:240','burst','roam','nominal_repeat']],
    ['历史配对 · 固定延时与抖动',['d1','d2','d3','d4','d5','j1','j2']],
    ['历史配对 · 应用丢帧与原生无线',['l1','l2','good','poor','weak']]
];
for(const [label,keys] of groups){
    const group=document.createElement('optgroup');
    group.label=label;
    for(const k of keys)if(arms[k])group.append(new Option(k==='nominal_repeat'?'同配置跨批重复':titles[k].join(' / '),k));
    $('arm').append(group);
}
['全部车辆','1 号','2 号','3 号'].forEach((name,i)=>{
    const btn=document.createElement('button');
    btn.textContent=name;
    btn.setAttribute('aria-pressed',String(i===0));
    btn.className=i?'':'pressed';
    btn.onclick=()=>{
        focusCar=i;
        for(const b of $('focus').children){
            b.classList.toggle('pressed',b===btn);
            b.setAttribute('aria-pressed',String(b===btn));
        }
        render();
    };
    $('focus').append(btn);
});
const pairs=Object.values(arms).flatMap(Object.values);
$('count').textContent=`${pairs.length} 组配对　·　${pairs.reduce((n,p)=>n+p.steps.length,0)} 个共同决策拍`;
$('arm').onchange=e=>selectArm(e.target.value);
$('block').onchange=e=>selectPair(e.target.value);
$('prev').onclick=()=>{if(pos>0){pos--;render();}};
$('next').onclick=()=>{if(pos<pair.steps.length-1){pos++;render();}};
$('jump').onclick=()=>{pos=pair.steps.findIndex(changed);render();};
$('step').oninput=e=>{pos=Number(e.target.value);render();};
document.addEventListener('keydown',e=>{
    if(['INPUT','SELECT'].includes(e.target.tagName))return;
    if(e.key==='ArrowLeft')$('prev').click();
    if(e.key==='ArrowRight')$('next').click();
});
selectArm('poor','w6',40);
'''


if __name__=='__main__':
    data = build()
    records = json.dumps(data,ensure_ascii=False,separators=(',',':'),allow_nan=False)
    output = DIRECTORY/'compare.html'
    output.write_text(PAGE.replace('__SCRIPT__',SCRIPT).replace('__RECORDS__',records))
    print(output,len(data['images']),'grids',output.stat().st_size,'bytes')
