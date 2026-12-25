"""F407 LOG1 decoder. Python 3.10+, standard library only. No access to the probe."""
import argparse
import csv
from pathlib import Path
import struct
import json
import math

MASK = 0xffffffff
HEADER = """magic version bytes hz boot error stage polls good bad io_errors retries published
last_publish loops completed last_loop_ms last_loop_cycles rx_in rx_out sce_in sce_out popped skipped
reason stalled last_pop_cycles irq_cycles max_irq_cycles max_loop_cycles tx_ok tx_busy tx_error trigger
trigger_ms trigger_cycles frozen input_head drive_head pad_head ctrl_head can_head ps2_started control_started
vision_rx_errors parser_errors vision_timeouts invalid_speeds ps2_cycles last_good last_complete_cycles fault_mask"""
FAULT = """seq ms cycles irq esr rf0r ier tsr msr hal_before hal_after remaining entered exited popped skipped
reason polls published loops completed last201 last202 last203 last204 count201 count202 count203 count204 finished"""
EVENTS = """unknown boot pad_state retry remote_state mode_change button_edge wheel_seen wheel_lost
wheel_back tx_change current_start vision_state claw_change""".split()
TRIGGERS = ['运行中','Bus-Off','连续 64 次积压未取帧','手动控制输入超时','手动冻结']
REASONS = ['无提前返回','未识别的控制器','未启动','驱动已标错','取帧失败']
TX = {0:'queued',1:'error',2:'not_configured',3:'invalid_arg',4:'busy',5:'not_initialized',6:'timeout',255:'no_attempt'}
BUTTONS = 'SELECT L3 R3 START 上 右 下 左 L2 R2 L1 R1 三角 圆圈 叉 方块'.split()
LINK_LABELS = {
    'INITIAL':'初始状态', 'HISTORY_TRUNCATED':'更早记录已覆盖或缺失',
    'PS2_LOST':'有效帧超时', 'PS2_NO_SIGNAL':'尚未收到首帧', 'PS2_FIRST':'首次收到有效帧',
    'PS2_RECOVERED':'有效帧恢复', 'PERMISSION_ON':'权限恢复', 'PERMISSION_OFF':'权限关闭',
    'WAIT_NEUTRAL':'第一层等待回中', 'NEUTRAL_OK':'第一层解除', 'PUBLISH_RESUME':'发布遥控数据',
    'CONTROL_WAIT':'第二层等待回中', 'CONTROL_READY':'第二层解除',
    'CONTROL_ONLINE':'手动控制获准', 'CONTROL_OFFLINE':'手动控制暂停',
    'AUTO_DELAY':'启动或模式切换等待', 'STATE_CHANGE':'阻塞条件变化',
}

def bits(n, labels):
    return {k:(n >> i) & 1 for i,k in enumerate(labels.split())}


def link_events(rows, pad):
    """One row per change. Keep simultaneous transitions and the values that caused them together."""
    previous = None
    for r in rows:
        flags = r.pop('flags')
        blocked = r.pop('blocked')
        elapsed = r.pop('elapsed_ms')
        r['source'] = 'PS2' if pad else 'control'
        r.update(valid=None, published=None, waiting=None, permitted=None, timed_out=None,
                 seen=None, gap=None, input_valid=None, fresh=None, wait_neutral=None, online=None)
        r['good_gap_ms'] = elapsed if pad else None
        r['auto_age_ms'] = None if pad else elapsed
        r['remaining_ms'] = None
        tags, reasons = [], []
        if previous is None:
            tags.append('INITIAL' if r['seq']==1 else 'HISTORY_TRUNCATED')
        if pad:
            r.update(bits(flags >> 1, 'valid published waiting permitted timed_out seen gap'))
            if r['gap'] or (r['timed_out'] and (r['seq']==1 or (previous and not previous['timed_out']))):
                tags.append('PS2_LOST' if r['seen'] else 'PS2_NO_SIGNAL')
            if r['gap'] or (r['valid'] and previous and previous['timed_out'] and previous['seen']):
                tags.append('PS2_RECOVERED')
            elif r['valid'] and previous and not previous['seen']:
                tags.append('PS2_FIRST')
            if previous and r['permitted'] != previous['permitted']:
                tags.append('PERMISSION_ON' if r['permitted'] else 'PERMISSION_OFF')
            if previous and r['waiting'] != previous['waiting']:
                tags.append('WAIT_NEUTRAL' if r['waiting'] else 'NEUTRAL_OK')
            if r['published'] and previous and not previous['published']:
                tags.append('PUBLISH_RESUME')
            if not r['permitted']:
                reasons.append('遥控权限关闭')
            if not r['valid']:
                reasons.append('有效帧超时' if r['timed_out'] else '无有效帧')
            if r['gap']:
                reasons.append('本次查询才发现超时间隔')
            usable = r['valid'] and r['permitted']
        else:
            r.update(bits(flags, 'input_valid fresh wait_neutral online'))
            if previous and r['wait_neutral'] != previous['wait_neutral']:
                tags.append('CONTROL_WAIT' if r['wait_neutral'] else 'CONTROL_READY')
            if previous and r['online'] != previous['online']:
                tags.append('CONTROL_ONLINE' if r['online'] else 'CONTROL_OFFLINE')
            if not r['fresh']:
                reasons.append('快照过期' if r['input_valid'] else '尚无快照')
            elif not r['online'] and not r['wait_neutral']:
                reasons.append('控制判定时遥控权限关闭')
            if blocked & 32:
                tags.append('AUTO_DELAY')
                r['remaining_ms'] = 121 - elapsed
                reasons.append(f"切换或启动后已过 {elapsed} ms，仍需 {121-elapsed} ms")
            r['ry'] = None
            usable = r['fresh']
        if not usable:
            r.update(lx=None, ly=None, rx=None, ry=None, buttons=None)
        for i, axis in enumerate(('lx','ly','rx','ry')):
            if blocked & (1 << i) and r[axis] is not None:
                reasons.append(f"{axis.upper()}={r[axis]:.3g}")
        if blocked & 16 and r['buttons'] is not None:
            keys = '+'.join(key for i,key in enumerate(BUTTONS) if r['buttons'] & (1<<i))
            reasons.append(f"按键 {keys} 0x{r['buttons']:04X}")
        r['event'] = '|'.join(tags) or 'STATE_CHANGE'
        r['reason'] = '，'.join(reasons)
        previous = r
    return rows


WHEELS = ('201', '202', '203', '204')
POSITIONS = ('左前', '右前', '左后', '右后')


def add_motion(r, h):
    """轮速沿各自电机正方向。只有整车反解时才应用安装方向。"""
    modern = h['version'] >= 5
    linear = []
    for i, k in enumerate(WHEELS):
        valid = bool(r['valid_mask'] & (1 << i)) and r['age'+k] is not None
        if modern:
            # 原始转子 RPM 与反馈电流来自同一帧。空转、开环电流和未选中的轮没有速度给定。
            closed = r['mode']==3 or (r['mode']==2 and r['wheel']==i)
            if not closed:
                r['ref'+k] = None
            if not valid:
                r['rotor_rpm'+k] = r['feedback_raw'+k] = None
            rpm = r['rotor_rpm'+k] / h['reduction'] if valid else None
            r['speed'+k] = rpm * math.tau / 60 if valid else None
            r['feedback_est_a'+k] = r['feedback_raw'+k] / 1000 if valid else None
            ref = r['ref'+k]
            r['ref_rpm'+k] = ref * 60 / math.tau if ref is not None else None
            error = ref - r['speed'+k] if valid and ref is not None else None
            r['error'+k] = error
            r['error_rpm'+k] = error * 60 / math.tau if error is not None else None
        else:
            if not valid:
                r['speed'+k] = None
            rpm = r['speed'+k] * 60 / math.tau if valid else None
        r['rpm'+k] = rpm
        r['cmd_a'+k] = r['cmd'+k] / 1000 if r['cmd'+k] is not None else None
        if valid:
            linear.append(r['speed'+k] * h['direction'+k] * h['radius_m'])

    r['target_mps'] = math.hypot(r['vx'],r['vy']) if r['mode']==3 else None
    r.update(est_vx=None, est_vy=None, est_omega=None, est_mps=None)
    if len(linear)==4:
        fl,fr,rl,rr = linear
        r['est_vx'] = (fl+fr+rl+rr) / 4
        r['est_vy'] = (-fl+fr+rl-rr) / 4
        r['est_omega'] = (-fl+fr-rl+rr) / (4*h['rotation_arm_m'])
        r['est_mps'] = math.hypot(r['est_vx'],r['est_vy'])


def decode(data):
    pos = 0
    def read(fmt, keys):
        nonlocal pos
        layout = struct.Struct('<'+fmt)
        fields = layout.unpack_from(data,pos)
        pos += layout.size
        return dict(zip(keys.split(),fields,strict=True))

    if len(data)<12 or data[:4]!=b'LOG1':
        raise ValueError('文件头无效，可能读失败、未启动或未启用日志。')
    h=read('52I',HEADER)
    if h['bytes']!=len(data) or h['version'] not in (1,2,3,4,5,6):
        raise ValueError('长度或版本错误，请用本次固件对应的完整 BIN。')
    has_link = h['version'] >= 3
    motion = h['version'] >= 5
    vision = h['version'] in (2,4,6)
    samples = 240 if has_link else 256
    motors=[]
    for i in range(4):
        m=read('6I','frames last_ms cycles max_gap_ms losses online')
        m['id']=hex(0x201+i)
        m['status']='never_seen' if not m['frames'] else ('online' if m['online'] else 'lost')
        motors.append(m)
    faults=[]
    for name in ['first_error','bus_off','no_pop_1','no_pop_8','no_pop_64','no_pop_512']:
        f=read('30I',FAULT)
        if not f['seq']:
            continue
        e=f['esr']
        f.update(name=name, TEC_low=e>>16&255, REC=e>>24&255, LEC=e>>4&7, BOFF=e>>2&1,
                 pending=f['rf0r']&3, notify=f['ier']>>1&1)
        if not f['finished']:
            for k in 'hal_after remaining exited popped skipped reason'.split():
                f[k]=None
        for k in 'esr rf0r ier tsr msr hal_before hal_after remaining'.split():
            if f[k] is not None:
                f[k]=hex(f[k])
        faults.append(f)

    def ring(fmt,fields,n):
        rows=[read('3I'+fmt,'seq ms cycles '+fields) for _ in range(n)]
        # Commit sequence, not pointer: a halt can occur between those writes.
        return sorted((r for r in rows if r['seq']),key=lambda r:r['seq'])

    pads=ring('4fH9sB','lx ly rx ry buttons raw flags',samples)
    for r in pads:
        r.update(bits(r.pop('flags'),'io_ok valid published waiting permitted'))
        r['raw']=r['raw'].hex(' ').upper() if r['io_ok'] else None
        if not r['valid']:
            for k in 'lx ly rx ry buttons'.split():
                r[k]=None
    prefix = 'input_ms vx vy omega bench_speed '
    suffix = ' cmd201 cmd202 cmd203 cmd204 age201 age202 age203 age204 flags buttons claw_us mode wheel arm tx valid_mask vision'
    if motion:
        fields = 'ref201 ref202 ref203 ref204 rotor_rpm201 rotor_rpm202 rotor_rpm203 rotor_rpm204 '
        fields += 'feedback_raw201 feedback_raw202 feedback_raw203 feedback_raw204'
        drives=ring('I8f12h7H6B',prefix+fields+suffix,149 if vision else 198)
    else:
        drives=ring('I8f4h7H6B',prefix+'speed201 speed202 speed203 speed204'+suffix,
                    samples-64 if vision else samples)
    for r in drives:
        flags=r.pop('flags')
        r.update(bits(flags,'input_valid fresh wait_neutral online whole_arm'))
        r['stair']=flags>>5
        r.update(bits(r.pop('vision'),'automatic live waiting_ack fault stopped timed_out paused'))
        r['tx']=TX.get(r['tx'],'unknown')
        for i in range(4):
            key=str(201+i)
            if r['age'+key]==65535:
                r['age'+key]=None
            if r['tx']=='no_attempt':
                r['cmd'+key]=None
        r['input_age_ms']=(r['ms']-r['input_ms'])&MASK if r['input_valid'] else None
    events=[]
    for source,n in [('PS2',16),('control',32),('CAN',16)]:
        for r in ring('HHII','kind detail a b',n):
            r['source']=source
            r['kind']=EVENTS[r['kind']] if r['kind']<len(EVENTS) else 'unknown'
            r['id']=hex(0x201+r['detail']) if r['kind'].startswith('wheel_') else ''
            r['currents']=''
            if r['kind']=='current_start':
                r['currents']=' '.join(map(str,struct.unpack('<4h',struct.pack('<II',r['a'],r['b']))))
            events.append(r)
    # The event rings may outlive multiple DWT wraps. Keep raw cycles for ties.
    def offset(ms):
        return ((ms-h['last_loop_ms']+2**31)&MASK)-2**31
    events.sort(key=lambda r:offset(r['ms']))
    camera=[]
    if vision:
        camera=ring('I9fBBH','arrival_ms raw_vx raw_vy raw_w target_vx target_vy target_w vx vy omega frame flags reserved',80)
        for r in camera:
            r.update(bits(r.pop('flags'),'invalid auto fault waiting_ack stopped feedback_valid paused'))
            r.pop('reserved')
            r['accepted']=int(r['auto'] and not (r['invalid'] or r['fault'] or r['paused'] or r['waiting_ack']))
            r['queue_ms']=(r['ms']-r['arrival_ms'])&MASK
            if not r['feedback_valid']:
                r.update(vx=None,vy=None,omega=None)
    reconnect=[]
    if has_link:
        for pad in (True,False):
            rows=ring('I4fHBB','elapsed_ms lx ly rx ry buttons flags blocked',32)
            reconnect.extend(link_events(rows,pad))
        reconnect.sort(key=lambda r:offset(r['ms']))
    if motion:
        h.update(read('7f','radius_m rotation_arm_m reduction direction201 direction202 direction203 direction204'))
        if (not all(math.isfinite(h[k]) and h[k]>0 for k in ('radius_m','rotation_arm_m','reduction'))
                or any(h['direction'+k] not in (-1,1) for k in WHEELS)):
            raise ValueError('底盘参数无效，请检查固件版本和 BIN 完整性。')
    else:
        h.update(radius_m=0.038, rotation_arm_m=0.235,
                 direction201=1, direction202=-1, direction203=1, direction204=-1)
    h['geometry_source'] = 'firmware' if motion else 'legacy_default'
    for row in drives:
        add_motion(row,h)
    if pos!=len(data):
        raise ValueError('结构尺寸不匹配。')
    return h,dict(ps2=pads,control=drives,events=events,motors=motors,faults=faults,vision=camera,
                  reconnect=reconnect)


def findings(h,t):
    out=['高频历史冻结原因是'+TRIGGERS[h['trigger']] if h['frozen'] else '读取时尚未冻结，时间线可能仍在更新。']
    names={f['name'] for f in t['faults']}
    if 'bus_off' in names:
        out.append('已捕获 CAN1 Bus-Off。')
    if 'no_pop_64' in names:
        out.append('捕获连续 64 次 RX0 有积压且未出队。对比 faults.csv 的 entered、exited、popped 和线程心跳。')
    for f in t['faults']:
        if f['name']=='first_error' and f['LEC']==3:
            out.append('首次记录为 ACK 错误，单凭这一条不能认定 Bus-Off。')
        if f['reason']==3:
            out.append('至少一次在驱动状态异常时提前返回。')
            break
    for irq in ['rx','sce']:
        if h[irq+'_in']!=h[irq+'_out']:
            out.append(irq+' 有未完成的中断，单次暂停不能证明卡死。')
    for m in t['motors']:
        if not m['frames']:
            out.append(m['id']+' 未见过有效反馈。')
        elif m['losses']:
            out.append(f"{m['id']} 出现 {m['losses']} 次超时，最大已恢复间隔 {m['max_gap_ms']} ms。")
    out.append('支线结论需结合真实端口、供电和线束对照。queued 仅表示成功入邮箱。')
    return out


def link_report(h, rows):
    if h['version'] < 3:
        return '<section>旧版固件没有独立的重连记录，请对照 ps2.csv 和 control.csv。</section>'
    if not rows:
        return '<section>没有已提交的重连记录，请检查线程是否启动。</section>'
    first = rows[0]['ms']
    recovered = sum('PS2_RECOVERED' in r['event'] for r in rows)
    truncated = any('HISTORY_TRUNCATED' in r['event'] for r in rows)
    body = []
    for r in rows:
        label = '、'.join(LINK_LABELS[tag] for tag in r['event'].split('|'))
        if r['source']=='PS2':
            stage = '手柄'
            state = '已发布' if r['published'] else '未发布'
            if r['waiting']:
                state += ' · 等回中'
        else:
            stage = '控制'
            state = '已获准' if r['online'] else '未获准'
            if r['wait_neutral']:
                state += ' · 等回中'
        elapsed = ((r['ms'] - first) & MASK) / 1000
        reason = r['reason'] or '—'
        color = '#9a410e' if r['reason'] else '#066d63'
        body.append(f'<tr><td>{elapsed:.3f}</td><td>{stage}</td><td>{label}</td>'
                    f'<td>{state}</td><td style="color:{color}">{reason}</td></tr>')
    notice = '<p>部分早期事件已覆盖或缺失，表中只统计可见记录。</p>' if truncated else ''
    return f"""<section><h3>手柄重连与回中保护</h3>
    <p>记录内有效帧恢复 {recovered} 次。无线配对次数未知。高频历史冻结后，本表仍可随线程更新。</p>
    {notice}<div style="overflow:auto"><table>
    <thead><tr><th>相对秒数</th><th>来源</th><th>状态变化</th><th>处理结果</th><th>当时的阻塞条件或观测</th></tr></thead>
    <tbody>{''.join(body)}</tbody></table></div>
    <small>起点为最早保留的事件。相同毫秒内的跨线程顺序未确定。原始时间和状态见 reconnect.csv。
    手动控制获准不代表电机已经动作。</small></section>"""

def plot(t):
    """Offline report with a shared relative time axis. Break segments on missing values."""
    drives=t['control']
    modern=bool(drives and 'ref201' in drives[0])
    groups=[
        ('合成平移速度 / m/s','control',['target_mps','est_mps']),
        ('前进速度 vx / m/s','control',['vx','est_vx']),
        ('横移速度 vy / m/s','control',['vy','est_vy']),
        ('旋转角速度 ω / rad/s','control',['omega','est_omega']),
        ('四轮速度误差 / rad/s','control',['error'+k for k in WHEELS]) if modern else
        ('四轮转速 / RPM','control',['rpm'+k for k in WHEELS])]
    labels_cn = dict(target_mps='目标',est_mps='轮速反解',vx='目标 vx',vy='目标 vy',
                     omega='目标 ω',est_vx='反解 vx',est_vy='反解 vy',est_omega='反解 ω')
    for k, position in zip(WHEELS,POSITIONS):
        wheel=f'{position}轮 · 0x{k}'
        labels_cn.update({'error'+k:position,'ref_rpm'+k:'目标','rpm'+k:'反馈 '+position,
                          'cmd_a'+k:'指令','feedback_est_a'+k:'反馈（估算）'})
        if modern:
            groups.append((wheel+' 转速 / RPM','control',['ref_rpm'+k,'rpm'+k]))
            groups.append((wheel+' 转矩电流 / A','control',['cmd_a'+k,'feedback_est_a'+k]))
    groups.extend([
        ('手柄输入','ps2',['lx','ly','rx','ry']),
        ('反馈距今 / ms','control',['age201','age202','age203','age204']),
        ('四轮指令 / C610 计数','control',['cmd201','cmd202','cmd203','cmd204']),
        ('轮速 / rad/s','control',['speed201','speed202','speed203','speed204']),
        ('视觉前进 / m/s','vision',['raw_vx','target_vx','vx']),
        ('视觉横移 / m/s','vision',['raw_vy','target_vy','vy']),
        ('视觉旋转 / rad/s','vision',['raw_w','target_w','omega'])])
    traces=[r for _,table,_ in groups for r in t[table]]
    if not traces:
        return ''
    zero=traces[0]['ms']
    def x(r):
        return ((r['ms']-zero+2**31)&MASK)-2**31
    low=min(map(x,traces))
    high=max(low+1,max(map(x,traces)))
    charts=[]
    for title,table,keys in groups:
        if not t[table]:
            continue
        data=t[table]
        vals=[r[k] for k in keys for r in data if r[k] is not None and math.isfinite(r[k])]
        if not vals:
            continue
        bottom,top=min(0,min(vals)),max(0,max(vals))
        if top==bottom:
            top+=1
        svg=['<svg viewBox="0 0 870 172" role="img">']
        for j in range(5):
            y=12+32*j
            svg.append(f'<path d="M72 {y}H852" stroke="#dce5ed"/><text x="64" y="{y+4}" text-anchor="end">{top-(top-bottom)*j/4:.3g}</text>')
            svg.append(f'<text x="{72+195*j}" y="162" text-anchor="middle">{(high-low)*j/4:.0f}</text>')
        labels=[]
        for k,color in zip(keys,['#007a76','#c65515','#2755c1','#8637aa']):
            name=labels_cn.get(k,k) if table=='control' else k
            labels.append(f'<b style="color:{color}">{name}</b>')
            points=[]
            move=True
            for r in data:
                v=r[k]
                if v is None or not math.isfinite(v) or (
                        table=='control' and k in ('vx','vy','omega') and r['mode']!=3):
                    move=True
                    continue
                px=72+780*(x(r)-low)/(high-low)
                py=12+128*(top-v)/(top-bottom)
                points.append(f'{"M" if move else "L"}{px:.1f},{py:.1f}')
                if len(points)==1 or points[-1].startswith('M'):
                    svg.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="2" fill="{color}"/>')
                move=False
            svg.append(f'<path d="{" ".join(points)}" stroke="{color}" stroke-width="1.7" fill="none"/>')
        charts.append('<section><h3>'+title+'</h3>'+' · '.join(labels)+''.join(svg)+'</svg></section>')
    return ''.join(charts)


def frame_view(drives):
    """One shared cursor for the four wheels and chassis. No external JS or CSV loading."""
    fields = ['ms','est_vx','est_vy','est_omega','est_mps','tx']
    for k in WHEELS:
        fields.extend(name+k for name in ['ref_rpm','rpm','error_rpm','cmd_a','feedback_est_a','age'])
    frames = []
    for row in drives:
        frame = []
        for field in fields:
            value = row.get(field)
            if isinstance(value,float):
                value = round(value, 4) if math.isfinite(value) else None
            frame.append(value)
        frames.append(frame)
    return """<section id="inspect" hidden><h3>逐帧查看 · 四轮与底盘</h3>
    <p id="time"></p><input id="seek" type="range" min="0" aria-label="查看采样帧"
    style="width:100%;accent-color:#007a76"><p id="velocity"></p>
    <div style="overflow:auto"><table><thead><tr><th>轮位</th><th>目标 RPM</th><th>反馈 RPM</th>
    <th>误差 RPM</th><th>指令 A</th><th>反馈估算 A</th><th>距反馈 ms</th></tr></thead>
    <tbody id="wheels"></tbody></table></div></section>
    <script>
    const frames = """ + json.dumps(frames, separators=(',',':')) + """;
    const get = id => document.getElementById(id);
    const seek = get('seek');
    seek.max = frames.length - 1;
    seek.value = seek.max;
    function showFrame() {
        const i = Number(seek.value);
        const [ms,x,y,w,v,tx,...values] = frames[i];
        const fmt = n => n == null ? '—' : n.toFixed(3);
        get('time').textContent = '第 '+(i+1)+' / '+frames.length+' 帧　HAL '+ms+' ms　发送状态 '+tx;
        get('velocity').textContent = '反解速度 '+fmt(v)+' m/s　前进 '+fmt(x)+' m/s　横移 '+
            fmt(y)+' m/s　旋转 '+fmt(w)+' rad/s';
        get('wheels').innerHTML = ['左前 201','右前 202','左后 203','右后 204'].map((name,j) =>
            '<tr><td>'+name+'</td>'+values.slice(6*j,6*j+6).map((n,k) =>
                '<td>'+(k===5 ? n ?? '—' : fmt(n))+'</td>').join('')+'</tr>').join('');
    }
    seek.oninput = showFrame;
    showFrame();
    get('inspect').hidden = false;
    </script>"""


def motion_report(h, drives):
    if not drives:
        return ''
    modern=h['version']>=5
    source=('底盘参数来自本次固件。' if modern else
            '旧版只存轮速和指令，按轮半径 0.038 m、半长加半宽 0.235 m 和左右反向估算。')
    good=sum(r['est_mps'] is not None for r in drives)
    def peak(key):
        values=[abs(r[key]) for r in drives if r.get(key) is not None and math.isfinite(r[key])]
        return f'{max(values):.3f}' if values else '—'
    body=[]
    for k,pos in zip(WHEELS,POSITIONS):
        missing=sum(r['speed'+k] is None for r in drives)
        body.append(f'<tr><td>{pos} · 0x{k}</td><td>{peak("rpm"+k)}</td><td>{peak("error_rpm"+k)}</td>'
                    f'<td>{peak("cmd_a"+k)}</td><td>{peak("feedback_est_a"+k)}</td><td>{missing}</td></tr>')
    return f"""<section><h3>底盘与四轮 · 采样绝对峰值</h3>
    <p>轮速反解最高平移速度 <strong>{peak('est_mps')} m/s</strong>　四轮反馈有效 {good} / {len(drives)} 组</p>
    <div style="overflow:auto"><table><thead><tr><th>软件轮位</th><th>轮速 RPM</th><th>误差 RPM</th>
    <th>电流指令 A</th><th>反馈估算 A</th><th>缺测帧</th></tr></thead><tbody>{''.join(body)}</tbody></table></div>
    <p>{source}轮速误差按目标减反馈计算。打滑、悬空或台架测试时，反解值不能代表对地速度。</p>
    <small>电流为 C610 转矩电流。反馈按 1000 计数/A 估算，原始值见 control.csv 的 feedback_raw201～204。
    采样值无法反映两次采样之间的尖峰。缺测和未使用的通道显示为空。</small></section>""" + frame_view(drives)


def export(path,out):
    h,t=decode(path.read_bytes())
    out.mkdir(parents=True,exist_ok=False)
    (out/'state.json').write_text(json.dumps(h,indent=2),encoding='utf8')
    for name,rows in t.items():
        if not rows:
            continue
        with (out/(name+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    title='模拟数据 · 请勿当作实测' if path.stem.startswith('SIMULATED') else '小车运行记录'
    intro=''.join('<li>'+s+'</li>' for s in findings(h,t))
    content=f"""<!doctype html><html lang="zh"><meta charset="utf-8">
    <meta name="viewport" content="width=device-width,initial-scale=1">
    <title>{title}</title><style>body{{background:#f2f6f9;color:#152e41;margin:32px auto;
    font:15px/1.7 system-ui,sans-serif;max-width:920px;padding:0 12px}}h2,h3{{margin:0}}
    section{{background:white;margin:16px 0;padding:18px;border-radius:14px}}
    table{{border-collapse:collapse;width:100%;min-width:685px;font-size:14px;text-align:left}}
    td,th{{padding:8px;border-bottom:1px solid #dce5ed}}th{{background:#edf5f6}}
    td:first-child{{font-variant-numeric:tabular-nums}}small{{color:#486174}}
    svg{{width:100%;display:block;font:12px monospace;fill:#425869}}b{{font:600 14px monospace}}</style>
    <h2>{title}</h2><section><ul>{intro}</ul>RX0 进入 / 退出 {h['rx_in']} / {h['rx_out']}　
    成功出队 {h['popped']}　提前返回 {h['skipped']}　PS2 发布 {h['published']}　控制完成 {h['completed']}</section>
    {motion_report(h,t['control'])}
    {link_report(h,t['reconnect'])}
    下方图表横轴为高频历史片段的相对时间（ms），起点与重连表独立。时钟停滞时请对照 faults.csv 中的 cycles 和中断次数。空白表示缺测。</html>"""
    (out/'report.html').write_text(content.replace('</html>',plot(t)+'</html>'),encoding='utf8')
    return h,t


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('bin',type=Path)
    cli.add_argument('--out',type=Path,help='New directory only')
    args=cli.parse_args()
    dest=args.out or args.bin.with_suffix('.report')
    try:
        export(args.bin,dest)
    except (OSError,struct.error,ValueError,IndexError) as e:
        cli.error(str(e))
    print(dest/'report.html')
