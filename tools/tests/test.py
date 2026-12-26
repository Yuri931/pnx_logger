"""Run from the diagnostic project root. No board, probe or external packages."""
from pathlib import Path
import subprocess as sp
import sys
import tempfile
import csv
import math

root = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(dir=root / 'tools') as work:
    work = Path(work)
    for logging in (False, True):
        gate = work / ('rfid_log.exe' if logging else 'rfid.exe')
        flags = ['-DCAR_LOG'] if logging else []
        sp.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-O2', *flags, '-Iapp/include',
                '-Ilibs/types/include', '-Ilibs/crc/include', '-Imodules/rfid/include',
                '-Idevices/rfid/include', '-Idevices/remoter/remoter/include',
                'devices/remoter/remoter/src/remoter.cpp', 'tools/tests/rfid_mode.cpp',
                '-o', str(gate)], cwd=root, check=True)
        sp.run([gate], check=True)
    recovery = work / 'recovery.exe'
    sp.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-O2', '-Iapp/include',
            '-Ilibs/crc/include', 'tools/tests/recovery.cpp', '-o', str(recovery)],
           cwd=root, check=True)
    sp.run([recovery], check=True)
    mock = work / 'vision_io'
    mock.mkdir()
    for name in ('logger.hpp', 'vision.hpp', 'bsp_usart.hpp', 'main.h', 'ps2_remote.hpp',
                 'user_config.hpp'):
        (mock / name).touch()
    io = mock / 'check.exe'
    sp.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-O2', '-I'+str(mock), '-Iapp/include',
            '-Ilibs/types/include', '-Ilibs/crc/include', 'tools/tests/vision_io.cpp',
            '-o', str(io)], cwd=root, check=True)
    sp.run([io], check=True)
    for name in ('tx_api.h', 'bsp.hpp', 'can.h'):
        (mock / name).touch()
    can = mock / 'can.exe'
    sp.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-O2', '-I'+str(mock),
            '-Ilibs/types/include', '-Ibsp/can/include', 'tools/tests/can_restart.cpp',
            '-o', str(can)], cwd=root, check=True)
    sp.run([can], check=True)
    for name in ('bsp_can.hpp', 'can.h', 'vision.hpp', 'stair.hpp', 'user_config.hpp', 'tuning.hpp'):
        (work / name).write_text('#include "fake.hpp"\n')
    for vision in (False, True):
        exe = work / 'test.exe'
        args = ['g++', '-std=c++17', '-Wall', '-Wextra', '-O2', '-DCAR_LOG']
        if vision:
            args.append('-DCAR_LOG_VISION')
        sp.run(args + ['-I'+str(work), '-Itools/tests','-Iapp/include','-Ilibs/types/include',
                       '-Idevices/remoter/remoter/include',
                       'app/src/logger.cpp','tools/tests/sim.cpp','-o',str(exe)], cwd=root,check=True)
        for test in ['normal','ack','irq','partial','freeze','lost','reconnect','irq_link',
                     'overwrite','permission','short','motion']:
            path = work / (test+str(int(vision))+'.bin')
            sp.run([exe,test,path],check=True)
            if test in ('irq','reconnect') and not vision:
                (root / 'build').mkdir(exist_ok=True)
                name = 'SIMULATED.bin' if test=='irq' else 'SIMULATED_reconnect.bin'
                (root / 'build' / name).write_bytes(path.read_bytes())
            sys.path.insert(0,str(root/'tools'))
            import log_analysis as analysis
            h,t=analysis.export(path,path.with_suffix('.report'))
            assert h['frozen']==(test in ('irq','freeze','lost','reconnect','irq_link','overwrite','short'))
            assert t['ps2'][0]['seq']==h['input_head']+1 and t['ps2'][0]['raw'].startswith('FF 79')
            assert len(t['ps2'])==(239 if test=='partial' else 240)
            assert len(t['control'])==(149 if vision else 198)
            assert len(path.read_bytes())==(32680 if vision else 32708)
            link=t['reconnect']
            if test in ('reconnect','irq_link'):
                assert h['trigger']==(3 if test=='reconnect' else 1)
                assert len([r for r in link if 'PS2_RECOVERED' in r['event']])==3
                assert len([r for r in link if 'PS2_LOST' in r['event']])==3
                assert any('RY=0.12' in r['reason'] and r['good_gap_ms']>300000 for r in link)
                assert any('0x0008' in r['reason'] for r in link)
                assert any('AUTO_DELAY' in r['event'] and r['remaining_ms']==81 for r in link)
                assert any('LY=0.25' in r['reason'] and r['wait_neutral']==1 for r in link)
                assert any('NEUTRAL_OK|PUBLISH_RESUME' in r['event'] for r in link)
                assert 'CONTROL_ONLINE' in link[-1]['event']
                assert link[-1]['ms']-t['ps2'][-1]['ms']>300000
                report = path.with_suffix('.report')
                html = (report/'report.html').read_text(encoding='utf8')
                assert '有效帧恢复 3 次' in html and '按键 START' in html and '手动控制获准' in html
                assert html.count('转矩电流 / A')==4 and html.count('转速 / RPM')==4
                assert '合成平移速度' in html and '四轮速度误差' in html and 'showFrame()' in html
                with (report/'reconnect.csv').open(encoding='utf-8-sig') as f:
                    assert [r['event'] for r in csv.DictReader(f)] == [r['event'] for r in link]
                if test=='irq_link':
                    assert any(r['name']=='bus_off' for r in t['faults'])
            if test=='short':
                assert sum('PS2_LOST' in r['event'] for r in link)==1
                assert any(r['good_gap_ms']==400 and 'PS2_RECOVERED' in r['event'] for r in link)
                assert link[-2]['remaining_ms']==1 and 'CONTROL_ONLINE' in link[-1]['event']
            if test=='permission':
                assert 'PERMISSION_OFF' in link[2]['event'] and link[2]['lx'] is None
                assert 'PERMISSION_ON' in link[3]['event']
                assert link[-1]['event']=='PS2_LOST|PS2_RECOVERED'
            if test=='overwrite':
                assert len(link)==63
                assert sum('HISTORY_TRUNCATED' in r['event'] for r in link)==2
            if test=='normal':
                assert len(link)==2
            if test not in ('reconnect','motion'):
                assert t['control'][-1]['cmd202']==-2
                assert t['control'][-1]['tx']=='queued'
                assert t['control'][-1]['cmd_a202']==-0.002
            assert any(r['age203']>30 and r['feedback_raw203'] is None and r['est_mps'] is None
                       and r['speed201'] is not None for r in t['control'])
            if test=='motion':
                fwd,side,spin,bench,amps = t['control'][-5:]
                speed=math.tau*0.038
                assert fwd['rpm201']==60 and fwd['rpm202']==-60 and fwd['rotor_rpm202']==-2160
                assert abs(fwd['est_vx']-speed)<1e-6 and fwd['est_vy']==fwd['est_omega']==0
                assert abs(side['est_vy']-speed)<1e-6 and side['est_vx']==side['est_omega']==0
                assert abs(spin['est_omega']-speed/0.235)<1e-6 and spin['est_mps']==0
                assert fwd['feedback_raw201']==-1234 and fwd['feedback_est_a201']==-1.234
                assert fwd['cmd_a201'] is None and abs(fwd['error201']-(7-math.tau))<1e-6
                assert bench['ref201'] is None and bench['ref202']==7 and bench['target_mps'] is None
                assert amps['ref202'] is None and amps['error202'] is None and amps['est_vx'] is None
            assert t['motors'][2]['losses']==1
            assert any(r['kind']=='wheel_back' and r['id']=='0x203' for r in t['events'])
            if test=='irq':
                assert t['faults'][1]['BOFF']==1
                assert t['faults'][-1]['reason']==3 and t['faults'][-1]['skipped']==512
            if test=='ack':
                assert t['faults'][0]['LEC']==3 and not t['faults'][0]['BOFF']
            if vision:
                assert t['vision'][0]['frame']==17 and t['vision'][0]['queue_ms']==4
            for invalid in (bytes(32256), b'', path.read_bytes()[:-2], b'USB read failed'):
                try:
                    analysis.decode(invalid)
                except ValueError:
                    pass
                else:
                    raise AssertionError('invalid read accepted')
old, tables = analysis.decode((root/'examples'/'SIMULATED.bin').read_bytes())
assert old['version']==1 and len(tables['ps2'])==256 and not tables['reconnect']
old, tables = analysis.decode((root/'examples'/'SIMULATED_reconnect.bin').read_bytes())
assert old['version']==3 and len(tables['control'])==240 and tables['reconnect']
print('PASS end-to-end CSV, report, wrap, interrupted write, legacy and invalid reads')

# Simulate SWD locally. No tool or probe is launched by this test.
import struct
import read_log
from unittest.mock import patch
from types import SimpleNamespace

with tempfile.TemporaryDirectory(dir=root/'tools') as temp:
    d=Path(temp)
    elf=d/'fixture.elf'
    symbol=b'\0_ZN6logger7captureE\0'
    image=bytearray(256)
    image[:6]=b'\x7fELF\x01\x01'
    struct.pack_into('<H',image,18,40)
    struct.pack_into('<I',image,32,52)
    struct.pack_into('<HH',image,46,40,3)
    struct.pack_into('<10I',image,92,0,3,0,0,172,len(symbol),0,0,1,0)
    struct.pack_into('<10I',image,132,0,2,0,0,208,16,1,0,4,16)
    image[172:172+len(symbol)]=symbol
    fixture=(root/'build/SIMULATED.bin').read_bytes()
    struct.pack_into('<IIIBBH',image,208,1,0x20001234,len(fixture),17,0,1)
    elf.write_bytes(image)
    def mock_read(args,cwd,stdout,**kw):
        assert 'reset' not in args[-1] and 'program' not in args[-1]
        assert f'0x20001234 {len(fixture)}' in args[-1]
        (cwd/'memory.partial').write_bytes(fixture)
        if fail:
            stdout.write(b'Error: USB write failed\n')
        return SimpleNamespace(returncode=0)
    with patch('read_log.subprocess.run',mock_read):
        fail=False
        read_log.read_board(elf,d/'captures')
        fail=True
        try:
            read_log.read_board(elf,d/'captures')
        except ValueError:
            pass
        else:
            raise AssertionError('USB error went unnoticed')
        files=list((d/'captures').glob('*/capture.bin'))
        assert len(files)==1 and files[0].read_bytes()==fixture
print('PASS ELF address lookup, simulated SWD read, USB failure and preservation')

import build_log
with patch('build_log.subprocess.run'), patch('build_log.Path.read_bytes',return_value=image), \
        patch('build_log.subprocess.check_output',return_value=b'bl <__wrap_HAL_CAN_IRQHandler>') as dump:
    with patch('builtins.print'):
        build_log.build('f407_log')
    assert dump.call_count==2
    dump.return_value=b'bl <HAL_CAN_IRQHandler>'
    try:
        build_log.build('f407_log')
    except ValueError:
        pass
    else:
        raise AssertionError('missing IRQ wrapper accepted')
print('PASS simulated firmware build checks, positive and missing IRQ wrapper')
