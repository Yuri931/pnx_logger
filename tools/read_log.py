"""Read one halted F407 SRAM capture through CMSIS-DAP. No programming or reset commands."""
import argparse
import datetime
from pathlib import Path
import shutil
import struct
import subprocess
import sys

import log_analysis


def elf_region(blob):
    """Resolve the C++ symbol from a little-endian ARM ELF32, without fixed RAM addresses."""
    if blob[:6] != b'\x7fELF\x01\x01' or struct.unpack_from('<H',blob,18)[0] != 40:
        raise ValueError('需要未去符号的 F407 ELF 文件')
    base = struct.unpack_from('<I',blob,32)[0]
    stride, count = struct.unpack_from('<HH',blob,46)
    sections = [struct.unpack_from('<10I',blob,base+i*stride) for i in range(count)]
    for section in sections:
        if section[1] != 2:
            continue
        strings = sections[section[6]]
        names = blob[strings[4]:strings[4]+strings[5]]
        entries = blob[section[4]:section[4]+section[5]]
        for offset,addr,size,_,_,_ in struct.iter_unpack('<IIIBBH',entries):
            if names.startswith(b'_ZN6logger7captureE\0',offset):
                if 0x20000000 <= addr and addr+size <= 0x20020000 and 0 < size <= 32768:
                    return addr,size
    raise ValueError('ELF 中没有有效的 logger::capture，请核对日志构建和固件。')


def read_board(elf,root):
    elf=elf.resolve(strict=True)
    addr,size=elf_region(elf.read_bytes())
    dest=root/datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    dest.mkdir(parents=True,exist_ok=False)
    shutil.copy2(elf,dest/'firmware.elf')
    partial=dest/'memory.partial'
    output=dest/'openocd.txt'
    commands=('gdb_port disabled; tcl_port disabled; telnet_port disabled; init; halt 2000; '
              'reg pc; reg xpsr; reg primask; '
              f'dump_image memory.partial 0x{addr:08x} {size}; shutdown')
    args=['openocd','-f','interface/cmsis-dap.cfg','-f','target/stm32f4x.cfg','-c',commands]
    print('读取目录',dest)
    with output.open('wb') as f:
        result=subprocess.run(args,cwd=dest,stdout=f,stderr=subprocess.STDOUT,timeout=30)
    if (result.returncode or b'Error:' in output.read_bytes() or
            not partial.exists() or partial.stat().st_size != size):
        raise ValueError('读取失败。此次数据无效，请保留 openocd.txt，不要重启主控。')
    log_analysis.decode(partial.read_bytes())
    path=partial.rename(dest/'capture.bin')
    log_analysis.export(path,dest/'report')
    print('已读取。保持动力隔离，核对 CPU 状态。',dest/'report'/'report.html')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('elf',type=Path,help='此次烧录所用的原始 ELF')
    p.add_argument('--isolated',action='store_true',required=True,
                   help='确认驱动和舵机已安全隔离。将暂停 MCU。')
    opts=p.parse_args()
    try:
        read_board(opts.elf,Path(__file__).resolve().parents[1]/'captures')
    except (OSError,ValueError,struct.error,subprocess.SubprocessError) as exc:
        print('读取未完成。请保留现场，不要把缺测当作零值。',exc,file=sys.stderr)
        sys.exit(1)
