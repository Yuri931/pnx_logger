"""Recover an F407 LOG1 recording when the matching ELF is unavailable. No reset or flash."""
import argparse
from datetime import datetime
from pathlib import Path
import struct
import subprocess
import sys

import log_analysis


def extract(data, dest):
    # The F407 linker places capture in contiguous SRAM1 + SRAM2, outside CCM.
    if len(data) != 131072:
        raise ValueError('SRAM 读取长度异常，保留现场和原文件。')
    candidates = []
    for offset in range(0, len(data) - 16, 4):
        if data[offset:offset+4] != b'LOG1':
            continue
        version, size = struct.unpack_from('<II', data, offset+4)
        if version not in (5, 6) or size != (32708 if version == 5 else 32680):
            continue
        block = data[offset:offset+size]
        try:
            header, _ = log_analysis.decode(block)
        except (ValueError, IndexError, struct.error):
            continue
        if header['boot'] <= 10 and header['frozen'] <= 1:
            candidates.append((offset, block))
    if len(candidates) != 1:
        raise ValueError(f'找到 {len(candidates)} 个符合新版格式的日志区，无法唯一确认。请保留原始文件。')
    offset, block = candidates[0]
    path = dest/'capture.bin'
    path.write_bytes(block)
    print(f'找到日志区 0x{0x20000000+offset:08x}，已保存 {path}')
    log_analysis.export(path, dest/'report')
    print('已读取，请保持动力隔离。报告位于', dest/'report'/'report.html')


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    group = cli.add_mutually_exclusive_group(required=True)
    group.add_argument('--isolated', action='store_true', help='已隔离驱动及危险机构，允许暂停主控')
    group.add_argument('--file', type=Path, help='仅解析已保存的 128 KiB SRAM 文件，不连接板子')
    args = cli.parse_args()
    dest = Path(__file__).resolve().parents[1]/'captures'/datetime.now().strftime('rescue-%Y%m%d-%H%M%S-%f')
    dest.mkdir(parents=True, exist_ok=False)
    print('保存位置', dest, flush=True)
    if args.file:
        extract(args.file.read_bytes(), dest)
        return
    commands = ('gdb_port disabled; tcl_port disabled; telnet_port disabled; init; halt 2000; '
                'dump_image sram.bin 0x20000000 0x20000; reg pc; reg xpsr; reg primask; shutdown')
    output = dest/'openocd.txt'
    with output.open('wb') as f:
        proc = subprocess.run(['openocd','-f','interface/cmsis-dap.cfg','-f','target/stm32f4x.cfg',
                               '-c',commands], cwd=dest, stdout=f, stderr=subprocess.STDOUT, timeout=45)
    if proc.returncode or b'Error:' in output.read_bytes():
        raise ValueError('OpenOCD 报错，请保留 openocd.txt 和已读出的文件。')
    extract((dest/'sram.bin').read_bytes(), dest)


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, subprocess.SubprocessError, struct.error, IndexError) as exc:
        print('未完成，请勿复位或烧录。', exc, file=sys.stderr)
        sys.exit(1)
