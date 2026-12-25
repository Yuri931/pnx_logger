"""Build and inspect the diagnostic ELF. Never opens a debug probe."""
import argparse
from pathlib import Path
import subprocess
import sys

from read_log import elf_region


def build(preset):
    root = Path(__file__).resolve().parents[1]
    elf = root / 'build' / preset / 'embedded_framework.elf'
    subprocess.run(['arm-none-eabi-gcc', '--version'], check=True)
    subprocess.run(['cmake', '--preset', preset], cwd=root, check=True)
    subprocess.run(['cmake', '--build', '--preset', preset], cwd=root, check=True)
    address, size = elf_region(elf.read_bytes())
    expected = 32680 if preset == 'f407_vision_log' else 32708
    if size != expected:
        raise ValueError(f'日志长度异常，预期 {expected} 字节，实际 {size} 字节')
    for handler in ('CAN1_RX0_IRQHandler', 'CAN1_SCE_IRQHandler'):
        code = subprocess.check_output(['arm-none-eabi-objdump', '--disassemble='+handler, str(elf)])
        if b'<__wrap_HAL_CAN_IRQHandler>' not in code:
            raise ValueError(f'{handler} 没有调用日志中断入口')
    print(f'检查通过。日志起始地址 0x{address:08X}，占用 {size} 字节。')
    print('固件已生成，未烧录。请保留此次 ELF 供读日志时使用。')
    print(elf)


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--vision', action='store_true', help='加录视觉速度帧')
    try:
        build('f407_vision_log' if cli.parse_args().vision else 'f407_log')
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        print('构建或检查未通过。请勿使用残留的旧固件。', exc, file=sys.stderr)
        sys.exit(1)
