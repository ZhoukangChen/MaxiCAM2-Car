"""按百分比构建 v3.6.7，确认断动力后备份、烧录并读回。"""
import argparse
import hashlib
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('percent', nargs='?', help='60–100，基准为 v3.6.2')
parser.add_argument('--build-only', action='store_true', help='仅编译，不访问设备')
args = parser.parse_args()
s = args.percent if args.percent is not None else input('绕行幅度 60–100（回车默认 100）> ').strip() or '100'
if not re.fullmatch(r'[6-9][0-9]|100', s):
    parser.error('请输入 60 到 100 之间的整数')
name = '3.6.7-a' + s
out = root / 'firmware/local-backups'
out.mkdir(parents=True, exist_ok=True)
run = Path(tempfile.mkdtemp(prefix=name+'-',dir=out))
print('本次构建与备份目录',run)
with tempfile.TemporaryDirectory() as work:
    # 独立编译，不改冻结的源码和其他幅度的产物。
    src = Path(work)/'firmware'
    shutil.copytree(root/'versions/v3.6.7/firmware',src,ignore=shutil.ignore_patterns('build'))
    d = src/'line_follow_v1'
    cfg = d/'config.h'
    cfg.write_text(cfg.read_text().replace('#define ARC_PERCENT 100','#define ARC_PERCENT '+s))
    subprocess.run(['sh',d/'build.sh'],check=True)
    binary = run/(name+'.bin')
    shutil.copyfile(d/'build/active_v367.bin',binary)
data = binary.read_bytes()
if name.encode() not in data or not 0 < len(data) <= 32768:
    raise SystemExit('版本或固件长度异常，取消')
print(name,'轮差目标',(775*int(s)+50)//100,'ticks，SHA256',hashlib.sha256(data).hexdigest())
if args.build_only:
    raise SystemExit(0)
cli = shutil.which('STM32_Programmer_CLI') or Path.home()/'Library/Application Support/stm32cube/bundles/programmer/2.24.0+st.1/bin/STM32_Programmer_CLI'
if not Path(cli).is_file():
    raise SystemExit('找不到 STM32_Programmer_CLI')
if input('确认 AT8236 已关闭、不按 B1，回车备份并烧录（Ctrl+C 取消）> '):
    raise SystemExit('已取消')
# 绑定本车板载调试器。F446 前两扇区各 16 KiB。
sn = '066EFF574955897167133519'
def program(stage,*args):
    proc = subprocess.run([cli,'-c','port=SWD','sn='+sn,'mode=UR','freq=100',*args],
                          stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    log = proc.stdout.decode(errors='replace')
    (run/(stage+'.log')).write_text(log)
    if proc.returncode or sn not in log or '0x421' not in log or 'STM32F446' not in log:
        raise SystemExit(stage+' 失败，请保持驱动关闭，查看日志 '+str(run))
    return log

backup = run/'before.bin'
# STM32_Programmer_CLI 不支持命令行中的非 ASCII（中文）路径，备份与烧录均经 /tmp 中转。
with tempfile.TemporaryDirectory(prefix='stm32_arc_', dir='/tmp') as stage_dir:
    tmp_backup = Path(stage_dir)/'before.bin'
    program('backup','-u','0x08000000','0x8000',tmp_backup)
    if not tmp_backup.exists() or tmp_backup.stat().st_size != 32768:
        raise SystemExit('备份不完整，未写入')
    shutil.copyfile(tmp_backup, backup)
    tmp_bin = Path(stage_dir)/(name+'.bin')
    shutil.copyfile(binary, tmp_bin)
    log = program('flash','-w',tmp_bin,'0x08000000','-v','-rst')
if 'Download verified successfully' not in log or 'reset is performed' not in log:
    raise SystemExit('未确认校验或复位，请检查 flash.log')
print(name,'已烧录、校验并复位。先在监控中确认 READY、版本号和视觉通信。')
