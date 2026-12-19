"""Optional MIO key. Only a preinstalled supervised panel can be started."""
import hashlib
import os
from pathlib import Path
import re
import sys

FILES = ('gateway.py', 'manual.py', 'vision.py')
TRIAL = r'lab_[0-9]{8}_[0-9]{6}_[0-9a-f]{8}'


def validate(raw, folder):
    h = hashlib.sha256()
    sources = {}
    for name in FILES:
        path = folder/name
        if path.is_symlink() or not path.is_file():
            raise ValueError('실물 화면 실행 파일을 확인하세요.')
        sources[name] = path.read_bytes()
        h.update(name.encode()+b'\0'+hashlib.sha256(sources[name]).digest())
    version = h.hexdigest()
    if raw == 'box-panel-v1 probe '+version:
        for name in FILES[1:]:
            compile(sources[name], name, 'exec')
        return None, version
    match = re.fullmatch(r'box-panel-v1 (manual|vision) ('+TRIAL+r') '+version, raw)
    if not match:
        raise ValueError('실물 화면 전용 키 또는 설치 버전 불일치')
    return folder/(match[1]+'.py'), match[2]


def main():
    if (Path.home()!=Path('/home/ksn') or os.uname().nodename!='MIO'
            or os.environ.get('SSH_CONNECTION','').split(' ')[:1]!=['192.168.10.12']):
        raise ValueError('검사대와 MIO 계정 확인 필요')
    path, token = validate(os.environ.get('SSH_ORIGINAL_COMMAND',''), Path(__file__).resolve().parent)
    if path is None:
        print('MIO_PANEL_VERIFIED '+token)
        return
    # The separate panel process checks the physical desktop, its lock and its
    # installed modules. It never receives program text, commands or motion data.
    os.chdir(Path.home())
    with open(os.devnull,'rb') as null:
        os.dup2(null.fileno(),0)
    os.execv('/usr/bin/python3', ['/usr/bin/python3','-I','-B','-u',str(path),token])


if __name__=='__main__':
    try:
        main()
    except (OSError, ValueError, SyntaxError) as exc:
        sys.exit('MIO 실물 창 준비 중단 · '+str(exc))
