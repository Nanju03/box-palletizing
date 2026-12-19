"""Start a fixed 22-item attended camera panel. No live command transport."""
import re
import subprocess

from .link import HERE, check, manifest_id, ssh
from .panel_gateway import FILES, TRIAL


def package():
    from .assisted import build
    return {'gateway.py': (HERE/'panel_gateway.py').read_text(),
            'manual.py': build(False).decode(), 'vision.py': build(True).decode()}


def identity(files):
    return manifest_id(FILES,files)


def verify(version):
    raw = subprocess.check_output(ssh(panel=True)+['box-panel-v1 probe '+version],
                                  timeout=25, stdin=subprocess.DEVNULL)
    check(raw.splitlines()==[('MIO_PANEL_VERIFIED '+version).encode()],
          '실물 창의 전용 키를 확인하세요.')
    print('MIO_PANEL_VERIFIED · 22개 실물 창 실행기 확인 · 장비 명령 없음')


def start_panel(trial, vision, source):
    check(re.fullmatch(TRIAL,trial) and type(vision) is bool, '실물 회차 형식 오류')
    name = 'vision' if vision else 'manual'
    files = package()
    check(source == files[name+'.py'].encode(),'실물 창 실행기 버전이 바뀌었습니다.')
    request = ' '.join(('box-panel-v1',name,trial,identity(files)))
    print('MIO 22개 실물 창 준비 중 · 전용 키 인증',flush=True)
    try:
        result = subprocess.run(ssh(panel=True)+[request],stdin=subprocess.DEVNULL,
                                stdout=subprocess.PIPE,timeout=110,check=True)
        if result.stdout.splitlines()!=[('MIO_QUICK_READY '+trial).encode()]:
            raise RuntimeError('MIO 회차 응답 불일치 · 원격 창을 확인하세요.')
    except (subprocess.CalledProcessError,subprocess.TimeoutExpired) as exc:
        raise RuntimeError('MIO 실물 창 연결 실패 · 기존 창과 --install-assisted 설치 상태를 확인하세요.') from exc
    print('MIO 실물 창 준비 완료 · '+trial,flush=True)
