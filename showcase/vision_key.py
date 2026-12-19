"""Optional, trial-bound launch of the existing NERO camera sender only."""
from contextlib import contextmanager
from hashlib import sha256
import inspect
import json
import os
from pathlib import Path
import pwd
import re
import secrets
import select
import shlex
import subprocess
import sys
from time import monotonic

from . import deploy, link


_FILES = ('gateway.py',)
_TRIAL = r'lab_[0-9]{8}_[0-9]{6}_[0-9a-f]{8}'


def _check_host():
    connection = os.environ.get('SSH_CONNECTION', '').split()
    if (Path.home() != Path('/home/ksn') or pwd.getpwuid(os.getuid()).pw_name != 'ksn'
            or os.uname().nodename != 'ksn-ThinkPad' or len(connection) != 4
            or connection[0] != '192.168.10.12' or connection[2:] != ['192.168.10.11', '22']
            or not re.fullmatch('[0-9]{1,5}', connection[1]) or not 0 < int(connection[1]) <= 65535):
        raise ValueError('NERO 호스트·계정 또는 검사대 연결 주소 불일치')


def _parse(raw, path):
    if path.is_symlink() or not path.is_file():
        raise ValueError('NERO 인식 실행기 경로를 확인하세요.')
    version = sha256(b'gateway.py\0' + sha256(path.read_bytes()).digest()).hexdigest()
    if raw == 'box-vision-v1 probe ' + version:
        return None, version
    match = re.fullmatch('box-vision-v1 start (' + _TRIAL + ') ' + version, raw)
    if not match:
        raise ValueError('NERO 인식 요청 또는 버전 불일치')
    return match[1], version


def _probe(hashes):
    root = Path.home() / 'development/projects/cobot_design/box_palletizing/pc_link'
    for name, expected in hashes.items():
        path = root/name
        if path.is_symlink() or not path.is_file() or sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError('NERO 인식 프로그램 버전을 확인하세요 · ' + name)


_IMPORTS = 'import os, pwd, re\nfrom pathlib import Path\nfrom hashlib import sha256\n'


def _package():
    from pc_link import nero_desktop as vision
    if (vision.HERE != link.HERE.parent/'pc_link' or
            vision.FILES != ('nero_feed.py', 'nero_display.py', 'nero_vision.py')
            or vision.UNIT != 'box-palletizing-nero.service'):
        raise ValueError('기존 NERO 카메라 실행기 버전을 확인하세요.')
    hashes = {name: sha256((vision.HERE/name).read_bytes()).hexdigest() for name in vision.FILES}
    source = _IMPORTS + f'_TRIAL = {_TRIAL!r}\nHASHES = {hashes!r}\n'
    for fn in (_check_host, _parse, _probe, vision.camera_running, vision.remote):
        source += inspect.getsource(fn) + '\n'
    source += f"""
try:
    _check_host()
    trial, version = _parse(os.environ.get('SSH_ORIGINAL_COMMAND', ''), Path(__file__))
    if trial is None:
        _probe(HASHES)
        print('NERO_VISION_VERIFIED ' + version, flush=True)
    else:
        remote(trial, HASHES, {vision.UNIT!r})
except Exception as exc:
    raise SystemExit(str(exc))
"""
    return {'gateway.py': source}


def _marker():
    return link.CONFIG/'show-vision.version'


def _installed_version():
    path = _marker()
    if path.is_symlink():
        raise RuntimeError('NERO 인식 설치 기록 경로를 확인하세요.')
    if not path.exists() or path.read_text().strip() == 'revoked':
        return None
    ident = link.manifest_id(_FILES, _package())
    key = link.VISION_IDENTITY
    if (not key.is_file() or key.is_symlink() or path.read_text().strip() != ident):
        raise RuntimeError('NERO 인식 전용 키 또는 버전 변경 · --install-vision으로 갱신하세요.')
    return ident


def installed():
    return _installed_version() is not None


def install(remove=False):
    files = {} if remove else _package()
    ident = 'revoked' if remove else link.manifest_id(_FILES, files)
    payload = dict(vision=True, public=deploy.public_key(remove, vision=True),
                   remove=remove, revision=ident, files=files)
    script = (_IMPORTS + 'import json, sys\n' + inspect.getsource(_check_host)
              + inspect.getsource(deploy.install_payload) + '\n_check_host()\n'
              + f'print(install_payload(json.load(sys.stdin), Path.home(), {_FILES!r}, {link.BIND!r}))\n')
    print('NERO 인식 전용 키 설정 · NERO 계정 암호는 터미널에만 입력하세요.', flush=True)
    try:
        subprocess.run(link.ssh(install=True, vision=True) + ['/usr/bin/python3 -I -B -c ' + shlex.quote(script)],
                       input=json.dumps(payload).encode(), timeout=150, check=True)
        if not remove:
            out = subprocess.check_output(link.ssh(vision=True) + ['box-vision-v1 probe ' + ident],
                                          stdin=subprocess.DEVNULL, timeout=25)
            if out.splitlines() != [('NERO_VISION_VERIFIED ' + ident).encode()]:
                raise RuntimeError('NERO 인식 전용 키 확인 응답 오류')
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
        raise RuntimeError('NERO 인식 전용 키 설정 실패 · 연결과 인식 프로그램 버전을 확인하세요.') from exc
    path = _marker()
    tmp = path.with_name(path.name + '.' + secrets.token_hex(8))
    with tmp.open('x') as handle:
        handle.write(ident + '\n')
    os.replace(tmp, path)
    print('NERO 인식 전용 키 해제 완료' if remove else 'NERO_VISION_VERIFIED · 인식 창 전용 키 확인 완료')


def _ready(stream, trial):
    deadline = monotonic()+90
    expected = ('NERO_DESKTOP_READY ' + trial + '\n').encode()
    data = b''
    while len(data) < len(expected):
        if not select.select([stream], [], [], max(0, deadline-monotonic()))[0]:
            return False
        part = os.read(stream.fileno(), 160)
        if not part or not expected.startswith(data + part):
            return False
        data += part
    return data == expected


@contextmanager
def session(trial):
    if type(trial) is not str or not re.fullmatch(_TRIAL, trial):
        raise ValueError('NERO 시험 번호 오류')
    ident = _installed_version()
    if ident is None:
        raise RuntimeError('NERO 인식 전용 키를 먼저 설치하세요.')
    cmd = link.ssh(vision=True) + [f'box-vision-v1 start {trial} {ident}']
    print('NERO 인식 창 준비 중 · 전용 키 인증', flush=True)
    # Keep stdin open solely as a lifetime signal. No bytes are sent.
    with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
        try:
            if not _ready(proc.stdout, trial):
                raise RuntimeError('NERO 인식 창 시작 확인 실패 · NERO 화면을 확인하세요.')
            print('NERO 인식 창 준비 완료 · ②·④ 묶음 요청 대기', flush=True)
            yield
        finally:
            proc.stdin.close()
            try:
                result = proc.wait(timeout=45)
            except subprocess.TimeoutExpired:
                proc.terminate()
                raise RuntimeError('NERO 인식 창 종료 응답이 없습니다.') from None
            if result and sys.exc_info()[0] is None:
                raise RuntimeError('NERO 인식 연결이 종료되었습니다.')
