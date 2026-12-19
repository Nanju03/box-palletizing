"""Small bounded JSONL protocol over one SSH pipe. No serial or robot commands."""
import hashlib
import json
import math
import os
from pathlib import Path
import re

HERE = Path(__file__).resolve().parent
FILES = ('__init__.py', 'gateway.py', 'link.py', 'app.py', 'flow.py',
         'dashboard.py', 'panda.py', 'field.py')
SESSION = re.compile(r'show_[0-9a-f]{16}')
LIMIT = 65536
PREFIX = 'box-show-v1'
CONFIG = Path.home()/'.config/box-palletizing'
IDENTITY = CONFIG/'show-mio-ed25519'
PANEL_IDENTITY = CONFIG/'show-panel-ed25519'
VISION_IDENTITY = CONFIG/'show-vision-ed25519'
PIN = CONFIG/'mio_known_hosts'
HOST = 'ksn@192.168.10.13'
BIND = '192.168.10.12'


def check(ok, message):
    if not ok:
        raise ValueError(message)


def manifest_id(files, manifest):
    h = hashlib.sha256()
    for name in files:
        h.update(name.encode()+b'\0'+hashlib.sha256(manifest[name].encode()).digest())
    return h.hexdigest()


def revision(directory=HERE):
    h = hashlib.sha256()
    for name in FILES:
        path = directory/name
        check(not path.is_symlink(), '시연 파일의 경로가 변경됐습니다.')
        h.update(name.encode()+b'\0'+hashlib.sha256(path.read_bytes()).digest())
    return h.hexdigest()


def ssh(install=False, control=None, *, panel=False, vision=False):
    check(not (vision and (panel or control)), '인식 연결과 MIO 연결을 분리하세요.')
    pin = CONFIG/'nero_known_hosts' if vision else PIN
    check(pin.is_file() and not pin.is_symlink(), f'호스트 키 파일 확인 필요 · {pin}')
    options = ['StrictHostKeyChecking=yes', 'HostKeyAlgorithms=ssh-ed25519',
               'UserKnownHostsFile='+str(pin), 'GlobalKnownHostsFile=/dev/null',
               'UpdateHostKeys=no', 'ForwardAgent=no', 'ClearAllForwardings=yes',
               'ConnectTimeout=6', 'ServerAliveInterval=5', 'ServerAliveCountMax=2']
    cmd = ['/usr/bin/ssh', '-F', '/dev/null', '-x', '-T', '-b', BIND]
    if install:
        if control:
            check(Path(control).is_socket(), '설치용 연결이 만료됐습니다.')
            cmd.extend(['-S', str(control)])
            options.extend(['BatchMode=yes', 'ProxyCommand=false'])
        else:
            options.append('NumberOfPasswordPrompts=2')
    else:
        key = VISION_IDENTITY if vision else PANEL_IDENTITY if panel else IDENTITY
        check(key.is_file() and not key.is_symlink() and
              key.stat().st_uid == os.getuid() and not key.stat().st_mode & 0o077,
              '시연 전용 키가 없습니다. 검사대 PC에서 run_show.sh --install을 먼저 실행하세요.')
        cmd.extend(['-i', str(key)])
        options.extend(['BatchMode=yes', 'IdentitiesOnly=yes', 'IdentityAgent=none',
                        'PreferredAuthentications=publickey', 'PasswordAuthentication=no'])
    for opt in options:
        cmd.extend(['-o', opt])
    return cmd+['ksn@192.168.10.11' if vision else HOST]


def request(mode, trial):
    check(mode in ('lan', 'field', 'probe', 'smoke') and SESSION.fullmatch(trial), '시연 요청 오류')
    return f'{PREFIX} {mode} {trial} {revision()}'


def parse_request(raw):
    parts = raw.split(' ')
    check(len(parts)==4 and parts[0]==PREFIX and parts[1] in ('lan','field','probe','smoke')
          and SESSION.fullmatch(parts[2]), '시연 전용 키입니다. 다른 명령은 실행할 수 없습니다.')
    check(parts[3] == revision(), 'MIO와 검사대 버전이 다릅니다. run_show.sh --install로 갱신하세요.')
    return parts[1], parts[2]


def line(obj):
    raw = json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(',',':')).encode()+b'\n'
    check(len(raw)<=LIMIT, '통신 데이터 크기 초과')
    return raw


def decode(raw):
    def unique(pairs):
        check(len(dict(pairs)) == len(pairs), '수신 정보 중복')
        return dict(pairs)
    def invalid(_):
        raise ValueError('잘못된 숫자')
    check(len(raw)<=LIMIT, '통신 데이터 크기 초과')
    def finite(raw):
        value=float(raw)
        check(math.isfinite(value),'범위를 벗어난 숫자')
        return value
    data=json.loads(raw.decode('utf8'), object_pairs_hook=unique, parse_constant=invalid, parse_float=finite)
    check(type(data) is dict, '수신 형식 오류')
    return data


class Pipe:
    """Counters start anew for each direction and each random trial."""
    def __init__(self, mode, trial, write):
        self.mode, self.trial, self.write = mode, trial, write
        self.tx = self.rx = 0
        self.buffer = bytearray()

    def send(self, kind, data=None):
        raw = line(dict(trial=self.trial, mode=self.mode, seq=self.tx, kind=kind, data=data))
        self.write(raw)
        self.tx += 1

    def feed(self, block):
        self.buffer.extend(block)
        while b'\n' in self.buffer:
            end=self.buffer.index(b'\n')
            packet=decode(self.buffer[:end])
            del self.buffer[:end+1]
            check(packet.keys()=={'trial','mode','seq','kind','data'} and
                  packet['trial']==self.trial and packet['mode']==self.mode and
                  type(packet['seq']) is int and packet['seq']==self.rx and
                  type(packet['kind']) is str, '회차·모드·통신 순서 불일치')
            self.rx += 1
            yield packet['kind'],packet['data']
        check(len(self.buffer)<LIMIT, '통신 한 줄 크기 초과')


def instance_lock(role):
    import fcntl
    folder=Path.home()/'.cache/box-show'
    folder.mkdir(mode=0o700,parents=True,exist_ok=True)
    lock=(folder/(role+'.lock')).open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        raise ValueError('이미 같은 PC에서 시연이 실행 중입니다.') from None
    return lock
