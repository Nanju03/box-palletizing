"""One-time pinned install. The run-time identity is never used for installation."""
import inspect
import os
import secrets
import shlex
import subprocess
from pathlib import Path
from .link import (BIND, CONFIG, HERE, FILES, IDENTITY, PANEL_IDENTITY, VISION_IDENTITY, check,
                   decode, request, revision, ssh)


def install_payload(payload, home, files, bind):
    # This function is sent once under the operator's normal SSH authentication.
    import base64
    import fcntl
    import hashlib
    import os
    from pathlib import Path
    import re
    import shutil
    import subprocess
    import tempfile

    def require(ok,msg):
        if not ok:
            raise ValueError(msg)

    def private(folder):
        require(not folder.is_symlink(), '별도 경로인 디렉터리는 변경하지 않습니다.')
        folder.mkdir(mode=0o700,parents=True,exist_ok=True)
        require(folder.resolve()==folder and folder.stat().st_uid==os.getuid()
                and not folder.stat().st_mode & 0o022, '소유자와 쓰기 권한을 확인하세요 · '+str(folder))

    os.umask(0o077)
    panel=payload.get('panel',False)
    vision=payload.get('vision',False)
    require(not (vision and panel),'실물 창과 인식 창은 다른 설치본입니다.')
    base=home/'.local/share'/('box-show-vision' if vision else 'box-show-panel' if panel else 'box-show')
    private(base)
    private(home/'.ssh')
    keys=home/'.ssh/authorized_keys'
    require(not keys.is_symlink() and (not keys.exists() or (keys.is_file()
            and keys.stat().st_uid==os.getuid() and not keys.stat().st_mode & 0o022)),
            'MIO authorized_keys 소유자와 권한을 확인하세요.')
    public=payload['public']
    require(re.fullmatch(r'ssh-ed25519 [A-Za-z0-9+/]{68}',public),'시연용 공개키 형식 오류')
    require(base64.b64decode(public.split()[1],validate=True).startswith(
        b'\x00\x00\x00\x0bssh-ed25519\x00\x00\x00\x20'), '시연용 공개키 구성 오류')
    forced=f'/usr/bin/python3 -I -B -u {base}/current/showcase/gateway.py'
    tag='box-show-vision-v1' if vision else 'box-show-panel-v1' if panel else 'box-show-mio-v1'
    entry=f'from="{bind}",restrict,command="{forced}" {public} {tag}'.encode()
    with (home/'.ssh/box-show-install.lock').open('a') as guard:
        fcntl.flock(guard,fcntl.LOCK_EX)
        prior=keys.read_bytes() if keys.exists() else b''
        matching=[s for s in prior.splitlines() if public.split()[1].encode() in s.split()]
        require(matching in ([],[entry]), '기존에 다른 용도로 쓰이는 키는 변경하지 않습니다.')
        if payload['remove']:
            if matching:
                updated=b''.join(s for s in prior.splitlines(True) if s.rstrip(b'\r\n')!=entry)
                with tempfile.NamedTemporaryFile(dir=keys.parent,delete=False) as tmp:
                    tmp.write(updated)
                require(keys.read_bytes()==prior,'설치 중 키 파일 변경')
                os.replace(tmp.name,keys)
            return 'SHOW_KEY_REVOKED'
        manifest=payload['files']
        require(set(manifest)==set(files),'시연 파일 목록 오류')
        stage=Path(tempfile.mkdtemp(dir=base,prefix='staging-'))
        try:
            pkg=stage/'showcase'
            pkg.mkdir()
            h=hashlib.sha256()
            for name in files:
                data=manifest[name].encode()
                h.update(name.encode()+b'\0'+hashlib.sha256(data).digest())
                (pkg/name).write_bytes(data)
            ident=h.hexdigest()
            require(ident==payload['revision'],'배포 파일 손상')
            # Test before activating a release or registering a new key.
            env=dict(os.environ,SSH_ORIGINAL_COMMAND='box-show-v1 probe show_0000000000000000 '+ident)
            if panel:
                env['SSH_ORIGINAL_COMMAND']='box-panel-v1 probe '+ident
            if vision:
                env['SSH_ORIGINAL_COMMAND']='box-vision-v1 probe '+ident
            subprocess.run(['/usr/bin/python3','-I','-B',str(pkg/'gateway.py')],env=env,
                           check=True,timeout=60,stdin=subprocess.DEVNULL)
            release=base/ident
            if release.exists():
                require(release.resolve()==release and (release/'showcase').resolve()==release/'showcase'
                        and all((release/'showcase'/p).is_file() and not (release/'showcase'/p).is_symlink()
                                and (release/'showcase'/p).read_bytes()==(pkg/p).read_bytes() for p in files),
                        '기존 배포본이 변경되었습니다.')
            else:
                os.rename(stage,release)
            current=base/'current'
            require(not current.exists() or current.is_symlink(),'기존 설치 경로 확인 필요')
            require(not keys.is_symlink() and (keys.read_bytes() if keys.exists() else b'')==prior,
                    '설치 중 키 파일 변경')
            pointer=base/('switch-'+str(os.getpid()))
            pointer.symlink_to(ident,target_is_directory=True)
            try:
                if not matching:
                    with keys.open('ab') as handle:
                        handle.write((b'\n' if prior and not prior.endswith(b'\n') else b'')+entry+b'\n')
                os.replace(pointer,current)
            finally:
                pointer.unlink(missing_ok=True)
            return 'SHOW_INSTALLED '+ident
        finally:
            if stage.exists():
                shutil.rmtree(stage)


def public_key(remove=False, *, panel=False, vision=False):
    check(not (panel and vision),'시연 키 종류 오류')
    CONFIG.mkdir(mode=0o700,parents=True,exist_ok=True)
    check(not CONFIG.is_symlink() and CONFIG.stat().st_uid==os.getuid()
          and not CONFIG.stat().st_mode & 0o077,'검사대 PC의 시연 설정 폴더 권한을 확인하세요.')
    key=VISION_IDENTITY if vision else PANEL_IDENTITY if panel else IDENTITY
    check(not key.is_symlink(), '키 경로를 확인하세요.')
    if not key.exists():
        check(not remove, '검사대 시연 키를 찾지 못했습니다.')
        check(not os.path.lexists(str(key)+'.pub'),'기존 공개키 파일을 확인하세요.')
        tag='box-show-vision-v1' if vision else 'box-show-panel-v1' if panel else 'box-show-mio-v1'
        subprocess.run(['/usr/bin/ssh-keygen','-q','-t','ed25519','-f',str(key),
                        '-C',tag,'-N',''],check=True,stdin=subprocess.DEVNULL)
    check(key.is_file() and key.stat().st_uid==os.getuid()
          and not key.stat().st_mode & 0o077,'시연 키 소유자와 권한을 확인하세요.')
    pub=subprocess.check_output(['/usr/bin/ssh-keygen','-y','-P','','-f',str(key)],text=True)
    return ' '.join(pub.split()[:2])


def marker(panel):
    return CONFIG/('show-panel.version' if panel else 'show-mio.version')


def installed(panel=False):
    path = marker(panel)
    key = PANEL_IDENTITY if panel else IDENTITY
    if not path.is_file() or path.is_symlink() or not key.is_file():
        return False
    if panel:
        from .operator_key import identity, package
        expected = identity(package())
    else:
        expected = revision()
    return path.read_text().strip()==expected


def remember(version, panel=False):
    path=marker(panel)
    tmp=path.with_name(path.name+'.'+secrets.token_hex(8))
    with tmp.open('x') as handle:
        handle.write(version+'\n')
    os.replace(tmp,path)


def install(*, remove=False, control=None, assisted=False):
    import json
    data=[]
    if not remove or IDENTITY.exists():
        data.append(dict(public=public_key(remove), remove=remove, revision=revision(),
                         files={} if remove else {n:(HERE/n).read_text() for n in FILES}))
    if assisted or (remove and PANEL_IDENTITY.exists()):
        from .operator_key import identity, package
        files={} if remove else package()
        data.append(dict(panel=True, public=public_key(remove,panel=True), remove=remove,
                         revision='' if remove else identity(files), files=files))
    check(data, '시연 키가 없습니다.')
    program=inspect.getsource(install_payload)+"""
import os, sys, json
from pathlib import Path
home=Path.home()
if home!=Path('/home/ksn') or os.uname().nodename!='MIO' or os.environ.get('SSH_CONNECTION','').split(' ')[:1]!=['192.168.10.12']:
    raise SystemExit('MIO 호스트 또는 검사대 주소가 다릅니다.')
"""
    program+=f"""
for payload in json.load(sys.stdin):
    files=('gateway.py','manual.py','vision.py') if payload.get('panel') else {FILES!r}
    print(install_payload(payload,home,files,{BIND!r}))
"""
    print('MIO 기존 계정으로 설치 인증 중입니다. 암호는 터미널에만 입력하세요.',flush=True)
    subprocess.run(ssh(True,control)+['/usr/bin/python3 -I -B -c '+shlex.quote(program)],
                   input=json.dumps(data).encode(),check=True,timeout=180)
    if remove:
        for panel in (False,True):
            remember('revoked',panel)
        print('MIO에 등록한 시연 권한을 해제했습니다.')
        return
    verify()
    remember(data[0]['revision'])
    if assisted:
        from .operator_key import verify as verify_panel
        verify_panel(data[-1]['revision'])
        remember(data[-1]['revision'],True)


def verify():
    trial='show_'+secrets.token_hex(8)
    out=subprocess.check_output(ssh()+[request('probe',trial)],timeout=55,stdin=subprocess.DEVNULL)
    check(decode(out)==dict(version=revision(), trial=trial, count=22, z_offset_mm=2., c4_width_mm=66.558),
          '설치본과 MIO 응답 불일치')
    print('MIO_SHOW_VERIFIED · 암호 입력 없이 연결 · V3-D 22개 · 3번 Z +2 mm · C4 66.558 mm')
