"""Pinned command for the MIO presentation account. Never executes client code."""
import os
import sys
from pathlib import Path
import re
import subprocess

if __name__ == '__main__':
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from showcase.link import BIND, check, line, parse_request, revision


def desktop():
    """Attach to the logged-in local user's X server, not to an SSH display."""
    uid=os.getuid()
    runtime=Path('/run/user')/str(uid)
    check((runtime/'bus').is_socket() and runtime.stat().st_uid==uid,
          'MIO 로컬 데스크톱에 로그인하세요.')
    os.environ.update(XDG_RUNTIME_DIR=str(runtime), DBUS_SESSION_BUS_ADDRESS='unix:path='+str(runtime/'bus'))

    def query(*args):
        return subprocess.check_output(args,text=True,timeout=6).strip()

    def fields(text):
        return dict(s.split('=',1) for s in text.splitlines() if '=' in s)

    login=query('loginctl','show-user','ksn','-p','Display','--value')
    info=fields(query('loginctl','show-session',login,'-p','Name','-p','Active','-p','Remote',
                      '-p','LockedHint','-p','Type')) if login else {}
    check(info.get('Name')=='ksn' and info.get('Active')=='yes' and info.get('Remote')=='no'
          and info.get('LockedHint')=='no' and info.get('Type') in ('x11','wayland'),
          'MIO에서 ksn으로 로그인하고 화면 잠금을 해제하세요.')
    env=fields(query('systemctl','--user','show-environment'))
    disp=re.fullmatch(r':([0-9]+)(?:\.[0-9]+)?',env.get('DISPLAY',''))
    auth=Path(env.get('XAUTHORITY',''))
    check(disp and Path('/tmp/.X11-unix/X'+disp[1]).is_socket()
          and auth.is_absolute() and auth.is_file() and auth.stat().st_uid==uid,
          'MIO의 로컬 화면 연결을 확인하세요.')
    os.environ.update(DISPLAY=env['DISPLAY'],XAUTHORITY=str(auth),QT_QPA_PLATFORM='xcb')


def main():
    check(Path.home()==Path('/home/ksn') and os.uname().nodename=='MIO'
          and os.environ.get('SSH_CONNECTION','').split(' ')[:1]==[BIND],
          '등록된 검사대 PC와 MIO 계정만 사용할 수 있습니다.')
    mode,trial=parse_request(os.environ.get('SSH_ORIGINAL_COMMAND',''))
    os.environ.update(OPENBLAS_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1')
    os.chdir(Path.home())
    from showcase.app import plan_data,run
    if mode=='probe':
        from showcase.flow import frames
        data=plan_data('lan')
        final=list(frames(data['plan']))[-1]
        sys.stdout.buffer.write(line(dict(trial=trial, version=revision(), count=final['completed'],
                                         **data['settings'])))
        return 0
    from showcase.link import instance_lock
    with instance_lock('mio'):
        if mode=='smoke':
            os.environ['QT_QPA_PLATFORM']='offscreen'
        else:
            desktop()
        return run('lan' if mode=='smoke' else mode,trial,mirror=True,smoke=mode=='smoke')


if __name__=='__main__':
    try:
        sys.exit(main())
    except Exception as exc:
        sys.exit('MIO 시연 준비 중단 · '+str(exc))
