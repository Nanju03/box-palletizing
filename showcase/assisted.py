"""Optional local adapter for the existing, operator-approved 22-item trial.

The installed MIO launcher accepts just a trial name. The normal USB selection,
exclusive lock, camera setup and local confirmation UI stay in the lab process.
This adapter never requests a remote shutdown or an inventory reset.
"""
import argparse
from contextlib import contextmanager
import inspect
import os
from pathlib import Path
import re
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
LAB = ROOT / 'pc_link'
if __name__ == '__main__':
    sys.path.insert(0, str(ROOT))


def _trial(argv):
    if (len(argv) != 2 or type(argv[1]) is not str
            or not re.fullmatch(r'lab_[0-9]{8}_[0-9]{6}_[0-9a-f]{8}', argv[1])):
        raise ValueError('실물 시험 번호 형식 오류')
    return argv[1]


@contextmanager
def _legacy():
    if not (LAB / 'quick_launch.py').is_file():
        raise RuntimeError('이 검사대 PC에는 기존 실물 시험 프로그램이 없습니다.')
    original = sys.path[:]
    sys.path.insert(0, str(LAB))
    try:
        import quick_launch
        if Path(quick_launch.__file__).resolve() != LAB / 'quick_launch.py':
            raise RuntimeError('실물 시험 프로그램 경로를 확인하세요.')
        yield quick_launch
    finally:
        sys.path[:] = original


def _command(lab, vision, trial):
    if type(vision) is not bool:
        raise ValueError('공급 방식 오류')
    return lab.command('mio', 'series', trial, 22, camera=True, bottom=True, nero=vision)


def build(vision: bool) -> bytes:
    """Generate a fixed, install-time program. Only argv[1] varies on MIO."""
    with _legacy() as lab:
        args = _command(lab, vision, 'lab_20000101_000000_00000000')
        source = lab.remote_program(args, lab.revisions(ROOT))
    # Bind the variable argument as data outside the launcher's source literals.
    # Refuse a changed lab template rather than falling back to SSH code upload.
    call = f'    invocation = remote_start({args!r}, '
    if source.count(call) != 1:
        raise RuntimeError('실물 시험 시작 코드 버전이 변경됐습니다.')
    fixed = (f'    args = {args!r}\n'
             "    args[args.index('--trial') + 1] = _trial(sys.argv)\n"
             '    invocation = remote_start(args, ')
    return ('import re, sys\n' + inspect.getsource(_trial) + '\n'
            + source.replace(call, fixed, 1)).encode('utf-8')


class Attended:
    """The field display must only attach to its own supervised run."""
    def __init__(self, vision):
        self.trial = None
        argv = ['/usr/bin/python3', '-I', '-B', '-u', str(Path(__file__).resolve())]
        if vision:
            argv.append('--vision')
        read_fd, write_fd = os.pipe()
        try:
            self.process = subprocess.Popen(argv, cwd=ROOT, pass_fds=(write_fd,),
                env=dict(os.environ, BOX_SHOW_TRIAL_FD=str(write_fd)))
        except BaseException:
            os.close(read_fd)
            raise
        finally:
            os.close(write_fd)
        self.fd = read_fd
        os.set_blocking(self.fd, False)

    def ready(self):
        if self.process.poll() not in (None, 0):
            raise RuntimeError('검사대 실물 창 중단 · 현장 상태와 터미널을 확인하세요.')
        if self.trial is None:
            try:
                raw = os.read(self.fd, 96)
            except BlockingIOError:
                return False
            if not raw:
                raise RuntimeError('실물 운전을 시작하지 않았습니다.')
            self.trial = _trial([None,raw.decode('ascii')])
        return True

    def wait(self):
        os.close(self.fd)
        if self.process.poll() is None:
            print('시연 표시를 종료했습니다. 실물 운전 창은 별도입니다. 현장 종료를 기다립니다.',flush=True)
        return self.process.wait()


def main(vision: bool, dry_run=False):
    if type(vision) is not bool or type(dry_run) is not bool:
        raise ValueError('실물 시험 옵션 오류')
    options = ['--nero'] if vision else ['--camera', '--count', '22']
    with _legacy() as lab:
        if dry_run:
            return lab.main(options + ['--dry-run'])
        import lab_session
        from showcase.operator_key import start_panel
        channel = os.environ.pop('BOX_SHOW_TRIAL_FD', None)

        @contextmanager
        def panel(args, trial, mode):
            if mode != 'series' or args != _command(lab, vision, _trial([None, trial])):
                raise RuntimeError('MIO 시험 시작 조건 불일치')
            start_panel(trial, vision, build(vision))
            if channel is not None:
                os.write(int(channel), trial.encode('ascii'))
                os.close(int(channel))
            print('MIO 인계 창 준비 완료 · 실물 동작은 현장 화면에서 승인하세요.', flush=True)
            try:
                yield
            finally:
                print('현장 작업 상태를 확인한 후 MIO 인계 창은 직접 닫아 주세요.', flush=True)

        # This process is separate from both dashboards and run_lab.sh. Keep
        # supervise_trial's socket handshake and the optional NERO vision peer.
        original = lab_session.peer
        original_camera = lab_session.nero_desktop.session
        if vision:
            from showcase import vision_key
            if vision_key.installed():
                lab_session.nero_desktop.session = vision_key.session
        lab_session.peer = panel
        try:
            return lab.main(options)
        finally:
            lab_session.peer = original
            lab_session.nero_desktop.session = original_camera


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='실물 22개 보조 시험', allow_abbrev=False)
    parser.add_argument('--vision', action='store_true', help='NERO ②·④ 인식 연동')
    parser.add_argument('--dry-run', action='store_true', help='장비 연결 없이 실행 옵션만 확인')
    cli = parser.parse_args()
    try:
        sys.exit(main(cli.vision, cli.dry_run))
    except (ImportError, OSError, RuntimeError, ValueError) as exc:
        sys.exit('보조 시험 시작 중단 · ' + str(exc))
