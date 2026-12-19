"""Run the independent demonstration from the inspection machine."""
import argparse
import os
from pathlib import Path
import secrets
import subprocess
import sys

if __name__ == '__main__':
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))

from showcase import link


def main(argv=None):
    parser=argparse.ArgumentParser(description='검사대·MIO 자동 시연 / 현장 보조 운전',
                                   allow_abbrev=False)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--local',action='store_true',help='검사대 PC 한 대에서 모의 시연')
    mode.add_argument('--lan',action='store_true',help='두 PC에서 22개 자동 모의 시연 (기본)')
    mode.add_argument('--field',action='store_true',help='새 실물 검사 기록 실시간 관찰 · 구동 명령 없음')
    mode.add_argument('--assisted',action='store_true',help='실물 운전 창 함께 열기 · NERO ②·④ 인식 · 현장 승인')
    mode.add_argument('--test',action='store_true',help='시연판 없이 같은 전용 키로 22개 실물 시험 창 열기')
    mode.add_argument('--setup',action='store_true',help='MIO와 NERO 인식 창 키 최초 설치 및 모의 통신 점검')
    mode.add_argument('--install-assisted',action='store_true',help='두 시연 화면과 22개 현장 운전 창 전용 키 설치 · 구동 없음')
    mode.add_argument('--install-vision',action='store_true',help='선택 사항 · NERO 인식 창 전용 키 설치 · 카메라 시작 없음')
    mode.add_argument('--remove-vision-key',action='store_true',help='NERO 인식 창 전용 키 권한 해제')
    mode.add_argument('--install',action='store_true',help='MIO 시연 화면과 전용 키 설치·갱신 후 통신 검사')
    mode.add_argument('--remove-key',action='store_true',help='MIO에서 이 시연 키의 권한만 해제')
    mode.add_argument('--check',action='store_true',help='PC 한 대에서 22개 모의 시연 자동 점검')
    mode.add_argument('--probe',action='store_true',help='화면 없이 MIO 연결·계획 점검')
    mode.add_argument('--smoke',action='store_true',help='두 PC 화면을 가상 디스플레이에서 자동 점검')
    parser.add_argument('--wait',action='store_true',help='모의 시연 준비 후 전체 시작 버튼 대기')
    parser.add_argument('--manual-feed',action='store_true',help='--assisted에서 NERO 인식 없이 MIO에서 규격 입력')
    parser.add_argument('--dry-run',action='store_true',help='--assisted 시작 옵션 점검 · 통신 및 구동 없음')
    parser.add_argument('--speed',type=float,default=1.,help='모의 진행 속도 배율 (0.25~5)')
    args=parser.parse_args(argv)
    if not .25<=args.speed<=5 or ((args.wait or args.speed!=1) and
            any((args.field,args.assisted,args.test,args.setup,args.install,args.install_assisted,args.remove_key,
                 args.install_vision,args.remove_vision_key,
                 args.check,args.probe,args.smoke))):
        parser.error('모의 시연에서만 대기 또는 속도 옵션을 지정할 수 있습니다.')
    if (args.manual_feed or args.dry_run) and not (args.assisted or args.test):
        parser.error('--manual-feed와 --dry-run은 --assisted 또는 --test에서만 사용할 수 있습니다.')
    vision=(args.assisted or args.test) and not args.manual_feed
    if args.dry_run:
        from showcase import assisted
        return assisted.main(vision,dry_run=True)
    if args.setup:
        from showcase import deploy, vision_key
        with link.instance_lock('inspection'):
            if deploy.installed() and deploy.installed(True):
                ensure_ready(True, True)
            else:
                deploy.install(assisted=True)
            if not vision_key.installed():
                vision_key.install()
        return main(['--smoke'])
    if args.install_vision or args.remove_vision_key:
        from showcase import vision_key
        with link.instance_lock('inspection'):
            vision_key.install(remove=args.remove_vision_key)
        return 0
    if args.remove_key or args.install or args.install_assisted or args.probe:
        from showcase import deploy
        if args.probe:
            deploy.verify()
        else:
            with link.instance_lock('inspection'):
                deploy.install(remove=args.remove_key, assisted=args.install_assisted)
        return 0
    local=args.local or args.check
    headless=args.check or args.smoke
    if headless:
        os.environ['QT_QPA_PLATFORM']='offscreen'
    elif not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        raise ValueError('검사대의 그래픽 화면에서 실행하세요. 터미널 검증은 --check를 사용하세요.')
    trial='show_'+secrets.token_hex(8)
    name='local' if local else 'field' if args.field or args.assisted else 'lan'
    with link.instance_lock('inspection'):
        if not local:
            ensure_ready(args.assisted or args.test, headless)
        if args.test:
            from showcase import assisted
            return assisted.main(vision)
        if args.assisted:
            print('현장 보조 시연',trial,'·', 'NERO ②·④ 인식' if vision else '수동 규격 입력',
                  '· 실제 동작은 운전 창에서 승인 · 터미널을 유지하세요.')
        else:
            print('시연',trial,'·',{'field':'실물 기록 관찰','local':'한 PC 모의','lan':'두 PC 모의'}[name],
                  '· 실제 장비 제어 없음')
        from showcase.app import run
        return run(name,trial,manual=args.wait,smoke=headless,speed=args.speed,
                   assisted=args.assisted,vision=vision)


def ensure_ready(assisted, headless):
    from showcase import deploy
    missing=[panel for panel in ([False,True] if assisted else [False])
             if not deploy.installed(panel)]
    if missing:
        flag='--install-assisted' if assisted else '--install'
        if headless or not sys.stdin.isatty() or any(deploy.marker(p).exists() for p in missing):
            raise ValueError('검사대 터미널에서 ~/box-palletizing/run_show.sh '+flag+' 을 실행하세요.')
        print('최초 설치 · MIO 시연 화면과 제한된 전용 키를 설치합니다.')
        if assisted:
            print('22개 실물 운전 창을 여는 전용 키도 별도로 설치합니다.')
        deploy.install(assisted=assisted)
    elif assisted:
        from showcase import operator_key
        operator_key.verify(operator_key.identity(operator_key.package()))


if __name__=='__main__':
    try:
        sys.exit(main())
    except (subprocess.CalledProcessError,subprocess.TimeoutExpired):
        sys.exit('연결 또는 설치 실패 · 해당 PC의 로그인과 호스트 키, 네트워크를 확인하세요.')
    except (ImportError,OSError,ValueError,RuntimeError) as exc:
        sys.exit('시연 준비 중단 · '+str(exc))
