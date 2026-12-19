"""Dry runs with no SSH, USB, cameras, desktop, controllers or live journals."""
import ast
from contextlib import redirect_stdout
from io import StringIO
import sys
from tempfile import TemporaryFile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from showcase import assisted


TRIAL = 'lab_20261219_101010_f00df00d'


class ArgsTests(unittest.TestCase):
    def test_single_literal(self):
        self.assertEqual(assisted._trial(['launcher', TRIAL]), TRIAL)
        for argv in ([], ['launcher'], ['launcher', TRIAL, '--nero'],
                     ['launcher', TRIAL + '\n'], ['launcher', TRIAL + ';test'],
                     ['launcher', TRIAL.upper()], ['launcher', TRIAL[:-1]],
                     ['launcher', 'lab_２０２６１２１９_101010_f00df00d']):
            with self.subTest(argv=argv), self.assertRaises(ValueError):
                assisted._trial(argv)


@unittest.skipUnless((assisted.LAB/'quick_launch.py').is_file(), 'Optional lab installation required')
class AssistedTests(unittest.TestCase):
    def test_fixed_install_program(self):
        for vision in (False, True):
            script = assisted.build(vision)
            self.assertEqual(script, assisted.build(vision))
            tree = ast.parse(script)
            calls = {node.func.id for node in ast.walk(tree)
                     if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)}
            self.assertFalse(calls.intersection({'exec', 'eval', 'input', 'close_panel', 'retire_ledger'}))
            self.assertIn('remote_start', calls)
            self.assertFalse(any(isinstance(n, ast.Attribute) and n.attr == 'stdin' for n in ast.walk(tree)))
            block, = [s for s in tree.body if isinstance(s, ast.Try)]
            self.assertEqual(ast.unparse(block.body[1].value), '_trial(sys.argv)')
            args = ast.literal_eval(block.body[0].value)
            self.assertEqual(args, ['/bin/bash', 'pc_link/run_camera_cycle.sh', 'mio', '--mode',
                              'series', '--trial', 'lab_20000101_000000_00000000', '--count',
                              '22', '--field', '--quick', '--bottom'] + (['--nero'] if vision else []))

    def test_dry_run_no_process(self):
        for vision in (False, True):
            out = StringIO()
            with redirect_stdout(out), patch('subprocess.Popen') as launch:
                assisted.main(vision, dry_run=True)
            launch.assert_not_called()
            for role in ('inspection', 'mio'):
                line, = [s for s in out.getvalue().splitlines() if f' {role} --mode series' in s]
                self.assertIn('--count 22 --field --quick --bottom', line)
                self.assertEqual('--nero' in line, vision)

    def exercise(self, vision, request, error=False):
        with assisted._legacy() as lab:
            import lab_session
            old = lab_session.peer
            start = Mock(side_effect=RuntimeError('panel failure') if error else None)

            def supervisor(options):
                self.assertEqual(options, ['--nero'] if vision else ['--camera','--count','22'])
                args = assisted._command(lab, vision, TRIAL)
                # Test a local socket handshake using a disposable process in
                # place of the inspection panel. Cancellation sends no request.
                code = 'pass'
                if request:
                    code = ('import socket,os\n'
                            's=socket.socket(fileno=int(os.environ["BOX_LAB_START_FD"]))\n'
                            f's.sendall({TRIAL.encode()!r})\n'
                            f'assert s.recv(8)=={b"" if error else b"READY"!r}\n')
                with TemporaryFile() as lock:
                    lab_session.supervise_trial([sys.executable, '-I', '-B', '-c', code],
                                                args, TRIAL, 'series', lock)

            key = SimpleNamespace(start_panel=start)
            with patch.dict(sys.modules, {'showcase.operator_key': key}), \
                 patch('showcase.vision_key.installed', return_value=False), \
                 patch.object(lab, 'main', side_effect=supervisor), \
                 patch.object(lab_session.nero_desktop, 'session') as nero, \
                 patch.object(lab_session.exit_history, 'connection') as cleanup, \
                 redirect_stdout(StringIO()):
                if error:
                    with self.assertRaisesRegex(RuntimeError, 'panel failure'):
                        assisted.main(vision)
                else:
                    assisted.main(vision)
                cleanup.assert_not_called()
                self.assertEqual(nero.called, vision and request)
            self.assertIs(lab_session.peer, old)
            if request:
                start.assert_called_once_with(TRIAL, vision, assisted.build(vision))
            else:
                start.assert_not_called()

    def test_cancel_before_remote_start(self):
        self.exercise(True, False)

    def test_ready_handshake(self):
        self.exercise(True, True)
        self.exercise(False, True)

    def test_failure_no_fallback(self):
        self.exercise(True, True, error=True)

    def test_changed_lab_template_refused(self):
        with assisted._legacy() as lab, patch.object(lab, 'remote_program', return_value=''):
            with self.assertRaises(RuntimeError):
                assisted.build(False)
