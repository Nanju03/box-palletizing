"""Inspection launcher checks without SSH, Qt windows, journals or devices."""
from contextlib import ExitStack, redirect_stderr, redirect_stdout
from importlib.util import find_spec
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase, skipUnless
from unittest.mock import Mock, patch

from showcase import assisted, deploy, launch, link, operator_key
from showcase.test_flow import sample


class LauncherTests(TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(redirect_stderr(StringIO()))
        stack.enter_context(redirect_stdout(StringIO()))
        self.lock = stack.enter_context(patch.object(link, 'instance_lock'))
        self.spawn = stack.enter_context(patch('subprocess.Popen', side_effect=AssertionError))
        self.install = stack.enter_context(patch.object(deploy, 'install'))

    def test_invalid_combinations_exit_before_setup(self):
        for flags in ('--assisted --field', '--assisted --lan', '--assisted --wait',
                      '--assisted --speed 2', '--assisted --install-assisted',
                      '--manual-feed', '--field --dry-run', '--local --manual-feed'):
            with self.subTest(flags=flags), self.assertRaises(SystemExit) as error:
                launch.main(flags.split())
            self.assertEqual(error.exception.code, 2)
        self.lock.assert_not_called()

    @skipUnless((assisted.LAB/'quick_launch.py').is_file(), 'Optional lab launcher required')
    def test_assisted_dry_run(self):
        for options in ([], ['--manual-feed']):
            with redirect_stdout(StringIO()) as output:
                launch.main(['--assisted', '--dry-run'] + options)
            for role in ('inspection', 'mio'):
                command, = [s for s in output.getvalue().splitlines() if f' {role} --mode series' in s]
                self.assertIn('--count 22 --field --quick --bottom', command)
                self.assertEqual('--nero' in command, not options)
        self.lock.assert_not_called()
        self.spawn.assert_not_called()

    def test_only_first_interactive_install_is_automatic(self):
        with TemporaryDirectory() as tmp, patch.object(deploy, 'CONFIG', Path(tmp)), \
                patch.object(deploy, 'PANEL_IDENTITY', Path(tmp)/'panel'), \
                patch('sys.stdin.isatty', return_value=True) as tty:
            with self.assertRaisesRegex(ValueError, '--install'):
                launch.ensure_ready(False, True)
            tty.return_value = False
            with self.assertRaisesRegex(ValueError, '--install-assisted'):
                launch.ensure_ready(True, False)
            tty.return_value = True
            launch.ensure_ready(True, False)
            deploy.marker(True).write_text('revoked\n')
            with self.assertRaisesRegex(ValueError, '--install-assisted'):
                launch.ensure_ready(True, False)
        self.install.assert_called_once_with(assisted=True)

    def test_installed_panel_is_verified_only_for_assisted(self):
        with patch.object(deploy, 'installed', return_value=True), \
                patch.object(operator_key, 'package'), patch.object(operator_key, 'identity', return_value='v'), \
                patch.object(operator_key, 'verify') as verify:
            launch.ensure_ready(False, False)
            verify.assert_not_called()
            launch.ensure_ready(True, False)
            verify.assert_called_once_with('v')
            self.install.assert_not_called()

    def test_setup_installs_both_peers_then_rehearses_without_activating_workcell(self):
        from showcase import vision_key
        main = launch.main
        with patch.object(deploy, 'installed', return_value=False), \
                patch.object(vision_key, 'installed', return_value=False), \
                patch.object(vision_key, 'install') as camera, \
                patch.object(launch, 'main', return_value=0) as smoke:
            self.assertEqual(main(['--setup']), 0)
        self.install.assert_called_once_with(assisted=True)
        camera.assert_called_once_with()
        smoke.assert_called_once_with(['--smoke'])
        self.spawn.assert_not_called()

    def test_test_mode_opens_supervised_panels_only(self):
        with patch.dict('os.environ', DISPLAY=':0'), patch.object(launch,'ensure_ready') as prepare, \
                patch.object(assisted,'main') as panel:
            launch.main(['--test','--manual-feed'])
            prepare.assert_called_once_with(True,False)
            panel.assert_called_once_with(False)
        self.spawn.assert_not_called()


@skipUnless(find_spec('PyQt5'), 'PyQt5 required to import Session')
class SupervisorTests(TestCase):
    def setUp(self):
        from showcase import app
        stack = ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(redirect_stderr(StringIO()))
        for name in ('Dashboard', 'QTimer', 'ssh', 'QProcess'):
            stack.enter_context(patch.object(app, name))
        self.start = stack.enter_context(patch.object(assisted, 'Attended'))
        self.monitor = stack.enter_context(patch('showcase.field.FieldMonitor')).return_value
        self.session = app.Session('field', 'show_0123456789abcdef', assisted=True, vision=True)
        self.session.conn = Mock()
        self.ready = dict(settings=dict(z_offset_mm=2., c4_width_mm=66.558), plan=None)

    def test_valid_ready_starts_once(self):
        self.session.tick()
        self.start.assert_not_called()
        self.session.on_packet('ready', self.ready)
        self.assertTrue(self.session.connected)
        with self.assertRaises(ValueError):
            self.session.on_packet('ready', self.ready)
        self.start.return_value.trial = self.monitor.trial = 'lab_20261219_000000_00000001'
        self.monitor.poll.return_value = dict(phase='RUN')
        self.session.tick()
        self.session.conn.send.assert_called_once_with('observation', dict(phase='RUN'))
        self.start.assert_called_once_with(True)

    def test_invalid_ready_and_rehearsal_never_start(self):
        from showcase.app import Session
        rehearsal = dict(self.ready, plan=sample())
        for packet in (rehearsal, dict(self.ready, settings={})):
            with self.assertRaises(ValueError):
                self.session.on_packet('ready', packet)
        for mode in ('local', 'lan'):
            Session(mode, self.session.trial).prepare(rehearsal)
            with self.assertRaises(ValueError):
                Session(mode, self.session.trial, assisted=True)
        self.start.assert_not_called()

    def test_wait_for_operator_then_match_trial_before_sending(self):
        self.session.on_packet('ready', self.ready)
        operator = self.start.return_value
        operator.ready.side_effect = [False, True]
        operator.trial = 'lab_20261219_000000_00000001'
        self.monitor.trial = 'lab_20261219_000000_00000002'
        self.session.tick()
        self.monitor.poll.assert_not_called()
        self.session.next_due = 0
        self.session.tick()
        self.assertEqual(self.session.state['phase'], 'HOLD')
        self.assertEqual(self.session.conn.send.call_args.args[0], 'fault')
        self.assertEqual(self.session.conn.send.call_count, 1)
        self.assertIsNone(self.session.pending)
