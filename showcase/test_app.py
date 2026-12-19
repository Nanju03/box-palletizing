"""Two in-process screens, a virtual clock and byte queues. No SSH or devices."""
from contextlib import ExitStack, redirect_stderr, redirect_stdout
from io import StringIO
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5.QtWidgets import QApplication

from showcase import app, link
from showcase.test_flow import sample


TRIAL = 'show_0123456789abcdef'
CFG = {'z_offset_mm': 2., 'c4_width_mm': 66.558}


def ready():
    return {'settings': CFG.copy(), 'plan': sample()}


class ProtocolTests(TestCase):
    def test_split_utf8_frames_and_concatenated_records(self):
        q = []
        tx = link.Pipe('lan', TRIAL, q.append)
        rx = link.Pipe('lan', TRIAL, self.fail)
        tx.send('frame', '한글 확인')
        tx.send('pulse')
        tx.send('stop')
        items = []
        for byte in q[0]:
            items.extend(rx.feed(bytes([byte])))
        items.extend(rx.feed(q[1]+q[2]))
        self.assertEqual(items, [('frame', '한글 확인'), ('pulse', None), ('stop', None)])
        self.assertEqual((rx.rx, rx.tx, tx.rx, tx.tx), (3,0,0,3))

    def test_replayed_wrong_trial_wrong_mode_or_out_of_order(self):
        packet = dict(trial=TRIAL, mode='lan', seq=0, kind='pulse', data=None)
        for delta in (dict(trial='old'), dict(mode='field'), dict(seq=1), dict(seq=False),
                      dict(kind=[]), dict(unknown='ignored')):
            rx = link.Pipe('lan', TRIAL, self.fail)
            with self.subTest(delta=delta), self.assertRaises(ValueError):
                list(rx.feed(link.line(dict(packet, **delta))))
            self.assertEqual(rx.rx, 0)
        rx = link.Pipe('lan', TRIAL, self.fail)
        list(rx.feed(link.line(packet)))
        with self.assertRaises(ValueError):
            list(rx.feed(link.line(packet)))

    def test_invalid_records_and_size_limit(self):
        for malformed in (b'[]', b'{"x":0,"x":1}', b'{"n":NaN}', b'{"n":1e309}', b'\xff'):
            with self.subTest(malformed=malformed), self.assertRaises(ValueError):
                link.decode(malformed)
        rx = link.Pipe('lan', TRIAL, self.fail)
        with self.assertRaises(ValueError):
            list(rx.feed(b' ' * link.LIMIT))
        with self.assertRaises(ValueError):
            link.line({'x': 'x' * link.LIMIT})

    def test_request_scope_and_version(self):
        with patch.object(link, 'revision', return_value='12ab'):
            for mode in ('lan', 'field', 'probe', 'smoke'):
                self.assertEqual(link.parse_request(link.request(mode,TRIAL)), (mode,TRIAL))
            for raw in ('', 'box-show-v1 lan trial 12ab', f'box-show-v1 lan {TRIAL} old',
                        f'box-show-v1 local {TRIAL} 12ab', f'box-show-v1 lan {TRIAL} 12ab extra'):
                with self.subTest(raw=raw), self.assertRaises(ValueError):
                    link.parse_request(raw)

    def test_exclusive_instance_and_cleanup(self):
        with TemporaryDirectory() as tmp, patch.object(Path, 'home', return_value=Path(tmp)):
            with link.instance_lock('inspection'):
                with self.assertRaises(ValueError):
                    link.instance_lock('inspection')
            with link.instance_lock('inspection'):
                pass

    def test_runtime_uses_only_the_pinned_noninteractive_identity(self):
        with TemporaryDirectory() as tmp:
            pin, key = Path(tmp)/'pin', Path(tmp)/'identity'
            with patch.object(link, 'PIN', pin), patch.object(link, 'IDENTITY', key):
                key.touch(mode=0o600)
                with self.assertRaises(ValueError):
                    link.ssh()
                pin.touch()
                command = link.ssh()
                self.assertEqual(command[-1], link.HOST)
                self.assertEqual(command[command.index('-i')+1], str(key))
                for option in ('BatchMode=yes', 'IdentitiesOnly=yes', 'PasswordAuthentication=no',
                               'StrictHostKeyChecking=yes', 'UserKnownHostsFile='+str(pin),
                               'ForwardAgent=no', 'ClearAllForwardings=yes'):
                    self.assertIn(option, command)
                key.chmod(0o644)
                with self.assertRaises(ValueError):
                    link.ssh()


class SessionTests(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.ui = QApplication.instance() or QApplication([])

    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.clock = stack.enter_context(patch.object(app, 'monotonic', return_value=100.))
        self.after = stack.enter_context(patch.object(app.QTimer, 'singleShot'))
        self.ssh = stack.enter_context(patch.object(app, 'ssh', side_effect=AssertionError('No SSH')))
        stack.enter_context(redirect_stderr(StringIO()))
        self.out = stack.enter_context(redirect_stdout(StringIO()))

    def make(self, mode='lan', mirror=False, manual=True):
        session = app.Session(mode, TRIAL, mirror=mirror, manual=manual)
        self.addCleanup(session.viewer.close)
        self.addCleanup(session.close)
        return session

    def peers(self, manual=True):
        host = self.make(manual=manual)
        remote = self.make(mirror=True)
        self.to_remote, self.to_host = [], []
        host.conn = link.Pipe('lan', TRIAL, self.to_remote.append)
        remote.conn = link.Pipe('lan', TRIAL, self.to_host.append)
        packet = ready()
        remote.prepare(packet)
        remote.send('ready', packet)
        host.consume(self.to_host.pop())
        self.assertTrue(host.connected and remote.connected)
        return host, remote

    def test_auto_launch_22_without_intermediate_operator_input(self):
        host, remote = self.peers(manual=False)
        start_callbacks = [c.args[1] for c in self.after.call_args_list if c.args[1] == host.start]
        self.assertEqual(start_callbacks, [host.start])
        start_callbacks[0]()
        for i in range(len(host.frames)):
            self.clock.return_value += 1.
            host.tick()
            self.assertEqual(host.pos, i)
            self.assertIsNotNone(host.pending)
            remote.consume(self.to_remote.pop())
            self.assertFalse(remote.failed)
            self.assertEqual(remote.pos, i+1)
            host.consume(self.to_host.pop())
            self.assertEqual(host.pos, i+1)
            self.assertEqual(host.state['phase'], remote.state['phase'])
        for view in (host, remote):
            self.assertEqual(view.state['phase'], 'DONE')
            self.assertEqual(view.state['placements'], sample())
        self.assertIn('SHOW_OK', self.out.getvalue())
        self.ssh.assert_not_called()

    def test_manual_wait_then_first_frame_only_after_ack(self):
        host, remote = self.peers()
        host.tick()
        self.assertFalse(self.to_remote)
        remote.start()
        self.assertFalse(remote.started)
        host.start()
        host.tick()
        host.tick()
        self.assertEqual(len(self.to_remote), 1)
        self.assertEqual(host.state['phase'], 'WAIT')
        remote.consume(self.to_remote.pop())
        self.assertEqual(remote.state['phase'], 'RUN')
        host.consume(self.to_host.pop())
        self.assertEqual(host.state['phase'], 'RUN')
        self.assertEqual(host.pos, 1)

    def test_operator_stop_before_delayed_receipt_is_terminal(self):
        host, remote = self.peers()
        host.start()
        host.tick()
        remote.consume(self.to_remote.pop())
        host.stop()
        remote.consume(self.to_remote.pop())
        host.consume(self.to_host.pop())
        for view in (host, remote):
            self.assertEqual(view.state['phase'], 'STOPPED')
            self.assertIsNone(view.pending)
            view.start()
            view.tick()
            self.assertEqual(view.state['phase'], 'STOPPED')
        self.assertEqual(host.pos, 0)
        self.assertFalse(self.to_remote)

    def test_stop_before_last_receipt_synchronises_both_views(self):
        host, remote = self.peers()
        host.pos = remote.pos = len(host.frames)-1
        host.start()
        host.tick()
        remote.consume(self.to_remote.pop())
        self.assertEqual(remote.state['phase'], 'DONE')
        host.stop()
        remote.consume(self.to_remote.pop())
        host.consume(self.to_host.pop())
        self.assertEqual([host.state['phase'], remote.state['phase']], ['STOPPED']*2)

    def test_stop_from_panda_does_not_resume(self):
        host, remote = self.peers()
        host.start()
        host.tick()
        remote.consume(self.to_remote.pop())
        remote.stop()
        host.consume(b''.join(self.to_host))
        host.tick()
        self.assertEqual(host.state['phase'], 'STOPPED')
        self.assertEqual(host.pos, 1)
        self.assertFalse(self.to_remote)

    def test_ack_timeout_and_heartbeat_timeout(self):
        for pending in (True, False):
            with self.subTest(pending=pending):
                host, _ = self.peers()
                if pending:
                    host.start()
                    host.tick()
                    self.clock.return_value += 9.
                else:
                    self.clock.return_value += 13.
                host.tick()
                self.assertTrue(host.failed)
                self.assertEqual(host.state['phase'], 'HOLD')
                self.assertIsNone(host.pending)
                self.assertEqual(host.pos, 0)

    def test_corrupted_or_ill_typed_ack_never_commits(self):
        for index, bad_digest in ((0,True), (False,False), (0.0,False), (3,False)):
            with self.subTest(index=index, bad_digest=bad_digest):
                host, remote = self.peers()
                host.start()
                host.tick()
                remote.send('seen', [index, 'mismatch' if bad_digest else app.digest(host.pending)])
                host.consume(self.to_host.pop())
                self.assertTrue(host.failed)
                self.assertEqual(host.state['phase'], 'HOLD')
                self.assertEqual(host.pos, 0)
                host.start()
                host.tick()
                self.assertIsNone(host.pending)

    def test_wrong_frame_or_session_halts_mirror(self):
        host, remote = self.peers()
        host.send('frame', 1)
        remote.consume(self.to_remote.pop())
        self.assertTrue(remote.failed)
        host.consume(self.to_host.pop())
        self.assertTrue(host.failed)
        self.assertEqual(host.pos, 0)

    def test_setup_errors_and_early_close(self):
        local = self.make('local')
        with patch('showcase.panda.preflight', return_value=dict(CFG, z_offset_mm=1.)):
            local.open()
        self.assertEqual(local.state['phase'], 'HOLD')
        other = self.make()
        self.clock.return_value += 46.
        other.tick()
        self.assertTrue(other.failed)
        closed = self.make()
        closed.close()
        closed.open()
        self.ssh.assert_not_called()

    def test_field_mirror_rejects_fake_plan_and_display_frames(self):
        display = self.make('field', mirror=True)
        with self.assertRaises(ValueError):
            display.prepare(ready())
        display.prepare(dict(settings=CFG, plan=None))
        display.start()
        self.assertFalse(display.started)
        self.assertFalse(display.frames)
        display.conn = link.Pipe('field', TRIAL, lambda b: None)
        source = link.Pipe('field', TRIAL, display.consume)
        source.send('frame', 0)
        self.assertTrue(display.failed)
        self.assertEqual(display.state['phase'], 'HOLD')

    def test_malformed_field_data_cannot_poison_hold_display(self):
        for wrong in (dict(peers=None), dict(plates='not a list'), dict(phase='UNKNOWN')):
            with self.subTest(wrong=wrong):
                display = self.make('field', mirror=True)
                display.prepare(dict(settings=CFG, plan=None))
                display.conn = link.Pipe('field', TRIAL, lambda b: None)
                source = link.Pipe('field', TRIAL, display.consume)
                source.send('observation', dict({'phase': 'RUN'}, **wrong))
                self.assertTrue(display.failed)
                self.assertEqual(display.state['phase'], 'HOLD')
                self.assertEqual(display.pos, 0)
                self.assertIsInstance(display.state['peers'], dict)
