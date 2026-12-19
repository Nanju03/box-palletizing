"""Isolated installation tests. Keys and homes are temporary; no SSH connection."""
from contextlib import ExitStack, redirect_stdout
from io import StringIO
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from showcase import deploy, link, operator_key, panel_gateway


class DeployTests(TestCase):
    def setUp(self):
        ctx = ExitStack()
        self.addCleanup(ctx.close)
        ctx.callback(os.umask, os.umask(0o077))
        tmp = Path(ctx.enter_context(TemporaryDirectory())).resolve()
        self.home = tmp/'mio'
        self.home.mkdir()
        self.base = self.home/'.local/share/box-show'
        self.current = self.base/'current'
        self.keys = self.home/'.ssh/authorized_keys'
        self.keys.parent.mkdir()
        self.config = tmp/'inspector'
        self.identity, self.pin = self.config/'demo', self.config/'pin'
        self.panel_identity = self.config/'panel'
        ctx.enter_context(patch.dict(os.environ, clear=True, HOME=str(tmp), PATH='/usr/bin:/bin'))
        for module in (deploy, link):
            ctx.enter_context(patch.object(module, 'CONFIG', self.config))
            ctx.enter_context(patch.object(module, 'IDENTITY', self.identity))
            ctx.enter_context(patch.object(module, 'PANEL_IDENTITY', self.panel_identity))
        ctx.enter_context(patch.object(link, 'PIN', self.pin))
        # The only real subprocess used by this suite is local ssh-keygen.
        self.public = deploy.public_key()
        self.panel_public = deploy.public_key(panel=True)
        self.pin.touch()
        self.snapshot = tmp/'source'
        self.snapshot.mkdir()
        for name in link.FILES:
            (self.snapshot/name).write_bytes((link.HERE/name).read_bytes())
        self.probe = ctx.enter_context(patch.object(subprocess, 'run'))
        self.prior = b'# unrelated local key\r\nssh-ed25519 old-key old-comment\n'

    def payload(self):
        return dict(public=self.public, remove=False, revision=link.revision(self.snapshot),
                    files={name:(self.snapshot/name).read_text() for name in link.FILES})

    def apply(self, payload=None):
        data = self.payload() if payload is None else payload
        files = panel_gateway.FILES if data.get('panel') else link.FILES
        return deploy.install_payload(data, self.home, files, link.BIND)

    def panel_payload(self):
        # Exercise the real manifest and parser. No actual lab program is loaded.
        with patch('showcase.assisted.build', side_effect=[b'# manual\n', b'# vision\n']):
            files = operator_key.package()
        return dict(public=self.panel_public, panel=True, remove=False, files=files,
                    revision=operator_key.identity(files))

    def update(self):
        f = self.snapshot/'__init__.py'
        f.write_text(f.read_text()+'\n# new release\n')

    def test_key_is_reused_and_runtime_is_restricted(self):
        self.assertFalse(self.identity.stat().st_mode & 0o077)
        with patch.object(subprocess, 'check_output', return_value=self.public+'\n'):
            self.assertEqual(deploy.public_key(), self.public)
            self.assertEqual(deploy.public_key(remove=True), self.public)
        self.probe.assert_not_called()
        ident = link.revision(self.snapshot)
        self.assertEqual(self.apply(), 'SHOW_INSTALLED '+ident)
        self.assertEqual(self.current.resolve(), self.base/ident)
        self.assertEqual(link.revision(self.current/'showcase'), ident)
        self.assertFalse(self.keys.stat().st_mode & 0o077)
        self.assertEqual(self.keys.read_text(),
            f'from="{link.BIND}",restrict,command="/usr/bin/python3 -I -B -u '
            f'{self.current}/showcase/gateway.py" {self.public} box-show-mio-v1\n')
        self.probe.assert_called_once()
        args, kw = self.probe.call_args
        self.assertEqual(args[0][:3], ['/usr/bin/python3', '-I', '-B'])
        self.assertEqual(Path(args[0][-1]).name, 'gateway.py')
        self.assertTrue(kw['check'])
        self.assertEqual(kw['stdin'], subprocess.DEVNULL)
        self.assertEqual(kw['env']['SSH_ORIGINAL_COMMAND'], 'box-show-v1 probe show_0000000000000000 '+ident)

    def test_reinstall_upgrade_then_remove_only_this_key(self):
        self.keys.write_bytes(self.prior)
        self.apply()
        installed = self.keys.read_bytes()
        previous = self.current.resolve()
        self.assertTrue(installed.startswith(self.prior))
        self.apply()
        self.update()
        self.apply()
        self.assertEqual(self.keys.read_bytes(), installed)
        self.assertTrue(previous.is_dir())
        current = self.current.resolve()
        self.assertNotEqual(previous, current)
        self.assertEqual(link.revision(current/'showcase'), link.revision(self.snapshot))
        with self.keys.open('ab') as f:
            f.write(b'# appended by owner\n')
        revoke = dict(public=self.public, remove=True, files={})
        self.probe.reset_mock()
        for _ in range(2):
            self.assertEqual(self.apply(revoke), 'SHOW_KEY_REVOKED')
            self.assertEqual(self.keys.read_bytes(), self.prior+b'# appended by owner\n')
            self.assertEqual(self.current.resolve(), current)
        self.probe.assert_not_called()

    def test_panel_identity_and_revocation_are_separate(self):
        self.assertNotEqual(self.panel_public, self.public)
        self.apply()
        first = self.keys.read_bytes()
        panel = self.panel_payload()
        with self.assertRaises(ValueError):
            self.apply(dict(panel, public=self.public))
        self.assertEqual(self.keys.read_bytes(), first)
        self.apply(panel)
        panel_dir = self.home/'.local/share/box-show-panel/current'
        expected = (f'from="{link.BIND}",restrict,command="/usr/bin/python3 -I -B -u '
                    f'{panel_dir}/showcase/gateway.py" {self.panel_public} box-show-panel-v1\n')
        self.assertEqual(self.keys.read_bytes(), first+expected.encode())
        self.assertNotEqual(self.current.resolve(), panel_dir.resolve())
        self.assertIn(str(self.panel_identity), link.ssh(panel=True))
        self.assertNotIn(str(self.panel_identity), link.ssh())
        self.assertEqual(self.probe.call_args.kwargs['env']['SSH_ORIGINAL_COMMAND'],
                         'box-panel-v1 probe '+panel['revision'])
        self.apply(dict(panel, remove=True, files={}))
        self.assertEqual(self.keys.read_bytes(), first)

    def test_panel_gateway_accepts_only_installed_version_and_named_modes(self):
        panel = self.panel_payload()
        self.apply(panel)
        folder = self.home/'.local/share/box-show-panel/current/showcase'
        version = panel['revision']
        trial = 'lab_20261219_095800_1234abcd'
        self.assertEqual(panel_gateway.validate('box-panel-v1 probe '+version,folder),
                         (None,version))
        for mode in ('manual','vision'):
            command = f'box-panel-v1 {mode} {trial} {version}'
            self.assertEqual(panel_gateway.validate(command,folder), (folder/(mode+'.py'),trial))
        for raw in (f'box-panel-v1 vision old {version}',f'box-panel-v1 vision {trial} old',
                    f'box-panel-v1 other {trial} {version}',link.request('lan','show_'+'0'*16)):
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                panel_gateway.validate(raw,folder)
        (folder/'vision.py').write_text('# changed\n')
        with self.assertRaises(ValueError):
            panel_gateway.validate('box-panel-v1 probe '+version, folder)

    def test_panel_transport_uses_second_key_and_checks_trial_ack(self):
        panel = self.panel_payload()
        trial = 'lab_20261219_095800_1234abcd'
        self.probe.return_value.stdout = ('MIO_QUICK_READY '+trial+'\n').encode()
        with patch.object(operator_key,'package', return_value=panel['files']), redirect_stdout(StringIO()):
            source = panel['files']['vision.py'].encode()
            operator_key.start_panel(trial, True, source)
            args = self.probe.call_args.args[0]
            self.assertEqual(args[args.index('-i')+1],str(self.panel_identity))
            self.assertIn('PasswordAuthentication=no', args)
            self.assertEqual(args[-1], f"box-panel-v1 vision {trial} {panel['revision']}")
            self.assertEqual(self.probe.call_args.kwargs['stdin'],subprocess.DEVNULL)
            self.probe.return_value.stdout = b'MIO_QUICK_READY old\n'
            with self.assertRaises(RuntimeError):
                operator_key.start_panel(trial, True, source)
            self.probe.reset_mock()
            with self.assertRaises(ValueError):
                operator_key.start_panel(trial, False, source)
            self.probe.assert_not_called()

    def test_key_append_preserves_unterminated_owner_entry(self):
        existing = self.prior.rstrip()
        self.keys.write_bytes(existing)
        self.apply()
        self.assertTrue(self.keys.read_bytes().startswith(existing+b'\nfrom='))
        self.assertEqual(self.keys.read_bytes().count(self.public.encode()),1)

    def test_malformed_public_key_or_manifest_does_not_activate(self):
        data = self.payload()
        self.keys.write_bytes(self.prior)
        for delta in (dict(public=self.public+'\n'), dict(public='ssh-ed25519 '+'A'*68),
                      dict(public='invalid'), dict(revision='old'), dict(files={}),
                      dict(files=dict(data['files'],extra='unexpected'))):
            with self.subTest(fields=list(delta)), self.assertRaises(ValueError):
                self.apply(dict(data, **delta))
        self.probe.assert_not_called()
        self.assertEqual(self.keys.read_bytes(), self.prior)
        self.assertFalse(self.current.is_symlink())
        self.assertFalse(list(self.base.glob('staging-*')))

    def test_same_key_with_other_options_is_never_replaced_or_revoked(self):
        existing = self.prior+self.public.encode()+b' owner\n'
        self.keys.write_bytes(existing)
        for remove in (False, True):
            with self.assertRaises(ValueError):
                self.apply(dict(self.payload(), remove=remove))
            self.assertEqual(self.keys.read_bytes(), existing)
        self.probe.assert_not_called()

    def test_reject_key_file_symlink_and_insecure_permissions(self):
        original = self.home/'other'
        original.write_bytes(self.prior)
        self.keys.symlink_to(original)
        with self.assertRaises(ValueError):
            self.apply()
        self.assertEqual(original.read_bytes(), self.prior)
        self.keys.unlink()
        self.keys.write_bytes(self.prior)
        self.keys.chmod(0o666)
        with self.assertRaises(ValueError):
            self.apply()
        self.assertEqual(self.keys.read_bytes(), self.prior)
        self.probe.assert_not_called()

    def test_failed_preflight_preserves_previous_installation(self):
        self.apply()
        previous, keys = self.current.resolve(), self.keys.read_bytes()
        self.update()
        self.probe.side_effect = subprocess.CalledProcessError(1,'preflight')
        with self.assertRaises(subprocess.CalledProcessError):
            self.apply()
        self.assertEqual(self.current.resolve(), previous)
        self.assertEqual(self.keys.read_bytes(), keys)
        self.assertFalse(list(self.base.glob('staging-*')))

    def test_changed_existing_release_is_not_overwritten(self):
        self.apply()
        gateway = self.current/'showcase/gateway.py'
        gateway.write_text('# modified by owner\n')
        with self.assertRaises(ValueError):
            self.apply()
        self.assertEqual(gateway.read_text(), '# modified by owner\n')

    def test_recheck_keys_before_switching_releases(self):
        self.apply()
        old = self.current.resolve()
        installed = self.keys.read_bytes()
        self.update()
        owner_edit = self.prior+b'# concurrent owner edit\n'
        self.probe.side_effect = lambda *a, **kw: self.keys.write_bytes(owner_edit)
        for prior in (self.prior, installed):
            self.keys.write_bytes(prior)
            with self.assertRaises(ValueError):
                self.apply()
            self.assertEqual(self.keys.read_bytes(), owner_edit)
            self.assertEqual(self.current.resolve(), old)

    def test_runtime_probe_is_bound_to_identity_host_and_trial(self):
        tag = 'show_1234567890abcdef'
        valid = dict(trial=tag,version=link.revision(),count=22,z_offset_mm=2.,c4_width_mm=66.558)
        with patch.object(deploy.secrets,'token_hex',return_value=tag[5:]), \
                patch.object(subprocess,'check_output',return_value=link.line(valid)) as command, \
                redirect_stdout(StringIO()):
            deploy.verify()
            args = command.call_args.args[0]
            self.assertEqual(args[-2:], [link.HOST,link.request('probe',tag)])
            self.assertEqual(args[args.index('-i')+1], str(self.identity))
            self.assertIn('UserKnownHostsFile='+str(self.pin), args)
            self.assertIn('StrictHostKeyChecking=yes', args)
            self.assertIn('PasswordAuthentication=no', args)
            for delta in (dict(count=21),dict(trial='stale'),dict(version='stale'),
                          dict(z_offset_mm=1.),dict(c4_width_mm=67.558)):
                command.return_value = link.line(dict(valid,**delta))
                with self.assertRaises(ValueError):
                    deploy.verify()
        self.probe.assert_not_called()
