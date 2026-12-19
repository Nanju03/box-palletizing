"""Local fixtures only. No SSH, key generation, camera or service launch."""
import ast
from contextlib import redirect_stdout
from io import StringIO
import json
import os
from pathlib import Path
import shlex
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from showcase import vision_key as vk


TRIAL = 'lab_20261219_101010_1234abcf'


class GatewayTests(unittest.TestCase):
    def test_target_and_origin(self):
        with patch.object(Path, 'home', return_value=Path('/home/ksn')), \
             patch.object(vk.pwd, 'getpwuid', return_value=SimpleNamespace(pw_name='ksn')), \
             patch.object(os, 'uname', return_value=SimpleNamespace(nodename='ksn-ThinkPad')), \
             patch.dict(os.environ, SSH_CONNECTION='192.168.10.12 8500 192.168.10.11 22'):
            vk._check_host()
            for wrong in ('', '192.168.10.13 8500 192.168.10.11 22',
                          '192.168.10.12 8500 192.168.10.13 22', '192.168.10.12 0 192.168.10.11 22'):
                os.environ['SSH_CONNECTION'] = wrong
                with self.assertRaises(ValueError):
                    vk._check_host()

    @unittest.skipUnless((vk.link.HERE.parent/'pc_link/nero_desktop.py').is_file(), 'NERO app required')
    def test_fixed_gateway(self):
        files = vk._package()
        script = files['gateway.py']
        code = ast.parse(script)
        self.assertEqual(set(files), {'gateway.py'})
        self.assertFalse(any(isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
                             and n.func.id in {'exec','eval','input'} for n in ast.walk(code)))
        self.assertNotIn('panda-stacking', script)
        version = vk.link.manifest_id(vk._FILES, files)
        with TemporaryDirectory() as tmp:
            gateway = Path(tmp)/'gateway.py'
            gateway.write_text(script)
            start = f'box-vision-v1 start {TRIAL} {version}'
            self.assertEqual(vk._parse(start, gateway), (TRIAL, version))
            self.assertEqual(vk._parse('box-vision-v1 probe '+version, gateway), (None, version))
            for wrong in (start+'\n', start+' --extra', start.replace('start','stop'),
                          start.replace(TRIAL, 'unknown'), 'anything'):
                with self.assertRaises(ValueError):
                    vk._parse(wrong, gateway)
            gateway.write_text(script+'\n')
            with self.assertRaises(ValueError):
                vk._parse(start, gateway)

    def test_probe_checks_file_contents_only(self):
        with TemporaryDirectory() as tmp, patch.object(Path, 'home', return_value=Path(tmp)), \
             patch.object(vk.subprocess, 'Popen', side_effect=AssertionError):
            app = Path(tmp)/'development/projects/cobot_design/box_palletizing/pc_link/nero_feed.py'
            app.parent.mkdir(parents=True)
            app.write_bytes(b'test')
            hashes = {app.name: vk.sha256(b'test').hexdigest()}
            vk._probe(hashes)
            app.write_bytes(b'changed')
            with self.assertRaises(ValueError):
                vk._probe(hashes)


class ClientTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        key = self.root/'vision'
        key.touch(mode=0o600)
        self.files = {'gateway.py': '# example'}
        self.ident = vk.link.manifest_id(vk._FILES, self.files)
        for obj in (patch.object(vk.link, 'CONFIG', self.root),
                    patch.object(vk.link, 'VISION_IDENTITY', key),
                    patch.object(vk, '_package', return_value=self.files),
                    patch.object(vk.link, 'ssh', return_value=['dummy']), redirect_stdout(StringIO())):
            obj.__enter__()
            self.addCleanup(obj.__exit__, None, None, None)

    def test_install_then_revoke(self):
        self.assertFalse(vk.installed())
        with patch.object(vk.deploy, 'public_key', return_value='fixture'), \
             patch.object(vk.subprocess, 'run') as run, \
             patch.object(vk.subprocess, 'check_output',
                          return_value=('NERO_VISION_VERIFIED '+self.ident+'\n').encode()) as verify:
            vk.install()
            self.assertTrue(vk.installed())
            args, kwargs = run.call_args
            ast.parse(shlex.split(args[0][-1])[-1])
            self.assertTrue(json.loads(kwargs['input'])['vision'])
            self.assertEqual(verify.call_args.args[0][-1], 'box-vision-v1 probe '+self.ident)
            vk.install(remove=True)
            verify.assert_called_once()
            self.assertFalse(vk.installed())

    def test_stale_or_invalid_request_never_starts(self):
        with patch.object(vk.subprocess, 'Popen') as process:
            with self.assertRaises(ValueError), vk.session(TRIAL+' extra'):
                self.fail()
            vk._marker().write_text('different')
            with self.assertRaises(RuntimeError), vk.session(TRIAL):
                self.fail()
            process.assert_not_called()

    def test_session_only_holds_pipe(self):
        vk._marker().write_text(self.ident)
        read, write = os.pipe()
        with os.fdopen(read, 'rb') as stream, patch.object(vk.subprocess, 'Popen') as process:
            os.write(write, ('NERO_DESKTOP_READY '+TRIAL+'\n').encode())
            os.close(write)
            proc = Mock(stdout=stream)
            proc.wait.return_value = 0
            process.return_value.__enter__.return_value = proc
            with vk.session(TRIAL):
                self.assertEqual(process.call_args.args[0][-1], f'box-vision-v1 start {TRIAL} {self.ident}')
                proc.stdin.close.assert_not_called()
            proc.stdin.write.assert_not_called()
            proc.stdin.close.assert_called_once()
