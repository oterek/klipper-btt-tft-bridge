#!/usr/bin/env python3
"""Offline tests for tftbridge.py against a minimal fake of the Klipper API.

Run from the repository root:  python3 -m unittest discover -s tests -v
No Klipper, printer or pyserial needed.
"""
import os
import sys
import tempfile
import time
import types
import unittest
from unittest import mock

# tftbridge imports pyserial at module level; the tests never open a port.
sys.modules.setdefault('serial', types.ModuleType('serial'))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tftbridge  # noqa: E402


# ---------------------------------------------------------------- fakes ---
class FakeReactor:
    NEVER = 9999999999.

    def __init__(self):
        self.now = 1000.

    def monotonic(self):
        return self.now

    def register_timer(self, cb):
        return cb

    def update_timer(self, timer, when):
        pass

    def register_fd(self, fd, cb):
        return object()

    def unregister_fd(self, handle):
        pass

    def register_async_callback(self, cb):
        cb(None)


class FakeGcode:
    def __init__(self):
        self.ready_gcode_handlers = {}
        self.output_handlers = []
        self.scripts = []
        self.fail = set()

    def register_command(self, cmd, func, desc=None):
        if cmd in self.ready_gcode_handlers:
            raise Exception("gcode command %s already registered" % cmd)
        self.ready_gcode_handlers[cmd] = func

    def register_output_handler(self, cb):
        self.output_handlers.append(cb)

    def respond(self, msg):
        for cb in self.output_handlers:
            cb(msg)

    def run_script(self, script):
        self.scripts.append(script)
        if script in self.fail:
            raise Exception("simulated failure")
        if script.startswith('SDCARD_PRINT_FILE'):
            # Like virtual_sdcard._load_file(): echoes, then Klipper's ok.
            self.respond('File opened:x.gcode Size:10')
            self.respond('File selected')
        self.respond('ok')


class Status:
    def __init__(self, **st):
        self.st = st

    def get_status(self, eventtime):
        return self.st


class FakeVsd(Status):
    def __init__(self, dirname):
        Status.__init__(self, file_position=0, file_size=0)
        self.sdcard_dirname = dirname


class FakePrinter:
    def __init__(self, reactor, gcode):
        self.reactor = reactor
        self.objects = {'gcode': gcode}

    def get_reactor(self):
        return self.reactor

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

    def register_event_handler(self, event, cb):
        pass


class FakeConfig:
    def __init__(self, printer, **opts):
        self.printer = printer
        self.opts = dict(tft_device='/dev/null', **opts)

    def get_printer(self):
        return self.printer

    def get(self, key, default=None):
        return self.opts.get(key, default)

    def getint(self, key, default=None, minval=None):
        return int(self.opts.get(key, default))

    def getfloat(self, key, default=None, above=None):
        return float(self.opts.get(key, default))

    def getboolean(self, key, default=None):
        return bool(self.opts.get(key, default))


class FakeSerial:
    def __init__(self):
        self.out = b''

    def write(self, data):
        self.out += data

    def flush(self):
        pass


# ---------------------------------------------------------------- tests ---
class BridgeTestCase(unittest.TestCase):
    def setUp(self, **opts):
        self.reactor = FakeReactor()
        self.gcode = FakeGcode()
        self.printer = FakePrinter(self.reactor, self.gcode)
        self.ps = Status(state='standby', filename='', info={})
        self.printer.objects.update({
            'print_stats': self.ps,
            'extruder': Status(temperature=210.04, target=210.),
            'heater_bed': Status(temperature=60.0, target=60.),
            'toolhead': Status(extruder='extruder'),
            'gcode_move': Status(gcode_position=[1., 2., 3., 4.],
                                 speed_factor=1., extrude_factor=1.),
        })
        self.tmp = tempfile.TemporaryDirectory()
        self.printer.objects['virtual_sdcard'] = FakeVsd(self.tmp.name)
        self.bridge = tftbridge.TftBridge(FakeConfig(self.printer, **opts))
        self.gcode.register_output_handler(self.bridge._relay_klipper_output)
        self.bridge.tft = FakeSerial()

    def tearDown(self):
        self.tmp.cleanup()

    def make_file(self, rel, size=10, age=0):
        path = os.path.join(self.tmp.name, rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'wb') as f:
            f.write(b'G1\n' * size)
        t = time.time() - age
        os.utime(path, (t, t))

    def send(self, *lines):
        """Feed TFT lines, run the pump, return (and clear) the TFT output."""
        self.bridge.tft.out = b''
        for line in lines:
            self.bridge._classify(line.encode())
        self.bridge._pump()
        return self.bridge.tft.out.decode()

    def tick(self, state=None, **info):
        if state is not None:
            self.ps.st['state'] = state
        if info:
            self.ps.st['info'] = info
        self.bridge.tft.out = b''
        self.reactor.now += 1.
        self.bridge._printwatch_event(self.reactor.now)
        return self.bridge.tft.out.decode()

    @staticmethod
    def oks(out):
        return [l for l in out.split('\r\n') if l == 'ok' or l.startswith('ok ')]


class TestSdBrowser(BridgeTestCase):
    def test_list_newest_first_with_subdirs_and_spaces(self):
        self.make_file('old.gcode', age=300)
        self.make_file('sub/My Part.gcode', age=100)
        self.make_file('newest.gco', age=0)
        out = self.send('M20')
        body = out.split('\r\n')
        self.assertEqual(body[0], 'Begin file list')
        names = [l.split(' ')[0] for l in body[1:-3]]
        self.assertEqual(names, ['newest.gco', 'sub/My_Part.gcode', 'old.gcode'])
        self.assertTrue(out.endswith('End file list\r\nok\r\n'))
        self.assertEqual(len(self.oks(out)), 1)

    def test_list_skips_unopenable_names(self):
        self.make_file('ok.gcode')
        self.make_file('upper.GCODE')       # Klipper matches extensions case-sensitively
        self.make_file('semi;colon.gcode')
        self.make_file('star*.gcode')
        self.make_file('.hidden/x.gcode')
        self.make_file('notes.txt')
        out = self.send('M20')
        self.assertIn('ok.gcode ', out)
        for bad in ('upper', 'semi', 'star', 'hidden', 'notes'):
            self.assertNotIn(bad, out)

    def test_list_long_names(self):
        self.make_file('sub/My Part.gcode')
        out = self.send('M20 L')
        self.assertIn('sub/My_Part.gcode 30 /sub/My Part.gcode\r\n', out)

    def test_list_stays_under_tft_buffer(self):
        for i in range(400):
            self.make_file('file_with_a_fairly_long_name_%03d.gcode' % i, size=1)
        out = self.send('M20')
        self.assertLessEqual(len(out), tftbridge._M20_MAX_BYTES)
        self.assertTrue(out.endswith('End file list\r\nok\r\n'))

    def test_select_and_start_single_ok_each(self):
        self.make_file('sub/My Part.gcode')
        self.send('M20')
        out = self.send('M23 sub/My_Part.gcode')
        self.assertEqual(out, 'File opened: sub/My_Part.gcode Size: 30\r\n'
                              'File selected\r\nok\r\n')
        self.assertEqual(self.gcode.scripts, [])   # M23 never reaches Klipper
        out = self.send('M24')
        self.assertEqual(self.gcode.scripts,
                         ['SDCARD_PRINT_FILE FILENAME="sub/My Part.gcode"'])
        # Klipper's own "File opened:" echo is muted, exactly one ok.
        self.assertEqual(out, 'ok\r\n')

    def test_select_without_prior_list(self):
        self.make_file('a b.gcode')
        out = self.send('M23 /a_b.gcode')
        self.assertTrue(out.startswith('File opened: a_b.gcode Size: 30'))

    def test_select_missing_file(self):
        out = self.send('M23 nope.gcode')
        self.assertEqual(out, 'open failed, File: nope.gcode.\r\nok\r\n')
        self.send('M24')
        self.assertEqual(self.gcode.scripts, ['M24'])

    def test_select_refused_while_printing(self):
        self.make_file('a.gcode')
        self.ps.st['state'] = 'printing'
        self.assertTrue(self.send('M23 a.gcode').startswith('open failed'))

    def test_tft_started_print_not_announced_again(self):
        self.make_file('a.gcode')
        self.send('M23 a.gcode', 'M24')
        self.assertNotIn('File opened', self.tick('printing'))

    def test_m21_m22(self):
        self.assertEqual(self.send('M21'), 'echo:SD card ok\r\nok\r\n')
        self.assertEqual(self.send('M22'), 'ok\r\n')
        del self.printer.objects['virtual_sdcard']
        self.assertEqual(self.send('M21'), 'echo:No SD card\r\nok\r\n')


class TestCommands(BridgeTestCase):
    def test_m24_resumes_only_when_paused(self):
        self.ps.st['state'] = 'paused'
        self.send('M24')
        self.assertEqual(self.gcode.scripts, ['RESUME'])

    def test_m290_babystep(self):
        out = self.send('M290 Z0.05', 'M290')
        self.assertEqual(self.gcode.scripts,
                         ['SET_GCODE_OFFSET Z_ADJUST=0.050 MOVE=1'])
        self.assertEqual(len(self.oks(out)), 2)

    def test_quiet_command_unless_user_macro(self):
        self.assertEqual(self.send('M150 R255'), 'ok\r\n')
        self.assertEqual(self.gcode.scripts, [])
        self.gcode.ready_gcode_handlers['M150'] = lambda g: None
        self.send('M150 R255')
        self.assertEqual(self.gcode.scripts, ['M150 R255'])

    def test_tool_select_acked_unless_macro(self):
        self.assertEqual(self.send('T0'), 'ok\r\n')
        self.assertEqual(self.gcode.scripts, [])
        self.gcode.ready_gcode_handlers['T1'] = lambda g: None
        self.send('T1')
        self.assertEqual(self.gcode.scripts, ['T1'])

    def test_noise_line_number_and_checksum(self):
        self.send('\x7f~N12 G28 X*55')
        self.assertEqual(self.gcode.scripts, ['G28 X'])

    def test_failed_command_one_ok(self):
        self.gcode.fail.add('G28')
        out = self.send('G28')
        self.assertIn('echo:simulated failure', out)
        self.assertEqual(len(self.oks(out)), 1)


class TestTemperatures(BridgeTestCase):
    def test_single_extruder_unchanged(self):
        self.assertEqual(self.send('M105'),
                         'ok T:210.0 /210.0 B:60.0 /60.0 @:0 B@:0\r\n')
        self.assertIn('EXTRUDER_COUNT:1 ', self.send('M115'))

    def test_dual_extruder_autodetect(self):
        self.printer.objects['extruder1'] = Status(temperature=25., target=0.)
        self.assertEqual(self.send('M105'),
                         'ok T:210.0 /210.0 B:60.0 /60.0 T0:210.0 /210.0 '
                         'T1:25.0 /0.0 @:0 B@:0\r\n')
        self.assertIn('EXTRUDER_COUNT:2 ', self.send('M115'))


class TestExtruderCountOption(BridgeTestCase):
    def setUp(self):
        BridgeTestCase.setUp(self, extruder_count=2)

    def test_forced_count(self):
        self.assertIn('T1:0.0 /0.0', self.send('M105'))


class TestHostActions(BridgeTestCase):
    def setUp(self):
        BridgeTestCase.setUp(self)
        self.tick('printing')   # host-started print

    def test_host_pause_resume_cancel(self):
        self.assertIn('//action:pause\r\n', self.tick('paused'))
        self.assertIn('//action:resume\r\n', self.tick('printing'))
        self.assertIn('//action:cancel\r\n', self.tick('cancelled'))

    def test_tft_initiated_pause_not_echoed(self):
        self.send('M25')
        self.assertNotIn('//action:pause', self.tick('paused'))
        self.send('M24')
        self.assertNotIn('//action:resume', self.tick('printing'))
        self.send('M524')
        self.assertNotIn('//action:cancel', self.tick('cancelled'))

    def test_expectation_expires(self):
        self.send('M25')
        self.reactor.now += tftbridge._EXPECT_TIMEOUT + 5.
        self.assertIn('//action:pause', self.tick('paused'))

    def test_layer_fan_message(self):
        out = self.tick(current_layer=3, total_layer=120)
        self.assertIn('//action:notification Layer Left 3/120\r\n', out)
        self.assertNotIn('Layer Left', self.tick())       # unchanged -> silent
        self.printer.objects['fan'] = Status(speed=0.5)
        self.assertIn('M106 P0 S128\r\n', self.tick())
        self.printer.objects['display_status'] = Status(message='Heating')
        self.assertIn('//action:notification Heating\r\n', self.tick())

    def test_start_and_done(self):
        self.assertIn('Done printing file', self.tick('complete'))
        self.ps.st['filename'] = 'a.gcode'
        self.assertIn('File opened: a.gcode Size: 0', self.tick('printing'))


class TestHostActionsDisabled(BridgeTestCase):
    def setUp(self):
        BridgeTestCase.setUp(self, host_actions=False)
        self.tick('printing')

    def test_no_pushes(self):
        self.printer.objects['fan'] = Status(speed=1.)
        out = self.tick('paused', current_layer=1, total_layer=2)
        self.assertEqual(out, '')


class ImmediateThread:
    def __init__(self, target=None, args=(), daemon=None):
        self.target = target
        self.args = args

    def start(self):
        self.target(*self.args)


class TestWifiCommands(BridgeTestCase):
    def fake_output(self, cmd, **kwargs):
        self.commands.append(cmd)
        if cmd[:2] == ['nmcli', '-t'] and 'list' in cmd:
            return '80:WPA2:Home\\:Net\n42:--:Cafe\n'
        if cmd[:2] == ['nmcli', '-t']:
            return 'yes:HomeNet\n'
        if cmd[0] == 'hostname':
            return '10.0.0.2\n'
        return ''

    def setUp(self):
        BridgeTestCase.setUp(self)
        self.commands = []

    def run_wifi(self, line):
        with mock.patch.object(tftbridge.subprocess, 'check_output',
                               side_effect=self.fake_output), \
                mock.patch.object(tftbridge.threading, 'Thread',
                                  ImmediateThread):
            return self.send(line)

    def test_m980_status(self):
        out = self.run_wifi('M980')
        self.assertIn('//bridge:wifi_status:1|10.0.0.2|HomeNet\r\n', out)
        self.assertIn('M118 P0 IP:10.0.0.2\r\n', out)
        self.assertTrue(out.endswith('ok\r\n'))

    def test_m981_scan(self):
        out = self.run_wifi('M981')
        self.assertIn('//bridge:wifi_ap:80|1|Home:Net\r\n', out)
        self.assertIn('//bridge:wifi_ap:42|0|Cafe\r\n', out)
        self.assertIn('//bridge:wifi_scan_done\r\n', out)
        self.assertTrue(out.endswith('ok\r\n'))

    def test_m982_connect_and_invalid_hex(self):
        out = self.run_wifi('M982 S%s P%s' % (
            b'HomeNet'.hex(), b'secret'.hex()))
        self.assertIn('//bridge:wifi_conn:1|10.0.0.2\r\n', out)
        self.assertTrue(out.endswith('ok\r\n'))
        connect = [c for c in self.commands
                   if c[:3] == ['nmcli', 'dev', 'wifi']][-1]
        self.assertEqual(connect,
                         ['nmcli', 'dev', 'wifi', 'connect', 'HomeNet',
                          'password', 'secret'])
        out = self.run_wifi('M982 Szzz')
        self.assertIn('//bridge:wifi_conn:0|Invalid Hex\r\n', out)
        self.assertTrue(out.endswith('ok\r\n'))


class TestM300(BridgeTestCase):
    def test_not_registered_by_default(self):
        self.assertNotIn('M300', self.gcode.ready_gcode_handlers)

    def test_enabled(self):
        self.tearDown()
        BridgeTestCase.setUp(self, enable_m300=True)
        gcmd = types.SimpleNamespace(
            get_int=lambda k, d, minval=None: {'S': 1000, 'P': 200}[k])
        self.gcode.ready_gcode_handlers['M300'](gcmd)
        self.assertEqual(self.bridge.tft.out, b'M300 S1000 P200\r\n')


if __name__ == '__main__':
    unittest.main()
