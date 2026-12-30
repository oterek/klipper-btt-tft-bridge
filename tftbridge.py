# BigTreeTech TFT35 E3 V3 <-> Klipper compatibility bridge (in-process).
#
# Runs inside Klippy as an [tftbridge] extras module. It reads the TFT serial
# port directly through the Klipper reactor (no helper threads, no klippy.serial
# pty round-trip) and speaks a Marlin-compatible dialect back to the screen:
#
#   * status queries (M105/M114/M220/M221/M27) are answered locally from the
#     Klipper object model -> they are NEVER injected into the gcode queue, so
#     the TFT status loop no longer competes with print/motion traffic;
#   * M115 advertises a Marlin firmware name + AUTOREPORT_TEMP capability;
#   * M155 starts a local temperature auto-report timer, so temperatures keep
#     updating on screen even while a long command (G28, heating) is running;
#   * exactly ONE "ok" is emitted per command; long commands are kept alive
#     with periodic "echo:busy: processing" instead of a premature "ok"
#     (the old double-ok was the root cause of "ACK timed out");
#   * Marlin-only commands are translated to Klipper equivalents (G29, M420,
#     M851, M290, M24/M25/M524); unsupported ones are acked quietly;
#   * the TFT's "Onboard SD" browser lists Klipper's virtual_sdcard files
#     (M20) and can start them (M23 + M24);
#   * host-side state changes are pushed to the TFT: print start/end, pause,
#     resume, cancel, layer number, part fan speed and M117 messages.
#
# Replaces the transparent oldhui-uk tftbridge.

import base64
import glob
import io
import logging
import os
import re
import serial
import struct
import time
import zlib

# Leading junk the TFT sometimes emits before a command (e.g. 0xFD bytes that
# survive as stray punctuation after ASCII decoding). Idea from @ankurvivid's
# V2 proposal (issue #6).
_NOISE_RE = re.compile(r'^[^A-Za-z0-9/;]+')

# Marlin commands Klipper has no equivalent for: acked locally as a no-op,
# unless the user defined a gcode_macro with the same name (then forwarded).
_QUIET_CMDS = frozenset(('M92', 'M150', 'M211', 'M500', 'M501', 'M502',
                         'M503'))
_TOOL_RE = re.compile(r'^T\d+$')

# Same list (and case-sensitive match) as klippy/extras/virtual_sdcard.py:
# a file with another extension could be listed but never opened by Klipper.
_GCODE_EXTS = ('gcode', 'g', 'gco')

# The TFT collects the whole M20 reply in a 5000-byte buffer (CMD_MAX_REV in
# TFT/src/User/API/Gcode/gcode.h); anything beyond is lost, including the
# closing "End file list", which leaves the file browser hanging. Stay well
# below it.
_M20_MAX_BYTES = 4200

# Characters that cannot survive the round trip TFT -> bridge -> Klipper:
# '*' is cut as a checksum, ';' starts a comment, '"' breaks FILENAME="...".
_BAD_NAME_CHARS = frozenset('*;"\r\n')

# How long a TFT-initiated pause/resume/cancel/start is remembered, so the
# resulting print_stats transition is not echoed back to the TFT.
_EXPECT_TIMEOUT = 30.


def decode_png_fallback(png_bytes):
    if not png_bytes or not png_bytes.startswith(b'\x89PNG\r\n\x1a\n'):
        return None
    idx = 8
    width = height = bit_depth = color_type = 0
    idat_parts = []
    palette = None
    while idx < len(png_bytes):
        if idx + 8 > len(png_bytes):
            break
        length, chunk_type = struct.unpack('>I4s', png_bytes[idx:idx+8])
        idx += 8
        if idx + length > len(png_bytes):
            break
        chunk_data = png_bytes[idx:idx+length]
        idx += length + 4
        if chunk_type == b'IHDR':
            width, height, bit_depth, color_type = struct.unpack(
                '>IIBB', chunk_data[:10])
        elif chunk_type == b'PLTE':
            palette = chunk_data
        elif chunk_type == b'IDAT':
            idat_parts.append(chunk_data)
        elif chunk_type == b'IEND':
            break

    if not idat_parts or width == 0 or height == 0:
        return None

    try:
        raw_data = zlib.decompress(b''.join(idat_parts))
    except Exception:
        return None

    bpp_map = {0: 1, 2: 3, 3: 1, 4: 2, 6: 4}
    if color_type not in bpp_map or bit_depth != 8:
        return None
    bpp = bpp_map[color_type]
    stride = width * bpp
    rows = []
    raw_idx = 0
    prev_row = bytearray(stride)
    for _ in range(height):
        if raw_idx >= len(raw_data):
            break
        filter_type = raw_data[raw_idx]
        raw_idx += 1
        scanline = bytearray(raw_data[raw_idx:raw_idx+stride])
        raw_idx += stride
        if filter_type == 0:
            pass
        elif filter_type == 1:
            for x in range(bpp, stride):
                scanline[x] = (scanline[x] + scanline[x - bpp]) & 0xFF
        elif filter_type == 2:
            for x in range(stride):
                scanline[x] = (scanline[x] + prev_row[x]) & 0xFF
        elif filter_type == 3:
            for x in range(stride):
                left = scanline[x - bpp] if x >= bpp else 0
                scanline[x] = (scanline[x]
                               + ((left + prev_row[x]) >> 1)) & 0xFF
        elif filter_type == 4:
            for x in range(stride):
                a = scanline[x - bpp] if x >= bpp else 0
                b = prev_row[x]
                c = prev_row[x - bpp] if x >= bpp else 0
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                pr = a if (pa <= pb and pa <= pc) else (b if pb <= pc else c)
                scanline[x] = (scanline[x] + pr) & 0xFF
        prev_row = scanline
        rows.append(scanline)
    return width, height, color_type, rows, palette


def render_70x70_rgb565(w, h, ctype, rows, palette=None):
    target_w, target_h = 70, 70
    lines = ['00460046']
    bg_r, bg_g, bg_b = 30, 30, 30
    for ty in range(target_h):
        row_hex = []
        sy = int(ty * h / target_h)
        scanline = rows[sy]
        for tx in range(target_w):
            sx = int(tx * w / target_w)
            if ctype == 6:
                r, g, b, a = scanline[sx*4:sx*4+4]
                if a == 0:
                    r, g, b = bg_r, bg_g, bg_b
                elif a < 255:
                    alpha = a / 255.0
                    r = int(r * alpha + bg_r * (1.0 - alpha))
                    g = int(g * alpha + bg_g * (1.0 - alpha))
                    b = int(b * alpha + bg_b * (1.0 - alpha))
            elif ctype == 2:
                r, g, b = scanline[sx*3:sx*3+3]
            elif ctype == 3 and palette:
                pidx = scanline[sx] * 3
                r, g, b = palette[pidx:pidx+3]
            elif ctype == 0:
                r = g = b = scanline[sx]
            else:
                r = g = b = 0
            rgb565 = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)
            row_hex.append(f'{rgb565:04X}')
        lines.append(''.join(row_hex))
    return lines


def render_png_to_70x70(png_bytes):
    try:
        from PIL import Image
        im = Image.open(io.BytesIO(png_bytes)).convert('RGBA')
        resample = (getattr(Image, 'Resampling', Image).LANCZOS
                    if hasattr(Image, 'Resampling')
                    else getattr(Image, 'ANTIALIAS', Image.BILINEAR))
        im = im.resize((70, 70), resample)
        pixels = list(im.getdata())
        lines = ['00460046']
        bg_r, bg_g, bg_b = 30, 30, 30
        for y in range(70):
            row_hex = []
            for x in range(70):
                r, g, b, a = pixels[y * 70 + x]
                if a == 0:
                    r, g, b = bg_r, bg_g, bg_b
                elif a < 255:
                    alpha = a / 255.0
                    r = int(r * alpha + bg_r * (1.0 - alpha))
                    g = int(g * alpha + bg_g * (1.0 - alpha))
                    b = int(b * alpha + bg_b * (1.0 - alpha))
                rgb565 = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)
                row_hex.append(f'{rgb565:04X}')
            lines.append(''.join(row_hex))
        return lines
    except Exception:
        pass
    decoded = decode_png_fallback(png_bytes)
    if decoded:
        w, h, ctype, rows, pal = decoded
        return render_70x70_rgb565(w, h, ctype, rows, pal)
    return None


def extract_gcode_png(filepath):
    try:
        with open(filepath, 'r', encoding='utf-8', errors='ignore') as f:
            in_b64 = False
            b64_lines = []
            best_png = None
            for idx, line in enumerate(f):
                if idx > 4000:
                    break
                s = line.strip()
                if not in_b64:
                    if s.startswith('; thumbnail begin'):
                        in_b64 = True
                        b64_lines = []
                else:
                    if s.startswith('; thumbnail end'):
                        in_b64 = False
                        try:
                            data = base64.b64decode(''.join(b64_lines))
                            if data.startswith(b'\x89PNG\r\n\x1a\n'):
                                best_png = data
                        except Exception:
                            pass
                    else:
                        if s.startswith(';'):
                            s = s[1:].strip()
                        b64_lines.append(s)
            return best_png
    except Exception:
        return None


class TftBridge:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()

        # Serial port to the TFT.
        self.tft_device = config.get('tft_device')
        self.tft_baud = config.getint('tft_baud', 115200)
        # Legacy options from the old transparent bridge - read so Klipper does
        # not reject them as "invalid" (unused by this implementation).
        config.getint('tft_timeout', 0)
        config.get('klipper_device', None)
        config.getint('klipper_baud', 0)
        config.getint('klipper_timeout', 0)

        # Tunables.
        self.busy_interval = config.getfloat('busy_interval', 2., above=0.)
        self.machine_type = config.get('machine_type', 'Ender-3')
        # 0 = auto-detect from [extruder], [extruder1], ...
        self.extruder_count = config.getint('extruder_count', 0, minval=0)
        # Push pause/resume/cancel, layer, fan and M117 updates to the TFT.
        self.host_actions = config.getboolean('host_actions', True)

        self.gcode = self.printer.lookup_object('gcode')
        # Optional M300 -> TFT buzzer. Off by default: many configs already
        # define [gcode_macro M300], and registering it twice is a config
        # error.
        if config.getboolean('enable_m300', False):
            self.gcode.register_command(
                'M300', self.cmd_M300,
                desc="Play a tone on the BTT TFT buzzer (S=Hz P=ms)")

        self.tft = None
        self.fd_handle = None
        self.rx_buf = b''
        # Queue of (script, tag) for the serialized command pump.
        self.cmd_queue = []
        self.processing = False
        self.output_hooked = False
        # True while a TFT-started SDCARD_PRINT_FILE runs: its "File opened:"
        # echo must not reach the TFT (see _relay_klipper_output).
        self.mute_sd_open = False

        self.autoreport_interval = 0.
        self.autoreport_timer = self.reactor.register_timer(
            self._autoreport_event)
        self.busy_timer = self.reactor.register_timer(self._busy_event)

        # Host print detection: the TFT only polls M27 (progress) once it has
        # been told a print is active via a "File opened:" notification.
        self.print_state = None
        self.printwatch_timer = self.reactor.register_timer(
            self._printwatch_event)
        self._reset_watch_state()

        # Onboard SD browser: name shown on the TFT (lower-case) -> real path
        # relative to virtual_sdcard, plus the file picked by the last M23.
        self.sd_names = {}
        self.sd_selected = None

        self.printer.register_event_handler('klippy:ready', self._handle_ready)
        self.printer.register_event_handler('klippy:disconnect',
                                            self._handle_disconnect)
        logging.info("TFTBridge: configured for %s @ %d",
                     self.tft_device, self.tft_baud)

    def _reset_watch_state(self):
        self.last_layer = None
        self.last_fan_pwm = None
        self.last_message = None
        # print_stats state -> deadline, for transitions the TFT asked for.
        self.expect = {}

    # ------------------------------------------------------------------ #
    # Lifecycle
    # ------------------------------------------------------------------ #
    def _handle_ready(self):
        if self.tft is not None:
            return
        try:
            # timeout=0 -> non-blocking reads; the reactor wakes us up when
            # bytes are available on the fd.
            self.tft = serial.Serial(self.tft_device, self.tft_baud, timeout=0)
        except Exception:
            logging.exception("TFTBridge: cannot open %s", self.tft_device)
            self.tft = None
            return
        self.fd_handle = self.reactor.register_fd(self.tft.fileno(),
                                                  self._tft_readable)
        if not self.output_hooked:
            self.gcode.register_output_handler(self._relay_klipper_output)
            self.output_hooked = True
        self.print_state = None
        self._reset_watch_state()
        self.reactor.update_timer(self.printwatch_timer,
                                  self.reactor.monotonic() + 1.)
        logging.info("TFTBridge: ready, listening on %s", self.tft_device)

    def _handle_disconnect(self):
        self.reactor.update_timer(self.busy_timer, self.reactor.NEVER)
        self.reactor.update_timer(self.autoreport_timer, self.reactor.NEVER)
        self.reactor.update_timer(self.printwatch_timer, self.reactor.NEVER)
        if self.fd_handle is not None:
            self.reactor.unregister_fd(self.fd_handle)
            self.fd_handle = None
        if self.tft is not None:
            try:
                self.tft.close()
            except Exception:
                pass
            self.tft = None

    # ------------------------------------------------------------------ #
    # TFT serial I/O
    # ------------------------------------------------------------------ #
    def _send(self, data):
        if self.tft is None:
            return
        if isinstance(data, str):
            data = data.encode('ascii', 'ignore')
        try:
            self.tft.write(data)
            self.tft.flush()
        except Exception:
            logging.exception("TFTBridge: write failed")
            return
        logging.debug("TFTBridge ->TFT: %r", data)

    def send_line(self, line):
        self._send(line + '\r\n')

    def _relay_klipper_output(self, msg):
        # Relay Klipper-originated messages (//, !!, data lines) to the TFT
        # terminal. Drop bare "ok" lines: this bridge emits exactly one ok per
        # command, so relaying Klipper's ok would desync the TFT ACK counter.
        if self.tft is None:
            return
        for line in msg.split('\n'):
            s = line.strip()
            if not s or s == 'ok' or s.startswith('ok '):
                continue
            if self.mute_sd_open and (s.startswith('File opened:')
                                      or s == 'File selected'):
                # The TFT already got this reply to its own M23. A second,
                # unsolicited "File opened:" would make it treat the job as a
                # remote-host print and reopen its print screen.
                continue
            self._send(s + '\r\n')

    def _tft_readable(self, eventtime):
        try:
            data = self.tft.read(256)
        except Exception:
            logging.exception("TFTBridge: read failed")
            return
        if not data:
            return
        logging.debug("TFTBridge: fd read %r", data)
        self.rx_buf += data
        # Extract all complete lines now, before any forwarded command can
        # block the greenlet -> rx_buf is only ever touched between yields.
        lines = []
        while b'\n' in self.rx_buf:
            line, self.rx_buf = self.rx_buf.split(b'\n', 1)
            lines.append(line)
        if len(self.rx_buf) > 512:
            # Runaway garbage with no newline -> drop it.
            self.rx_buf = b''
        for line in lines:
            self._classify(line)
        self._pump()

    # ------------------------------------------------------------------ #
    # Command classification
    # ------------------------------------------------------------------ #
    def _classify(self, raw):
        try:
            text = _NOISE_RE.sub('', raw.decode('ascii', 'ignore').strip())
        except Exception:
            return
        # Strip optional Marlin line number (N123 ...) and checksum (*42).
        if text[:1] in ('N', 'n') and ' ' in text:
            head, _, rest = text.partition(' ')
            if head[1:].isdigit():
                text = rest.strip()
        star = text.find('*')
        if star != -1:
            text = text[:star].strip()
        if not text:
            return
        cmd = text.split(' ', 1)[0].upper()
        logging.debug("TFTBridge TFT->: %s", text)

        # --- local status: answered immediately, never queued ---
        if cmd == 'M105':
            self._send(self._temp_report(with_ok=True))
            return
        if cmd == 'M114':
            self._send(self._position_report())
            return
        if cmd == 'M27':
            self._send(self._sd_report())
            return
        if cmd == 'M115':
            logging.info("TFTBridge: M115 capabilities query from TFT")
            self._send(self._m115_report())
            return
        if cmd == 'M155':
            self._set_autoreport(text)
            self._send('ok\r\n')
            return
        if cmd in ('M220', 'M221'):
            if self._param(text, 'S') is not None:
                # Setting -> Klipper supports M220/M221 natively; forward it.
                self._queue(text)
            else:
                # Query -> report current value (a bare M220/M221 forwarded to
                # Klipper would reset the factor to 100%).
                self._send(self._factor_report(cmd))
            return

        # --- Custom RPC block (M987) ---
        if cmd == 'M987':
            self._handle_m987_thumb(text)
            return

        # --- Onboard SD browser (Klipper's virtual_sdcard) ---
        if cmd == 'M21':
            # The TFT mounts "onboard SD" before listing it; it waits for
            # "SD card " followed by "ok" (request_M21 in gcode.c).
            if self._vsd() is not None:
                self._send('echo:SD card ok\r\nok\r\n')
            else:
                self._send('echo:No SD card\r\nok\r\n')
            return
        if cmd == 'M22':
            self._send('ok\r\n')
            return
        if cmd == 'M20':
            self._send(self._sd_file_list(text))
            return
        if cmd == 'M23':
            self._sd_select(text)
            return

        # --- quietly acked: Klipper has no equivalent / no-op ---
        if cmd in _QUIET_CMDS and not self._has_handler(cmd):
            self._send('ok\r\n')
            return
        # Tool select: the TFT sends "T0" before Extrude / Load-Unload / Tune
        # extruder (heatSetTool() in Temperature.c). Klipper only knows T<n>
        # when the user defined [gcode_macro T<n>] (multi-extruder setups).
        if _TOOL_RE.match(cmd) and not self._has_handler(cmd):
            self._send('ok\r\n')
            return

        # --- Marlin -> Klipper translations ---
        translated = self._translate(cmd, text)
        if translated is not None:
            self._queue(*translated)
            return

        # --- everything else: forward verbatim ---
        self._queue(text)

    def _translate(self, cmd, text):
        # Returns (script, tag) or None. An empty script just acks.
        if cmd == 'G29':
            return ('BED_MESH_CALIBRATE', None)
        if cmd == 'M420':
            if self._param(text, 'S') == 1.:
                return ('BED_MESH_PROFILE LOAD=default', None)
            return ('BED_MESH_CLEAR', None)
        if cmd == 'M851':
            z = self._param(text, 'Z')
            if z is None:
                return ('SET_GCODE_OFFSET Z=0', None)
            return ('SET_GCODE_OFFSET Z=%.3f MOVE=0' % z, None)
        if cmd == 'M290':
            # Babystep menu (enabled by Cap:BABYSTEPPING:1): live Z nudge.
            z = self._param(text, 'Z')
            if z is None:
                return ('', None)
            return ('SET_GCODE_OFFSET Z_ADJUST=%.3f MOVE=1' % z, None)
        if cmd == 'M24':
            state = self._print_info()[0]
            if state == 'paused':
                self._expect('printing')
                return ('RESUME', None)
            if self.sd_selected is not None:
                # Start the file picked in the TFT's Onboard SD browser.
                # SDCARD_PRINT_FILE (unlike Klipper's M23) also finds files in
                # sub-folders.
                path, self.sd_selected = self.sd_selected, None
                self._expect('printing')
                return ('SDCARD_PRINT_FILE FILENAME="%s"' % path,
                        'tft_sd_start')
            # Nothing selected on the TFT: let Klipper's own M24 decide
            # (e.g. a file selected with M23 from the console).
            return ('M24', None)
        if cmd == 'M25':
            self._expect('paused')
            return ('PAUSE', None)
        if cmd == 'M524':
            self._expect('cancelled')
            return ('CANCEL_PRINT', None)
        return None

    def _has_handler(self, cmd):
        # A user [gcode_macro] with this name takes precedence over the
        # built-in no-op.
        return cmd in getattr(self.gcode, 'ready_gcode_handlers', {})

    def _resolve_thumb_file(self, filename):
        filename = filename.lstrip('/\\').replace('\\', '/')
        key = filename.lower()
        rel = self.sd_names.get(key)
        if rel is None:
            rel = self.sd_names.get(key.replace('/', os.sep))
        if rel is None:
            for path, _ in self._gcode_files():
                norm = path.replace('\\', '/').lower()
                shown = norm.replace(' ', '_')
                if key in (norm, shown):
                    rel = path
                    break
        return rel

    def _handle_m987_thumb(self, text):
        hex_filename = ""
        slot_token = None
        for token in text.split()[1:]:
            if token.upper().startswith("S"):
                hex_filename = token[1:]
            elif token.upper().startswith("P"):
                slot_token = token[1:]
        try:
            filename = bytes.fromhex(hex_filename).decode(
                "utf-8", errors="ignore")
        except Exception:
            filename = hex_filename
        vsd = self.printer.lookup_object('virtual_sdcard', None)
        lines = None
        if vsd is not None and hasattr(vsd, 'sdcard_dirname') and filename:
            rel = self._resolve_thumb_file(filename)
            if rel is not None:
                filepath = os.path.join(vsd.sdcard_dirname, rel)
                sub_dir, fname = os.path.split(rel)
                base_name = os.path.splitext(fname)[0]
                thumbs_dir = os.path.join(
                    vsd.sdcard_dirname, sub_dir, '.thumbs')

                png_bytes = None
                if os.path.isdir(thumbs_dir):
                    candidates = [
                        os.path.join(thumbs_dir,
                                     f"{base_name}-300x300.png"),
                        os.path.join(thumbs_dir,
                                     f"{base_name}-48x48.png"),
                        os.path.join(thumbs_dir,
                                     f"{base_name}-32x32.png"),
                    ]
                    for cand in candidates:
                        if os.path.isfile(cand):
                            try:
                                with open(cand, 'rb') as pf:
                                    png_bytes = pf.read()
                                break
                            except Exception:
                                pass
                    if not png_bytes:
                        matches = glob.glob(os.path.join(
                            thumbs_dir, f"{glob.escape(base_name)}*.png"))
                        if matches:
                            try:
                                with open(matches[0], 'rb') as pf:
                                    png_bytes = pf.read()
                            except Exception:
                                pass

                if not png_bytes and os.path.isfile(filepath):
                    png_bytes = extract_gcode_png(filepath)

                if png_bytes:
                    lines = render_png_to_70x70(png_bytes)

                if not lines and os.path.isfile(filepath):
                    try:
                        with open(filepath, 'r', encoding='utf-8',
                                  errors='ignore') as f:
                            in_thumb = False
                            count = 0
                            cura_lines = []
                            for line in f:
                                s = line.strip()
                                if not in_thumb:
                                    if (s.startswith(';00460046')
                                            or s.startswith(';simage:')
                                            or s.startswith(';gimage:')):
                                        in_thumb = True
                                if in_thumb:
                                    if not s:
                                        continue
                                    if (count > 0 and len(s) < 20
                                            and (s.startswith(';00')
                                                 or s.startswith(';simage:')
                                                 or s.startswith(';gimage:'))):
                                        break
                                    cura_lines.append(s.lstrip('; '))
                                    count += 1
                                    if (count >= 71
                                            or (s.endswith(';') and len(s) < 5
                                                and count > 1)):
                                        break
                            if cura_lines:
                                lines = cura_lines
                    except Exception:
                        pass

        if lines:
            for l in lines:
                self.send_line(f"//bridge:thumb:{l}")
                time.sleep(0.002)
        if slot_token is not None:
            self.send_line(f"//bridge:thumb_done:{slot_token}")
        else:
            self.send_line("//bridge:thumb_done")
        self.send_line("ok")

    # ------------------------------------------------------------------ #
    # Serialized command pump
    # ------------------------------------------------------------------ #
    def _queue(self, script, tag=None):
        self.cmd_queue.append((script, tag))

    def _pump(self):
        if self.processing or not self.cmd_queue:
            return
        self.processing = True
        try:
            while self.cmd_queue:
                cmd, tag = self.cmd_queue.pop(0)
                if not cmd:
                    self._send('ok\r\n')
                    continue
                # Keep the TFT ACK timer alive while the command runs.
                self.reactor.update_timer(
                    self.busy_timer,
                    self.reactor.monotonic() + self.busy_interval)
                self.mute_sd_open = (tag == 'tft_sd_start')
                try:
                    self.gcode.run_script(cmd)
                except Exception as e:
                    info = str(e).replace('\n', ' ').replace('\r', ' ')
                    logging.warning("TFTBridge: cmd %r failed: %s", cmd, info)
                    self._send('echo:%s\r\n' % info)
                finally:
                    self.mute_sd_open = False
                self.reactor.update_timer(self.busy_timer, self.reactor.NEVER)
                self._send('ok\r\n')
        finally:
            self.processing = False

    def _busy_event(self, eventtime):
        self._send('echo:busy: processing\r\n')
        return eventtime + self.busy_interval

    # ------------------------------------------------------------------ #
    # Temperature auto-report (M155)
    # ------------------------------------------------------------------ #
    def _set_autoreport(self, text):
        interval = self._param(text, 'S')
        self.autoreport_interval = float(interval) if interval else 0.
        if self.autoreport_interval > 0.:
            self.reactor.update_timer(
                self.autoreport_timer,
                self.reactor.monotonic() + self.autoreport_interval)
        else:
            self.reactor.update_timer(self.autoreport_timer,
                                      self.reactor.NEVER)

    def _autoreport_event(self, eventtime):
        if self.autoreport_interval <= 0.:
            return self.reactor.NEVER
        self._send(self._temp_report(with_ok=False))
        return eventtime + self.autoreport_interval

    # ------------------------------------------------------------------ #
    # Object-model reports
    # ------------------------------------------------------------------ #
    def _heater(self, name):
        obj = self.printer.lookup_object(name, None)
        if obj is None:
            return (0., 0.)
        try:
            st = obj.get_status(self.reactor.monotonic())
            return (st.get('temperature', 0.) or 0.,
                    st.get('target', 0.) or 0.)
        except Exception:
            return (0., 0.)

    def _extruder_names(self):
        # Klipper names extruders "extruder", "extruder1", "extruder2", ...
        if self.extruder_count > 0:
            count = self.extruder_count
        else:
            count = 1
            while self.printer.lookup_object('extruder%d' % count,
                                             None) is not None:
                count += 1
        return ['extruder'] + ['extruder%d' % i for i in range(1, count)]

    def _active_extruder(self):
        th = self.printer.lookup_object('toolhead', None)
        try:
            return th.get_status(self.reactor.monotonic())['extruder']
        except Exception:
            return 'extruder'

    def _temp_report(self, with_ok):
        names = self._extruder_names()
        b, bt = self._heater('heater_bed')
        if len(names) == 1:
            t, tt = self._heater('extruder')
            body = 'T:%.1f /%.1f B:%.1f /%.1f @:0 B@:0' % (t, tt, b, bt)
        else:
            # Marlin multi-hotend format. The TFT counts hotends by the
            # consecutive "T0:", "T1:", ... keys in its first report and reads
            # each heater by its key, so "T:" (active tool) is informational.
            t, tt = self._heater(self._active_extruder())
            parts = ['T:%.1f /%.1f' % (t, tt), 'B:%.1f /%.1f' % (b, bt)]
            for i, name in enumerate(names):
                parts.append('T%d:%.1f /%.1f' % ((i,) + self._heater(name)))
            parts.append('@:0 B@:0')
            body = ' '.join(parts)
        return ('ok %s\r\n' % body) if with_ok else ('%s\r\n' % body)

    def _position_report(self):
        gm = self.printer.lookup_object('gcode_move', None)
        x = y = z = e = 0.
        if gm is not None:
            try:
                p = gm.get_status(self.reactor.monotonic())['gcode_position']
                x, y, z, e = p[0], p[1], p[2], p[3]
            except Exception:
                pass
        return 'X:%.2f Y:%.2f Z:%.2f E:%.2f\r\nok\r\n' % (x, y, z, e)

    def _factor_report(self, cmd):
        gm = self.printer.lookup_object('gcode_move', None)
        pct = 100
        if gm is not None:
            try:
                st = gm.get_status(self.reactor.monotonic())
                key = 'speed_factor' if cmd == 'M220' else 'extrude_factor'
                pct = int(round(st[key] * 100.))
            except Exception:
                pass
        if cmd == 'M220':
            # Current BTT TFT firmware parses the feedrate via the "FR:"
            # keyword, while older firmware looked for "Feedrate". ack_seen()
            # scans the whole line and ack_value() reads the number right after
            # the matched keyword, so emitting both keeps both firmwares happy.
            body = 'Feedrate: %d%% FR:%d%%' % (pct, pct)
        else:
            # "Flow:" is recognised by all known firmware versions.
            body = 'Flow: %d%%' % pct
        return 'echo:%s\r\nok\r\n' % body

    def _print_info(self):
        now = self.reactor.monotonic()
        state, filename, layer = 'standby', '', None
        ps = self.printer.lookup_object('print_stats', None)
        if ps is not None:
            try:
                st = ps.get_status(now)
                state = st.get('state', 'standby')
                filename = st.get('filename', '') or ''
                # Filled by SET_PRINT_STATS_INFO (slicer layer-change gcode).
                info = st.get('info') or {}
                if info.get('current_layer') is not None:
                    layer = (int(info['current_layer']),
                             int(info.get('total_layer') or 0))
            except Exception:
                pass
        pos = size = 0
        vsd = self._vsd()
        if vsd is not None:
            try:
                vst = vsd.get_status(now)
                pos = int(vst.get('file_position', 0) or 0)
                size = int(vst.get('file_size', 0) or 0)
            except Exception:
                pass
        return state, filename, pos, size, layer

    def _sd_report(self):
        state, filename, pos, size, layer = self._print_info()
        if state in ('printing', 'paused') and size > 0:
            return 'SD printing byte %d/%d\r\nok\r\n' % (pos, size)
        if state == 'complete':
            return 'Done printing file\r\nok\r\n'
        return 'Not SD printing\r\nok\r\n'

    # ------------------------------------------------------------------ #
    # Onboard SD browser: M20 (list) / M23 (select)
    # ------------------------------------------------------------------ #
    def _vsd(self):
        return self.printer.lookup_object('virtual_sdcard', None)

    def _gcode_files(self):
        # All printable files under virtual_sdcard, newest first, as
        # (relative path, size). Mirrors virtual_sdcard.get_file_list(), so
        # every listed file can be opened by SDCARD_PRINT_FILE.
        vsd = self._vsd()
        top = getattr(vsd, 'sdcard_dirname', None) if vsd else None
        if not top or not os.path.isdir(top):
            return []
        found = []
        for root, dirs, names in os.walk(top, followlinks=True):
            dirs[:] = [d for d in dirs if not d.startswith('.')]
            for name in names:
                if name.startswith('.'):
                    continue
                if name[name.rfind('.') + 1:] not in _GCODE_EXTS:
                    continue
                full = os.path.join(root, name)
                rel = full[len(top) + 1:]
                if (not rel.isascii()
                        or any(c in _BAD_NAME_CHARS for c in rel)):
                    continue
                try:
                    st = os.stat(full)
                except OSError:
                    continue
                found.append((st.st_mtime, rel, st.st_size))
        found.sort(key=lambda f: f[0], reverse=True)
        return [(rel, size) for _, rel, size in found]

    def _sd_file_list(self, text):
        # Marlin format: "<path> <size>" per file, or "<path> <size> <long
        # path>" for "M20 L". The TFT cuts the path at the first space
        # (mygcodefs.c), so spaces are shown as '_' and mapped back on M23;
        # with "M20 L" the real name is also sent as the long name.
        long_names = any(t.upper() == 'L' for t in text.split()[1:])
        head, tail = 'Begin file list\r\n', 'End file list\r\nok\r\n'
        total = len(head) + len(tail)
        lines, names = [], {}
        for rel, size in self._gcode_files():
            shown = rel.replace(' ', '_')
            if shown.lower() in names:
                continue  # an older file maps to the same shown name
            if long_names:
                line = '%s %d /%s\r\n' % (shown, size, rel)
            else:
                line = '%s %d\r\n' % (shown, size)
            if total + len(line) > _M20_MAX_BYTES:
                break  # newest files win; older ones stay printable via web UI
            names[shown.lower()] = rel
            lines.append(line)
            total += len(line)
        self.sd_names = names
        return head + ''.join(lines) + tail

    def _sd_select(self, text):
        # Answered locally because Klipper's M23 does not search sub-folders.
        # The TFT waits for "File opened" ... "File selected" (or "open
        # failed") and reads the size after "Size:" (request_M23_M36).
        req = text.split(' ', 1)[1].strip() if ' ' in text else ''
        req = req.lstrip('/')
        rel = self.sd_names.get(req.lower())
        if rel is None:
            # M23 without a preceding M20 (or the list changed): rescan.
            for path, _ in self._gcode_files():
                shown = path.replace(' ', '_')
                if req.lower() in (shown.lower(), path.lower()):
                    rel = path
                    break
        state = self._print_info()[0]
        if rel is None or state in ('printing', 'paused'):
            self.sd_selected = None
            self._send('open failed, File: %s.\r\nok\r\n' % req)
            return
        try:
            size = os.path.getsize(
                os.path.join(self._vsd().sdcard_dirname, rel))
        except OSError:
            self.sd_selected = None
            self._send('open failed, File: %s.\r\nok\r\n' % req)
            return
        self.sd_selected = rel
        self._send('File opened: %s Size: %d\r\nFile selected\r\nok\r\n'
                   % (req, size))

    # ------------------------------------------------------------------ #
    # Print state / host-action watcher
    # ------------------------------------------------------------------ #
    def _expect(self, state):
        self.expect[state] = self.reactor.monotonic() + _EXPECT_TIMEOUT

    def _was_expected(self, state, eventtime):
        deadline = self.expect.pop(state, None)
        return deadline is not None and eventtime <= deadline

    def _printwatch_event(self, eventtime):
        # Detect host-side print state changes and notify the TFT so it
        # enters/leaves its print screen. The TFT only starts polling M27
        # (progress) after it is told a print is active via "File opened:".
        # Transitions the TFT asked for itself (its own M24/M25/M524) are not
        # echoed back. Host action keywords are parsed by hostActionCommands()
        # in Mainboard_AckHandler.c; ":pause" is used rather than ":paused",
        # which on Marlin disables the TFT's Resume button.
        if self.tft is None:
            return self.reactor.NEVER
        state, filename, pos, size, layer = self._print_info()
        if state != self.print_state:
            prev = self.print_state
            self.print_state = state
            own = self._was_expected(state, eventtime)
            if state == 'printing' and prev == 'paused':
                if not own and self.host_actions:
                    self._send('//action:resume\r\n')
                    logging.info("TFTBridge: host resume -> //action:resume")
            elif state == 'printing' and prev != 'printing':
                self.last_layer = None
                if not own:
                    name = filename if filename else 'print.gcode'
                    self._send('File opened: %s Size: %d\r\n' % (name, size))
                    logging.info("TFTBridge: print start -> File opened: %s "
                                 "Size: %d", name, size)
                    if filename:
                        # Ask the TFT to prefetch this file thumbnail for the
                        # printing menu; it replies with a normal M987.
                        self._send('//bridge:print_file:%s\r\n'
                                   % filename.encode('utf-8').hex())
            elif state == 'paused' and prev == 'printing':
                if not own and self.host_actions:
                    self._send('//action:pause\r\n')
                    logging.info("TFTBridge: host pause -> //action:pause")
            elif state == 'complete' and prev in ('printing', 'paused'):
                self._send('Done printing file\r\n')
                logging.info("TFTBridge: print complete -> Done printing file")
            elif (state in ('cancelled', 'error')
                  and prev in ('printing', 'paused')):
                if not own and self.host_actions:
                    self._send('//action:cancel\r\n')
                    logging.info("TFTBridge: print %s -> //action:cancel",
                                 state)
        if self.host_actions:
            self._push_live_status(state, layer)
        return eventtime + 1.

    def _push_live_status(self, state, layer):
        # Layer number: "Layer Left <cur>/<total>" is parsed by the TFT (also
        # by the Dec 2022 V27 firmware) instead of being shown as a toast.
        if state in ('printing', 'paused') and layer is not None:
            if layer != self.last_layer:
                self.last_layer = layer
                self._send('//action:notification Layer Left %d/%d\r\n'
                           % layer)
        # Part fan: the TFT updates its fan display from lines starting with
        # "M106 P<n> S<0-255>".
        fan = self.printer.lookup_object('fan', None)
        if fan is not None:
            try:
                speed = fan.get_status(self.reactor.monotonic())['speed']
                pwm = int(round((speed or 0.) * 255.))
            except Exception:
                pwm = None
            if pwm is not None and pwm != self.last_fan_pwm:
                self.last_fan_pwm = pwm
                self._send('M106 P0 S%d\r\n' % pwm)
        # M117 messages (Klipper keeps them in display_status) -> TFT status
        # line.
        ds = self.printer.lookup_object('display_status', None)
        if ds is not None:
            try:
                msg = ds.get_status(self.reactor.monotonic()).get('message')
            except Exception:
                msg = None
            if msg != self.last_message:
                self.last_message = msg
                if msg:
                    self._send('//action:notification %s\r\n' % msg)

    def _m115_report(self):
        caps = [
            'FIRMWARE_NAME:Marlin 2.1.2 (Klipper bridge) '
            'SOURCE_CODE_URL:github.com/bigtreetech/BIGTREETECH-TouchScreenFirmware '
            'PROTOCOL_VERSION:1.0 MACHINE_TYPE:%s EXTRUDER_COUNT:%d '
            'UUID:00000000-0000-0000-0000-000000000000'
            % (self.machine_type, len(self._extruder_names())),
            'Cap:EEPROM:1',
            'Cap:AUTOREPORT_TEMP:1',
            'Cap:AUTOREPORT_SD_STATUS:0',
            'Cap:SDCARD:1',
            'Cap:AUTOREPORT_POS:0',
            'Cap:AUTOLEVEL:1',
            'Cap:Z_PROBE:1',
            'Cap:LEVELING_DATA:1',
            'Cap:BABYSTEPPING:1',
            'Cap:SOFTWARE_POWER:0',
            'Cap:TOGGLE_LIGHTS:0',
            'Cap:EMERGENCY_PARSER:1',
            'Cap:CHAMBER_TEMPERATURE:0',
            'ok',
        ]
        return '\r\n'.join(caps) + '\r\n'

    # ------------------------------------------------------------------ #
    # Klipper commands
    # ------------------------------------------------------------------ #
    def cmd_M300(self, gcmd):
        # The TFT plays "M300 S<Hz> P<ms>" lines on its buzzer (parseACK).
        hz = gcmd.get_int('S', 260, minval=0)
        ms = gcmd.get_int('P', 1000, minval=0)
        self._send('M300 S%d P%d\r\n' % (hz, ms))

    # ------------------------------------------------------------------ #
    # Helpers
    # ------------------------------------------------------------------ #
    def _param(self, text, letter):
        letter = letter.upper()
        for tok in text.split()[1:]:
            if tok[:1].upper() == letter:
                try:
                    return float(tok[1:])
                except ValueError:
                    return None
        return None


def load_config(config):
    return TftBridge(config)
