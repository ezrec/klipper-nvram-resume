# SPDX-License-Identifier: MIT
#
# klipper-nvram-resume: power-loss recovery for Klipper, with the recovery
# state in I2C non-volatile memory instead of on the SD card.
#
# The SD card can't be trusted during an outage, so all recovery state lives
# in an I2C FRAM (e.g. Adafruit #1895, MB85RC256V, 32 KB at 0x50 on
# /dev/i2c-1, 400 kHz). The layout also suits a 32 KB I2C EEPROM (set
# page_size).
#
# Layout (little-endian, every record ends in a CRC32 of the bytes before):
#   0x0000  print record, written when a print starts and when it ends:
#           'NvR1' start_age:u32 filament:16s len:u16 filename[len]
#           An empty filename means "no print". filament is the slicer's
#           filament_type (e.g. PCTG), the key into the adhesion table.
#   0x0440  ring of 256 progress records, 64 bytes each, written in turn
#           once a second and after every Z change (wear leveling):
#           age:u32 offset:u40 flags:u8 (2 reserved bytes) x y z
#           extruder bed fan speed flow pa accel z_offset e (f32 each)
#           crc32. Reserved bytes are written as zero.
#           age increases by one per record; the highest valid age is the
#           newest, and the next record goes in the slot after it. Records
#           with age >= start_age belong to the current print.
# offset is the start of the first G-code line whose moves have not finished
# executing (toolhead lookahead callbacks), so a resume replays ~1 s at most.
# The other fields are Klipper's live state when the parser was at offset
# (G-code position, heater targets, fan, M220/M221 factors, pressure
# advance, max_accel, SET_GCODE_OFFSET Z), so UI overrides survive too.
# A move transform also records each Z change from the file: upward ones as
# soon as the move has run, downward ones just before it starts. So the
# recorded Z is the nozzle's real height except during a Z move, and never
# above it: macros can trust Z even with Z hop.
#
# Each write commits on its last CRC byte: cut short, a record is simply
# invalid, so recovery sees either the state before the write or after it.
#
# At klippy:ready (after a power cut, a Klipper restart or a crash alike; a
# human who restarts Klipper mid-print can cancel it), the newest record of
# a recorded print is read and the user's NVRAM_RESUME_BED_WARM or
# NVRAM_RESUME_BED_COLD macro is run (with the recorded state as parameters),
# depending on whether the bed is still at the filament's adhesion
# temperature. NVRAM_RESUME_BED_WARM ends with NVRAM_RESUME_PRINT;
# NVRAM_RESUME_BED_COLD with NVRAM_RESUME_CLEAR; the module warns if a
# macro calls neither. NVRAM_RESUME_PRINT works from the stored record at
# any time (never homing), so a print can also be rescued by hand. A
# resume keeps the same print record and just adds progress.
#
# Install: see README.md (install.sh links this file into klippy/extras/).
#
# vim: set shiftwidth=4 expandtab:
import collections, fcntl, logging, os, re, struct, time, zlib

PRINT_ADDR = 0x0000
PRINT_HDR = struct.Struct('<4sI16sH')
MAGIC = b'NvR1'
MAX_NAME = 1024
RING_BASE = 0x0440           # after the largest print record, page aligned
RING_LEN = 256
# flags is a byte (FLAGS: bit 0 G90, bit 1 M82, as in gcode_move's status);
# the rest are f32.
FIELDS = ('flags', 'x', 'y', 'z', 'extruder', 'bed', 'fan', 'speed',
          'flow', 'pa', 'accel', 'z_offset', 'e')
RECORD = struct.Struct('<I5sB2x%df' % (len(FIELDS) - 1))
FLAGS = ('absolute_coordinates', 'absolute_extrude')
MAX_OFFSET = 1 << 40         # 1 TB of G-code
REC_SIZE = RECORD.size + 4   # 64: one 24LC256 page
MEM_SIZE = 32768
I2C_SLAVE = 0x0703
I2C_MAX = 8192               # i2c-dev's per-read() limit
WAKE_MARGIN = 0.005          # s after a Z move's end before recording it
Z_GAP = 0.05                 # s between Z-triggered writes (vase mode: 20/s)
Z_LEAD = 0.025               # s before a downward Z move to record it


def chunks(addr, data, page):
    """Split a write so no piece crosses a page boundary (page 0: one)."""
    while data:
        n = page - addr % page if page else len(data)
        yield addr, data[:n]
        addr, data = addr + n, data[n:]


class I2CMem:
    """FRAM/EEPROM through i2c-dev: a 2-byte address, then data."""
    def __init__(self, bus, addr, page_size=0):
        self.fd = os.open('/dev/i2c-%d' % bus, os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, addr)
        self.page = page_size

    def _io(self, op):
        # An EEPROM NAKs while a page write is in progress (~5 ms).
        deadline = time.monotonic() + (0.02 if self.page else 0.)
        while True:
            try:
                return op()
            except OSError:
                if time.monotonic() > deadline:
                    raise
                time.sleep(0.001)

    def read(self, addr, n):
        # i2c-dev returns at most 8192 bytes per read(), silently.
        out = b''
        while len(out) < n:
            a = addr + len(out)
            self._io(lambda: os.write(self.fd, a.to_bytes(2, 'big')))
            d = self._io(lambda: os.read(self.fd, min(n - len(out), I2C_MAX)))
            if not d:
                raise OSError('nvram_resume: empty read at 0x%04x' % (a,))
            out += d
        return out

    def write(self, addr, data):
        for a, d in chunks(addr, data, self.page):
            self._io(lambda: os.write(self.fd, a.to_bytes(2, 'big') + d))


def _crc(data):
    return struct.pack('<I', zlib.crc32(data))


def put_record(mem, slot, age, offset, vals):
    if not 0 <= offset < MAX_OFFSET:
        raise ValueError('offset %d does not fit in 40 bits' % offset)
    rec = RECORD.pack(age, offset.to_bytes(5, 'little'), *vals)
    mem.write(RING_BASE + slot * REC_SIZE, rec + _crc(rec))


def read_ring(mem):
    """[(age, offset, slot, vals)] of the intact records, newest first."""
    data = mem.read(RING_BASE, RING_LEN * REC_SIZE)
    out = []
    for slot in range(RING_LEN):
        rec = data[slot * REC_SIZE:(slot + 1) * REC_SIZE]
        if rec[RECORD.size:] == _crc(rec[:RECORD.size]):
            age, off, *vals = RECORD.unpack(rec[:RECORD.size])
            out.append((age, int.from_bytes(off, 'little'), slot,
                        tuple(vals)))
    return sorted(out, key=lambda r: r[0], reverse=True)


def put_print(mem, start_age, name, filament=''):
    name = name.encode()
    if len(name) > MAX_NAME:
        raise ValueError('filename longer than %d bytes' % MAX_NAME)
    rec = PRINT_HDR.pack(MAGIC, start_age, filament.encode()[:16],
                         len(name)) + name
    mem.write(PRINT_ADDR, rec + _crc(rec))


def get_print(mem):
    """(start_age, name, filament), or None if blank or torn."""
    hdr = mem.read(PRINT_ADDR, PRINT_HDR.size)
    magic, start_age, filament, n = PRINT_HDR.unpack(hdr)
    if magic != MAGIC or n > MAX_NAME:
        return None
    rest = mem.read(PRINT_ADDR + PRINT_HDR.size, n + 4)
    if rest[n:] != _crc(hdr + rest[:n]):
        return None
    return (start_age, rest[:n].decode(errors='replace'),
            filament.rstrip(b'\0').decode(errors='replace'))


class Store:
    """The FRAM state machine: what gets written, and what it means."""
    def __init__(self, mem):
        self.mem = mem
        ring = read_ring(mem)
        # The next record goes after the newest valid one, overwriting any
        # record a power cut tore.
        self.age, self.slot = (ring[0][0], ring[0][2]) if ring \
            else (0, RING_LEN - 1)

    def progress(self, offset, vals):
        # ponytail: age is u32, ~136 years at 1 Hz; no wraparound handling.
        self.age += 1
        self.slot = (self.slot + 1) % RING_LEN
        put_record(self.mem, self.slot, self.age, offset, vals)

    def begin(self, name, filament):
        # Every older record predates start_age, so a leftover print's
        # progress can never be read as this one's.
        put_print(self.mem, self.age + 1, name, filament)

    def clear(self):
        put_print(self.mem, self.age + 1, '')

    def resolve(self, path_of):
        """(name, filament, offset, state) of the recorded print, or a
        reason string."""
        rec = get_print(self.mem)
        if rec is None or not rec[1]:
            return 'no print recorded'
        start, name, filament = rec
        for age, off, slot, vals in read_ring(self.mem):
            if age < start:
                break
            if valid_offset(path_of(name), off):
                return name, filament, off, state(vals)
        return 'no valid progress for %s (since age %d)' % (name, start)


def valid_offset(path, offset):
    """Offsets always land on a line start; anything else is corrupt."""
    try:
        with open(path, 'rb') as f:
            if offset > os.fstat(f.fileno()).st_size:
                return False
            if offset == 0:
                return True
            f.seek(offset - 1)
            return f.read(1) == b'\n'
    except OSError:
        return False


def filament_type(path):
    """The slicer's filament_type from the settings block at the end of the
    file (OrcaSlicer, PrusaSlicer, SuperSlicer and Bambu Studio write one;
    the first one, for a multi-filament print), or ''."""
    try:
        with open(path, 'rb') as f:
            f.seek(max(0, os.fstat(f.fileno()).st_size - 65536))
            tail = f.read().decode(errors='replace')
    except OSError:
        return ''
    m = re.search(r'^; filament_type = ([^;\n]+)', tail, re.M)
    return m.group(1).strip().upper() if m else ''


def state(vals):
    """A record's values as a dict, with flags split into FLAGS (0/1)."""
    st = dict(zip(FIELDS, vals))
    flags = st.pop('flags')
    st.update((k, flags >> i & 1) for i, k in enumerate(FLAGS))
    return st


def macro_call(name, st):
    """The G-code line that hands the recorded state to a user macro."""
    return name + ''.join(' %s=%.7g' % (k.upper(), st[k]) for k in sorted(st))


class NVRAMResume:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        self.i2c_bus = config.getint('i2c_bus', 1)
        self.i2c_address = int(config.get('i2c_address', '0x50'), 0)
        # 0 for FRAM; the page size (e.g. 64 for a 24LC256) for an EEPROM.
        self.page_size = config.getint('page_size', 0, minval=0)
        self.period = config.getfloat('period', 1., above=0.)
        self.margin = config.getfloat('adhesion_margin', 15.)
        self.adhesion = {}
        for item in config.getlist('adhesion', ('PLA:40', 'PETG:55',
                                                'PCTG:55', 'ABS:85',
                                                'ASA:85')):
            k, v = item.split(':')
            self.adhesion[k.strip().upper()] = float(v)
        self.store = None
        self.file = None         # the print the stored record describes
        self.written = None
        self.samples = collections.deque()
        self.last_write = 0.     # reactor time of the newest record
        self.acted = False       # PRINT or CLEAR has run since startup
        self.printer.register_event_handler('klippy:ready', self._ready)
        for name, desc in (
                ('NVRAM_RESUME_STATUS', 'Show power-loss recovery state'),
                ('NVRAM_RESUME_CLEAR', 'Forget the power-loss record'),
                ('NVRAM_RESUME_PRINT', 'Continue the recovered print file')):
            self.gcode.register_command(name, getattr(self, 'cmd_' + name),
                                        desc=desc)

    # --- startup
    def _ready(self):
        try:
            self.store = Store(I2CMem(self.i2c_bus, self.i2c_address,
                                      self.page_size))
        except OSError as e:
            logging.warning('nvram_resume: no memory at i2c-%d 0x%02x (%s);'
                            ' disabled', self.i2c_bus, self.i2c_address, e)
            return
        lookup = self.printer.lookup_object
        self.sdcard = lookup('virtual_sdcard')
        self.print_stats = lookup('print_stats')
        self.toolhead = lookup('toolhead')
        self.mcu = lookup('mcu')
        self.gcode_move = lookup('gcode_move')
        self.extruder = lookup('extruder')
        self.bed = lookup('heater_bed', None)
        if self.bed is None:
            # ponytail: the resume/abort decision needs a heated bed.
            logging.warning('nvram_resume: no [heater_bed]; disabled')
            self.store = None
            return
        self.fan = lookup('fan', None)
        # Above bed_mesh (so Z is the G-code's, not the mesh's); transforms
        # added later (exclude_object, tuning_tower) chain on top of it.
        self.last_z = None
        self.next_transform = self.gcode_move.set_move_transform(self,
                                                                 force=True)
        # Let the bed thermistor report before deciding.
        self.reactor.register_timer(self._recover,
                                    self.reactor.monotonic() + 2.)
        self.next_tick = self.reactor.NOW
        self.timer = self.reactor.register_timer(self._tick, self.next_tick)

    def _path(self, name):
        return os.path.join(self.sdcard.sdcard_dirname, name)

    def _recover(self, eventtime):
        try:
            rec = self.store.resolve(self._path)
        except OSError:
            logging.exception('nvram_resume: read failed')
            return self.reactor.NEVER
        if isinstance(rec, str):
            logging.info('nvram_resume: %s', rec)
            return self.reactor.NEVER
        name, filament, off, st = rec
        logging.info('nvram_resume: %s (%s) @%d %s', name, filament, off,
                     st)
        if st['extruder'] <= 0.:
            self._clear()
            self.gcode.respond_info('nvram_resume: %s had not started'
                                    ' heating; nothing to recover' % (name,))
            return self.reactor.NEVER
        bed = self.bed.get_status(eventtime)['temperature']
        need = self.adhesion.get(filament, st['bed'] - self.margin)
        resume = bed >= need
        macro = 'NVRAM_RESUME_' + ('BED_WARM' if resume else 'BED_COLD')
        self.gcode.respond_info(
            'nvram_resume: %s at byte %d: bed %.1f C, %s needs %.1f C: %s'
            % (name, off, bed, filament or '?', need, macro))
        if macro not in self.gcode.ready_gcode_handlers:
            self.gcode.respond_info('nvram_resume: no [gcode_macro %s];'
                                    ' record kept' % (macro,))
            return self.reactor.NEVER
        line = macro_call(macro, st)

        def run(e):
            try:
                self.gcode.run_script(line)
            except Exception:
                pass             # gcode has already reported it
            if not self.acted:
                self.gcode.respond_info(
                    'nvram_resume: %s finished without NVRAM_RESUME_PRINT or'
                    ' NVRAM_RESUME_CLEAR; the record is kept and recovery'
                    ' runs again at the next Klipper start. Run'
                    ' NVRAM_RESUME_PRINT to continue the print, or'
                    ' NVRAM_RESUME_CLEAR to forget it.' % (macro,))
        self.reactor.register_callback(run)
        return self.reactor.NEVER

    # --- while printing
    def _clear(self):
        self.store.clear()
        self.file = None

    def _snapshot(self, eventtime):
        gm = self.gcode_move.get_status(eventtime)
        ex = self.extruder.get_status(eventtime)
        p = gm['gcode_position']
        fan = self.fan.get_status(eventtime)['speed'] if self.fan else 0.
        flags = sum(bool(gm[k]) << i for i, k in enumerate(FLAGS))
        return (flags, p.x, p.y, p.z, ex['target'],
                self.bed.get_status(eventtime)['target'], fan,
                gm['speed_factor'], gm['extrude_factor'],
                ex['pressure_advance'], self.toolhead.max_accel,
                gm['homing_origin'].z, p.e)

    def _sample(self, eventtime, lead=0., gap=None):
        """Queue the parser's state, to be written once its moves have run.
        The parser is at the reported position right now, so the snapshot
        matches it; the callback fires with the end time of the last
        queued move, i.e. when everything before that position has run.
        A Z change (gap not None) wakes the timer for it, lead seconds
        before that time, and at least gap after the last write."""
        sd = self.sdcard
        # Inside a file line (ticks mostly land in a G1's toolhead pause),
        # the G-code state already includes that line: resume after it.
        # ponytail: mid-macro, the rest of that macro is skipped on resume.
        pos = sd.next_file_position if sd.cmd_from_sd else sd.file_position
        s = (pos, self._snapshot(eventtime))

        def done(pt):
            due = pt - lead
            # Queued samples due no sooner are older: this one replaces them.
            while self.samples and self.samples[-1][0] >= due:
                self.samples.pop()
            self.samples.append((due, s, gap))
            if gap is not None:
                self._wake(self._when(due, gap))
        self.toolhead.register_lookahead_callback(done)

    def _when(self, pt, gap):
        """The reactor time just after print time pt, but at least gap
        after the last write."""
        now = self.reactor.monotonic()
        return max(now + pt - self.mcu.estimated_print_time(now)
                   + WAKE_MARGIN, self.last_write + gap)

    def _wake(self, t):
        if t < self.next_tick:
            self.next_tick = t
            self.reactor.update_timer(self.timer, t)

    # --- move transform: record each Z change from the file promptly, so
    # the recorded Z is never above the nozzle: a cut mid-move then resumes
    # a little high, never into the part.
    def get_position(self):
        return self.next_transform.get_position()

    def move(self, newpos, speed):
        z, self.last_z = self.last_z, newpos[2]
        if z == newpos[2] or self.file is None or not self.sdcard.cmd_from_sd:
            self.next_transform.move(newpos, speed)
        elif z is not None and newpos[2] < z:
            # Down: record the new Z just before the move starts.
            self._sample(self.reactor.monotonic(), lead=Z_LEAD, gap=0.)
            self.next_transform.move(newpos, speed)
        else:
            # Up: record it once the move has finished.
            self.next_transform.move(newpos, speed)
            self._sample(self.reactor.monotonic(), gap=Z_GAP)

    def _tick(self, eventtime):
        if self.printer.is_shutdown():
            # A browning-out 24 V rail can shut Klipper down just before
            # the Pi dies; keep the record exactly as it is.
            self.next_tick = self.reactor.NEVER
            return self.next_tick
        try:
            self._update(eventtime)
        except (OSError, ValueError):
            logging.exception('nvram_resume: write failed')
        self.next_tick = eventtime + self.period
        for due, s, gap in self.samples:       # in print-time order
            if gap is not None:
                self.next_tick = min(self.next_tick, self._when(due, gap))
                break
        return self.next_tick

    def _update(self, eventtime):
        state = self.print_stats.state
        if state in ('printing', 'paused') \
                and self.sdcard.current_file is not None:
            fname = self.print_stats.filename
            if len(fname.encode()) > MAX_NAME:
                return      # ponytail: no recovery for >1 KB filenames
            if fname != self.file:
                self.samples.clear()
                self.store.begin(fname, filament_type(self._path(fname)))
                self.file = fname
            if not self.toolhead.special_queuing_state:
                self._sample(eventtime)
            now = self.mcu.estimated_print_time(eventtime)
            best = None
            while self.samples and self.samples[0][0] <= now:
                best = self.samples.popleft()[1]
            if best is not None and best[0] != self.written:
                self.store.progress(*best)
                self.written = best[0]
                self.last_write = eventtime
        elif self.file is not None and state in ('complete', 'cancelled'):
            # Not 'error': an outage can raise one in the last milliseconds.
            self._clear()

    # --- commands
    def cmd_NVRAM_RESUME_STATUS(self, gcmd):
        if self.store is None:
            raise gcmd.error('nvram_resume: disabled (see klippy.log)')
        mem = self.store.mem
        gcmd.respond_info('print %s\nnewest records %s\n%s' % (
            get_print(mem), read_ring(mem)[:2],
            self.store.resolve(self._path)))

    def cmd_NVRAM_RESUME_CLEAR(self, gcmd):
        if self.store is not None:
            self._clear()
        self.acted = True

    def cmd_NVRAM_RESUME_PRINT(self, gcmd):
        # Works from the stored record at any time, so a print can also be
        # rescued by hand: tape the part down, reheat, home, then run this.
        if self.store is None:
            raise gcmd.error('nvram_resume: disabled (see klippy.log)')
        if self.print_stats.state in ('printing', 'paused'):
            raise gcmd.error('nvram_resume: a print is already running')
        rec = self.store.resolve(self._path)
        if isinstance(rec, str):
            raise gcmd.error('nvram_resume: nothing to continue: ' + rec)
        name, filament, off, st = rec
        eventtime = self.reactor.monotonic()
        homed = self.toolhead.get_status(eventtime)['homed_axes']
        missing = [a.upper() for a in 'xyz' if a not in homed]
        if missing:
            raise gcmd.error(
                'nvram_resume: not continuing %s: %s not homed.'
                ' NVRAM_RESUME_PRINT never homes, since homing Z could drive'
                ' the nozzle into the print. Home X and Y (G28 X Y), and set'
                ' Z from the record (SET_KINEMATIC_POSITION Z=%.3f'
                ' SET_HOMED=Z) or home it if that is safe on this printer.'
                ' Restore temperatures and the rest (NVRAM_RESUME_STATUS shows'
                ' the record), then run NVRAM_RESUME_PRINT again.'
                % (name, ' '.join(missing), st['z'] + st['z_offset']))
        self.file = name         # the resumed print keeps this record
        gcmd.respond_info('nvram_resume: continuing %s from byte %d'
                          % (name, off))
        self.gcode.run_script_from_command(
            'M23 %s\nM26 S%d\nM24' % (name, off))
        self.acted = True


def load_config(config):
    return NVRAMResume(config)

