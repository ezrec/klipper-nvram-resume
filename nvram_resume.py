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
#           'PLR4' start_age:u32 filament:16s len:u16 filename[len]
#           An empty filename means "no print". filament is the slicer's
#           filament_type (e.g. PCTG), the key into the adhesion table.
#   0x0440  ring of 256 progress records, 64 bytes each, written in turn
#           once a second (wear leveling):
#           age:u32 offset:u40 (3 reserved bytes) x y z extruder bed fan
#           speed flow pa accel z_offset (f32 each) (4 reserved bytes)
#           crc32. Reserved bytes are written as zero.
#           age increases by one per record; the highest valid age is the
#           newest, and the next record goes in the slot after it. Records
#           with age >= start_age belong to the current print.
# offset is the start of the first G-code line whose moves have not finished
# executing (toolhead lookahead callbacks), so a resume replays ~1 s at most.
# The other fields are Klipper's live state when the parser was at offset
# (G-code position, heater targets, fan, M220/M221 factors, pressure
# advance, max_accel, SET_GCODE_OFFSET Z), so UI overrides survive too.
#
# Each write commits on its last CRC byte: cut short, a record is simply
# invalid, so recovery sees either the state before the write or after it.
#
# At klippy:ready (after a power cut, a Klipper restart or a crash alike; a
# human who restarts Klipper mid-print can cancel it), the newest record of
# a recorded print is read and resume_gcode or abort_gcode is run depending
# on whether the bed is still at the filament's adhesion temperature. A
# resume keeps the same print record and just adds progress.
#
# Install: see README.md (install.sh links this file into klippy/extras/).
#
# vim: set shiftwidth=4 expandtab:
import collections, fcntl, logging, os, re, struct, time, zlib

PRINT_ADDR = 0x0000
PRINT_HDR = struct.Struct('<4sI16sH')
MAGIC = b'PLR4'
MAX_NAME = 1024
RING_BASE = 0x0440           # after the largest print record, page aligned
RING_LEN = 256
FIELDS = ('x', 'y', 'z', 'extruder', 'bed', 'fan', 'speed', 'flow', 'pa',
          'accel', 'z_offset')
RECORD = struct.Struct('<I5s3x%df4x' % len(FIELDS))
MAX_OFFSET = 1 << 40         # 1 TB of G-code
REC_SIZE = RECORD.size + 4   # 64: one 24LC256 page
MEM_SIZE = 32768
I2C_SLAVE = 0x0703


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
        self._io(lambda: os.write(self.fd, addr.to_bytes(2, 'big')))
        return self._io(lambda: os.read(self.fd, n))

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
                return name, filament, off, dict(zip(FIELDS, vals))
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


# Templates get params: X Y Z EXTRUDER BED FAN SPEED FLOW PA ACCEL Z_OFFSET
# (floats; G-code coordinates, FAN 0..1, SPEED/FLOW as factors) plus FILE,
# FILAMENT, OFFSET and HOME_AXES ('xy' or 'xyz', from the config). The
# toolhead's real Z is Z + Z_OFFSET. With HOME_AXES 'xy', Z isn't homed: the
# recorded Z is trusted (the axis must hold unpowered). With 'xyz' (deltas,
# Z-max endstops: homing moves away from the print) everything is homed.
DEFAULT_RESUME = """
M117 Power loss: reheating bed
M190 S{params.BED}
M117 Power loss: reheating nozzle
M109 S{params.EXTRUDER}
M83
G1 E-1 F1800
{% if 'z' in params.HOME_AXES %}
G28
{% else %}
SET_KINEMATIC_POSITION Z={params.Z + params.Z_OFFSET} SET_HOMED=Z
G91
G1 Z{[2, printer.toolhead.axis_maximum.z - params.Z - params.Z_OFFSET]|min} F600
G90
G28 X Y
{% endif %}
SET_GCODE_OFFSET Z={params.Z_OFFSET}
{% if 'bed_mesh' in printer and 'default' in printer.bed_mesh.profiles %}
BED_MESH_PROFILE LOAD=default
{% endif %}
M106 S{(params.FAN * 255)|round|int}
M220 S{params.SPEED * 100}
M221 S{params.FLOW * 100}
SET_PRESSURE_ADVANCE ADVANCE={params.PA}
SET_VELOCITY_LIMIT ACCEL={params.ACCEL}
G1 Z{[params.Z + 2, printer.toolhead.axis_maximum.z - params.Z_OFFSET]|min} F600
G1 X{params.X} Y{params.Y} F6000
G1 Z{params.Z} F600
G1 E1 F1800
M117 Power loss: resuming
NVRAM_RESUME_CONTINUE
"""

DEFAULT_ABORT = """
M117 Power loss: freeing nozzle
M109 S{params.EXTRUDER}
M83
G1 E-5 F1800
{% if 'z' in params.HOME_AXES %}
G28
{% else %}
SET_KINEMATIC_POSITION Z={params.Z + params.Z_OFFSET} SET_HOMED=Z
G91
G1 Z{[10, printer.toolhead.axis_maximum.z - params.Z - params.Z_OFFSET]|min} F600
G90
G28 X Y
SET_KINEMATIC_POSITION CLEAR_HOMED=Z
{% endif %}
M104 S0
M140 S0
M107
NVRAM_RESUME_CLEAR
M117 Power loss: print aborted
"""


class NVRAMResume:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        gcode_macro = self.printer.load_object(config, 'gcode_macro')
        # The default resume trusts (or homes) Z and then goes back to the
        # recorded Z. A homing_override with set_position_z resets Z on every
        # G28, G28 X Y included, so that would send the toolhead (or a belt
        # printer's belt) by the whole recorded Z. Abort only, unless the
        # user wrote a resume_gcode for this printer.
        self.resume_blocked = None
        if config.get('resume_gcode', None) is None \
                and config.has_section('homing_override') \
                and config.getsection('homing_override').get(
                    'set_position_z', None) is not None:
            self.resume_blocked = (
                '[homing_override] set_position_z resets Z on every G28, so'
                ' the default resume_gcode is unsafe; write a resume_gcode'
                ' for this printer to enable resuming')
        self.resume_gcode = gcode_macro.load_template(
            config, 'resume_gcode', DEFAULT_RESUME)
        self.abort_gcode = gcode_macro.load_template(
            config, 'abort_gcode', DEFAULT_ABORT)
        self.i2c_bus = config.getint('i2c_bus', 1)
        self.i2c_address = int(config.get('i2c_address', '0x50'), 0)
        # 0 for FRAM; the page size (e.g. 64 for a 24LC256) for an EEPROM.
        self.page_size = config.getint('page_size', 0, minval=0)
        self.period = config.getfloat('period', 1., above=0.)
        # Axes homed at power-up; the rest are trusted to have held still.
        self.home_axes = ''.join(
            a for a in 'xyz' if a in config.get('home_axes', 'xy').lower())
        if self.home_axes not in ('xy', 'xyz'):
            raise config.error('nvram_resume: home_axes must be xy or xyz')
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
        self.pending = None      # (file, offset) for NVRAM_RESUME_CONTINUE
        self.printer.register_event_handler('klippy:ready', self._ready)
        for name, desc in (
                ('NVRAM_RESUME_STATUS', 'Show power-loss recovery state'),
                ('NVRAM_RESUME_CLEAR', 'Forget the power-loss record'),
                ('NVRAM_RESUME_CONTINUE', 'Continue the recovered print')):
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
        if self.resume_blocked:
            logging.warning('nvram_resume: %s', self.resume_blocked)
        # Let the bed thermistor report before deciding.
        self.reactor.register_timer(self._recover,
                                    self.reactor.monotonic() + 2.)
        self.reactor.register_timer(self._tick, self.reactor.NOW)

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
        resume = bed >= need and not self.resume_blocked
        if bed >= need and self.resume_blocked:
            self.gcode.respond_info('nvram_resume: not resuming: %s'
                                    % (self.resume_blocked,))
        if resume:
            self.pending = (name, off)
            self.file = name     # the resumed print keeps this record
        tmpl = self.resume_gcode if resume else self.abort_gcode
        self.gcode.respond_info(
            'nvram_resume: %s at byte %d: bed %.1f C, %s needs %.1f C: %s'
            % (name, off, bed, filament or '?', need,
               'resuming' if resume else 'aborting'))

        def run(e):
            ctx = tmpl.create_template_context()
            ctx['params'] = dict({k.upper(): v for k, v in st.items()},
                                 FILE=name, FILAMENT=filament, OFFSET=off,
                                 HOME_AXES=self.home_axes)
            self.gcode.run_script(tmpl.render(ctx))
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
        return (p.x, p.y, p.z, ex['target'],
                self.bed.get_status(eventtime)['target'], fan,
                gm['speed_factor'], gm['extrude_factor'],
                ex['pressure_advance'], self.toolhead.max_accel,
                gm['homing_origin'].z)

    def _tick(self, eventtime):
        if self.printer.is_shutdown():
            # A browning-out 24 V rail can shut Klipper down just before
            # the Pi dies; keep the record exactly as it is.
            return self.reactor.NEVER
        try:
            self._update(eventtime)
        except (OSError, ValueError):
            logging.exception('nvram_resume: write failed')
        return eventtime + self.period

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
                # The parser is at pos right now, so the snapshot matches
                # it. The callback fires with the end time of the last
                # queued move, i.e. when everything before pos has run.
                pos = self.sdcard.file_position
                vals = self._snapshot(eventtime)
                self.toolhead.register_lookahead_callback(
                    lambda pt, s=(pos, vals): self.samples.append((pt, s)))
            now = self.mcu.estimated_print_time(eventtime)
            best = None
            while self.samples and self.samples[0][0] <= now:
                best = self.samples.popleft()[1]
            if best is not None and best[0] != self.written:
                self.store.progress(*best)
                self.written = best[0]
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
        self.pending = None

    def cmd_NVRAM_RESUME_CONTINUE(self, gcmd):
        if self.pending is None:
            raise gcmd.error('nvram_resume: nothing to continue')
        fname, off = self.pending
        self.pending = None
        self.gcode.run_script_from_command(
            'M23 %s\nM26 S%d\nM24' % (fname, off))


def load_config(config):
    return NVRAMResume(config)

