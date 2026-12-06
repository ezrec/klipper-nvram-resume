#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
#
# Self-check for nvram_resume.py: record layout, and power cut after
# every byte of each write sequence. Run: python3 test_nvram_resume.py
#
# vim: set shiftwidth=4 expandtab:
import os
import tempfile

from nvram_resume import *

class PowerCut(Exception):
    pass

class FakeMem:
    """Memory that loses power after `budget` more bytes are written."""
    def __init__(self, fill=0, b=None):
        self.b = bytearray(b) if b is not None \
            else bytearray([fill]) * MEM_SIZE
        self.budget = None
        self.written = 0

    def read(self, addr, n):
        return bytes(self.b[addr:addr + n])

    def write(self, addr, data):
        n = len(data)
        if self.budget is not None and n > self.budget:
            n = self.budget
            self.b[addr:addr + n] = data[:n]
            self.budget = 0
            raise PowerCut()
        self.b[addr:addr + n] = data
        self.written += n
        if self.budget is not None:
            self.budget -= n

def S(i):
    """A distinct state per i, exact in float32."""
    return (i % 4, i + .5, i + .25, i * .125, 245., 70., .5, 1.25, .875,
            .03125, 2400., -.0625, i * 1000. + .75)

# --- layout
assert list(chunks(60, b'x' * 10, 64)) == [(60, b'xxxx'), (64, b'x' * 6)]
assert list(chunks(60, b'x' * 10, 0)) == [(60, b'x' * 10)]
assert REC_SIZE == 64 and RING_BASE % 64 == 0
assert PRINT_HDR.size + MAX_NAME + 4 <= RING_BASE
assert RING_BASE + RING_LEN * REC_SIZE <= MEM_SIZE

gcode = ('PRINT_START EXTRUDER_TEMP=245 BED_TEMP=70\n'
         'G1 Z0.4 F600\nG1 X10 Y20 E1\nG1 Z0.8\nG1 X30.5 Y40 E2\n'
         'G1 X99 Y99 E3\nG1 X1 Y1 E1\nG1 X2 Y2 E1\nG1 X3 Y3 E1\n'
         'G1 X4 Y4 E1\nG1 X5 Y5 E1\n'
         '; filament_type = PCTG;PLA\n')
with tempfile.NamedTemporaryFile('w', suffix='.gcode',
                                 delete=False) as f:
    f.write(gcode)
path_of = lambda name: f.name
L = [0] + [i + 1 for i, c in enumerate(gcode[:-1]) if c == '\n']
assert all(valid_offset(f.name, o) for o in L)
assert not valid_offset(f.name, L[3] + 1)
assert not valid_offset(f.name, len(gcode) + 1)
assert filament_type(f.name) == 'PCTG'
assert filament_type('/nonexistent') == ''

def want(name, i, filament='PCTG'):
    return name, filament, L[i], state(S(i))

# --- every field and a >4 GB offset survive a round trip; the
#     reserved bytes stay zero; offsets past 40 bits are refused.
m = FakeMem()
put_record(m, 5, 7, 5 * 2 ** 30 + 3, S(9))
assert read_ring(m) == [(7, 5 * 2 ** 30 + 3, 5, S(9))]
put_record(m, 6, 8, MAX_OFFSET - 1, S(9))
assert read_ring(m)[0][:2] == (8, MAX_OFFSET - 1)
rec = m.b[RING_BASE + 6 * REC_SIZE:RING_BASE + 7 * REC_SIZE]
assert rec[9] == 1 and rec[10:12] == b'\0' * 2
try:
    put_record(m, 6, 9, MAX_OFFSET, S(9))
    assert False, 'offset past 40 bits accepted'
except ValueError:
    pass
st = state((2,) + S(0)[1:])                  # bit 1 only: G91 with M82
assert (st['absolute_coordinates'], st['absolute_extrude']) == (0, 1), st
assert 'flags' not in st and macro_call('M', st).split()[1:3] == \
    ['ABSOLUTE_COORDINATES=0', 'ABSOLUTE_EXTRUDE=1']
put_print(m, 3, 'a b.gcode', 'PCTG')
assert get_print(m) == (3, 'a b.gcode', 'PCTG')

# --- blank parts: FRAM ships zeroed, EEPROM erased to 0xff
for fill in (0x00, 0xff):
    s = Store(FakeMem(fill))
    assert s.resolve(path_of) == 'no print recorded'
    assert (s.age, s.slot) == (0, RING_LEN - 1)

def cut_everywhere(setup, op):
    """Run op on the state setup left, with power cut after every
    possible number of written bytes; yield (n, total, what a
    rebooted Store recovers, the memory)."""
    base = FakeMem()
    setup(Store(base))
    probe = FakeMem(b=base.b)
    op(Store(probe))
    total = probe.written
    assert total > 0
    for n in range(total + 1):
        m = FakeMem(b=base.b)
        m.budget = n
        try:
            op(Store(m))
            assert n == total
        except PowerCut:
            assert n < total
        m.budget = None
        yield n, total, Store(m).resolve(path_of), m

def mid_print(s):
    s.begin('a', 'PCTG')
    s.progress(L[2], S(2))
    s.progress(L[3], S(3))

# 1. torn progress record: the previous one, every field of it, stands
#    until the last byte.
for n, total, got, m in cut_everywhere(
        mid_print, lambda s: s.progress(L[4], S(4))):
    assert got == want('a', 4 if n == total else 3), (n, got)

# 2. same with a full ring, so the slot being torn held a valid older
#    record; after the reboot the next record goes into the torn slot.
def long_print(s):
    s.begin('a', 'PCTG')
    for i in range(RING_LEN + 44):
        s.progress(L[i % 8], S(i % 8))
last = (RING_LEN + 43) % 8
for n, total, got, m in cut_everywhere(
        long_print, lambda s: s.progress(L[9], S(9))):
    assert got == want('a', 9 if n == total else last), (n, got)
    s = Store(m)
    torn_slot = (s.slot + 1) % RING_LEN
    s.progress(L[10], S(10))
    assert s.resolve(path_of) == want('a', 10)
    ages = [r[0] for r in read_ring(m)]
    assert len(ages) == len(set(ages)) == RING_LEN, n
    if n < total:
        assert s.slot == torn_slot

# 3. a new print over a cleared record: nothing to recover either way.
def cleared(s):
    mid_print(s)
    s.clear()
for n, total, got, m in cut_everywhere(cleared,
                                       lambda s: s.begin('b', 'PLA')):
    assert got == ('no print recorded' if n < total
                   else 'no valid progress for b (since age 3)'), got

# 4. a new print over a leftover (never cleared) record. The print
#    record is rewritten in place, so a cut partway through leaves the
#    old print (only while the bytes written so far match it) or no
#    print; then nothing until the new print's first progress record
#    commits. Never the new name with the old print's progress.
def begin_and_progress(s):
    s.begin('b', 'PLA')
    s.progress(L[1], S(1))
rec_len = PRINT_HDR.size + 1 + 4
for n, total, got, m in cut_everywhere(mid_print, begin_and_progress):
    if n < rec_len:
        assert got in (want('a', 3), 'no print recorded'), (n, got)
        assert n > 4 or got == want('a', 3)     # magic is unchanged
    elif n < total:
        assert got == 'no valid progress for b (since age 3)', (n, got)
    else:
        assert got == want('b', 1, 'PLA'), (n, got)

# 5. torn clear: either the print stays recorded (as if power failed
#    just before it ended) or nothing is.
for n, total, got, m in cut_everywhere(mid_print, lambda s: s.clear()):
    assert got in (want('a', 3), 'no print recorded'), (n, got)
    assert n > 4 or got == want('a', 3)

# 6. a resume adds progress to the existing record (no print-record
#    write); a cut before its first record lands recovers the old point.
for n, total, got, m in cut_everywhere(
        mid_print, lambda s: s.progress(L[3], S(3))):
    assert got == want('a', 3), (n, got)

# 7. a CRC-valid offset that isn't a line start falls back to the one
#    before it; records older than the print's start never count.
m = FakeMem()
s = Store(m)
mid_print(s)
s.progress(L[3] + 1, S(4))
assert s.resolve(path_of) == want('a', 3)
s.begin('b', 'PLA')
assert s.resolve(path_of) == 'no valid progress for b (since age 4)'

# 8. EEPROM-style page splitting (32-byte pages split each 64-byte
#    record in two): a cut between pages still never yields a mix.
class PagedMem(FakeMem):
    def write(self, addr, data):
        for a, d in chunks(addr, data, 32):
            FakeMem.write(self, a, d)
base = FakeMem()
mid_print(Store(base))
for n in range(REC_SIZE + 1):
    m = PagedMem(b=base.b)
    m.budget = n
    try:
        Store(m).progress(L[4], S(4))
    except PowerCut:
        pass
    m.budget = None
    got = Store(m).resolve(path_of)
    assert got == want('a', 4 if n == REC_SIZE else 3), (n, got)

# 9. not a torn write, but a flipped bit anywhere in the newest record
#    (any field, or the CRC) must also fall back to the one before.
base = FakeMem()
s = Store(base)
mid_print(s)
s.progress(L[4], S(4))
newest = RING_BASE + s.slot * REC_SIZE
for i in range(REC_SIZE):
    m = FakeMem(b=base.b)
    m.b[newest + i] ^= 0x01
    assert Store(m).resolve(path_of) == want('a', 3), i

# 10. the example macros render (Klipper's config parser and Jinja
#     delimiters) from the parameters nvram_resume passes, with and without
#     a bed mesh, and lifts are capped at axis_maximum.
try:
    import jinja2
except ImportError:
    print('jinja2 not installed; skipping macro rendering checks')
else:
    import configparser
    cfg = configparser.RawConfigParser(strict=False,
                                       inline_comment_prefixes=(';', '#'))
    cfg.read(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          'nvram_resume_macros.cfg'))
    env = jinja2.Environment('{%', '%}', '{', '}')

    def render(macro, printer, **kw):
        st = dict(state(S(3)), **kw)
        line = macro_call('NVRAM_RESUME_' + macro, st)
        name, *args = line.split()
        assert name == 'NVRAM_RESUME_' + macro, line
        params = dict(a.split('=', 1) for a in args)    # strings, as Klipper
        tmpl = cfg.get('gcode_macro ' + name, 'gcode')
        out = env.from_string(tmpl).render(params=params, printer=printer)
        return [l.strip() for l in out.split('\n') if l.strip()]

    toolhead = {'axis_maximum': {'z': 300.}}
    for printer in ({'toolhead': toolhead,
                     'bed_mesh': {'profiles': {'default': {}}}},
                    {'toolhead': toolhead}):
        # trusted Z (S(3): Z=0.375, Z_OFFSET=-0.0625)
        out = render('BED_WARM', printer)
        assert out.index('SET_KINEMATIC_POSITION Z=0.3125 SET_HOMED=Z') \
            < out.index('G1 Z2 F600') < out.index('G28 X Y'), out
        assert ('BED_MESH_PROFILE LOAD=default' in out) \
            == ('bed_mesh' in printer)
        assert 'M106 S128' in out and 'M220 S125.0' in out, out
        assert 'SET_PRESSURE_ADVANCE ADVANCE=0.03125' in out, out
        assert 'M190 S70' in out and 'M109 S245' in out, out
        # approach: above the print, then XY, then down
        assert out.index('G1 Z2.375 F600') \
            < out.index('G1 X3.5 Y3.25 F6000') \
            < out.index('G1 Z0.375 F600'), out
        assert out[-1] == 'NVRAM_RESUME_PRINT', out
        # absolute E (S(3)): back to M82 at the recorded E after the prime
        assert out.index('G1 E1 F1800') < out.index('M82') \
            < out.index('G92 E3000.75') < out.index('NVRAM_RESUME_PRINT'), out
        assert out.count('G91') == 1, out    # only the lift's
        out = render('BED_WARM', printer, absolute_extrude=0)
        assert 'M82' not in out and not any(l.startswith('G92') for l in out)
        # a relative move was running (G91): back to G91 after the last move
        out = render('BED_WARM', printer, absolute_coordinates=0)
        assert out[-3:] == ['G91', 'M117 Power loss: resuming',
                            'NVRAM_RESUME_PRINT'], out
        assert out.count('G91') == 2, out   # the lift's own G91 too
        out = render('BED_COLD', printer)
        assert out.index('G1 Z10 F600') < out.index('G28 X Y') \
            < out.index('SET_KINEMATIC_POSITION CLEAR_HOMED=Z'), out
        assert 'NVRAM_RESUME_CLEAR' in out, out
    out = render('BED_COLD', {'toolhead': toolhead}, z=295.)
    assert 'G1 Z5.0625 F600' in out, out
    out = render('BED_WARM', {'toolhead': toolhead}, z=299.)
    assert 'G1 Z300.0625 F600' in out, out      # axis max minus Z_OFFSET

# 11. NVRAM_RESUME_PRINT works from the stored record (also after BED_COLD
#     or a restart), never homes, and refuses while a print runs; a
#     recovery macro that ends without PRINT or CLEAR gets a warning.
class Obj:
    def __init__(self, **kw):
        self.__dict__.update(kw)

class GCmdError(Exception):
    pass

def klipper(state='standby', homed='xyz', bed=60., macro_does=''):
    nv = NVRAMResume.__new__(NVRAMResume)
    out = Obj(info=[], scripts=[])
    nv.store = Store(FakeMem())
    nv.store.begin(os.path.basename(f.name), 'PCTG')
    nv.store.progress(L[3], S(3))
    nv.file, nv.acted, nv.margin, nv.adhesion = None, False, 15., {'PCTG': 55.}
    nv.sdcard = Obj(sdcard_dirname=os.path.dirname(f.name))
    nv.print_stats = Obj(state=state)
    nv.toolhead = Obj(get_status=lambda e: {'homed_axes': homed})
    nv.bed = Obj(get_status=lambda e: {'temperature': bed})
    nv.reactor = Obj(monotonic=lambda: 0., NEVER=None,
                     register_callback=lambda cb: cb(0.))

    def run_script(line):
        out.scripts.append(line)
        if macro_does == 'error':
            raise GCmdError('heater fault')
        if macro_does:
            getattr(nv, 'cmd_NVRAM_RESUME_' + macro_does)(gcmd)
    nv.gcode = Obj(respond_info=out.info.append, run_script=run_script,
                   run_script_from_command=out.scripts.append,
                   ready_gcode_handlers={'NVRAM_RESUME_BED_WARM': 0,
                                         'NVRAM_RESUME_BED_COLD': 0})
    gcmd = Obj(error=GCmdError, respond_info=out.info.append)
    return nv, gcmd, out

base = os.path.basename(f.name)
nv, gcmd, out = klipper()
nv.cmd_NVRAM_RESUME_PRINT(gcmd)
assert out.scripts == ['M23 %s\nM26 S%d\nM24' % (base, L[3])], out.scripts
assert nv.acted and nv.file == base
for kw, msg in (({'homed': 'xy'}, 'Z not homed'),
                ({'homed': ''}, 'X Y Z not homed'),
                ({'state': 'printing'}, 'already running')):
    nv, gcmd, out = klipper(**kw)
    try:
        nv.cmd_NVRAM_RESUME_PRINT(gcmd)
        assert False, kw
    except GCmdError as e:
        assert msg in str(e), e
        if 'homed' in msg:   # the recorded real Z, for SET_KINEMATIC_POSITION
            assert 'SET_KINEMATIC_POSITION Z=0.312' in str(e), e
    assert not out.scripts and not nv.acted and nv.file is None
nv, gcmd, out = klipper()
nv.store.clear()
try:
    nv.cmd_NVRAM_RESUME_PRINT(gcmd)
    assert False
except GCmdError as e:
    assert 'no print recorded' in str(e), e

warned = lambda out: any('finished without' in l for l in out.info)
for bed, does, warn in ((60., 'PRINT', False), (60., '', True),
                        (60., 'error', True), (20., 'CLEAR', False),
                        (20., '', True)):
    nv, gcmd, out = klipper(bed=bed, macro_does=does)
    nv._recover(0.)
    want_macro = 'NVRAM_RESUME_BED_' + ('WARM' if bed > 55 else 'COLD')
    assert out.scripts[0].startswith(want_macro + ' '), out.scripts
    assert warned(out) == warn, (bed, does, out.info)
    assert (nv.store.resolve(lambda n: f.name) == 'no print recorded') \
        == (does == 'CLEAR')

# 13. while printing: a Z change from the file is recorded as soon as its
#     move has run, not at the next periodic tick; X/Y moves aren't; a
#     sample taken inside a file line resumes after that line (its state
#     already includes it), one taken between lines resumes at the next.
class Printing:
    def __init__(self):
        nv = self.nv = NVRAMResume.__new__(NVRAMResume)
        nv.store = Store(FakeMem())
        nv.file = os.path.basename(f.name)
        nv.store.begin(nv.file, 'PCTG')
        nv.period, nv.written = 1., None
        nv.samples = collections.deque()
        self.now, self.callbacks, self.moves, self.timer = 0., [], [], None
        self.pos = [0., 0., .2, 0.]
        nv.printer = Obj(is_shutdown=lambda: False)
        nv.reactor = Obj(monotonic=lambda: self.now, NEVER=9e9,
                         update_timer=lambda t, w: setattr(self, 'timer', w))
        nv.mcu = Obj(estimated_print_time=lambda e: e)  # print time = clock
        nv.print_stats = Obj(state='printing', filename=nv.file)
        nv.sdcard = Obj(current_file=1, cmd_from_sd=True, file_position=100,
                        next_file_position=120,
                        sdcard_dirname=os.path.dirname(f.name))
        nv.toolhead = Obj(special_queuing_state='', max_accel=2400.,
                          register_lookahead_callback=self.callbacks.append)
        nv.next_transform = Obj(move=lambda p, s: self.moves.append(p),
                                get_position=lambda: self.pos)
        nv.gcode_move = Obj(get_status=lambda e: {
            'gcode_position': Obj(x=self.pos[0], y=self.pos[1],
                                  z=self.pos[2], e=self.pos[3]),
            'absolute_coordinates': True, 'absolute_extrude': False,
            'speed_factor': 1., 'extrude_factor': 1.,
            'homing_origin': Obj(z=0.)})
        nv.extruder = Obj(get_status=lambda e: {'target': 245.,
                                                'pressure_advance': .03})
        nv.bed = Obj(get_status=lambda e: {'target': 70.})
        nv.fan, nv.last_z = None, .2
        nv.next_tick, nv.timer, nv.last_write = 1., 'tick', -1.

    def move(self, x, y, z):
        self.pos = [x, y, z, 0.]
        self.nv.move(list(self.pos), 100.)

    def flush(self, pt):
        """The lookahead queue reaches the toolhead: moves end at pt."""
        cbs, self.callbacks[:] = list(self.callbacks), []
        for cb in cbs:
            cb(pt)

    def newest(self):
        r = read_ring(self.nv.store.mem)
        return (r[0][1], round(r[0][3][3], 3)) if r else None

p = Printing()
p.move(10., 10., .2)                       # X/Y only: nothing queued
assert p.callbacks == [] and p.moves[-1] == [10., 10., .2, 0.]
assert p.nv.get_position() is p.pos
p.move(10., 10., .6)                       # Z hop, inside line 100..120
p.move(20., 10., .6)                       # same Z: no new sample
assert len(p.callbacks) == 1
p.flush(.3)                                # the hop ends at print time .3
assert abs(p.timer - (.3 + WAKE_MARGIN)) < 1e-9, p.timer   # woken early
p.now = .3 + WAKE_MARGIN
nxt = p.nv._tick(p.now)
assert p.newest() == (120, .6), p.newest()  # after the line, at the hop
assert p.nv.last_write == p.now
assert abs(nxt - (p.now + 1.)) < 1e-9, nxt
# Down then up (a hop's descent, then a climb): the descent is recorded
# Z_LEAD before its move starts, so the recorded Z is never above the
# nozzle; the tick is then due again at the climb's end. A queued
# periodic sample due no sooner is replaced by the newer descent.
p.callbacks.clear()                        # the last tick's own sample
p.nv.samples.append((.5, (130, None), None))
p.nv.sdcard.file_position, p.nv.sdcard.next_file_position = 120, 140
p.move(20., 10., .2)                       # down: sampled before the move
assert p.moves[-1] == [20., 10., .2, 0.]
p.nv.sdcard.file_position, p.nv.sdcard.next_file_position = 140, 160
p.move(20., 20., .6)                       # up: sampled after the move
assert len(p.callbacks) == 2
p.callbacks.pop(0)(.5)                     # the descent starts at .5
assert abs(p.timer - (.5 - Z_LEAD + WAKE_MARGIN)) < 1e-9, p.timer
assert [d for d, s, g in p.nv.samples] == [.5 - Z_LEAD], p.nv.samples
p.callbacks.pop(0)(.8)                     # the climb ends at .8
p.now = .5 - Z_LEAD + WAKE_MARGIN
nxt = p.nv._tick(p.now)
assert p.newest() == (140, .2), p.newest()  # written before the descent
assert abs(nxt - (.8 + WAKE_MARGIN)) < 1e-9, nxt
p.now = nxt
p.nv._tick(p.now)
assert p.newest() == (160, .6), p.newest()
# Z changes right after a write wait out Z_GAP (vase mode would otherwise
# write after every segment).
p = Printing()
p.nv.last_write = p.now = 1.
p.nv.next_tick = 2.
p.move(10., 10., .6)
p.flush(1.01)
assert abs(p.timer - (1. + Z_GAP)) < 1e-9, p.timer
# ...but a descent doesn't wait: its record must land before it starts.
p = Printing()
p.nv.last_z, p.nv.next_tick = .6, 2.
p.nv.last_write = p.now = 1.
p.move(10., 10., .2)
p.flush(1.04)
assert abs(p.timer - (1.04 - Z_LEAD + WAKE_MARGIN)) < 1e-9, p.timer
# Not from the file (a macro, the console): no record.
p = Printing()
p.nv.sdcard.cmd_from_sd = False
p.move(10., 10., .6)
assert p.callbacks == []
# Periodic samples: between lines, file_position is the next line
# (next_file_position can be stale, from before the print started).
p.nv.sdcard.file_position, p.nv.sdcard.next_file_position = 120, 9999
p.nv._tick(0.)
p.flush(0.)
p.now = 1.
p.nv._tick(1.)
assert p.newest() == (120, .6), p.newest()

os.unlink(f.name)

# 12. the real I2CMem over a fake i2c-dev that, like the kernel's, caps
#     each read() at 8192 bytes: a ring filled past slot 127 (an 8 KB
#     read's worth) must still resolve to its newest record.
import types
import nvram_resume

class FakeI2CDev:
    def __init__(self):
        self.b, self.ptr = bytearray(MEM_SIZE), 0

    def write(self, fd, data):
        self.ptr = int.from_bytes(data[:2], 'big')
        self.b[self.ptr:self.ptr + len(data) - 2] = data[2:]
        return len(data)

    def read(self, fd, n):
        d = bytes(self.b[self.ptr:self.ptr + min(n, 8192)])
        self.ptr += len(d)
        return d

dev = FakeI2CDev()
real_os = nvram_resume.os
nvram_resume.os = types.SimpleNamespace(read=dev.read, write=dev.write)
try:
    mem = object.__new__(I2CMem)
    mem.fd, mem.page = 0, 0
    s = Store(mem)
    s.begin('a', 'PCTG')
    for i in range(RING_LEN + 44):
        s.progress(i, S(i))
    ring = read_ring(mem)
    assert len(ring) == RING_LEN, len(ring)
    assert ring[0][:3] == (RING_LEN + 44, RING_LEN + 43, 43), ring[0][:3]
    s = Store(mem)
    assert (s.age, s.slot) == (RING_LEN + 44, 43), (s.age, s.slot)
finally:
    nvram_resume.os = real_os

print('nvram_resume self-check ok')
