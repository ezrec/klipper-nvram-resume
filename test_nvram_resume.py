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
    return (i + .5, i + .25, i * .125, 245., 70., .5, 1.25, .875,
            .03125, 2400., -.0625)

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
    return name, filament, L[i], dict(zip(FIELDS, S(i)))

# --- every field and a >4 GB offset survive a round trip; the
#     reserved bytes stay zero; offsets past 40 bits are refused.
m = FakeMem()
put_record(m, 5, 7, 5 * 2 ** 30 + 3, S(9))
assert read_ring(m) == [(7, 5 * 2 ** 30 + 3, 5, S(9))]
put_record(m, 6, 8, MAX_OFFSET - 1, S(9))
assert read_ring(m)[0][:2] == (8, MAX_OFFSET - 1)
rec = m.b[RING_BASE + 6 * REC_SIZE:RING_BASE + 7 * REC_SIZE]
assert rec[9:12] == b'\0' * 3 and rec[56:60] == b'\0' * 4
try:
    put_record(m, 6, 9, MAX_OFFSET, S(9))
    assert False, 'offset past 40 bits accepted'
except ValueError:
    pass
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

# 10. the default templates render (Klipper's Jinja delimiters), with and
#     without a bed mesh, for both home_axes settings, and lifts are capped
#     at axis_maximum.
try:
    import jinja2
except ImportError:
    print('jinja2 not installed; skipping template rendering checks')
else:
    env = jinja2.Environment('{%', '%}', '{', '}',
                             extensions=['jinja2.ext.do'])

    def render(tmpl, home, printer, **kw):
        params = dict({k.upper(): v for k, v in zip(FIELDS, S(3))},
                      FILE='a b.gcode', FILAMENT='PCTG', OFFSET=L[3],
                      HOME_AXES=home)
        params.update(kw)
        lines = env.from_string(tmpl).render(params=params, printer=printer)
        return [l.strip() for l in lines.split('\n') if l.strip()]

    toolhead = {'axis_maximum': {'z': 300.}}
    for printer in ({'toolhead': toolhead,
                     'bed_mesh': {'profiles': {'default': {}}}},
                    {'toolhead': toolhead}):
        # trusted Z (S(3): Z=0.375, Z_OFFSET=-0.0625)
        out = render(DEFAULT_RESUME, 'xy', printer)
        assert out.index('SET_KINEMATIC_POSITION Z=0.3125 SET_HOMED=Z') \
            < out.index('G1 Z2 F600') < out.index('G28 X Y'), out
        assert ('BED_MESH_PROFILE LOAD=default' in out) \
            == ('bed_mesh' in printer)
        assert 'M106 S128' in out and 'M220 S125.0' in out, out
        # approach: above the print, then XY, then down
        assert out.index('G1 Z2.375 F600') < out.index('G1 X3.5 Y3.25 F6000') \
            < out.index('G1 Z0.375 F600'), out
        assert out[-1] == 'NVRAM_RESUME_CONTINUE', out
        out = render(DEFAULT_ABORT, 'xy', printer)
        assert out.index('G1 Z10 F600') < out.index('G28 X Y') \
            < out.index('SET_KINEMATIC_POSITION CLEAR_HOMED=Z'), out
        assert 'NVRAM_RESUME_CLEAR' in out, out
        # homed Z (delta): plain G28, nothing assumes the recorded Z
        for tmpl in (DEFAULT_RESUME, DEFAULT_ABORT):
            out = render(tmpl, 'xyz', printer)
            assert 'G28' in out and 'G28 X Y' not in out, out
            assert not any(l.startswith('SET_KINEMATIC_POSITION')
                           for l in out), out
        out = render(DEFAULT_RESUME, 'xyz', printer)
        assert out.index('G28') < out.index('G1 Z2.375 F600') \
            < out.index('G1 X3.5 Y3.25 F6000'), out
    near_top = {'toolhead': toolhead}
    out = render(DEFAULT_ABORT, 'xy', near_top, Z=295.)
    assert 'G1 Z5.0625 F600' in out, out
    out = render(DEFAULT_RESUME, 'xyz', near_top, Z=299.)
    assert 'G1 Z300.0625 F600' in out, out      # axis max minus Z_OFFSET

# 11. the homing_override guard: set_position_z resets Z on every G28, so
#     the default resume is blocked (abort still runs), unless the printer
#     has its own resume_gcode.
class FakeSection:
    def __init__(self, opts, sections):
        self.opts, self.sections = opts, sections

    def get(self, k, default=None, **limits):
        return self.opts.get(k, default)

    getint = getfloat = get

    def getlist(self, k, default=None):
        return default

    def has_section(self, name):
        return name in self.sections

    def getsection(self, name):
        return FakeSection(self.sections[name], self.sections)

    def get_printer(self):
        return FakePrinter()

    error = ValueError


class FakePrinter:
    def __getattr__(self, name):
        return lambda *a, **kw: self

    def load_object(self, config, name):
        return self


def guard(sections, opts=()):
    return NVRAMResume(FakeSection(dict(opts), sections)).resume_blocked

assert guard({}) is None
assert guard({'homing_override': {'gcode': 'G28 X Y'}}) is None
assert 'set_position_z' in guard({'homing_override': {'set_position_z': '0'}})
assert guard({'homing_override': {'set_position_z': '0'}},
             {'resume_gcode': 'NVRAM_RESUME_CONTINUE'}) is None

os.unlink(f.name)
print('nvram_resume self-check ok')
