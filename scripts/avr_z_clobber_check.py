"""
AVR Z-pointer clobber check - investigation tool for docs/design.md §16 point 6.

avr-gcc 7.3.0 (Arduino AVR Boards 1.8.x, PlatformIO toolchain-atmelavr 1.70300)
miscompiled smart_thermal_room::seg_add() inlined into update():

    movw r30, r14        ; Z = &_seg.s_hphi
    ...
    ldi  r31, 0x6B       ; r31 used as a scratch register: the high byte of Z is lost
    sub  r14, r31
    ldi  r31, 0xFC
    sbc  r15, r31        ; r15:r14 = &_seg.s_model
    subi r30, 0xCF       ; Z moved from s_hphi to _k ...
    sbci r31, 0x01       ; ... but r31 no longer holds the high byte of Z
    ld   r22, Z          ; _k read from outside the RAM

This script looks for that pattern only: "ldi r31, K" followed by an arithmetic
instruction that uses r31 as its source (scratch use), then Z (r31:r30) used again
before r31 is loaded. It is NOT a general check of the compiler: other wrong code
is not detected. The real safety net is the Benchmark example on a board compared
with the PC reference (test/native/out/bench_pc.csv).

Usage:
    avr-objdump -d firmware.elf > firmware.dis
    python scripts/avr_z_clobber_check.py firmware.dis

Exit code 1 when the pattern is found. Verified on 20/12/2026: it reports the
miscompile in the Benchmark firmware built without the workaround, nothing in the
Benchmark, ScheduleText and SimulatedRoom builds for the Mega with the workaround.
"""

import re
import sys

# arithmetic instructions "op rd, rr" that can use r31 as a scratch source
SCRATCH_OPS = ('sub', 'sbc', 'cp', 'cpc', 'add', 'adc', 'and', 'or', 'eor')
# end of a straight-line block: stop following Z there
BLOCK_END = ('ret', 'reti', 'rjmp', 'jmp', 'call', 'rcall', 'ijmp', 'eijmp',
             'brne', 'breq', 'brcs', 'brcc', 'brge', 'brlt', 'brsh', 'brlo', 'brpl', 'brmi')
# instructions that give r31 a new value (end of the risk)
R31_LOADS = ('ldi', 'mov', 'ld', 'ldd', 'pop', 'lds', 'lpm', 'elpm', 'in')
LOOKAHEAD = 60  # instructions followed after the scratch use


def parse(path):
    """objdump -d text -> list of (address, mnemonic, operands); ('FN', name, '') for labels."""
    code = []
    with open(path, encoding='utf-8', errors='replace') as f:
        for line in f:
            label = re.match(r'^([0-9a-f]+) <(.*)>:', line)
            if label:
                code.append(('FN', label.group(2), ''))
                continue
            ins = re.match(r'\s+([0-9a-f]+):\t(?:[0-9a-f]{2} )+\s*\t(\S+)\t?([^;]*)', line)
            if ins:
                code.append((ins.group(1), ins.group(2), ins.group(3).strip()))
    return code


def dst(args):
    return args.split(',')[0].strip()


def src(args):
    parts = args.split(',')
    return parts[1].strip() if len(parts) > 1 else ''


def is_scratch_pair(code, i):
    """'ldi r31, K' at i followed by an arithmetic use of r31 as source."""
    _, op, args = code[i]
    if not (op == 'ldi' and dst(args) == 'r31') or i + 1 >= len(code):
        return False
    _, op1, args1 = code[i + 1]
    return op1 in SCRATCH_OPS and src(args1) == 'r31' and dst(args1) not in ('r30', 'r31')


def uses_z(code, j):
    """True when instruction j reads or moves the Z pointer."""
    _, op, args = code[j]
    if re.search(r'\bZ\b|Z\+|-Z', args) or op in ('icall', 'eicall'):
        return True
    d = dst(args)
    if op in ('sbci', 'cpc', 'sbiw', 'adiw') and d in ('r30', 'r31'):
        return True
    # subi r30 / sbci r31: the pointer is moved
    if op in ('subi', 'cpi') and d == 'r30' and j + 1 < len(code):
        _, op1, args1 = code[j + 1]
        return op1 in ('sbci', 'cpc') and dst(args1) == 'r31'
    return False


def check(code):
    hits = []
    func = '?'
    for i, (addr, op, _) in enumerate(code):
        if addr == 'FN':
            func = op
            continue
        if not is_scratch_pair(code, i):
            continue
        j = i + 2
        while j < min(i + LOOKAHEAD, len(code)):
            addr2, op2, args2 = code[j]
            if addr2 == 'FN' or op2 in BLOCK_END:
                break
            if is_scratch_pair(code, j):  # another scratch use: r31 still not a pointer
                j += 2
                continue
            d = dst(args2)
            if (op2 == 'movw' and d == 'r30') or (op2 in R31_LOADS and d == 'r31'):
                break  # Z reloaded: safe
            if uses_z(code, j):
                hits.append((func, addr, addr2, op2 + ' ' + args2))
                break
            j += 1
    return hits


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    hits = check(parse(sys.argv[1]))
    for func, at, used, ins in hits:
        print(f'{func}: r31 used as scratch at 0x{at}, Z used at 0x{used}: {ins}')
    print(f'{len(hits)} occurrence(s) found')
    return 1 if hits else 0


if __name__ == '__main__':
    sys.exit(main())
