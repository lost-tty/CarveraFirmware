#!/usr/bin/env python3
import argparse, fnmatch, subprocess, sys, collections

AHB_SIZE = 32 * 1024
MAIN_SIZE = 32 * 1024 - 0xC8
MAIN_RESERVED = 3072 + 2048

def sections(obj):
    out = subprocess.run(['arm-none-eabi-readelf', '-S', '-W', obj], capture_output=True, text=True).stdout
    for line in out.splitlines():
        if '] ' not in line:
            continue
        body = line.split('] ', 1)[1].split()
        if len(body) < 7:
            continue
        name, kind, _addr, _off, size, _es, flags = body[:7]
        align = int(body[-1]) if body[-1].isdigit() else 1
        if 'A' not in flags or 'W' not in flags:
            continue
        yield name, kind, int(size, 16), align

def kept_sections(path):
    import re
    kept = collections.Counter()
    text = open(path).read()
    text = text[text.index('Linker script and memory map'):]
    out = None
    pending = None
    for line in text.splitlines():
        head = re.match(r'^(\.[\w.]+|AHBSRAM)(\s+0x[0-9a-f]+\s+0x[0-9a-f]+)?', line)
        if head and not line.startswith(' '):
            out = head.group(1)
            pending = None
            continue
        if out not in ('.data', '.bss', '.AHBSRAM'):
            continue
        one = re.match(r'^ (\S+)\s+0x[0-9a-f]+\s+0x([0-9a-f]+)\s+\S', line)
        if one:
            kept[one.group(1)] += int(one.group(2), 16)
            continue
        alone = re.match(r'^ (\S+)$', line)
        if alone:
            pending = alone.group(1)
            continue
        cont = re.match(r'^\s+0x[0-9a-f]+\s+0x([0-9a-f]+)\s+\S', line)
        if cont and pending:
            kept[pending] += int(cont.group(1), 16)
            pending = None
    return kept

def pinned_end(path):
    import re
    text = open(path).read()
    text = text[text.index('Linker script and memory map'):]
    start = None
    end = 0
    for line in text.splitlines():
        head = re.match(r'^\.AHBSRAM\s+0x([0-9a-f]+)', line)
        if head:
            start = int(head.group(1), 16)
            continue
        if start is None:
            continue
        if line and not line.startswith(' '):
            break
        one = re.match(r'^ (\.ohci_data|AHBSRAM)\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)', line)
        if one:
            end = max(end, int(one.group(2), 16) + int(one.group(3), 16) - start)
    return end

def pack(names, room, size_of, align_of):
    weight = {n: (size_of[n] + align_of[n] - 1) // align_of[n] * align_of[n] for n in names}
    unit = 4
    cells = room // unit
    best = [-1] * (cells + 1)
    best[0] = 0
    taken = [[] for _ in range(cells + 1)]
    for n in names:
        w = weight[n] // unit
        for c in range(cells, w - 1, -1):
            if best[c - w] >= 0 and best[c - w] + w > best[c]:
                best[c] = best[c - w] + w
                taken[c] = taken[c - w] + [n]
    full = max(range(cells + 1), key=lambda c: best[c])
    chosen = set(taken[full])
    return [n for n in names if n in chosen]

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--template', required=True)
    ap.add_argument('--hot', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--table', required=True)
    ap.add_argument('--map', required=True, help="the probe link's map: what the linker keeps")
    ap.add_argument('objects', nargs='+')
    args = ap.parse_args()
    kept = kept_sections(args.map)
    hot = [l.strip() for l in open(args.hot) if l.strip() and not l.startswith('#')]

    size_of = collections.Counter()
    align_of = {}
    kind_of = {}
    where = collections.defaultdict(list)
    for obj in args.objects:
        for name, kind, size, align in sections(obj):
            if size == 0 or name not in kept:
                continue
            size_of[name] += size
            align_of[name] = max(align_of.get(name, 1), align)
            kind_of[name] = kind
            where[name].append(obj.split('/')[-1])

    def used(names):
        at = 0
        for n in names:
            a = align_of[n]
            at = (at + a - 1) // a * a + size_of[n]
        return at

    pinned_ahb = sorted([n for n in size_of if n == 'AHBSRAM' or n.startswith('.ohci_data')], key=lambda n: (-align_of[n], n))
    is_hot = lambda n: any(fnmatch.fnmatch(n, h) for h in hot)
    movable = [n for n in size_of if n.startswith('.bss.') and kind_of[n] == 'NOBITS' and not is_hot(n)]
    movable.sort(key=lambda n: (-align_of[n], -size_of[n], n))
    # the packed block starts at the alignment of its first object, the largest among the
    # chosen: each alignment present is tried as the base's, over the objects it can lead, and
    # the fullest fit whose largest alignment is that one wins
    end = pinned_end(args.map)
    best = None
    for top in sorted(set([align_of[n] for n in movable] + [4])):
        at = (end + top - 1) // top * top
        chosen = pack([n for n in movable if align_of[n] <= top], AHB_SIZE - at, size_of, align_of)
        if max([align_of[n] for n in chosen] + [4]) != top:
            continue
        if best is None or at + used(chosen) > best[0] + used(best[1]):
            best = (at, chosen)
    base, placed = best

    tpl = open(args.template).read()
    lines = ''.join('        *(%s)\n' % n for n in placed)
    assert '        /*PLACED*/\n' in tpl
    open(args.out, 'w').write(tpl.replace('        /*PLACED*/\n', lines))

    main_names = [n for n in size_of if n not in placed and n not in pinned_ahb]
    main_static = sum(size_of[n] for n in main_names)
    ahb_static = base + used(placed)
    with open(args.table, 'w') as t:
        t.write('main RAM: %d static, about %d for the heap after the %d reserved\n' % (main_static, MAIN_SIZE - MAIN_RESERVED - main_static, MAIN_RESERVED))
        t.write('AHB RAM:  %d static, %d free\n\n' % (ahb_static, AHB_SIZE - ahb_static))
        for bank, names in (('AHB, pinned by source', pinned_ahb), ('AHB, placed by size', placed), ('main RAM', main_names)):
            t.write('== %s\n' % bank)
            for n in sorted(names, key=lambda n: (-size_of[n], n)):
                t.write('  %6d  %-50s %s\n' % (size_of[n], n[:50], ','.join(sorted(set(where[n])))[:40]))
            t.write('\n')
    print('placing statics: main RAM %d bytes (%d left for the heap), AHB %d bytes (%d free); %d objects packed into AHB, table in %s' % (main_static, MAIN_SIZE - MAIN_RESERVED - main_static, ahb_static, AHB_SIZE - ahb_static, len(placed), args.table))

if __name__ == '__main__':
    main()
