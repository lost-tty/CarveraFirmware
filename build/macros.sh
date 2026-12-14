#!/bin/sh
# Strip comments/indentation from machine scripts (keeping MSG/DEBUG/PRINT),
# BPE-compress them with up to 128 byte-pair tokens (0x80..0xFF), and pack into:
#   uint8 n_pairs, uint8 pairs[n_pairs][2],
#   then per file: uint8 name_len, uint16_le raw_size, uint16_le packed_size,
#                  char name[name_len+1] (NUL), uint8 data[packed_size]
exec python3 - "$@" <<'EOF'
import collections, os, re, struct, sys

KEEP = re.compile(r'\(\s*(?:MSG|DEBUG|PRINT)\s*,', re.I)
MAX_STACK = 32

def strip_line(line):
    parts, i, n = [], 0, len(line)
    while i < n:
        c = line[i]
        if c == '(':
            j = line.find(')', i + 1)
            if j < 0:
                break
            cmt = line[i:j + 1]
            if KEEP.match(cmt):
                parts.append(cmt)
            i = j + 1
        elif c == ';':
            break
        else:
            j = i
            while j < n and line[j] not in '(;':
                j += 1
            chunk = ' '.join(line[i:j].split())
            if chunk:
                parts.append(chunk)
            i = j
    return ' '.join(parts)

files = []
for path in sys.argv[1:]:
    name = os.path.basename(path).encode('ascii')
    with open(path, 'r', encoding='utf-8') as f:
        lines = [s for s in (strip_line(l) for l in f) if s]
    raw = ('\n'.join(lines) + '\n').encode('ascii') if lines else b''
    assert 0 < len(name) < 256 and len(raw) < 65536, f'{path}: {len(name)}/{len(raw)}'
    assert all(b < 0x80 for b in raw), f'{path}: non-ASCII byte in macro'
    files.append((name, raw))

tokens = [list(raw) for _, raw in files]
# Stack height needed to expand a token: max(depth[a] + 1, depth[b]) with right pushed first
depth = [1] * 256
pairs = []
for sym in range(0x80, 0x100):
    cnt = collections.Counter()
    for t in tokens:
        for i in range(len(t) - 1):
            cnt[(t[i], t[i + 1])] += 1
    pair = None
    for (a, b), freq in cnt.most_common():
        if freq <= 3:
            break
        d = max(depth[a] + 1, depth[b])
        if d <= MAX_STACK:
            pair = (a, b)
            depth[sym] = d
            break
    if pair is None:
        break
    a, b = pair
    pairs.append(pair)
    for idx, t in enumerate(tokens):
        out, i, n = [], 0, len(t)
        while i < n:
            if i + 1 < n and t[i] == a and t[i + 1] == b:
                out.append(sym)
                i += 2
            else:
                out.append(t[i])
                i += 1
        tokens[idx] = out

# Verify lossless round-trip and stack bound
def decode(buf):
    res, stack = bytearray(), []
    for byte in buf:
        stack.append(byte)
        while stack:
            assert len(stack) <= MAX_STACK
            c = stack.pop()
            if c < 0x80:
                res.append(c)
            else:
                a, b = pairs[c - 0x80]
                stack.append(b)
                stack.append(a)
    return bytes(res)

out = sys.stdout.buffer
out.write(bytes([len(pairs)]))
for a, b in pairs:
    out.write(bytes([a, b]))
for (name, raw), packed_list in zip(files, tokens):
    packed = bytes(packed_list)
    assert decode(packed) == raw, f'BPE round-trip mismatch for {name}'
    out.write(struct.pack('<BHH', len(name), len(raw), len(packed)) + name + b'\0' + packed)
EOF
