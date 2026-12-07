#!/bin/sh
# Strip comments/indentation from machine scripts (keeping MSG/DEBUG/PRINT)
# and pack them into a compact binary table for MacroFS:
#   uint8 name_len, uint16_le size, char name[name_len+1] (NUL), char data[size]
exec python3 - "$@" <<'EOF'
import os, re, struct, sys

KEEP = re.compile(r'\(\s*(?:MSG|DEBUG|PRINT)\s*,', re.I)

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

out = sys.stdout.buffer
for path in sys.argv[1:]:
    name = os.path.basename(path).encode('ascii')
    with open(path, 'r', encoding='utf-8') as f:
        lines = [s for s in (strip_line(l) for l in f) if s]
    data = ('\n'.join(lines) + '\n').encode('utf-8') if lines else b''
    assert 0 < len(name) < 256 and len(data) < 65536, f'{path}: {len(name)}/{len(data)}'
    out.write(struct.pack('<BH', len(name), len(data)) + name + b'\0' + data)
EOF
