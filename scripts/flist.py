#!/usr/bin/env python3
# NEXA-SoC | flist.py | expand a (nested) .f file into plain tool arguments
# Usage: python3 scripts/flist.py soc/nexa_soc.f [files|incdirs|defines]
# Run from the nexa/ root. Handles: -f nested.f, +incdir+dir, +define+NAME[=v],
# // and # comments. Prints one item per line (default: files).
import os, re, sys

def expand(path, files, incs, defs, seen):
    path = os.path.normpath(path)
    if path in seen:
        return
    seen.add(path)
    for line in open(path).read().replace('\r', '').split('\n'):
        line = re.sub(r'//.*', '', line).split('#')[0].strip()
        if not line:
            continue
        if line.startswith('-f '):
            expand(line[3:].strip(), files, incs, defs, seen)
        elif line.startswith('+incdir+'):
            incs.extend(x for x in line[8:].split("+") if x and x not in incs)
        elif line.startswith('+define+'):
            defs.extend(x for x in line[8:].split('+') if x)
        elif line.startswith('+') or line.startswith('-'):
            continue
        elif line not in files:
            files.append(line)

if __name__ == '__main__':
    kind = sys.argv[2] if len(sys.argv) > 2 else 'files'
    f, i, d = [], [], []
    expand(sys.argv[1], f, i, d, set())
    missing = [x for x in f if not os.path.exists(x)]
    if missing:
        sys.exit("flist.py: missing files: " + ", ".join(missing))
    print("\n".join({'files': f, 'incdirs': i, 'defines': d}[kind]))