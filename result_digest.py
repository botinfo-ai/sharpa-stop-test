#!/usr/bin/env python3
"""One line a reader can paste back.

Usage: python3 result_digest.py <test-name> <your stdout.txt> <the repo's sealed stdout.txt>

Prints one line that only a real run of the test produces:
  BOTINFO-RESULT <test> | rows <8 hex> | sealed <8 hex> MATCH|DIFFERENT | mujoco <v> numpy <v> | <OS> <CPU> py<v>
'rows' hashes your printout with the timing lines removed (they change every run); 'sealed' hashes the printout
the repo ships from BotInfo's sealed run the same way. MATCH means your machine reproduced every result row.
Nothing is sent anywhere: you decide whether to paste the line (in a GitHub issue or a video comment).
"""
import hashlib
import platform
import sys


def canonical(path):
    keep = []
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            if "elapsed" in line.lower():  # timing lines differ on every run
                continue
            keep.append(line.rstrip())
    while keep and not keep[-1]:
        keep.pop()
    return "\n".join(keep).encode()


def short(b):
    return hashlib.sha256(b).hexdigest()[:8]


def version(mod):
    try:
        return __import__(mod).__version__
    except Exception:
        return "?"


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    test, mine, sealed = sys.argv[1:]
    a, b = short(canonical(mine)), short(canonical(sealed))
    verdict = "MATCH" if a == b else "DIFFERENT"
    print(f"BOTINFO-RESULT {test} | rows {a} | sealed {b} {verdict} | mujoco {version('mujoco')} "
          f"numpy {version('numpy')} | {platform.system()} {platform.machine()} py{platform.python_version()}")


if __name__ == "__main__":
    main()
