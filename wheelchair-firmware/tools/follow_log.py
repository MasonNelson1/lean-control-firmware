r"""Follow the tap's live log and print lines matching a regex, one per line,
flushed, so a watcher (or a person) sees chair events as they happen.

    python -X utf8 tools\follow_log.py "btn-glitch|VFAULT|regen-trip"

Reopens current.csv when the tap restarts it. `tail -F` doesn't do this
reliably on Windows, which is why this exists.
"""
import os
import re
import sys
import time

PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs", "live", "current.csv")


def main():
    pattern = re.compile(sys.argv[1] if len(sys.argv) > 1 else ".")
    f, ino = None, None
    while True:
        try:
            st = os.stat(PATH)
        except FileNotFoundError:
            time.sleep(0.5)
            continue
        if f is None or (st.st_ino, st.st_ctime) != ino or st.st_size < f.tell():
            if f:
                f.close()
            f = open(PATH, encoding="utf-8", errors="replace")
            f.seek(0, 2)
            ino = (st.st_ino, st.st_ctime)
        line = f.readline()
        if not line:
            time.sleep(0.1)
            continue
        if pattern.search(line):
            print(line.rstrip(), flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
