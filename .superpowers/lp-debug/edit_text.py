"""Exact-text edits on CRLF or LF source files: python edit_text.py FILE EDITS.py
EDITS.py defines EDITS = [(old, new), ...] written with \n line ends; each old must occur once."""
import runpy
import sys

path, edits_path = sys.argv[1], sys.argv[2]
edits = runpy.run_path(edits_path)["EDITS"]
raw = open(path, "rb").read().decode("utf-8")
crlf = "\r\n" in raw
text = raw.replace("\r\n", "\n")
for old, new in edits:
    n = text.count(old)
    if n != 1:
        raise SystemExit("%s: expected 1 match, found %d for:\n%s" % (path, n, old[:200]))
    text = text.replace(old, new)
if crlf:
    text = text.replace("\n", "\r\n")
open(path, "wb").write(text.encode("utf-8"))
print("%s: %d edit(s), %s" % (path, len(edits), "CRLF" if crlf else "LF"))
