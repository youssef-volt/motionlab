"""Ownership of the README's generated blocks, checked in both directions.

`motionlab.bench` is the only thing that writes the tables. This module checks that the README carries
exactly the blocks `bench.sections()` lists - every section owns a block, and every block is owned by
a section - so a section that writes nothing and a block nothing generates both fail.
"""
import re

from motionlab import bench

BEGIN = "<!-- MOTIONLAB:BEGIN {name} -->"
END = "<!-- MOTIONLAB:END {name} -->"
BLOCK_RE = re.compile(r"<!-- MOTIONLAB:BEGIN (\w+) -->\n(.*?)\n<!-- MOTIONLAB:END \1 -->", re.S)


def blocks(text):
    """The blocks in a README, by section name."""
    found = {}
    for m in BLOCK_RE.finditer(text):
        if m.group(1) in found:
            raise ValueError(f"section {m.group(1)!r} appears twice")
        found[m.group(1)] = m.group(2)
    return found


def sync(text, rendered=None):
    """Replace every owned block's body with the generator's output, in place."""
    rendered = rendered if rendered is not None else bench.render()
    for name, body in rendered.items():
        pattern = re.compile(re.escape(BEGIN.format(name=name)) + r"\n.*?\n"
                             + re.escape(END.format(name=name)), re.S)
        replacement = BEGIN.format(name=name) + "\n" + body + "\n" + END.format(name=name)
        if not pattern.search(text):
            raise ValueError(f"no block for section {name!r} in the README")
        text = pattern.sub(lambda _m, r=replacement: r, text, count=1)
    return text


def problems(text, rendered=None):
    """Every way the README and the generator disagree, as a list of strings."""
    rendered = rendered if rendered is not None else bench.render()
    out = []
    try:
        found = blocks(text)
    except ValueError as exc:
        return [str(exc)]
    for name in rendered:
        if name not in found:
            out.append(f"section {name!r} has no block in the README")
        elif found[name].strip() != rendered[name].strip():
            out.append(f"block {name!r} does not match what the generator writes")
    for name in found:
        if name not in rendered:
            out.append(f"block {name!r} is in the README but no section owns it")
    return out
