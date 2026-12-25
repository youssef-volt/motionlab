"""The repository's own check: the suite, then the README against the generator.

    python3 -m motionlab.check           # check only, exit 1 on any disagreement
    python3 -m motionlab.check --write   # regenerate the README's blocks, then check

No test framework is needed: every `test_*` in `tests/test_bus.py` is called directly, so the same
command works in a fresh clone with nothing installed.
"""
import importlib
import pathlib
import re
import sys
import traceback

from motionlab import bench, page, readme

ROOT = pathlib.Path(__file__).resolve().parent.parent
TESTS = "tests.test_motion"


def run_suite():
    """Call every test_* function; return (passed, failures)."""
    module = importlib.import_module(TESTS)
    names = sorted(n for n in dir(module) if n.startswith("test_"))
    if not names:
        return 0, [("(none)", "no test_* functions found - the suite would pass by being empty")]
    passed, failures = 0, []
    for name in names:
        try:
            getattr(module, name)()
            passed += 1
        except Exception as exc:                                  # noqa: BLE001 - report, do not raise
            failures.append((name, f"{type(exc).__name__}: {exc}"))
            if not isinstance(exc, AssertionError):
                traceback.print_exc()
    return passed, failures


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    write = "--write" in argv
    path = ROOT / "README.md"

    passed, failures = run_suite()
    text = path.read_text()
    if write:
        text = readme.sync(text)
        path.write_text(text)
    problems = readme.problems(text)

    #: the README states how many checks the suite has, and a stale count is a claim the code cannot
    #: produce - the same rule as any other number in this repository.
    stated = set(re.findall(r"(\d+) checks\b", text))
    total = passed + len(failures)
    if not stated:
        problems.append("the README does not state how many checks the suite has")
    for n in sorted(stated):
        if int(n) != total:
            problems.append(f"the README says {n} checks and the suite has {total}")

    page_path = page.path(ROOT)
    if write:
        page_path.parent.mkdir(parents=True, exist_ok=True)
        page_path.write_text(page.build())
    built = page.build()
    if not page_path.exists():
        problems.append("docs/index.html is missing")
    elif page_path.read_text() != built:
        problems.append("docs/index.html does not match what motionlab.page builds from the model")

    print(f"suite: {passed} passed, {len(failures)} failed")
    for name, msg in failures:
        print(f"  FAIL {name}: {msg}")
    print(f"readme: {len(bench.sections())} sections, {len(readme.blocks(text))} blocks")
    print(f"page: {'present' if page_path.exists() else 'MISSING'}")
    print(f"problems: {len(problems)}")
    for p in problems:
        print(f"  {p}")
    ok = not failures and not problems
    print("OK" if ok else "FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
