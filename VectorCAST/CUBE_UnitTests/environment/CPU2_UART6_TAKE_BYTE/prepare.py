"""Prepare the portable CPU2 UART6 raw-byte and STOP environment."""
import argparse
from pathlib import Path
import shutil


PACKAGE = Path(__file__).resolve().parent
ROOT = PACKAGE.parents[3]
NAME = "CPU2_UART6_PROTOCOLS_ENGINEERING_R1"


def source_map():
    pairs = {}
    for row in (PACKAGE / "source-files.txt").read_text(encoding="ascii").splitlines():
        target, _, original = row.partition(" | ")
        file = (ROOT / (original or target)).resolve(strict=True)
        if not file.is_relative_to(ROOT / "LTD_MAIN_CPU2") or not file.is_file():
            raise ValueError("Unexpected source file: " + str(file))
        relative = Path(target)
        if relative.is_absolute() or ".." in relative.parts:
            raise ValueError("Unexpected target path: " + target)
        pairs[relative] = file
    return pairs


def materialize(work):
    pairs = source_map()
    source_tree = work / "source-tree"
    support = work / "support"
    cache = work / "quickparse-cache"
    params = {"@SOURCE@": source_tree.as_posix(), "@SUPPORT@": support.as_posix(),
              "@CACHE@": cache.as_posix()}
    work.mkdir(parents=True, exist_ok=False)
    support.mkdir()
    cache.mkdir()
    for relative, source in pairs.items():
        target = source_tree / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, target)
    for filename in ["uart6_protocols_ports.c", "uart6_protocols_host_prefix.h",
                     "byte-observer.h", "stop-observer.h"]:
        shutil.copyfile(PACKAGE / filename, support / filename)
    for filename, directory in [(NAME + ".env", work), ("CCAST_.CFG", work),
                                ("uart6_protocols_ports.h", support)]:
        text = (PACKAGE / (filename + ".in")).read_text(encoding="ascii")
        for tag, value in params.items():
            text = text.replace(tag, value)
        (directory / filename).write_text(text, encoding="utf-8")
    observer = "\n".join('#include "' + (support / name).as_posix() + '"'
                         for name in ["stop-observer.h", "byte-observer.h"])
    (work / "appendix.inc").write_text(observer + "\n", encoding="utf-8")
    shutil.copyfile(PACKAGE / "take-byte-and-stop.tst", work / "take-byte-and-stop.tst")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Check the source paths without generating files.")
    args = parser.parse_args()
    if args.check:
        print("Resolved", len(source_map()), "CPU2 source files from", ROOT)
        return
    work = PACKAGE.parents[1] / "build/uart6-take-byte"
    if work.exists():
        parser.exit(1, f"Work directory already exists: {work}\n")
    materialize(work)
    print("Prepared:", work)


if __name__ == "__main__":
    main()
