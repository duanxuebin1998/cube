"""Prepare a standalone VectorCAST work directory from this checkout."""
import argparse
from pathlib import Path
import shutil


PACKAGE = Path(__file__).resolve().parent
GROUPS = {
    "bench": "monitor_wire_engineering.tst",
    "rules3": "monitor_protocol_rules3.tst",
}


def settings(work):
    prefix = "ENVIRO.SEARCH_LIST: "
    lines = (PACKAGE / "CPU2_MONITOR_WIRE.env").read_text(encoding="ascii").splitlines()
    for index, line in enumerate(lines):
        if line.startswith(prefix):
            directory = (PACKAGE / line[len(prefix):]).resolve(strict=True)
            if not directory.is_dir():
                raise NotADirectoryError(directory)
            lines[index] = prefix + directory.as_posix()
    config = (PACKAGE / "CCAST_.CFG").read_text(encoding="ascii").splitlines()
    key = "VCAST_DEPENDENCY_CACHE_DIR: "
    cache_line = config.index(key + "quickparse-cache")
    config[cache_line] = key + (work / "quickparse-cache").as_posix()
    return "\n".join(lines) + "\n", "\n".join(config) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("group", choices=GROUPS)
    parser.add_argument("--check", action="store_true", help="Resolve all inputs without creating files.")
    args = parser.parse_args()
    work = PACKAGE.parents[1] / "build" / ("monitor-wire-" + args.group)
    source = (PACKAGE / GROUPS[args.group]).resolve(strict=True)
    env, config = settings(work)
    if args.check:
        print(env, end="")
        print("Selected cases:", source)
        return
    if work.exists():
        parser.exit(1, f"Work directory already exists: {work}\n")
    work.mkdir(parents=True)
    (work / "quickparse-cache").mkdir()
    (work / "CPU2_MONITOR_WIRE.env").write_text(env, encoding="utf-8")
    (work / "CCAST_.CFG").write_text(config, encoding="utf-8")
    shutil.copyfile(source, work / "selected.tst")
    print("Prepared:", work)


if __name__ == "__main__":
    main()
