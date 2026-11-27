"""Verify the retained SSC1 inputs and materialize an isolated host environment."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import re
import shutil
import subprocess

FIXTURE = Path(__file__).resolve().parent
PROJECT = FIXTURE.parent.parent
CPU2 = PROJECT.parent.parent / "LTD_MAIN_CPU2"
MANIFEST = json.loads((FIXTURE / "cases-and-inputs.json").read_bytes())


def check(path, digest):
    if sha256(path.read_bytes()).hexdigest() != digest:
        raise ValueError(f"Input changed: {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-name", help="New subdirectory under VectorCAST/CUBE_UnitTests/build")
    parser.add_argument("--vcast", type=Path, default=Path("C:/VCAST"))
    args = parser.parse_args()
    for name, digest in MANIFEST["fixtureSha256"].items():
        check(FIXTURE / name, digest)
    for name, digest in MANIFEST["sources"].items():
        check(CPU2 / name, digest)
    if not args.build_name:
        print(f'Inputs verified; {len(MANIFEST["sources"])} project files, {MANIFEST["expectedCases"]} cases.')
        return
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", args.build_name):
        raise ValueError("Use a single new workspace name")
    work = PROJECT / "build" / args.build_name
    work.mkdir(exist_ok=False)
    tree = work / "sources"
    for name, digest in MANIFEST["sources"].items():
        target = tree / name
        target.parent.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(CPU2 / name, target)
        check(target, digest)
    (work / "quickparse-cache").mkdir()
    env = (FIXTURE / "CPU2_SSC1_FLOW.env.in").read_text(encoding="ascii")
    env = env.replace("@CAPTURE@", tree.as_posix()).replace("@FIXTURE@", FIXTURE.as_posix())
    dirs = []
    for line in env.splitlines():
        if line.startswith(("ENVIRO.SEARCH_LIST:", "ENVIRO.TYPE_HANDLED_SOURCE_DIR:")):
            path = Path(line.split(":", 1)[1])
            path.mkdir(parents=True, exist_ok=True)
            dirs.append("-I" + path.as_posix())
    cfg = (FIXTURE / "CCAST_.CFG.in").read_text(encoding="ascii")
    cfg = cfg.replace("@BUILD@", work.as_posix()).replace("@VCAST@", args.vcast.resolve().as_posix())
    (work / "CPU2_SSC1_FLOW.env").write_text(env, encoding="ascii", newline="\r\n")
    (work / "CCAST_.CFG").write_text(cfg, encoding="ascii", newline="\r\n")
    gcc = args.vcast / "MinGW/bin/gcc.exe"
    flags = ["-std=c11", "-g", "-D__USE_MINGW_ANSI_STDIO", "-DUSE_HAL_DRIVER", "-DSTM32F429xx",
             "-DCPU2_INTERFACE_LEVEL_ENGINEERING=1", *dirs]
    subprocess.run([gcc, *flags, "-c", FIXTURE / "host_data.c", "-o", work / "host_data.o"], cwd=work, check=True)
    print(work)


if __name__ == "__main__":
    main()
