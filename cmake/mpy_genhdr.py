#!/usr/bin/env python3
"""Cross-platform MicroPython genhdr generator (Windows / Linux / macOS).

Replaces POSIX cat/sed/touch pipes in MicroPython's mkrules.cmake so that
genhdr/{mpversion.h, qstrdefs.generated.h, moduledefs.h, root_pointers.h}
generate identically under Ninja/cmd.exe, PowerShell, and Unix shells.
"""

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path


def run(cmd, *, input_bytes=None, capture=False):
    res = subprocess.run(
        cmd,
        input=input_bytes,
        stdout=subprocess.PIPE if capture else None,
        stderr=subprocess.PIPE if capture else None,
        check=False,
    )
    if res.returncode != 0:
        if capture:
            sys.stderr.write(res.stderr.decode("utf-8", errors="replace"))
        raise SystemExit(f"Command failed ({res.returncode}): {' '.join(cmd)}")
    return res.stdout if capture else None


def write_if_changed(path: Path, data: bytes):
    if path.exists() and path.read_bytes() == data:
        return
    path.write_bytes(data)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mpy-dir", required=True)
    parser.add_argument("--genhdr-dir", required=True)
    parser.add_argument("--cc", required=True)
    parser.add_argument("--port-qstr", required=True)
    parser.add_argument("--inc", nargs="*", default=[])
    parser.add_argument("--defs", nargs="*", default=[])
    parser.add_argument("--sources", nargs="+", required=True)
    args = parser.parse_args()

    cflags = ["-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard"]
    cflags += [f"-I{d}" for d in args.inc] + [f"-D{m}" for m in args.defs]

    py = sys.executable
    mpy_dir = Path(args.mpy_dir).resolve()
    py_dir = mpy_dir / "py"
    genhdr = Path(args.genhdr_dir).resolve()
    genhdr.mkdir(parents=True, exist_ok=True)

    # 1. genhdr/mpversion.h
    mpversion_h = genhdr / "mpversion.h"
    run([py, str(py_dir / "makeversionhdr.py"), str(mpversion_h)])

    # 2. Preprocess all QSTR/module/root_pointer candidate sources
    qstr_i_last = genhdr / "qstr.i.last"
    pp_cflags = list(cflags) + ["-DNO_QSTR"]
    run(
        [
            py,
            str(py_dir / "makeqstrdefs.py"),
            "pp",
            args.cc,
            "-E",
            "output",
            str(qstr_i_last),
            "cflags",
            *pp_cflags,
            "cxxflags",
            *pp_cflags,
            "sources",
            *args.sources,
        ]
    )

    # 3. Split & collect qstr / module / root_pointer artifacts
    collected = {}
    for kind in ("qstr", "module", "root_pointer"):
        split_dir = genhdr / kind
        split_dir.mkdir(parents=True, exist_ok=True)
        run(
            [
                py,
                str(py_dir / "makeqstrdefs.py"),
                "split",
                kind,
                str(qstr_i_last),
                str(split_dir),
                "_",
            ]
        )
        out_coll = genhdr / f"{kind}.collected"
        run(
            [
                py,
                str(py_dir / "makeqstrdefs.py"),
                "cat",
                kind,
                "_",
                str(split_dir),
                str(out_coll),
            ]
        )
        collected[kind] = out_coll

    # 4. Preprocess QSTR defs (pure-Python replacement for cat | sed | cc -E | sed)
    qstr_inputs = [
        py_dir / "qstrdefs.h",
        Path(args.port_qstr).resolve(),
        collected["qstr"],
    ]
    combined = "\n".join(p.read_text(encoding="utf-8") for p in qstr_inputs)
    wrapped = re.sub(r"^(Q\(.*\))$", r'"\1"', combined, flags=re.MULTILINE)

    pp_out = run(
        [args.cc, "-E", *cflags, "-"],
        input_bytes=wrapped.encode("utf-8"),
        capture=True,
    ).decode("utf-8", errors="replace").replace("\r\n", "\n")

    unwrapped = re.sub(r'^"(Q\(.*\))"$', r"\1", pp_out, flags=re.MULTILINE)
    qstr_pre = genhdr / "qstrdefs.preprocessed.h"
    qstr_pre.write_text(unwrapped, encoding="utf-8", newline="\n")

    # 5. genhdr/qstrdefs.generated.h
    qstr_gen = run(
        [py, str(py_dir / "makeqstrdata.py"), str(qstr_pre)],
        capture=True,
    )
    write_if_changed(genhdr / "qstrdefs.generated.h", qstr_gen)

    # 6. genhdr/moduledefs.h
    mod_gen = run(
        [py, str(py_dir / "makemoduledefs.py"), str(collected["module"])],
        capture=True,
    )
    write_if_changed(genhdr / "moduledefs.h", mod_gen)

    # 7. genhdr/root_pointers.h
    rp_gen = run(
        [py, str(py_dir / "make_root_pointers.py"), str(collected["root_pointer"])],
        capture=True,
    )
    write_if_changed(genhdr / "root_pointers.h", rp_gen)


if __name__ == "__main__":
    main()
