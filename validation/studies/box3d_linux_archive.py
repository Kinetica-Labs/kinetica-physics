"""Архив сырых результатов Linux. Побитовые повторы сохраняются как ссылки tar, SHA всех файлов внутри."""
import argparse
import hashlib
import io
import tarfile
from pathlib import Path

from box3d_linux_run import sha


def archive(directory, output, patterns):
    files = sorted({p for pattern in patterns for p in directory.glob(pattern) if p.is_file()})
    if not files:
        raise ValueError("no matching data")
    partial = output.with_suffix(output.suffix + ".partial")
    known, manifest = {}, []
    with tarfile.open(partial, "w:gz", compresslevel=3) as tar:
        for path in files:
            name = str(path.relative_to(directory))
            digest = sha(path)
            info = tar.gettarinfo(str(path), name)
            info.mtime = info.uid = info.gid = 0
            info.uname = info.gname = ""
            if digest in known:
                info.type, info.linkname, info.size = tarfile.LNKTYPE, known[digest], 0
                tar.addfile(info)
            else:
                with path.open("rb") as stream:
                    tar.addfile(info, stream)
                known[digest] = name
            manifest.append(f"{digest}  {name}\n")
        data = "".join(manifest).encode()
        info = tarfile.TarInfo("SHA256SUMS-" + output.name + ".txt")
        info.size = len(data)
        tar.addfile(info, io.BytesIO(data))
    partial.replace(output)
    print(f"{len(files)} files, {len(known)} distinct, manifest {hashlib.sha256(data).hexdigest()}, "
          f"archive {sha(output)}  {output}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("patterns", nargs="+")
    args = parser.parse_args()
    archive(args.directory, args.output, args.patterns)
