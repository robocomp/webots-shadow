"""Extract three ProcTHOR validation scenes and only their referenced assets."""
from pathlib import Path
import shutil
import subprocess
import tarfile
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[1] / "models/molmospaces"
scenes = root / "scenes/procthor"
objects = root / "objects/thor"
required = set()
remaining = 500 * 1024**2


def extract(package, member, folder, needed=None):
    global remaining
    with package.extractfile(member) as compressed:
        # Feed only this member to zstd, without staging uncompressed tar files.
        import threading
        with subprocess.Popen(["zstd", "-dc"], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
            def feed():
                with proc.stdin:
                    shutil.copyfileobj(compressed, proc.stdin)
            thread = threading.Thread(target=feed)
            thread.start()
            with tarfile.open(fileobj=proc.stdout, mode="r|") as files:
                for item in files:
                    dest = (folder / item.name).resolve()
                    if not item.isfile() or not dest.is_relative_to(folder):
                        continue
                    if needed is not None and dest not in needed:
                        continue
                    if dest.exists() and dest.stat().st_size == item.size:
                        continue
                    remaining -= item.size
                    if remaining < 0 or shutil.disk_usage(root).free - item.size < 20 * 1024**3:
                        proc.kill()
                        raise SystemExit("Extraction budget reached")
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    with dest.open("xb") as out:
                        shutil.copyfileobj(files.extractfile(item), out)
            while proc.stdout.read(65536):
                pass
            thread.join()
            if proc.wait():
                raise RuntimeError(member.name)


with tarfile.open(root / "scenes.tar") as package:
    for n in (251, 439, 750):
        extract(package, package.getmember(f"procthor-10k-val_val_{n}.tar.zst"), scenes)
        scene = ET.parse(scenes / f"val_{n}.xml")
        for node in scene.iter():
            if "file" in node.attrib:
                required.add((scenes / node.attrib["file"]).resolve())
        print(n, len(scene.findall(".//geom")), "geoms", flush=True)
with tarfile.open(root / "objects.tar") as package:
    for member in package:
        if member.name.endswith(".tar.zst") and any(
                not p.exists() and p.is_relative_to(objects / member.name[5:-8].split("/")[0]) for p in required):
            extract(package, member, objects, required)
missing = [p for p in required if not p.is_file()]
print(len(required), "references,", len(missing), "missing", missing[:2])
raise SystemExit(bool(missing))
