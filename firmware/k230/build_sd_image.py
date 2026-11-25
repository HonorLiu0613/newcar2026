"""Build a Lushan Pi K230 SD image from the official CanMV v1.7 archive."""

import argparse
import gzip
import hashlib
from pathlib import Path
import shutil
import struct
import tempfile

from pyfatfs.PyFatFS import PyFatFS


OFFICIAL_SHA256 = "d26e5aa591aa4ad906c394bc811a33a83338dcc816bd276c9a4a40addb104143"
BUFFER_SIZE = 1024 * 1024


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(BUFFER_SIZE), b""):
            digest.update(block)
    return digest.hexdigest()


def build(archive, output):
    if output.suffix.lower() != ".img":
        raise ValueError("Choose an .img file as the output.")
    if sha256(archive) != OFFICIAL_SHA256:
        raise ValueError("Expected the official CanMV_K230_LCKFB v1.7 .img.gz archive.")
    script = Path(__file__).with_name("main.py").read_text(encoding="utf-8").encode("utf-8")
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as staging:
        image = Path(staging) / "card.img"
        with gzip.open(archive, "rb") as compressed, image.open("wb") as raw:
            shutil.copyfileobj(compressed, raw, BUFFER_SIZE)
            release_time = compressed.mtime

        # In the verified v1.7 image, MBR partition 2 is the user-facing /sdcard.
        with image.open("rb") as raw:
            mbr = raw.read(512)
            start_sector = struct.unpack_from("<I", mbr, 446 + 16 + 8)[0]
            offset = start_sector * 512
            raw.seek(offset)
            boot_sector = raw.read(512)
        if mbr[510:512] != b"\x55\xaa" or boot_sector[43:54].rstrip() != b"SDCARD":
            raise ValueError("The SDCARD partition was not found.")
        with PyFatFS(str(image), offset=offset, utc=True) as sdcard:
            sdcard.writebytes("/main.py", script)
            # Give the new directory entry the archive timestamp for reproducible images.
            sdcard.setinfo("/main.py", {"details": dict.fromkeys(
                ("created", "modified", "accessed"), release_time)})
        with PyFatFS(str(image), offset=offset, read_only=True) as sdcard:
            if sdcard.readbytes("/main.py") != script:
                raise OSError("Reading main.py back from the image failed verification.")
        image.replace(output)
    return sha256(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path, help="Official CanMV_K230_LCKFB v1.7 .img.gz")
    parser.add_argument("output", type=Path, help="Output .img file")
    args = parser.parse_args()
    print(build(args.archive, args.output), args.output)
