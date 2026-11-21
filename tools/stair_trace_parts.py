"""Archive and restore one large mission.npz byte-for-byte in Git-sized parts."""

import argparse
import hashlib
import json
from pathlib import Path

PART_SIZE = 48 * 1024 * 1024


def pack(source, directory, part_size=PART_SIZE):
    if part_size < 1:
        raise ValueError("Part size must be positive")
    directory.mkdir(parents=True, exist_ok=False)
    total = hashlib.sha256()
    parts = []
    with source.open("rb") as stream:
        while data := stream.read(part_size):
            name = f"mission.npz.{len(parts) + 1:03d}"
            with (directory / name).open("xb") as dest:
                dest.write(data)
            total.update(data)
            parts.append(
                {"name": name, "bytes": len(data), "sha256": hashlib.sha256(data).hexdigest()}
            )
    if not parts:
        raise ValueError("The source trace is empty")
    manifest = {
        "name": "mission.npz",
        "bytes": sum(p["bytes"] for p in parts),
        "sha256": total.hexdigest(),
        "parts": parts,
    }
    with (directory / "parts.json").open("x", encoding="utf-8") as output:
        json.dump(manifest, output, indent=2)
        output.write("\n")
    return manifest


def restore(directory, destination):
    manifest = json.loads((directory / "parts.json").read_bytes())
    parts = manifest["parts"]
    if not parts or manifest["name"] != "mission.npz":
        raise ValueError("Invalid mission archive")
    if destination.exists():
        with destination.open("rb") as stream:
            if hashlib.file_digest(stream, "sha256").hexdigest() == manifest["sha256"]:
                return manifest
        raise FileExistsError(f"Different file already exists at {destination}")
    total = hashlib.sha256()
    length = 0
    with destination.open("xb") as output:
        try:
            for i, part in enumerate(parts, start=1):
                name = f"mission.npz.{i:03d}"
                if part["name"] != name:
                    raise ValueError(f"Expected part {name}")
                data = (directory / name).read_bytes()
                if len(data) != part["bytes"] or hashlib.sha256(data).hexdigest() != part["sha256"]:
                    raise ValueError(f"Damaged part {name}")
                output.write(data)
                length += len(data)
                total.update(data)
            if length != manifest["bytes"] or total.hexdigest() != manifest["sha256"]:
                raise ValueError("Reconstructed trace does not match the whole-file digest")
        except BaseException:
            output.close()
            destination.unlink()
            raise
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    split = sub.add_parser("pack")
    split.add_argument("source", type=Path)
    split.add_argument("directory", type=Path)
    join = sub.add_parser("restore")
    join.add_argument("directory", type=Path)
    join.add_argument("destination", type=Path)
    args = parser.parse_args()
    if args.action == "pack":
        result = pack(args.source, args.directory)
    else:
        result = restore(args.directory, args.destination)
    print(f"{result['bytes']} bytes, {len(result['parts'])} parts, SHA-256 {result['sha256']}")


if __name__ == "__main__":
    main()
