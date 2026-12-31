"""Packs race_ai.so and the PengVIn package into a zip for Linux players.

    python3 tools/pack_pengvin.py build/race_ai.so

Writes to dist: FormulaGTA-<version>-pengvin.zip and its .sha256. The zip holds one folder, race_ai/, with
mod.toml, race_ai.so, README.md and the data that comes with the mod in race_ai/race_ai/.
The version comes from src/CMakeLists.txt. With --tag v<version> it stops if the tag is another version.
"""
import pathlib
import sys

import pack


def text(path: pathlib.Path, release: str) -> bytes:
    return path.read_text("utf-8").replace("{version}", release).encode("utf-8")


def contents(so: pathlib.Path, release: str) -> dict[str, bytes]:
    return {
        "race_ai/mod.toml": text(pack.REPO / "package/pengvin/mod.toml", release),
        "race_ai/README.md": text(pack.REPO / "package/pengvin/README.md", release),
        "race_ai/LICENSE": (pack.REPO / "LICENSE").read_bytes(),
        "race_ai/THIRD_PARTY_NOTICES.md": (pack.REPO / "THIRD_PARTY_NOTICES.md").read_bytes(),
        "race_ai/race_ai.so": pack.binary(so, b"\x7fELF", release),
        **pack.data("race_ai/race_ai/"),
    }


def check(files: dict[str, bytes]) -> None:
    if not all(files.values()):
        raise SystemExit("the package has an empty file")
    if not any(name.startswith("race_ai/race_ai/tracks/") for name in files):
        raise SystemExit("no courses in the package")


def main() -> int:
    options, release = pack.arguments(__doc__, "so")
    files = contents(options.so, release)
    check(files)
    pack.write(options.out / f"FormulaGTA-{release}-pengvin.zip", files)
    return 0


if __name__ == "__main__":
    sys.exit(main())
