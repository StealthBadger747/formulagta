"""Packs race_ai.so and the PengVIn package into a zip for Linux players.

    python3 tools/pack_pengvin.py build/race_ai.so

Writes dist/FormulaGTA-<version>-pengvin.zip and its .sha256. The archive holds
one top-level folder `race_ai/` with mod.toml, race_ai.so, README.md and the
bundled data folder `race_ai/`. The version comes from src/CMakeLists.txt.
"""
import argparse
import hashlib
import pathlib
import re
import sys
import zipfile

REPO = pathlib.Path(__file__).resolve().parent.parent


def version() -> str:
    text = (REPO / "src/CMakeLists.txt").read_text("utf-8")
    number = re.search(r"project\(formula_gta VERSION ([\d.]+)", text)
    label = re.search(r'set\(FORMULA_GTA_LABEL "([^"]*)"\)', text)
    if not number or not label:
        raise SystemExit("no version in src/CMakeLists.txt")
    return number.group(1) + label.group(1)


def text(path: pathlib.Path, release: str) -> bytes:
    return path.read_text("utf-8").replace("{version}", release).encode("utf-8")


def contents(so: pathlib.Path, release: str) -> dict[str, bytes]:
    code = so.read_bytes()
    if code[:4] != b"\x7fELF" or len(code) < 100_000:
        raise SystemExit(f"{so} is not the Linux mod")
    if release.encode() not in code:
        raise SystemExit(f"{so} was not built as {release}")
    files = {
        "race_ai/mod.toml": text(REPO / "package/pengvin/mod.toml", release),
        "race_ai/README.md": text(REPO / "package/pengvin/README.md", release),
        "race_ai/LICENSE": (REPO / "LICENSE").read_bytes(),
        "race_ai/THIRD_PARTY_NOTICES.md": (REPO / "THIRD_PARTY_NOTICES.md").read_bytes(),
        "race_ai/race_ai.so": code,
    }
    data = REPO / "package/race_ai"
    for path in sorted(data.rglob("*")):
        if path.is_file():
            files["race_ai/race_ai/" + path.relative_to(data).as_posix()] = path.read_bytes()
    return files


def check(files: dict[str, bytes]) -> None:
    if len(files) > 512:
        raise SystemExit("too many files in the package")
    if any(not content for content in files.values()):
        raise SystemExit("the package has an empty file")
    if not any(name.startswith("race_ai/race_ai/tracks/") for name in files):
        raise SystemExit("no courses in the package")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("so", type=pathlib.Path)
    parser.add_argument("--tag")
    parser.add_argument("--out", type=pathlib.Path, default=REPO / "dist")
    options = parser.parse_args()
    release = version()
    if options.tag and options.tag != f"v{release}":
        raise SystemExit(f"the tag is {options.tag}, the source is v{release}")
    files = contents(options.so, release)
    check(files)
    options.out.mkdir(parents=True, exist_ok=True)
    archive = options.out / f"FormulaGTA-{release}-pengvin.zip"
    with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as pack:
        for name, content in files.items():
            pack.writestr(name, content)
    digest = hashlib.sha256(archive.read_bytes()).hexdigest()
    (options.out / f"{archive.name}.sha256").write_text(
        f"{digest}  {archive.name}\n", "ascii", newline="\n")
    print(f"{archive} ({archive.stat().st_size / 1e6:.1f} MB, {len(files)} files)\nsha256 {digest}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
