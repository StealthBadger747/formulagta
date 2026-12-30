"""Packs race_ai.dll and the folder package into the zip that players download, and checks it.

    python tools/pack.py build/Release/race_ai.dll

Writes to dist: FormulaGTA-<version>.zip, its .sha256 and notes.md (this version's part of CHANGELOG.md).
The version comes from src/CMakeLists.txt. With --tag v<version> it stops if the tag is another version.
"""
import argparse
import hashlib
import pathlib
import re
import sys
import zipfile

REPO = pathlib.Path(__file__).resolve().parent.parent
# What AmericasLauncher's one-click install takes: data under mods/, and only these texts beside it.
DATA_TYPES = {".ini", ".json", ".toml", ".cfg", ".txt", ".png", ".dds", ".wav"}
TOP_FILES = {"README.txt", "LICENSE.txt", "THIRD_PARTY_NOTICES.txt"}


def version() -> str:
    text = (REPO / "src/CMakeLists.txt").read_text("utf-8")
    number = re.search(r"project\(formula_gta VERSION ([\d.]+)", text)
    label = re.search(r'set\(FORMULA_GTA_LABEL "([^"]*)"\)', text)
    if not number or not label:
        raise SystemExit("no version in src/CMakeLists.txt")
    return number.group(1) + label.group(1)


def notes(release: str) -> str:
    text = (REPO / "CHANGELOG.md").read_text("utf-8")
    part = re.search(rf"(?ms)^## {re.escape(release)}\b[^\n]*\n(.*?)(?=^## |\Z)", text)
    if not part or not part.group(1).strip():
        raise SystemExit(f"CHANGELOG.md says nothing about {release}")
    return part.group(1).strip() + "\n"


def windows_text(path: pathlib.Path, release: str = "") -> bytes:
    return path.read_text("utf-8").replace("{version}", release or "{version}").replace("\n", "\r\n").encode("utf-8")


def binary(path: pathlib.Path, magic: bytes, release: str) -> bytes:
    code = path.read_bytes()
    if not code.startswith(magic) or len(code) < 100_000:
        raise SystemExit(f"{path} is not the mod")
    if release.encode() not in code:
        raise SystemExit(f"{path} was not built as {release}")
    return code


def data(prefix: str) -> dict[str, bytes]:
    folder = REPO / "package/race_ai"
    return {prefix + path.relative_to(folder).as_posix(): path.read_bytes()
            for path in sorted(folder.rglob("*")) if path.is_file()}


def contents(dll: pathlib.Path, release: str) -> dict[str, bytes]:
    return {"README.txt": windows_text(REPO / "package/README.txt", release),
            "LICENSE.txt": windows_text(REPO / "LICENSE"),
            "THIRD_PARTY_NOTICES.txt": windows_text(REPO / "THIRD_PARTY_NOTICES.md"),
            "mods/race_ai.dll": binary(dll, b"MZ", release),
            **data("mods/race_ai/")}


def check(files: dict[str, bytes]) -> None:
    wrong = [name for name in files if name not in TOP_FILES and name != "mods/race_ai.dll" and not (
        name.startswith("mods/race_ai/") and pathlib.PurePosixPath(name).suffix in DATA_TYPES)]
    empty = [name for name, content in files.items() if not content]
    if wrong or empty or len(files) > 256:
        raise SystemExit(f"the launcher would refuse this zip: {wrong or empty or len(files)}")
    if not any(name.startswith("mods/race_ai/tracks/") for name in files):
        raise SystemExit("no courses in the package")


def arguments(description: str, built: str) -> tuple[argparse.Namespace, str]:
    parser = argparse.ArgumentParser(description=description.split("\n")[0])
    parser.add_argument(built, type=pathlib.Path)
    parser.add_argument("--tag")
    parser.add_argument("--out", type=pathlib.Path, default=REPO / "dist")
    options = parser.parse_args()
    release = version()
    if options.tag and options.tag != f"v{release}":
        raise SystemExit(f"the tag is {options.tag}, the source is v{release}")
    return options, release


def write(archive: pathlib.Path, files: dict[str, bytes]) -> None:
    archive.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as pack:
        for name, content in files.items():
            pack.writestr(name, content)
    digest = hashlib.sha256(archive.read_bytes()).hexdigest()
    archive.with_name(f"{archive.name}.sha256").write_text(f"{digest}  {archive.name}\n", "ascii", newline="\n")
    print(f"{archive} ({archive.stat().st_size / 1e6:.1f} MB, {len(files)} files)\nsha256 {digest}")


def main() -> int:
    options, release = arguments(__doc__, "dll")
    text = notes(release)
    files = contents(options.dll, release)
    check(files)
    write(options.out / f"FormulaGTA-{release}.zip", files)
    (options.out / "notes.md").write_text(text, "utf-8", newline="\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
