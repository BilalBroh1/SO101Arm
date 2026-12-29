"""Publish reviewed milestone 1 captures without touching the operator's Git checkout."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
from zipfile import BadZipFile, ZipFile

REPO = "https://github.com/BilalBroh1/SO101Arm"
DEST = Path("tests/milestone1testset1")
WEB_UPLOAD = f"{REPO}/upload/main/{DEST.as_posix()}"
NAME = re.compile(r"capture-[0-9]{8}-[0-9]{6}-[0-9]{6}\.zip")
REQUIRED = {"report.json", "overhead.png", "dashboard.png"}
ALLOWED = REQUIRED | {"wrist.png", "mask.png", "board.png", "annotated.png"}


def choose(folder):
    captures = sorted(p for p in folder.glob("capture-*.zip")
                      if NAME.fullmatch(p.name) and p.is_file() and not p.is_symlink())
    if not captures:
        raise ValueError("No camera captures in outputs. Start run.bat and press S to save.")
    for i, path in enumerate(captures, 1):
        print(f"{i:3}   {path.name}   {path.stat().st_size / 1e6:.1f} MB")
    answer = input("Enter file numbers separated by spaces, Enter for latest 3, or Q to quit: ").strip()
    if answer.lower() == "q":
        return []
    if not answer:
        return captures[-3:]
    numbers = answer.replace(",", " ").split()
    if not numbers or not all(n.isdecimal() and 1 <= int(n) <= len(captures) for n in numbers):
        raise ValueError("Use the file numbers shown in the list.")
    return sorted({captures[int(n)-1] for n in numbers})


def validate(path):
    with ZipFile(path) as archive:
        names = archive.namelist()
        if not REQUIRED <= set(names) <= ALLOWED or len(names) != len(set(names)):
            raise ValueError(f"Unexpected contents in {path.name}. Check the capture before sharing.")
        if archive.testzip() is not None:
            raise ValueError(f"Damaged capture: {path.name}")


def publish(paths):
    # A separate shallow clone works even when the user downloaded the project
    # as a ZIP. Staged desktop edits and local commits never enter this push.
    with tempfile.TemporaryDirectory() as temp:
        def git(*args):
            return subprocess.run(["git", *args], cwd=temp, check=True)

        git("clone", "--depth", "1", "--branch", "main", REPO + ".git", ".")
        target = Path(temp) / DEST
        target.mkdir(parents=True, exist_ok=True)
        additions = []
        for path in paths:
            dest = target / path.name
            if dest.exists():
                if dest.read_bytes() != path.read_bytes():
                    raise ValueError(f"Different file already on main: {path.name}. Nothing overwritten.")
                print(f"Already uploaded: {path.name}")
                continue
            shutil.copyfile(path, dest)
            validate(dest)
            additions.append((DEST / path.name).as_posix())
        if additions:
            git("add", "--", *additions)
            git("commit", "-m", "Add milestone 1 test set 1 captures", "--", *additions)
            git("push", "origin", "HEAD:refs/heads/main")
        print(f"Verified {len(paths)} capture(s) at {REPO}/tree/main/{DEST.as_posix()}")


def main():
    try:
        paths = choose(Path(__file__).resolve().parent / "outputs")
        if not paths:
            return 0
        print(f"Destination: {REPO}/tree/main/{DEST.as_posix()}")
        print("Full camera images will be in Git history. Check for private details first.")
        for path in paths:
            print(" ", path.name)
        if not shutil.which("git"):
            print("Git is unavailable. Upload the listed ZIPs in your browser instead:", WEB_UPLOAD)
            return 1
        if input("Type UPLOAD to publish these files, or Enter to cancel: ").strip() != "UPLOAD":
            print("Cancelled.")
            return 0
        publish(paths)
        return 0
    except (OSError, ValueError, BadZipFile, RuntimeError, subprocess.CalledProcessError, EOFError) as exc:
        print(f"Upload not confirmed: {exc}")
        print("Your local captures are unchanged. Check GitHub before retrying:", WEB_UPLOAD)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
