"""Download the XFOIL and AVL binaries into <repo>/bin/ (Windows x64).

These are Mark Drela / MIT freely-distributed executables, not committed to the
repo. Run once to enable the high-fidelity verify module:

    python tools/download_solvers.py
"""
import io
import urllib.request
import zipfile
from pathlib import Path

BIN = Path(__file__).resolve().parents[1] / "bin"
XFOIL_ZIP = "https://web.mit.edu/drela/Public/web/xfoil/XFOIL6.99.zip"
AVL_EXE = "https://web.mit.edu/drela/Public/web/avl/avl3.40_execs/WIN64/avl.exe"
_UA = {"User-Agent": "Mozilla/5.0"}


def _get(url: str) -> bytes:
    return urllib.request.urlopen(urllib.request.Request(url, headers=_UA), timeout=120).read()


def main() -> None:
    BIN.mkdir(exist_ok=True)

    print(f"Downloading AVL -> {BIN/'avl.exe'}")
    (BIN / "avl.exe").write_bytes(_get(AVL_EXE))

    print(f"Downloading XFOIL zip -> extracting xfoil.exe")
    with zipfile.ZipFile(io.BytesIO(_get(XFOIL_ZIP))) as z:
        for name in z.namelist():
            if name.lower().endswith("xfoil.exe"):
                (BIN / "xfoil.exe").write_bytes(z.read(name))
                break

    ok = (BIN / "avl.exe").exists() and (BIN / "xfoil.exe").exists()
    print("Done." if ok else "WARNING: one or both binaries missing.")


if __name__ == "__main__":
    main()
