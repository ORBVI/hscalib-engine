"""tools/check_public.py passes on this repository and catches leaks."""
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def test_public_hygiene_scan_passes_and_catches_leaks(tmp_path):
    assert subprocess.run([sys.executable, str(ROOT / "tools/check_public.py")], cwd=ROOT).returncode == 0
    leak = tmp_path / "leak.txt"
    # Assembled at runtime so the scan of this file itself stays clean.
    leak.write_text("url = 'https://user" + ":pw@example.org/x'\nhost " + ".".join(["10", "1", "2", "3"]) + "\n")
    result = subprocess.run([sys.executable, str(ROOT / "tools/check_public.py"), str(leak)], capture_output=True, text=True)
    assert result.returncode == 1 and "URL with credentials" in result.stderr and "private IPv4" in result.stderr
    # Internal names are matched by hash; prove it with a made-up name passed the way CI passes secrets.
    import hashlib
    leak.write_text("contact: someone@examplecorpname.com\n")
    clean = subprocess.run([sys.executable, str(ROOT / "tools/check_public.py"), str(leak)], capture_output=True, text=True)
    assert clean.returncode == 0
    environment = {**os.environ, "HSCALIB_PRIVATE_TERMS_SHA256": hashlib.sha256(b"examplecorpname").hexdigest()}
    result = subprocess.run([sys.executable, str(ROOT / "tools/check_public.py"), str(leak)], capture_output=True, text=True, env=environment)
    assert result.returncode == 1 and "internal name: examplecorpname" in result.stderr
