#!/usr/bin/env python3
"""Fail if files that are about to be published contain internal infrastructure details.

hscalib-engine is a public repository. Run this before every push and in CI:
    python3 tools/check_public.py            # all tracked files
    python3 tools/check_public.py PATH...    # specific files or directories
"""
from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PATTERNS = {
    "private key": re.compile(r"BEGIN [A-Z ]*PRIVATE KEY"),
    "access token": re.compile(r"\b(?:glpat-|ghp_|gho_|github_pat_|xox[abp]-|AKIA)[A-Za-z0-9_-]{8,}"),
    "credential assignment": re.compile(r"(?i)\b(?:password|passwd|secret|api_key)\s*[:=]\s*['\"][^'\"\s]{4,}['\"]"),
    "URL with credentials": re.compile(r"[a-z][a-z0-9+.-]*://[^/\s:@]+:[^/\s@]+@"),
    "internal host": re.compile(r"(?i)huanshi|harbor\.|omnisense|\.corp\b|\.lan\b|\.intranet\b"),
    "private IPv4": re.compile(r"\b(?:10\.\d{1,3}|172\.(?:1[6-9]|2\d|3[01])|192\.168)\.\d{1,3}\.\d{1,3}\b"),
    "developer home": re.compile(r"/Users/[A-Za-z0-9_.-]+|/home/(?!orbvi\b)[A-Za-z0-9_.-]+|[A-Z]:\\\\Users\\\\"),
    "internal email": re.compile(r"(?i)[A-Za-z0-9._%+-]+@(?:[A-Za-z0-9-]+\.)*huanshizhineng\.com\b"),
}
# Public product defaults that are part of the device contract, not infrastructure.
ALLOWED = {
    "private IPv4": {"192.168.3.100"},
    # Third-party upstream text: Livox message headers and the rovio export template.
    "developer home": {"/home/dji", "/home/user"},
}
SKIP = {"LICENSE", "tools/check_public.py"}


def files(arguments):
    if arguments:
        for argument in arguments:
            path = Path(argument)
            yield from (p for p in path.rglob("*") if p.is_file()) if path.is_dir() else [path]
        return
    listed = subprocess.run(["git", "ls-files", "-z"], cwd=ROOT, capture_output=True, check=True).stdout
    for name in listed.decode().split("\0"):
        if name:
            yield ROOT / name


def scan(paths):
    problems = []
    for path in paths:
        relative = path.resolve().relative_to(ROOT).as_posix() if path.resolve().is_relative_to(ROOT) else str(path)
        if relative in SKIP or "__pycache__" in path.parts:
            continue
        try:
            text = path.read_text(encoding="utf-8")
        except (UnicodeDecodeError, OSError):
            continue
        for number, line in enumerate(text.splitlines(), 1):
            for label, pattern in PATTERNS.items():
                for match in pattern.finditer(line):
                    if match.group(0) not in ALLOWED.get(label, ()):
                        problems.append(f"{relative}:{number}: {label}: {match.group(0)}")
    return problems


def main(arguments):
    problems = scan(files(arguments))
    for problem in problems:
        print(problem, file=sys.stderr)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
