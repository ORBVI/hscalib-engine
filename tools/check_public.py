#!/usr/bin/env python3
"""Fail if files that are about to be published contain internal infrastructure details.

hscalib-engine is a public repository. Run this before every push and in CI:
    python3 tools/check_public.py            # all tracked files
    python3 tools/check_public.py PATH...    # specific files or directories
"""
from __future__ import annotations

import hashlib
import os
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
    "internal host": re.compile(r"(?i)harbor\.|\.corp\b|\.lan\b|\.intranet\b"),
    "private IPv4": re.compile(r"\b(?:10\.\d{1,3}|172\.(?:1[6-9]|2\d|3[01])|192\.168)\.\d{1,3}\.\d{1,3}\b"),
    "developer home": re.compile(r"/Users/[A-Za-z0-9_.-]+|/home/(?!orbvi\b)[A-Za-z0-9_.-]+|[A-Z]:\\\\Users\\\\"),
}
# Internal organisation, host and group names, stored only as SHA-256 of the lower-case word so
# this public file does not spell them out. CI may add more through HSCALIB_PRIVATE_TERMS_SHA256
# (comma-separated digests, e.g. from a repository secret). A word matches when it, or its first
# 7 letters, hashes to one of these.
PRIVATE_TERMS_SHA256 = {
    "9e3ea77f22234b73d55617d619e0959ea984c61d6678a76a2d2de417ae21b97e",
    "db8133cf61f2ed37a197c86b7ecd28bb151835e9b00ad9081ef75b7ddac9460b",
    "e8312067265e276a2364026c130448e7521f3dd6b6c75d9fb537c65fa6e350af",
} | {h.strip() for h in os.environ.get("HSCALIB_PRIVATE_TERMS_SHA256", "").split(",") if h.strip()}
WORD = re.compile(r"[a-z0-9]+")


def private_terms(line):
    for word in WORD.findall(line.lower()):
        for candidate in {word, word[:7]}:
            if hashlib.sha256(candidate.encode()).hexdigest() in PRIVATE_TERMS_SHA256:
                yield word
                break
# Public product defaults that are part of the device contract, not infrastructure.
ALLOWED = {
    "private IPv4": {"192.168.3.100"},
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
            for word in private_terms(line):
                problems.append(f"{relative}:{number}: internal name: {word}")
    return problems


def main(arguments):
    problems = scan(files(arguments))
    for problem in problems:
        print(problem, file=sys.stderr)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
