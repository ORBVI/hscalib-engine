# SPDX-License-Identifier: MPL-2.0
"""Run an algorithm tool and keep the end of its output for error messages."""
import subprocess
from pathlib import Path

ENGINE = Path(__file__).resolve().parent.parent


class ToolError(RuntimeError):
    """The tool exited with a code that the caller did not accept."""

    def __init__(self, command, returncode, output):
        self.command, self.returncode, self.output = command, returncode, output
        tail = '\n'.join(output.splitlines()[-20:])
        super().__init__(f'{Path(command[0]).name} exited {returncode}:\n{tail}')


def run(command, *, accept=(0,), cwd=None, env=None, timeout=None):
    command = [str(part) for part in command]
    result = subprocess.run(command, cwd=cwd, env=env, timeout=timeout,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors='replace')
    if result.returncode not in accept:
        raise ToolError(command, result.returncode, result.stdout)
    return result
