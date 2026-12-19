# SPDX-License-Identifier: MPL-2.0
"""Kalibr stereo camera + IMU solve of one bag (``scripts/kalibr_native.py --mode bag``) from Python."""
import json
from pathlib import Path
import tempfile

from ._run import ENGINE, run

ADAPTER = ENGINE / 'scripts' / 'kalibr_native.py'


def run_prefix(python, kalibr_prefix):
    """Command prefix that runs one Kalibr CLI by name (append the CLI name and its arguments)."""
    return [str(python), str(ADAPTER), '--kalibr-prefix', str(kalibr_prefix), '--run']


def solve_bag(python, kalibr_prefix, bag, parameters, output, timeout=None):
    """Solve ``bag`` with a parameter set (see ``vins_solve.parameters``) into the new directory ``output``.

    ``python`` is the Kalibr environment's interpreter, ``kalibr_prefix`` the install's
    site-packages. Returns the record of ``<bag>-solve.json``: the parameters, the IMU rate used
    and measured, sampling, optimization summary, ``camchain_imucam`` and ``opencv_version``.
    """
    output, bag = Path(output), Path(bag)
    with tempfile.TemporaryDirectory() as temporary:
        source = Path(temporary) / 'parameters.json'
        source.write_text(json.dumps(parameters, indent=2) + '\n', encoding='utf-8')
        run([python, ADAPTER, '--kalibr-prefix', kalibr_prefix, '--mode', 'bag', '--bag', bag,
             '--parameters', source, '--output', output], timeout=timeout)
    return json.loads((output / f'{bag.stem}-solve.json').read_text(encoding='utf-8'))
