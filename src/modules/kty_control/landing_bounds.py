"""Export the native numeric ranges missing from PX4's runtime param API."""
import math
from pathlib import Path
import sys

import yaml


def generate(sources):
    names = ('MPC_LAND_ALT1', 'MPC_LAND_ALT2', 'MPC_LAND_ALT3', 'MPC_Z_VEL_MAX_DN')
    limits = {}
    for path in sources:
        for group in yaml.safe_load(Path(path).read_text())['parameters']:
            for name, spec in group['definitions'].items():
                if name not in names:
                    continue
                low, high = float(spec['min']), float(spec['max'])
                if (name in limits or spec['type'] != 'float' or not math.isfinite(low)
                        or not math.isfinite(high) or low > high):
                    raise ValueError(f'Invalid native range for {name}')
                limits[name] = low, high

    lines = ['#pragma once', 'namespace kty { namespace bounds {']
    for name in names:
        low, high = limits[name]
        if name == 'MPC_Z_VEL_MAX_DN':
            lines.append(f'constexpr float max_{name} = {high}f;')
        lines.append(f'inline bool valid_{name}(float x) {{ return x >= {low}f && x <= {high}f; }}')
    return '\n'.join(lines + ['} }', ''])


if __name__ == '__main__':
    Path(sys.argv[1]).write_text(generate(sys.argv[2:]))
