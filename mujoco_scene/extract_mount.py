"""Rebuild the fixed exterior only for the removable game prop scene."""

import argparse
from collections import defaultdict
from pathlib import Path

from cad_extract import component_models, leaves, load_vehicle, write_mesh


def split(source):
    # load_vehicle checks the source hash. Keep the same tessellation, placement and
    # display palette as the original scene. Never rewrite the normal exterior meshes.
    groups = defaultdict(list)
    load_vehicle(source, groups)
    models = component_models(source.read_bytes())
    fixed = defaultdict(list)
    index = defaultdict(int)
    for route, n, _, _, exterior in leaves(models):
        if not exterior or route.startswith("机械臂-"):
            continue
        tint = ("graphite", "slate", "steel", "midnight", "steel")[n % 5]
        points, faces = groups["exterior", tint][index[tint]]
        index[tint] += 1
        low, high = points.min(axis=0), points.max(axis=0)
        # Clear the occupied front bay and top crosspiece for the training carrier.
        if low[1] > 0.093 and low[2] > 0.398 and high[2] < 0.51:
            continue
        fixed[tint].append((points, faces))
    for tint, pieces in fixed.items():
        print(tint, len(pieces), write_mesh("carrier_mount_" + tint, pieces))
    assert sum(index.values()) == 99 and sum(map(len, fixed.values())) == 76


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("assembly", type=Path)
    split(parser.parse_args().assembly)
