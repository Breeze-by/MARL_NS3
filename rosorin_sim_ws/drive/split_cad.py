"""Separate complete connected parts of the vendor binary STL without cutting triangles."""
from pathlib import Path
import struct

import numpy as np
from scipy.optimize import minimize
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import ConvexHull


HERE = Path(__file__).resolve().parent
SOURCE = HERE.parent / 'src/rosorin_description/meshes/base_link_mec.stl'
DEST = HERE / 'meshes'
TRIANGLE = np.dtype([('normal', '<3f4'), ('vertices', '<f4', (3, 3)), ('attr', '<u2')])


def wheel_center(points):
    # Fit the outer roller envelope in the rolling plane. Use mid-width for Y.
    xz = points[:, (0, 2)]
    rim = xz[ConvexHull(xz).vertices]
    mid = (points.min(0) + points.max(0)) / 2
    fit = minimize(lambda p: np.linalg.norm(rim - p, axis=1).max(), mid[[0, 2]],
                   method='Nelder-Mead', options={'xatol': 1e-10, 'fatol': 1e-10})
    if not fit.success:
        raise ValueError(fit.message)
    mid[[0, 2]] = fit.x
    return mid, fit.fun


def save(part, facets):
    with (DEST / (part + '.stl')).open('wb') as output:
        output.write(struct.pack('<80sI', part.encode(), len(facets)))
        facets.tofile(output)


def main():
    facets = np.fromfile(SOURCE, dtype=TRIANGLE, offset=84)
    points, ids = np.unique(facets['vertices'].reshape(-1, 3), axis=0, return_inverse=True)
    ids = ids.reshape(-1, 3)
    # Two edges per facet connect all three vertices. Every component remains intact.
    edges = ids[:, :2].ravel(), ids[:, 1:].ravel()
    graph = coo_matrix((np.ones(2 * len(ids)), edges), shape=(len(points), len(points)))
    count, labels = connected_components(graph, directed=False)
    low = np.full((count, 3), np.inf)
    high = -low
    np.minimum.at(low, labels, points)
    np.maximum.at(high, labels, points)
    x, y, _ = ((low + high) / 2).T
    parts = labels[ids[:, 0]]
    DEST.mkdir(exist_ok=True)
    chassis = np.ones(len(facets), dtype=bool)
    # On base_link_mec, motor shafts and collars have |mid-Y| < 71 mm.
    # Hubs, roller pins and rollers lie beyond that line in four disjoint quadrants.
    for end, axis in [('front', x), ('rear', -x)]:
        for side, lateral in [('left', y), ('right', -y)]:
            name = end + '_' + side
            selected = ((axis > 0) & (lateral > .071))[parts]
            chassis[selected] = False
            wheel = facets[selected]
            origin, radius = wheel_center(wheel['vertices'].reshape(-1, 3).astype(float))
            wheel['vertices'] -= origin
            save(name, wheel)
            print(name, len(wheel), 'origin_m', origin, 'radius_m', round(radius, 8))
    save('chassis', facets[chassis])
    print('chassis', chassis.sum(), 'of', len(facets), 'triangles')


if __name__ == '__main__':
    main()
