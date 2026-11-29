"""Reference step block: a printed object whose step heights are known, so a real scan has a
truth to be measured against (`scan_bench eval-steps`, android/core/algo/src/bench/steps.rs).

A staircase of `steps` tops, `step_w` wide each along X and `depth` deep along Y, the tops at
`h1` .. `h4` above the bottom face. Unequal rises (5, 10, 15 mm by default) keep the tops apart
in a scan, and the 30 mm from the lowest to the highest top is long enough for a 1 % depth
scale error to show as 0.3 mm.

The tops are horizontal faces, printed as top layers: flat, and exactly as high as the layers
make them. Measure each top's height above the bottom face with a caliper's depth rod (block on
a flat plate) and give those to `eval-steps --heights`. Only the tops count; the risers'
corners carry a fillet, which keeps them clean to print and off the tops.

Printed as built, bottom face on the bed, no supports. A light, matte filament (white or grey
PLA): the laser line on dark or glossy plastic is weak or smeared. 0.2 mm layers, at least 5 top
layers, ironing on, 3 walls. The bottom edge has a chamfer so the first layers' squish does not
stand out. Units mm.
"""
import cadquery as cq

PARAMS = {
    'h1': {'default': 5.0, 'min': 2.0, 'max': 20.0, 'step': 0.5},
    'h2': {'default': 10.0, 'min': 4.0, 'max': 30.0, 'step': 0.5},
    'h3': {'default': 20.0, 'min': 6.0, 'max': 40.0, 'step': 0.5},
    'h4': {'default': 35.0, 'min': 8.0, 'max': 60.0, 'step': 0.5},
    'step_w': {'default': 14.0, 'min': 8.0, 'max': 30.0, 'step': 1.0},
    'depth': {'default': 40.0, 'min': 20.0, 'max': 80.0, 'step': 1.0},
}

FOOT_CHAMFER = 0.4    # bottom edge, against the first layers' squish
RISER_FILLET = 1.0    # inside corner at each riser's foot


def build(p):
    heights = [p['h1'], p['h2'], p['h3'], p['h4']]
    assert all(a < b for a, b in zip(heights, heights[1:])), 'the tops must rise'
    w, depth = p['step_w'], p['depth']
    # the staircase's side outline in XZ, extruded along Y
    outline = [(0.0, 0.0), (0.0, heights[0])]
    for i, h in enumerate(heights[1:], start=1):
        outline += [(i * w, heights[i - 1]), (i * w, h)]
    outline += [(len(heights) * w, heights[-1]), (len(heights) * w, 0.0)]
    body = cq.Workplane('XZ').polyline(outline).close().extrude(-depth)
    # the risers' inside corners: edges along Y at the foot of each riser
    for i, h in enumerate(heights[:-1], start=1):
        body = body.edges(cq.selectors.NearestToPointSelector((i * w, depth / 2, h))).fillet(RISER_FILLET)
    return body.faces('<Z').edges().chamfer(FOOT_CHAMFER).val()
