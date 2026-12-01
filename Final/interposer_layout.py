"""Deterministic rectangular interposer packing shared by the pipeline."""


def pack_footprints(footprints, rows, cols, gap):
    """Shelf-pack fixed-orientation footprints, leaving a gap between them."""
    placements = {}
    x = y = row_height = 0
    for footprint in footprints:
        width, height = int(footprint["w"]), int(footprint["h"])
        if width > cols or height > rows:
            return None
        if x and x + width > cols:
            y += row_height + gap
            x = row_height = 0
        if y + height > rows:
            return None
        placements[footprint["key"]] = (x, y, width, height)
        x += width + gap
        row_height = max(row_height, height)
    return placements


def compute_interposer_plan(footprints, gap):
    """Return (rows, cols, placements) for the smallest-area shelf layout.

    Search integer shelf widths in both directions without rotating chiplets.
    Equal-area layouts prefer the shorter longest side, then fewer rows.
    Dimensions cover the footprints and required gaps, without outer padding.
    """
    footprints = list(footprints)
    gap = int(gap)
    if gap < 0:
        raise ValueError("Interposer gap must be non-negative")
    if not footprints:
        return 0, 0, {}
    if any(int(fp["w"]) < 1 or int(fp["h"]) < 1 for fp in footprints):
        raise ValueError("Chiplet footprints must have positive dimensions")

    best = None
    for transpose in (False, True):
        oriented = (
            [dict(fp, w=fp["h"], h=fp["w"]) for fp in footprints]
            if transpose else footprints
        )
        max_rows = sum(int(fp["h"]) for fp in oriented) + gap * (len(oriented) - 1)
        max_cols = sum(int(fp["w"]) for fp in oriented) + gap * (len(oriented) - 1)
        for width in range(max(int(fp["w"]) for fp in oriented), max_cols + 1):
            placements = pack_footprints(oriented, max_rows, width, gap)
            cols = max(x + w for x, y, w, h in placements.values())
            rows = max(y + h for x, y, w, h in placements.values())
            if transpose:
                rows, cols = cols, rows
                placements = {key: (y, x, h, w) for key, (x, y, w, h) in placements.items()}
            score = (rows * cols, max(rows, cols), rows)
            if best is None or score < best[0]:
                best = score, rows, cols, placements
    return best[1:]
