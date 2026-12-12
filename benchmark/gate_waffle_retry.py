"""Opt-in Waffle replay: admit already-exported retries using causal image geometry."""
import argparse
import csv
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

from mark_recovered_flow import HEADER, mark, rows

RADIUS_MIN_PX = 68.0
CENTER_FACTOR_MAX = 0.11


def image_supported(datum):
    g = datum.get("inlier_geometry")
    n = datum.get("inliers")
    if not isinstance(g, dict) or type(n) is not int or n < 12:
        return False
    r, f = (g.get(k) for k in ("centered_rms_radius_px", "image_center_variance_inflation"))
    return (type(r) in (int, float) and math.isfinite(r) and r >= RADIUS_MIN_PX
            and type(f) in (int, float) and math.isfinite(f) and f >= 1
            and f <= CENTER_FACTOR_MAX * n)


def gate(baseline, candidate, diagnostic, output):
    with TemporaryDirectory() as d:
        tagged = Path(d)/"tagged.csv"
        total = mark(baseline, candidate, diagnostic, tagged, allow_empty=True)
        keep = {r["stamp_ns"] for line in diagnostic.read_text().splitlines()
                if (r := json.loads(line)).get("corner_retry") is True and image_supported(r)}
        with output.open("w", newline="") as handle:
            writer = csv.writer(handle, lineterminator="\n")
            writer.writerow(HEADER)
            for event in rows(tagged):
                if event[1] != "flow_recovered":
                    writer.writerow(event)
                elif int(event[0]) in keep:
                    writer.writerow([event[0], "flow", *event[2:]])
    return dict(retry_total=total, retry_kept=len(keep), retry_rejected=total-len(keep),
                radius_min_px=RADIUS_MIN_PX, center_factor_max=CENTER_FACTOR_MAX)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("baseline", "candidate", "diagnostic", "output"):
        parser.add_argument("--"+name, type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(gate(args.baseline, args.candidate, args.diagnostic, args.output)))


if __name__ == "__main__":
    main()
