"""Tag only independently verified additions in a paired optical-flow CSV."""
import argparse
import csv
import json
from pathlib import Path

HEADER = ["stamp_ns", "kind", "v0", "v1"]


def rows(path):
    with path.open(newline="") as file:
        source = csv.reader(file)
        if next(source) != HEADER:
            raise ValueError(f"wrong header in {path}")
        yield from source


def mark(baseline, candidate, diagnostic, output, *, allow_empty=False):
    recovered = set()
    for line in diagnostic.read_text().splitlines():
        datum = json.loads(line)
        if datum.get("corner_retry") is True:
            if datum["reason"] != "ok" or datum["stamp_ns"] in recovered:
                raise ValueError("invalid recovered stamp")
            recovered.add(datum["stamp_ns"])
    original = list(rows(baseline))
    tagged, retained = [], []
    seen = set()
    for row in rows(candidate):
        stamp, kind, a, b = row
        if kind == "flow" and int(stamp) in recovered:
            if int(stamp) in seen:
                raise ValueError("duplicate recovered flow event")
            seen.add(int(stamp))
            tagged.append([stamp, "flow_recovered", a, b])
        else:
            tagged.append(row)
            retained.append(row)
    if (not seen and not allow_empty) or seen != recovered or retained != original:
        raise ValueError("retry replay is not the untouched baseline plus the marked recovered events")
    with output.open("w", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(HEADER)
        writer.writerows(tagged)
    return len(seen)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for option in ("baseline", "candidate", "diagnostic", "output"):
        parser.add_argument("--" + option, required=True, type=Path)
    args = parser.parse_args()
    print(f"M11_RECOVERED_MARKS {mark(args.baseline, args.candidate, args.diagnostic, args.output)}")
