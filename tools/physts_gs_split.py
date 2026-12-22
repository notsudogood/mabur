#!/usr/bin/env python3
"""physts_gs_split -- turn a GS physts.log ([physts_hunt], experiment) into
one rx.physts JSONL stream per card for devourer's tools/physts_hunt.py.

    python3 tools/physts_gs_split.py physts.log -o out/
    python3 ../devourer/tools/physts_hunt.py out/physts-card1.jsonl --rate 15

Per card because the analyzer's "a loss within the next H frames" walks one
receiver's frame sequence; mixing two cards would interleave two links.
Every line in physts.log is already a drone frame (maburgs drops foreign
CRC-good frames before logging), so sa is written as 1. Header (physts),
drop (D) and cap (X) lines are counted and reported, not converted.
"""

import argparse
import json
import os
import sys
from collections import defaultdict


def split(path, outdir):
    os.makedirs(outdir, exist_ok=True)
    outs = {}
    stats = defaultdict(lambda: {"n": 0, "bad": 0, "pages": defaultdict(int)})
    headers, drops, capped = [], 0, False
    with open(path, "r", errors="replace") as fh:
        for line in fh:
            parts = line.split()
            if not parts:
                continue
            if parts[0] == "physts":
                headers.append(line.strip())
                continue
            if parts[0] == "D" and len(parts) >= 3:
                drops = max(drops, int(parts[2]))
                continue
            if parts[0] == "X":
                capped = True
                continue
            if parts[0] != "F" or len(parts) != 9:
                continue
            t_us, card, crc, rate, bw, ln, ch, raw = parts[1:]
            try:
                page = int(raw[:2], 16) & 0x0F
            except ValueError:
                continue
            card = int(card)
            if card not in outs:
                outs[card] = open(os.path.join(outdir, "physts-card%d.jsonl" % card), "w")
            ev = {"ev": "rx.physts", "t": int(t_us) // 1000, "t_us": int(t_us),
                  "len": int(ln), "crc": int(crc), "sa": 1, "rate": int(rate),
                  "bw": int(bw), "ch": int(ch), "page": page, "raw": raw}
            outs[card].write(json.dumps(ev, separators=(",", ":")) + "\n")
            s = stats[card]
            s["n"] += 1
            s["bad"] += int(crc)
            s["pages"][page] += 1
    for f in outs.values():
        f.close()
    for h in headers:
        print(h)
    for card in sorted(stats):
        s = stats[card]
        print("card %d: %d frames, %d FCS-bad, pages %s -> %s" % (
            card, s["n"], s["bad"], dict(sorted(s["pages"].items())),
            os.path.join(outdir, "physts-card%d.jsonl" % card)))
    if drops:
        print("WARNING: the GS dropped %d records (disk too slow): sequences have gaps" % drops)
    if capped:
        print("note: the log hit max_mb and stopped early")
    return stats


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log")
    ap.add_argument("-o", "--outdir", default="physts-split")
    a = ap.parse_args()
    split(a.log, a.outdir)
    return 0


if __name__ == "__main__":
    sys.exit(main())
