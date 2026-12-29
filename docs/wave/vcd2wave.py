#!/usr/bin/env python3
"""WaveDrom JSON from a simulation VCD (docs/wave, chapter 6.7).

Reads one config (<name>.cfg.json): the VCD, the clock, a trigger and the
signals to show. Every signal is sampled just before each rising edge of
the clock (the value that edge sees), from the first trigger hit minus
`pre` cycles, for `cycles` cycles. Writes <name>.json next to the config;
render.sh turns it into <name>.svg (WaveDrom CLI).

Config keys:
  vcd      path of the VCD (tb/run.sh with TB_VCD_TEST=<n>, see gen.sh)
  clock    full name, e.g. TOP.clk
  trigger  {"signal": name, "value": v, "nth": 1}: first sample == v
  pre, cycles
  title, note (shown below the waves)
  signals  list of {"label", "sig", "fmt": "bit" | "hex" | "dec" |
           "enum", "enum": [names], "bits": [msb, lsb], "blank": [labels
           drawn as an empty line]}, or {"label", "vars": {name: sig},
           "expr": python expression of the names giving the label}, or a
           string: a group name
"""
import json
import os
import sys


def parse_vcd(path, wanted):
    """Value changes [(time, value-string)] for the wanted full names."""
    ids = {}  # vcd id -> [names]
    scope = []
    with open(path) as f:
        for line in f:
            t = line.split()
            if not t:
                continue
            if t[0] == "$scope":
                scope.append(t[2])
            elif t[0] == "$upscope":
                scope.pop()
            elif t[0] == "$var":
                name = ".".join(scope + [t[4]])
                if name in wanted:
                    ids.setdefault(t[3], []).append(name)
            elif t[0] == "$enddefinitions":
                break
        missing = set(wanted) - {n for v in ids.values() for n in v}
        if missing:
            sys.exit("not in the VCD: " + ", ".join(sorted(missing)))
        ch = {n: [] for n in wanted}
        now = 0
        for line in f:
            if not line or line[0] == "$":
                continue
            c = line[0]
            if c == "#":
                now = int(line[1:])
            elif c in "01xz":
                for n in ids.get(line[1:].strip(), ()):
                    ch[n].append((now, c))
            elif c == "b":
                val, vid = line[1:].split()
                for n in ids.get(vid, ()):
                    ch[n].append((now, val))
    return ch


def value_before(changes, t, cache):
    """Value of a signal just before time t (changes sorted by time)."""
    i = cache.get("i", 0)
    while i + 1 < len(changes) and changes[i + 1][0] < t:
        i += 1
    cache["i"] = i
    return changes[i][1] if changes and changes[0][0] < t else "x"


def to_int(v):
    return None if any(c in "xz" for c in v) else int(v, 2)


def main(cfg_path):
    cfg = json.load(open(cfg_path))
    here = os.path.dirname(os.path.abspath(cfg_path))
    sigs = [s for s in cfg["signals"] if isinstance(s, dict)]
    trig = cfg["trigger"]
    wanted = {cfg["clock"], trig["signal"]}
    for s in sigs:
        wanted |= set(s["vars"].values()) if "vars" in s else {s["sig"]}
    ch = parse_vcd(os.path.join(here, cfg["vcd"]), wanted)
    clk = ch[cfg["clock"]]
    edges = [t for (t, v), (_, p) in zip(clk[1:], clk[:-1]) if v == "1" and p == "0"]
    caches = {n: {} for n in wanted}
    samples = {n: [value_before(ch[n], t, caches[n]) for t in edges] for n in wanted}
    hits = [i for i, v in enumerate(samples[trig["signal"]])
            if to_int(v) == trig.get("value", 1)]
    if len(hits) < trig.get("nth", 1):
        sys.exit("trigger not found")
    start = max(0, hits[trig.get("nth", 1) - 1] - cfg.get("pre", 2))
    end = start + cfg["cycles"]

    out = [{"name": "clk", "wave": "p" + "." * (cfg["cycles"] - 1)}]
    for s in cfg["signals"]:
        if not isinstance(s, dict):
            out.append({})  # spacer, then the group name
            out.append({"name": s})
            continue
        if "vars" in s:
            # computed row: expr over the named samples, gives the label
            vals = []
            for i in range(start, end):
                env = {k: to_int(samples[v][i]) for k, v in s["vars"].items()}
                vals.append(str(eval(s["expr"], {}, env)))
            fmt = "label"
        else:
            vals = samples[s["sig"]][start:end]
            fmt = s.get("fmt", "bit")
        if "bits" in s:
            msb, lsb = s["bits"]
            vals = [v.zfill(msb + 1)[::-1][lsb:msb + 1][::-1] for v in vals]
        wave, data, last = "", [], None
        for v in vals:
            n = None if fmt == "label" else to_int(v)
            if fmt == "bit":
                c = "x" if n is None else str(n & 1)
                wave += "." if c == last else c
                last = c
                continue
            if fmt == "label":
                label = v
            elif n is None:
                label = "x"
            elif fmt == "enum":
                names = s["enum"]
                label = names[n] if n < len(names) else str(n)
            elif fmt == "dec":
                label = str(n)
            else:
                label = format(n, "x")
            if label == last:
                wave += "."
            elif label in s.get("blank", []):
                wave += "z"  # idle value: drawn as an empty line
            else:
                wave += "="
                data.append(label)
            last = label
        e = {"name": s["label"], "wave": wave}
        if data:
            e["data"] = data
        out.append(e)
    doc = {"signal": out, "config": {"hscale": cfg.get("hscale", 1)},
           "head": {"text": cfg["title"]}}
    if cfg.get("note"):
        doc["foot"] = {"text": cfg["note"]}
    name = os.path.basename(cfg_path).replace(".cfg.json", "")
    with open(os.path.join(here, name + ".json"), "w") as f:
        json.dump(doc, f, indent=1)
    print("wrote", name + ".json", "cycles", start, "-", end, "of", len(edges))


if __name__ == "__main__":
    for p in sys.argv[1:]:
        main(p)
