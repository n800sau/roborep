#!/usr/bin/env python3
"""Append a country-code column to pipe-separated table rows.

Usage:
    some_command | ip_geo_table.py <ip-column-index> [extra-columns...]

Reads stdin lines of '|' separated fields, looks up the country for the
IP in the given column via ip-api.com (cached in
~/.cache/ip_geo_cache.json), and prints an aligned table.
"""

import json
import sys
import urllib.request
from pathlib import Path

CACHE = Path.home() / ".cache" / "ip_geo_cache.json"
API = "http://ip-api.com/batch?fields=status,country,query"


def load_cache():
    if CACHE.exists():
        try:
            return json.loads(CACHE.read_text())
        except (json.JSONDecodeError, OSError):
            pass
    return {}


def save_cache(cache):
    try:
        CACHE.parent.mkdir(parents=True, exist_ok=True)
        CACHE.write_text(json.dumps(cache))
    except OSError:
        pass


def lookup(ips):
    """Return {ip: country_code} for IPs not in cache."""
    cache = load_cache()
    missing = [ip for ip in ips if ip not in cache]
    for i in range(0, len(missing), 100):
        batch = missing[i:i + 100]
        try:
            req = urllib.request.Request(
                API, data=json.dumps(batch).encode(),
                headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=15) as r:
                for row in json.loads(r.read()):
                    cache[row["query"]] = (
                        row.get("country", "?")
                        if row.get("status") == "success" else "?")
        except OSError:
            for ip in batch:
                cache[ip] = "?"
    save_cache(cache)
    return cache


def main():
    if len(sys.argv) < 2:
        sys.exit("usage: ip_geo_table.py <ip-column-index>")
    ip_col = int(sys.argv[1])

    rows = []
    for line in sys.stdin:
        line = line.rstrip("\n")
        if line.strip():
            rows.append(line.split("|"))

    cache = lookup({row[ip_col] for row in rows})

    ncols = len(rows[0]) if rows else 0
    names = sys.argv[2:]
    headers = (names + [f"col{i}" for i in range(len(names), ncols)])[:ncols] + ["country"]
    body = [[*row, cache.get(row[ip_col], "?")] for row in rows]

    widths = [0] * len(headers)
    for row in [headers] + body:
        for i, cell in enumerate(row):
            widths[i] = max(widths[i], len(str(cell)))

    def fmt(cells):
        return "  ".join(str(c).ljust(w) for c, w in zip(cells, widths)).rstrip()

    if headers:
        print(fmt(headers))
        print(fmt(["-" * w for w in widths]))
    for row in body:
        print(fmt(row))


if __name__ == "__main__":
    main()
