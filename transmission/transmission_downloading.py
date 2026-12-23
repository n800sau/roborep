#!/usr/bin/env python3
"""Show torrent status counts for transmission-daemon.

Usage:
    python3 transmission_downloading.py [host] [port] [username] [password] [--names]

Defaults come from environment variables:
    TRANSMISSION_HOST (default: 127.0.0.1)
    TRANSMISSION_PORT (default: 9091)
    TRANSMISSION_USER (default: empty)
    TRANSMISSION_PASS (default: empty)

Options:
    --names, -v   also list the name/progress/speed of each downloading torrent,
                  with its files as indented sub-entries
"""

import argparse
import json
import os
import sys
import time
from pathlib import Path

import requests

STATE_FILE = Path.home() / ".cache" / "transmission_downloading_state.json"


def rpc_url(host, port):
    scheme = "https" if port == 443 else "http"
    return f"{scheme}://{host}:{port}/transmission/rpc"


def get_session_id(session, url, auth):
    """Return the X-Transmission-Session-Id header value.

    Transmission answers the first RPC request with 409 Conflict and
    provides the session id in the response header.
    """
    r = session.post(url, json={"method": "session-get"}, auth=auth, timeout=10)
    if r.status_code not in (200, 409):
        r.raise_for_status()
    return r.headers.get("X-Transmission-Session-Id", "")


def rpc(session, url, auth, session_id, payload):
    headers = {"X-Transmission-Session-Id": session_id}
    r = session.post(url, json=payload, headers=headers, auth=auth, timeout=30)
    if r.status_code == 409:
        session_id = r.headers.get("X-Transmission-Session-Id", session_id)
        r = session.post(
            url, json=payload,
            headers={"X-Transmission-Session-Id": session_id},
            auth=auth, timeout=30,
        )
    r.raise_for_status()
    data = r.json()
    if data.get("result") != "success":
        raise RuntimeError(f"RPC error: {data.get('result')} - {data.get('result-details')}")
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("host", nargs="?", default=os.environ.get("TRANSMISSION_HOST", "127.0.0.1"))
    parser.add_argument("port", nargs="?", type=int, default=int(os.environ.get("TRANSMISSION_PORT", "9091")))
    parser.add_argument("username", nargs="?", default=os.environ.get("TRANSMISSION_USER") or None)
    parser.add_argument("password", nargs="?", default=os.environ.get("TRANSMISSION_PASS") or None)
    parser.add_argument("--names", "-v", action="store_true",
                        help="list name/progress/speed of each downloading torrent "
                             "and its wanted files")
    args = parser.parse_args()

    auth = (args.username, args.password) if args.username else None

    url = rpc_url(args.host, args.port)
    session = requests.Session()
    session_id = get_session_id(session, url, auth)

    stats = rpc(session, url, auth, session_id, {"method": "session-stats"})["arguments"]

    # Estimate volume over the last hour from cumulative counters.
    # Transmission only exposes lifetime totals, so we diff against the
    # previous run's snapshot stored in STATE_FILE.
    key = f"{args.host}:{args.port}"
    now = time.time()
    prev = {}
    if STATE_FILE.exists():
        try:
            prev = json.loads(STATE_FILE.read_text()).get(key, {})
        except (json.JSONDecodeError, OSError):
            pass
    hourly = None
    cum = stats.get("cumulative-stats", {})
    dl_total = cum.get("downloadedBytes", stats.get("downloadSize", 0))
    ul_total = cum.get("uploadedBytes", stats.get("uploadSize", 0))
    if prev.get("ts") and now > prev["ts"]:
        elapsed = now - prev["ts"]
        dl_delta = max(0, dl_total - prev.get("dl", dl_total))
        ul_delta = max(0, ul_total - prev.get("ul", ul_total))
        hourly = (dl_delta / elapsed * 3600, ul_delta / elapsed * 3600)
    try:
        STATE_FILE.parent.mkdir(parents=True, exist_ok=True)
        state = json.loads(STATE_FILE.read_text()) if STATE_FILE.exists() else {}
        state[key] = {"ts": now, "dl": dl_total, "ul": ul_total}
        STATE_FILE.write_text(json.dumps(state))
    except OSError:
        pass

    data = rpc(session, url, auth, session_id, {
        "method": "torrent-get",
        "arguments": {"fields": ["id", "status", "paused", "name", "percentDone",
                                "rateDownload", "file-count"]},
    })

    # status: 0=stopped, 1=check pending, 2=checking, 3=download pending,
    #         4=downloading, 5=seed pending, 6=seeding
    # 'paused' is a separate flag set when the torrent is manually paused.
    torrents = data["arguments"]["torrents"]
    downloading = [t for t in torrents if t["status"] == 4]
    paused = [t for t in torrents if t.get("paused")]
    queued = [t for t in torrents if t["status"] in (3, 5)]
    stopped = [t for t in torrents if t["status"] == 0]
    seeding = [t for t in torrents if t["status"] == 6]

    def files(items):
        return sum(t.get("file-count", 0) for t in items)

    # Only files ticked to download (wanted, priority != -1) that are
    # still incomplete count/list.
    download_ids = [t["id"] for t in downloading]
    wanted_files = {}
    seeders = {}
    if download_ids:
        fdata = rpc(session, url, auth, session_id, {
            "method": "torrent-get",
            "arguments": {"ids": download_ids,
                          "fields": ["id", "files", "wanted", "priorities", "peers"]},
        })
        for t in fdata["arguments"]["torrents"]:
            # 'wanted' is a per-file 0/1 array aligned with 'files';
            # priorities use -1 for skipped files.
            wanted = t.get("wanted") or []
            prios = t.get("priorities") or []
            wanted_files[t["id"]] = [
                f for i, f in enumerate(t.get("files", []))
                if (i >= len(wanted) or wanted[i])
                and (i >= len(prios) or prios[i] != -1)
                and f.get("bytesCompleted", 0) < f.get("length", 0)
            ]
            # A peer with progress == 1.0 has the complete torrent (seeder).
            seeders[t["id"]] = sum(
                1 for p in t.get("peers", [])
                if p.get("progress", 0) >= 1.0
            )
    dl_files = sum(
        len(wanted_files[t["id"]]) if t["id"] in wanted_files
        else t.get("file-count", 0)
        for t in downloading
    )

    print(f"Speed:       ↓ {stats['downloadSpeed'] / 1024 / 1024:.2f} MiB/s"
          f"  ↑ {stats['uploadSpeed'] / 1024 / 1024:.2f} MiB/s")
    if hourly:
        print(f"Last hour:   ↓ {hourly[0] / 1024**3:.2f} GiB"
              f"  ↑ {hourly[1] / 1024**3:.2f} GiB (est.)")
    else:
        print("Last hour:   n/a (no previous snapshot; run again later)")
    print(f"Downloading: {dl_files} files ({len(downloading)} torrents)")
    total_seeders = sum(seeders.values())
    print(f"Seeders:     {total_seeders} "
          f"({sum(1 for s in seeders.values() if s)} torrents)")
    print(f"Paused:      {files(paused)} files ({len(paused)} torrents)")
    print(f"Queued:      {files(queued)} files ({len(queued)} torrents)")
    print(f"Stopped:     {files(stopped)} files ({len(stopped)} torrents)")
    print(f"Seeding:     {files(seeding)} files ({len(seeding)} torrents)")
    print(f"Total:       {files(torrents)} files ({len(torrents)} torrents)")
    if args.names:
        for t in downloading:
            print(f"  - {t['name']} ({t['percentDone'] * 100:.1f}%, "
                  f"{t['rateDownload'] / 1024:.0f} KiB/s, "
                  f"{seeders.get(t['id'], 0)} seeders)")
            for f in wanted_files.get(t["id"], []):
                length = f.get("length") or 0
                pct = f.get("bytesCompleted", 0) / length * 100 if length else 0
                print(f"      {f['name']} ({pct:.1f}%)")


if __name__ == "__main__":
    main()
