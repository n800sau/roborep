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
    --names, -v   also list the name/progress/speed of each downloading torrent
"""

import argparse
import os
import sys

import requests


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
                        help="list name/progress/speed of each downloading torrent")
    args = parser.parse_args()

    auth = (args.username, args.password) if args.username else None

    url = rpc_url(args.host, args.port)
    session = requests.Session()
    session_id = get_session_id(session, url, auth)

    stats = rpc(session, url, auth, session_id, {"method": "session-stats"})["arguments"]

    data = rpc(session, url, auth, session_id, {
        "method": "torrent-get",
        "arguments": {"fields": ["status", "paused", "name", "percentDone", "rateDownload"]},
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

    print(f"Speed:       ↓ {stats['downloadSpeed'] / 1024 / 1024:.2f} MiB/s"
          f"  ↑ {stats['uploadSpeed'] / 1024 / 1024:.2f} MiB/s")
    print(f"Downloading: {len(downloading)}")
    print(f"Paused:      {len(paused)}")
    print(f"Queued:      {len(queued)}")
    print(f"Stopped:     {len(stopped)}")
    print(f"Seeding:     {len(seeding)}")
    print(f"Total:       {len(torrents)}")
    if args.names:
        for t in downloading:
            print(f"  - {t['name']} ({t['percentDone'] * 100:.1f}%, "
                  f"{t['rateDownload'] / 1024:.0f} KiB/s)")


if __name__ == "__main__":
    main()
