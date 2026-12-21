#!/usr/bin/env python3
"""Abandon specific Gerrit changes by change number.

Usage (PowerShell):
  py gerrit_batch_abandon.py 17897
  py gerrit_batch_abandon.py 17897 17898 17901
  py gerrit_batch_abandon.py            # prompts for change numbers

It shows each change's project/branch/subject/status, skips anything
that is not NEW (already merged/abandoned), asks once to confirm,
then abandons the rest. The Gerrit HTTP password is prompted
(or read from env GERRIT_HTTP_PASSWORD) and never stored.
"""

import getpass
import json
import os
import sys
import urllib.error
import urllib.request

BASE_URL = os.environ.get("GERRIT_BASE_URL", "http://10.1.8.206").rstrip("/")
USER = os.environ.get("GERRIT_USER", "")


def make_opener(password):
    mgr = urllib.request.HTTPPasswordMgrWithDefaultRealm()
    mgr.add_password(None, BASE_URL, USER, password)
    # Support both Basic and Digest; Gerrit servers differ.
    return urllib.request.build_opener(
        urllib.request.HTTPBasicAuthHandler(mgr),
        urllib.request.HTTPDigestAuthHandler(mgr),
    )


def request(opener, method, path, payload=None):
    data = None
    headers = {"Accept": "application/json"}
    if payload is not None:
        data = json.dumps(payload).encode("utf-8")
        headers["Content-Type"] = "application/json;charset=UTF-8"
    req = urllib.request.Request(BASE_URL + path, data=data,
                                 headers=headers, method=method)
    with opener.open(req, timeout=30) as resp:
        text = resp.read().decode("utf-8", "replace")
    if text.startswith(")]}'"):
        text = text[4:].lstrip("\n")
    return json.loads(text) if text.strip() else None


def parse_ids(argv):
    ids = []
    for token in argv:
        for part in token.replace(",", " ").split():
            # Accept a bare number or a URL like http://.../#/c/17897/
            part = part.rstrip("/").rsplit("/", 1)[-1]
            if not part.isdigit():
                raise SystemExit(f"Not a change number: {token!r}")
            ids.append(int(part))
    return list(dict.fromkeys(ids))  # dedupe, keep order


def main(argv):
    ids = parse_ids(argv)
    if not ids:
        ids = parse_ids([input("Change number(s), space separated: ")])
    if not ids:
        print("No change number given.")
        return 1

    password = os.environ.get("GERRIT_HTTP_PASSWORD") or getpass.getpass(
        f"Gerrit HTTP password for {USER}: ")
    opener = make_opener(password)

    todo = []
    for number in ids:
        try:
            change = request(opener, "GET", f"/a/changes/{number}")
        except urllib.error.HTTPError as e:
            print(f"  !! {number}: HTTP {e.code} "
                  f"{e.read().decode('utf-8', 'replace').strip()[:200]}")
            continue
        except urllib.error.URLError as e:
            print(f"Cannot reach {BASE_URL}: {e.reason}")
            print("Run this on a machine inside the intranet.")
            return 2
        print(f"  {number}  {change.get('status'):<9} "
              f"{change.get('project')} ({change.get('branch')})  "
              f"{change.get('subject')}")
        if change.get("status") == "NEW":
            todo.append(number)
        else:
            print(f"       -> skip, not NEW")

    if not todo:
        print("Nothing to abandon.")
        return 0
    if input(f"Abandon {len(todo)} change(s) {todo}? [y/N] ").strip().lower() != "y":
        print("Cancelled, nothing was done.")
        return 1

    failed = 0
    for number in todo:
        try:
            result = request(opener, "POST", f"/a/changes/{number}/abandon", {})
            status = (result or {}).get("status")
            print(f"  ok   {number} -> {status}")
            if status != "ABANDONED":
                failed += 1
        except urllib.error.HTTPError as e:
            failed += 1
            print(f"  FAIL {number}: HTTP {e.code} "
                  f"{e.read().decode('utf-8', 'replace').strip()[:200]}")
    print(f"Done: {len(todo) - failed} abandoned, {failed} failed.")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
