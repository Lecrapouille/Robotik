#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
"""Open the web page in a browser and play scenarios to their end.

The page may compile and still not start: a file missing from it, a function
the browser does not have, a stack too small. This script serves the folder,
opens robotik-sim.html?scenario=<id>&play in Chrome without a window, and
waits for the line the simulator prints at the end ("Run ... checks=9/9").

Usage: check_web_page.py <folder of robotik-sim.html> <scenario id> [...]
Needs: pip install playwright, and Google Chrome.
"""

import functools
import http.server
import re
import sys
import threading
import time

from playwright.sync_api import sync_playwright

LIMIT_S = 600


class Quiet(http.server.SimpleHTTPRequestHandler):
    """Serves the files without a line per request."""

    def log_message(self, *_):
        pass


def play(browser, address, scenario):
    """Play one scenario. Return True when its assertions pass."""
    # Small: a machine without a GPU draws each pixel itself.
    page = browser.new_page(viewport={"width": 480, "height": 270})
    lines = []
    page.on("console", lambda message: lines.append(message.text))
    page.on("pageerror", lambda error: lines.append(f"page error: {error}"))
    page.goto(f"{address}/robotik-sim.html?scenario={scenario}&play&progress")
    start = time.monotonic()
    seen = 0
    over = failed = False
    while time.monotonic() - start < LIMIT_S and not (over or failed):
        page.wait_for_timeout(500)
        for line in lines[seen:]:
            print(f"  {time.monotonic() - start:5.0f} s  {line[:300]}", flush=True)
            failed = failed or any(
                word in line for word in ("page error", "Aborted", "robotik-sim:")
            )
            # The line the simulator prints at the end of a run.
            if verdict := re.search(r"^Run .* checks=(\d+)/(\d+)", line):
                over = True
                failed = failed or verdict[1] != verdict[2]
        seen = len(lines)
    page.close()
    good = over and not failed
    print(f"{'ok' if good else 'FAILED'} {scenario} ({time.monotonic() - start:.0f} s)", flush=True)
    return good


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    handler = functools.partial(Quiet, directory=sys.argv[1])
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    address = f"http://127.0.0.1:{server.server_port}"
    with sync_playwright() as driver:
        browser = driver.chromium.launch(
            channel="chrome",
            args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"],
        )
        results = [play(browser, address, scenario) for scenario in sys.argv[2:]]
        browser.close()
    sys.exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
