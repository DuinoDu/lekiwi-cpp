#!/usr/bin/env python3
"""Drive headless Chrome via CDP to verify the LeKiwi 3D console served by the Pi."""
import argparse
import base64
import json
import os
import shutil
import subprocess
import tempfile
import time
import urllib.request

from websockets.sync.client import connect as ws_connect

parser = argparse.ArgumentParser()
parser.add_argument("--host", default="192.168.1.8")
parser.add_argument("--port", type=int, default=8080)
parser.add_argument("--out", default="pi_console_screenshot.png")
args = parser.parse_args()

url = f"http://{args.host}:{args.port}/"
chrome = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
prof = tempfile.mkdtemp(prefix="lekiwi_cdp_")
p = subprocess.Popen(
    [chrome, "--headless=new", "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
     "--no-sandbox", "--no-first-run", "--disable-extensions",
     f"--user-data-dir={prof}", "--window-size=1440,960",
     "--remote-debugging-port=19225", "about:blank"],
    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
)

try:
    ws_url = None
    for _ in range(50):
        try:
            targets = json.loads(urllib.request.urlopen("http://127.0.0.1:19225/json", timeout=1).read())
            pages = [t for t in targets if t.get("type") == "page"]
            if pages:
                ws_url = pages[0]["webSocketDebuggerUrl"]
                break
        except Exception:
            pass
        time.sleep(0.2)
    if not ws_url:
        raise RuntimeError("Chrome DevTools endpoint not available")

    with ws_connect(ws_url, max_size=64 * 1024 * 1024, open_timeout=10, close_timeout=3) as ws:
        events = []
        cid = 0

        def call(method, params=None):
            nonlocal_cid[0] += 1
            myid = nonlocal_cid[0]
            ws.send(json.dumps({"id": myid, "method": method, "params": params or {}}))
            while True:
                m = json.loads(ws.recv(timeout=20))
                if m.get("id") == myid:
                    return m.get("result", m)
                events.append(m)

        nonlocal_cid = [0]
        call("Page.enable")
        call("Runtime.enable")
        call("Log.enable")
        call("Page.navigate", {"url": url})
        time.sleep(7.0)
        ws.ping()

        expr = """JSON.stringify({
          canvases: document.querySelectorAll('canvas').length,
          loadingBadge: document.body.innerText.includes('正在载入 3D 机械臂模型'),
          connectedText: document.body.innerText.includes('已连接'),
          stlCount: performance.getEntriesByType('resource').filter(e => e.name.includes('.stl') && e.encodedBodySize > 1000).length,
          stlResources: performance.getEntriesByType('resource').filter(e => e.name.includes('.stl')).map(e => ({f: e.name.split('/').pop(), ms: Math.round(e.duration), bytes: e.encodedBodySize})),
          bodySnippet: document.body.innerText.slice(0, 160)
        })"""
        r = call("Runtime.evaluate", {"expression": expr, "returnByValue": True})
        info = json.loads(r["result"]["value"])

        errs = []
        for e in events:
            m = e.get("method")
            if m == "Log.entryAdded" and e["params"]["entry"]["level"] == "error":
                errs.append(e["params"]["entry"])
            if m == "Runtime.exceptionThrown":
                errs.append(e["params"]["exceptionDetails"].get("text"))

        shot = call("Page.captureScreenshot", {"format": "png"})
        out_path = os.path.abspath(args.out)
        with open(out_path, "wb") as f:
            f.write(base64.b64decode(shot["data"]))

        ok = (
            info["canvases"] >= 1
            and not info["loadingBadge"]
            and info["connectedText"]
            and info["stlCount"] == 13
            and len(errs) == 0
            and os.path.getsize(out_path) > 50000
        )
        print("INFO:", json.dumps(info, ensure_ascii=False))
        print("CONSOLE_ERRORS:", len(errs))
        for e in errs[:5]:
            print("  ERR:", str(e)[:240])
        print("SCREENSHOT:", out_path, os.path.getsize(out_path), "bytes")
        print("[PASS] browser 3D console test" if ok else "[FAIL] browser 3D console test")
        raise SystemExit(0 if ok else 1)
finally:
    p.terminate()
    try:
        p.wait(timeout=5)
    except Exception:
        p.kill()
    shutil.rmtree(prof, ignore_errors=True)
