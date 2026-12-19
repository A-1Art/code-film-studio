import json
import pathlib
import sys
import time
import numpy as np
from PIL import Image, ImageDraw
from playwright.sync_api import sync_playwright

OUT_DIR = pathlib.Path("artifacts/verify/smoke_test")
OUT_DIR.mkdir(parents=True, exist_ok=True)

FRAMES = [
    ("0%",   0),
    ("25%",  18),
    ("50%",  36),
    ("75%",  54),
    ("100%", 72),
]

def run_gate2():
    errors, records = [], []
    stats = {}
    args = [
        "--force-color-profile=srgb",
        "--no-sandbox",
        "--disable-dev-shm-usage",
        "--use-gl=angle",
        "--use-angle=swiftshader",
        "--enable-unsafe-swiftshader",
        "--ignore-gpu-blocklist",
    ]
    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True, args=args)
        page = browser.new_page(viewport={"width": 960, "height": 540}, device_scale_factor=1)
        page.on("pageerror", lambda e: errors.append(f"PAGEERROR: {e}"))
        page.on("console", lambda m: errors.append(f"CONSOLE_ERROR: {m.text}") if m.type == "error" else None)

        page.goto("http://127.0.0.1:8080/index.html?verify=1", wait_until="networkidle", timeout=30000)
        page.wait_for_function("() => window.__ENGINE_READY__ === true", timeout=20000)
        canvas = page.locator("canvas#film")

        for label, f_idx in FRAMES:
            t0 = time.perf_counter()
            status = page.evaluate("async ([sid, f]) => await window.seekAndRender(sid, f)", ["engine_v1", f_idx])
            ms = round((time.perf_counter() - t0) * 1000, 1)
            if status.get("glError", 0) != 0:
                errors.append(f"WebGL error {hex(status['glError'])} at frame {f_idx}")
            stats = {"verts": status.get("verts", 0), "tris": status.get("tris", 0)}
            png = OUT_DIR / f"f_{f_idx:03d}.png"
            canvas.screenshot(path=str(png))
            records.append({"label": label, "frame": f_idx, "ms": ms, "path": str(png)})
        browser.close()

    tw, th = 480, 270
    sheet = Image.new("RGB", (tw * 3, th * 2), (18, 18, 22))
    draw = ImageDraw.Draw(sheet)
    for idx, rec in enumerate(records):
        img = Image.open(rec["path"]).convert("RGB").resize((tw, th), Image.Resampling.LANCZOS)
        x, y = (idx % 3) * tw, (idx // 3) * th
        sheet.paste(img, (x, y))
        tag = f" [{idx+1}] {rec['label']} | f:{rec['frame']} ({rec['ms']}ms) "
        draw.rectangle([x, y, x + len(tag) * 7, y + 20], fill=(0, 0, 0))
        draw.text((x + 4, y + 4), tag, fill=(255, 240, 120))

    sheet_path = OUT_DIR / "contact_sheet.png"
    sheet.save(sheet_path)
    return {"pass": len(errors) == 0, "errors": errors, "frames": records, "stats": stats, "contact_sheet": str(sheet_path)}

def run_gate3(records):
    failures, metrics, imgs = [], {}, []
    for rec in records:
        arr = np.asarray(Image.open(rec["path"]).convert("RGB"), dtype=np.float32)
        imgs.append(arr)
        luma = 0.2126 * arr[..., 0] + 0.7152 * arr[..., 1] + 0.0722 * arr[..., 2]
        std_val = float(np.std(luma))
        black_pct = float(np.mean(luma <= 2.0)) * 100.0
        clip_pct = float(np.mean(luma >= 253.0)) * 100.0
        if std_val < 3.0:
            failures.append(f"{rec['label']}: Blank frame (std={std_val:.2f})")
        if black_pct > 85.0:
            failures.append(f"{rec['label']}: Crushed shadows ({black_pct:.1f}%)")
        if clip_pct > 15.0:
            failures.append(f"{rec['label']}: Clipped highlights ({clip_pct:.1f}%)")
        metrics[rec["label"]] = {"std": round(std_val, 1), "mean": round(float(np.mean(luma)), 1)}

    deltas = [float(np.mean(np.abs(imgs[i] - imgs[i - 1]))) for i in range(1, len(imgs))]
    avg_delta = round(float(np.mean(deltas)), 2) if deltas else 0.0
    metrics["avg_motion_delta"] = avg_delta
    if avg_delta < 0.8:
        failures.append(f"Frozen animation (avg_delta={avg_delta} < 0.8)")

    return {"pass": len(failures) == 0, "errors": failures, "metrics": metrics}

g2 = run_gate2()
g3 = run_gate3(g2["frames"]) if g2["pass"] else {"pass": False, "errors": ["Skipped due to Gate 2 fail"], "metrics": {}}
report = {"gate2": g2, "gate3": g3, "all_pass": bool(g2["pass"] and g3["pass"])}
(OUT_DIR / "report.json").write_text(json.dumps(report, indent=2))

st = g2.get("stats", {})
summary = (
    f"Engine v1 (C++/Wasm + 3-Pass WebGL2)\n"
    f"Mesh: {st.get('verts', 0)} verts / {st.get('tris', 0)} tris\n"
    f"Gate 2 (Capture): {'PASS' if g2['pass'] else 'FAIL'}\n"
    f"Gate 3 (NumPy): {'PASS' if g3['pass'] else 'FAIL'} | Delta: {g3.get('metrics', {}).get('avg_motion_delta', 'N/A')}"
)
if not report["all_pass"]:
    summary += "\nErrors: " + "; ".join((g2["errors"] + g3["errors"])[:3])
(OUT_DIR / "summary.txt").write_text(summary)
print(summary)
sys.exit(0 if report["all_pass"] else 1)
