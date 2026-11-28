"""Build reports/sim-prior-art-2026-11-28.html from the vault research note.

WHY: Zach, 2026-11-28 — "there are literally physics simulators already that do
analytical simulation of robots... I don't think we need to build any of these out."
The vault note is the source of truth; this page is the reviewable render of it.

Run: python3 /home/bam/robot_models/docs/report/build_sim_prior_art.py
"""

import pathlib
import re

import markdown

NOTE = pathlib.Path(
    "/home/bam/zach_brain/Projects/BAM Robotics/Notes/"
    "Robot Model Simulators — Off-the-Shelf Prior Art per Type (2026-11-28).md"
)
OUT = pathlib.Path("/home/bam/robot_models/reports/sim-prior-art-2026-11-28.html")

CSS = """
:root{--bg:#fbfbf9;--fg:#1d1d1b;--mut:#6b6b66;--line:#e3e2dc;--acc:#2f5d8a;--card:#fff}
@media (prefers-color-scheme:dark){:root{--bg:#161615;--fg:#e9e8e3;--mut:#a09f98;--line:#33322f;--acc:#86b4e0;--card:#1e1e1c}}
body{background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,sans-serif;margin:0;padding:24px 16px}
main{max-width:980px;margin:0 auto}
h1{font-size:26px;margin:.2em 0 .6em}h2{margin-top:1.8em;border-bottom:1px solid var(--line);padding-bottom:4px}
h3{margin-top:1.4em;color:var(--acc)}
a{color:var(--acc)}
table{border-collapse:collapse;width:100%;margin:.6em 0;background:var(--card);font-size:14px}
th,td{border:1px solid var(--line);padding:6px 9px;vertical-align:top;text-align:left}
th{background:color-mix(in srgb,var(--acc) 10%,var(--card))}
td:first-child{white-space:nowrap;font-weight:600;width:1%}
blockquote{border-left:3px solid var(--acc);margin:1em 0;padding:.4em 1em;background:var(--card);color:var(--fg)}
code{font-size:13px;background:color-mix(in srgb,var(--fg) 8%,transparent);padding:1px 4px;border-radius:3px}
.meta{color:var(--mut);font-size:13px}
"""


def callouts_to_quotes(text: str) -> str:
    # Obsidian "> [!note] Title" → plain blockquote with a bold title.
    return re.sub(r"^> \[!(\w+)\][-+]? ?(.*)$", lambda m: f"> **{m.group(2) or m.group(1).title()}**\n>", text, flags=re.M)


def wikilinks_to_text(text: str) -> str:
    return re.sub(r"\[\[([^\]|]+)(?:\|([^\]]+))?\]\]", lambda m: f"*{m.group(2) or m.group(1)}*", text)


def main() -> None:
    raw = NOTE.read_text()
    body = raw.split("---", 2)[2] if raw.startswith("---") else raw
    body = wikilinks_to_text(callouts_to_quotes(body))
    html = markdown.markdown(body, extensions=["tables"])
    page = (
        "<!doctype html><html lang=en><head><meta charset=utf-8>"
        "<meta name=viewport content='width=device-width,initial-scale=1'>"
        f"<title>Simulator Prior Art</title><style>{CSS}</style></head><body><main>"
        f"<p class=meta>robot_models · built from the vault note <code>{NOTE.name}</code> · Claude Opus 5.5</p>"
        f"{html}</main></body></html>"
    )
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(page)
    print(OUT, len(page), "bytes")


if __name__ == "__main__":
    main()
