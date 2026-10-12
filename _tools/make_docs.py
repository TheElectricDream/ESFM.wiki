#!/usr/bin/env python3
"""Build the wiki pages of the pipeline's functions from annotation sources.

Each source file documentation/_src/<page>.txt describes one MATLAB file:

    title: prog.step
    file: +prog/step.m
    summary: One paragraph, plain words: what the function is for.
    novel: What is new here (empty: a standard technique).
    ---
    ## | Signature And Help
    Explanation of the first block, which starts at line 1.
    ## @unique text on the block's first line | Block Title
    Explanation of this block, which runs to the line before the next
    block's anchor.

The generator quotes the code of every block verbatim from the .m file, so
the walkthrough can never drift from the code, and every line of the file
belongs to exactly one block. It also adds, from the code itself, the
parameters the function reads, what it calls and what calls it, with wiki
links. Run it after changing a function:

    python3 documentation/_tools/make_docs.py        # writes documentation/*.md
    python3 documentation/_tools/make_docs.py --check  # only verify the sources

Pages are GitHub-wiki Markdown: [[Text|Page-Name]] links, a Home page and a
_Sidebar; copy documentation/ into the wiki repository (the _src and _tools
folders are sources, not pages).
"""
import argparse
import re
import sys
from pathlib import Path

DOC = Path(__file__).resolve().parent.parent
ROOT = DOC.parent
SRC = DOC / "_src"
PKGS = ["io", "geom", "surface", "track", "warm", "traj", "adjust", "prog", "viz"]
REF = re.compile(r"(?<![\w.])([a-z]\w*)\.([A-Za-z]\w*)\s*(?=\()")
CFG = re.compile(r"\bcfg\.([A-Za-z]\w*)\.([A-Za-z]\w*)")
CFG_SHORT = {"icfg": "init", "ccfg": "closure", "tcfg": "track", "scfg": "surface", "acfg": "adjust",
             "fcfg": "filter", "ocfg": "output", "data_cfg": "data", "camera_cfg": "camera"}


def page_name(full):
    return full.replace(".", "-").replace("_", "_")


def link(full):
    return f"[[{full}|{page_name(full)}]]"


def functions():
    """full name -> path of every pipeline function, plus the two scripts."""
    out = {"main": ROOT / "main.m", "config": ROOT / "config.m"}
    for pkg in PKGS:
        for f in sorted((ROOT / f"+{pkg}").glob("*.m")):
            out[f"{pkg}.{f.stem}"] = f
    return out


def config_params():
    """cfg path -> (expression, comment) from config.m."""
    params = {}
    for line in (ROOT / "config.m").read_text().split("\n"):
        m = re.match(r"\s*cfg\.([A-Za-z]\w*(?:\.[A-Za-z]\w*)+)\s*=\s*(.*?);\s*(?:%\s*(.*))?$", line)
        if m:
            params[m.group(1)] = (m.group(2).strip(), (m.group(3) or "").strip())
    return params


def parse_source(path):
    text = path.read_text()
    head, _, body = text.partition("\n---\n")
    meta = {}
    key = None
    for line in head.split("\n"):
        m = re.match(r"^([a-z_]+):\s?(.*)$", line)
        if m:
            key = m.group(1)
            meta[key] = m.group(2)
        elif key and line.startswith("  "):
            meta[key] += "\n" + line[2:]
        elif key and line.strip():
            meta[key] += " " + line.strip()
    blocks = []
    for part in re.split(r"^## ", body, flags=re.M)[1:]:
        first, _, expl = part.partition("\n")
        anchor, _, title = first.partition("|")
        anchor = anchor.strip()
        blocks.append({"anchor": anchor[1:].strip() if anchor.startswith("@") else "", "title": title.strip(),
                       "text": expl.strip("\n")})
    return meta, blocks


def locate(blocks, lines, rel):
    """Start line (1-based) of every block; errors are reported with the file name."""
    starts = []
    pos = 0
    for k, b in enumerate(blocks):
        if k == 0:
            if b["anchor"]:
                raise SystemExit(f"{rel}: the first block must have no anchor (it starts at line 1)")
            starts.append(1)
            continue
        hits = [i for i in range(pos, len(lines)) if b["anchor"] in lines[i]]
        if not hits:
            raise SystemExit(f"{rel}: anchor not found after line {pos + 1}: {b['anchor']!r}")
        if len(hits) > 1 and b["anchor"] not in lines[hits[0]]:
            raise SystemExit(f"{rel}: anchor is ambiguous: {b['anchor']!r}")
        starts.append(hits[0] + 1)
        pos = hits[0] + 1
    return starts


def auto_sections(full, text, funcs, params, callers):
    out = []
    reads = sorted({(CFG_SHORT.get(a, a), b) if a in CFG_SHORT else (a, b) for a, b in
                    [(m.group(1), m.group(2)) for m in CFG.finditer(text)]})
    # short-hand structs (icfg.window_s -> init.window_s)
    for short, sec in CFG_SHORT.items():
        for m in re.finditer(rf"\b{short}\.([A-Za-z]\w*)", text):
            reads.append((sec, m.group(1)))
    reads = sorted(set(reads))
    if reads:
        rows = []
        for sec, field in reads:
            key = f"{sec}.{field}"
            expr, comment = params.get(key, ("", ""))
            if expr or comment:
                rows.append(f"| `cfg.{key}` | `{expr}` | {comment or '–'} |")
            else:
                rows.append(f"| `cfg.{key}` | | (not a config.m value) |")
        out.append("## Parameters It Reads\n\nFrom [[config|config]], with the value there and its description:\n\n"
                   "| parameter | default | meaning |\n| --- | --- | --- |\n" + "\n".join(rows))
    calls = sorted({f"{a}.{b}" for a, b in REF.findall(text) if f"{a}.{b}" in funcs and f"{a}.{b}" != full})
    if calls:
        out.append("## Calls\n\n" + "\n".join(f"- {link(c)}" for c in calls))
    cb = sorted(callers.get(full, []))
    if cb:
        out.append("## Called By\n\n" + "\n".join(f"- {link(c)}" for c in cb))
    return out


def build(check_only=False):
    funcs = functions()
    params = config_params()
    texts = {full: p.read_text() for full, p in funcs.items()}
    callers = {}
    for full, text in texts.items():
        for a, b in REF.findall(text):
            if f"{a}.{b}" in funcs and f"{a}.{b}" != full:
                callers.setdefault(f"{a}.{b}", set()).add(full)
    sources = sorted(SRC.glob("*.txt"))
    written, missing = [], []
    documented = set()
    for src in sources:
        meta, blocks = parse_source(src)
        full = meta.get("title", src.stem)
        rel = meta.get("file", "")
        path = ROOT / rel
        if not path.is_file():
            raise SystemExit(f"{src.name}: file not found: {rel}")
        lines = path.read_text().split("\n")
        if lines and lines[-1] == "":
            lines.pop()
        starts = locate(blocks, lines, src.name)
        documented.add(full)
        if check_only:
            continue
        pkg = full.split(".")[0] if "." in full else "script"
        novel = meta.get("novel", "").strip()
        box = ("| 🔬 **Novel In This Pipeline** |\n| --- |\n| " + novel.replace("\n", " ") + " |") if novel else \
              ("| ℹ️ **Standard Technique** |\n| --- |\n| " + (meta.get("standard", "This function implements a known method or plain bookkeeping; the novelty of the pipeline lies elsewhere.").replace("\n", " ")) + " |")
        parts = [f"# {full}", "", f"*File `{rel}` · {len(lines)} lines · " + (f"package `+{pkg}`" if pkg != "script" else "script") + "*", "", box, "",
                 "## What It Does", "", meta.get("summary", "").strip()]
        if meta.get("math"):
            parts += ["", "## The Idea In Equations", "", meta["math"].strip()]
        parts += ["", "## Line By Line", "", "Every line of the file, in order. The code is quoted from the file itself.", ""]
        for k, b in enumerate(blocks):
            a = starts[k]
            z = starts[k + 1] - 1 if k + 1 < len(blocks) else len(lines)
            code = "\n".join(lines[a - 1:z])
            title = b["title"] or f"Lines {a}–{z}"
            parts += [f"### {k + 1}. {title}", "", f"*Lines {a}–{z}*", "", "```matlab", code, "```", "", b["text"], ""]
        parts += auto_sections(full, texts[full], funcs, params, callers)
        if full == "config":
            rows = [f"| `cfg.{k}` | `{e.replace('|', '\\|')}` | {c or '–'} |" for k, (e, c) in params.items()]
            parts += ["", "## Every Parameter", "", "All `cfg` values as config.m sets them (generated from the file; FIXED, DERIVED and EXPERIMENT tags are the file's own).", "",
                      "| parameter | value | meaning |", "| --- | --- | --- |"] + rows
        parts += ["", "---", f"*Generated by `documentation/_tools/make_docs.py` from `{rel}` and `documentation/_src/{src.name}`.*", ""]
        (DOC / f"{page_name(full)}.md").write_text("\n".join(parts))
        written.append(page_name(full))
    for full in funcs:
        if full not in documented:
            missing.append(full)
    print(f"{len(sources)} sources, {len(written)} pages written; {len(missing)} functions without a page: {', '.join(missing) or 'none'}")
    return written, missing


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    build(a.check)
