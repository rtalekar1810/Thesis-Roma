#!/usr/bin/env python3
"""docs/paper.md -> docs/ieee/paper_ieee.tex (IEEEtran, two columns) + figures/.

Usage:  python3 docs/build_ieee/md2ieee.py
Then compile docs/ieee/ with pdflatex (or upload docs/ieee.zip to Overleaf).
"""
import os
import re
import shutil
import subprocess
import zipfile

DOCS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(DOCS, "ieee")
PANDOC = "/home/sai/.local/lib/python3.10/site-packages/pypandoc/files/pandoc"
TALL_FIGS = {"loc_batch_A_errors.png": "0.85", "loc_compare_errors_ukf.png": "0.6", "loc_compare_errors.png": "0.6"}   # tall multi-panel plots
WIDE_FIGS = {"paper_fig_approach.png", "paper_fig_architecture.png", "paper_fig_ekf_flow.png",
             "paper_fig_failure_chain.png", "paper_fig_laser_plane.png", "paper_fig_predict_correct.png",
             "paper_fig_pose_graph.png", "paper_fig_wrong_start.png", "loc_compare_errors.png",
             "office_map_three_runs.png", "loc_compare_errors_ukf.png", "ukf_vs_ekf_banana.png",
             "paper_fig_hybrid.png", "loc_batch_A_errors.png", "loc_batch_B_errors.png"}


def pandoc(md):
    return subprocess.run([PANDOC, "-f", "markdown-implicit_figures+raw_tex", "-t", "latex", "--columns=20"],
                          input=md, capture_output=True, text=True, check=True).stdout


def fix_table(tex, wide):
    """pandoc longtable -> tabular (longtable does not work in two-column mode)."""
    tex = tex.replace("\\begin{longtable}[]", "\\begin{tabular}").replace("\\end{longtable}", "\\end{tabular}")
    tex = re.sub(r"\\endhead\n|\\endfirsthead\n|\\endlastfoot\n|\\endfoot\n", "", tex)
    tex = tex.replace("\\bottomrule\\noalign{}\n", "")
    tex = tex.replace("\\end{tabular}", "\\bottomrule\\noalign{}\n\\end{tabular}")
    if wide:
        tex = tex.replace("\\columnwidth", "\\textwidth")
    return tex


def main():
    os.makedirs(os.path.join(OUT, "figures"), exist_ok=True)
    src = open(os.path.join(DOCS, "paper.md")).read()
    meta, body = re.match(r"---\n(.*?)\n---\n(.*)", src, re.S).groups()
    title = re.search(r'title: "(.*)"', meta).group(1)
    author = re.search(r'author: "(.*)"', meta).group(1)
    affil = re.search(r'date: "(.*)"', meta).group(1)
    body = re.sub(r"^---\s*$", "", body, flags=re.M)

    # abstract + keywords
    m = re.search(r"# Abstract\n(.*?)\*\*Keywords:\*\* (.*?)\n", body, re.S)
    abstract, keywords = m.group(1).strip(), m.group(2).strip().rstrip(".")
    body = body[m.end():]

    # references
    ref_md = body[body.index("# References"):body.index("# Appendix")]
    body = body.replace(ref_md, "@@REFERENCES@@\n\n")
    refs = [r.strip() for r in ref_md.split("\n") if r.strip() and not r.startswith("#")]

    # headings: strip manual numbers, add labels
    def head(mo):
        level, num, text = len(mo.group(1)), mo.group(2), mo.group(3).strip()
        if text.startswith("Appendix"):
            return "\\appendices\n\\section{" + text.split(":", 1)[1].strip() + "}\n"
        cmd = {1: "section", 2: "subsection", 3: "subsubsection"}[level]
        lab = "\\label{sec:" + num.rstrip(".") + "}" if num else ""
        return "@@H@@" + cmd + "@@" + text + "@@" + lab + "\n"
    body = re.sub(r"^(#{1,3}) (\d+(?:\.\d+)*\.?)? ?(.*)$", head, body, flags=re.M)

    # figures: image line + italic caption line
    figs = []

    def fig(mo):
        path, cap = mo.group(1), mo.group(2)
        n = re.match(r"Figure (\d+): (.*)", cap)
        num, text = n.group(1), n.group(2)
        text = text[:1].upper() + text[1:]
        name = os.path.basename(path)
        shutil.copy(os.path.join(DOCS, path), os.path.join(OUT, "figures", name))
        wide = name in WIDE_FIGS
        env = "figure*" if wide else "figure"
        width = ("\\textwidth" if wide else "0.65\\textwidth") + ",height=" + TALL_FIGS.get(name, "0.42") + "\\textheight,keepaspectratio"
        figs.append(num)
        return (f"@@RAW@@\\begin{{{env}}}[!t]\n\\centering\n\\includegraphics[width={width}]{{figures/{name}}}\n"
                f"\\caption{{@@MD@@{text}@@/MD@@}}\n\\label{{fig:{num}}}\n\\end{{{env}}}@@/RAW@@")
    body = re.sub(r"!\[[^\]]*\]\(([^)]+)\)\n\*(Figure \d+:.*?)\*\s*$", fig, body, flags=re.M)

    # tables: optional italic caption line "*Table N: ...*" before a pipe table
    def table(mo):
        cap, tab = mo.group(1), mo.group(2)
        ncol = tab.split("\n")[0].count("|") - 1
        wide = ncol >= 4 or len(tab.split("\n")[0]) > 120 or any(len(r) > 160 for r in tab.split("\n"))
        rows = [r.strip().strip("|").split("|") for r in tab.strip().split("\n")]
        lens = [max(min(len(r[c].strip()), 60) for r in rows if len(r) == ncol and not set(r[c].strip()) <= set("-:")) + 4
                for c in range(ncol)]
        lines = tab.strip().split("\n")
        lines[1] = "|" + "|".join("-" * l for l in lens) + "|"
        tex = fix_table(pandoc("\n".join(lines) + "\n"), wide)
        env = "table*" if wide else "table"
        out = f"\\begin{{{env}}}[!t]\n\\centering\n\\footnotesize\n"
        if cap:
            n = re.match(r"\*Table (\d+): (.*)\*", cap.strip())
            out += f"\\caption{{@@MD@@{n.group(2)}@@/MD@@}}\n\\label{{tab:{n.group(1)}}}\n"
        out += tex + f"\\end{{{env}}}"
        return "@@RAW@@" + out + "@@/RAW@@\n"
    body = re.sub(r"(?:^(\*Table \d+:.*\*)\n\n)?((?:^\|.*\|\n)+)", table, body, flags=re.M)

    # display equations with a manual number -> equation environment
    body = re.sub(r"\$\$((?:(?!\$\$).)*?)\s*\\qquad \((\d)\)\$\$",
                  lambda mo: "@@RAW@@\\begin{equation}\n" + mo.group(1) + "\n\\label{eq:" + mo.group(2) +
                  "}\n\\end{equation}@@/RAW@@", body, flags=re.S)

    # cross references
    def secrefs(mo):
        return re.sub(r"(?<![\d.])(\d)\.(\d{1,2})(?![\d])", r"\\ref{sec:\1.\2}", mo.group(0))
    body = re.sub(r"Sections? (?:\d\.\d{1,2}(?:, | and |–| or )?)+", secrefs, body)
    body = re.sub(r"Section (\d)(?![\d.])", r"Section \\ref{sec:\1}", body)
    body = re.sub(r"Figures (\d+)–(\d+)", r"Figs.~\\ref{fig:\1}--\\ref{fig:\2}", body)
    body = re.sub(r"Figure (\d+)(?![\d:])", r"Fig.~\\ref{fig:\1}", body)
    body = re.sub(r"Table (\d+)(?![\d:])", r"Table~\\ref{tab:\1}", body)

    # protect raw blocks, convert the rest with pandoc, restore
    raws = []

    def keep(mo):
        raws.append(mo.group(1))
        return f"\n\nRAWBLOCK{len(raws) - 1}X\n\n"
    body = re.sub(r"@@RAW@@(.*?)@@/RAW@@", keep, body, flags=re.S)
    heads = []

    def keeph(mo):
        heads.append(mo.groups())
        return f"\n\nHEADBLOCK{len(heads) - 1}X\n\n"
    body = re.sub(r"@@H@@(\w+)@@(.*?)@@(.*?)$", keeph, body, flags=re.M)
    tex = pandoc(body)
    for i, (cmd, text, lab) in enumerate(heads):
        t = pandoc(text).strip()
        tex = tex.replace(f"HEADBLOCK{i}X", f"\\{cmd}{{{t}}}{lab}")
    for i, r in enumerate(raws):
        r = re.sub(r"@@MD@@(.*?)@@/MD@@", lambda mo: pandoc(mo.group(1)).strip(), r, flags=re.S)
        tex = tex.replace(f"RAWBLOCK{i}X", r)
    # pandoc escapes the \ref commands we inserted in plain text
    tex = re.sub(r"\\textbackslash\{\}ref\\\{([^}]*)\\\}", r"\\ref{\1}", tex)
    tex = tex.replace("Fig.\\textasciitilde{}", "Fig.~").replace("Figs.\\textasciitilde{}", "Figs.~")
    tex = tex.replace("Table\\textasciitilde{}", "Table~")
    tex = tex.replace("@@REFERENCES@@", "REFS")
    refs_tex = "\\section*{References}\n{\\footnotesize\n" + "\n\n".join(
        "\\noindent\\hangindent=1.5em " + pandoc(r).strip() for r in refs) + "\\par\n}\n"
    tex = tex.replace("REFS", refs_tex)

    doc = TEMPLATE.replace("@TITLE@", title).replace("@AUTHOR@", author).replace("@AFFIL@", affil)
    doc = doc.replace("@ABSTRACT@", pandoc(abstract).strip()).replace("@KEYWORDS@", keywords)
    doc = doc.replace("@BODY@", tex)
    open(os.path.join(OUT, "paper_ieee.tex"), "w").write(doc)
    with zipfile.ZipFile(os.path.join(DOCS, "ieee.zip"), "w", zipfile.ZIP_DEFLATED) as z:
        for root, _, files in os.walk(OUT):
            for f in files:
                p = os.path.join(root, f)
                z.write(p, os.path.relpath(p, OUT))
    print("wrote", os.path.join(OUT, "paper_ieee.tex"), "and", os.path.join(DOCS, "ieee.zip"),
          f"({len(figs)} figures)")


TEMPLATE = r"""\documentclass[journal,onecolumn]{IEEEtran}
% Generated from docs/paper.md by docs/build_ieee/md2ieee.py -- edit the Markdown, then regenerate.
\usepackage[T1]{fontenc}
\usepackage[utf8]{inputenc}
\usepackage{amsmath,amssymb}
\usepackage{graphicx}
\usepackage{booktabs,array,calc}
\usepackage{cite}
\usepackage[hidelinks]{hyperref}
\usepackage{newunicodechar}
\newunicodechar{°}{\ensuremath{^\circ}}
\newunicodechar{±}{\ensuremath{\pm}}
\newunicodechar{²}{\ensuremath{^2}}
\newunicodechar{·}{\ensuremath{\cdot}}
\newunicodechar{¹}{\ensuremath{^1}}
\newunicodechar{×}{\ensuremath{\times}}
\newunicodechar{δ}{\ensuremath{\delta}}
\newunicodechar{σ}{\ensuremath{\sigma}}
\newunicodechar{χ}{\ensuremath{\chi}}
\newunicodechar{ᵀ}{\ensuremath{^\top}}
\newunicodechar{→}{\ensuremath{\rightarrow}}
\newunicodechar{−}{\ensuremath{-}}
\newunicodechar{≈}{\ensuremath{\approx}}
\newunicodechar{≤}{\ensuremath{\leq}}
\newunicodechar{≥}{\ensuremath{\geq}}
\providecommand{\tightlist}{\setlength{\itemsep}{0pt}\setlength{\parskip}{0pt}}
\providecommand{\real}[1]{#1}
\begin{document}

\title{@TITLE@}
\author{\IEEEauthorblockN{@AUTHOR@}\\
\IEEEauthorblockA{@AFFIL@}}
\maketitle

\begin{abstract}
@ABSTRACT@
\end{abstract}

\begin{IEEEkeywords}
@KEYWORDS@
\end{IEEEkeywords}

@BODY@

\end{document}
"""

if __name__ == "__main__":
    main()
