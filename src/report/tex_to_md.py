"""Write REPORT.md from report/report.tex, so that the repository shows the report without a LaTeX build.

    python -m src.report.tex_to_md            # reads report/report.tex, writes REPORT.md

The text, figures, tables and numbers are taken from the .tex file as they are. Only the markup changes:
sections become headings, floats are numbered in the order they appear, inline math uses GitHub's $`...`$ form.
The reference list is kept here (REFS), because part of the bibliography lives in note.bib on Overleaf.
"""
import argparse, re

REFS = {  # key: (name in the text, year, full entry)
    "Huang:GRT:2025": ("Huang et al.", "2025", "Tianshu Huang, Akarsh Prabhakara, Chuhan Chen, Jay Karhade, Deva Ramanan, Matthew O'Toole, and Anthony Rowe. 2025. Towards Foundational Models for Single-Chip Radar. In *Proceedings of the IEEE/CVF International Conference on Computer Vision (ICCV)*."),
    "Kellner:EgoMotion:2013": ("Kellner et al.", "2013", "Dominik Kellner, Michael Barjenbruch, Jens Klappstein, Jürgen Dickmann, and Klaus Dietmayer. 2013. Instantaneous Ego-Motion Estimation Using Doppler Radar. In *16th International IEEE Conference on Intelligent Transportation Systems (ITSC)*. 869-874."),
    "Kopf:JBU:2007": ("Kopf et al.", "2007", "Johannes Kopf, Michael F. Cohen, Dani Lischinski, and Matt Uyttendaele. 2007. Joint Bilateral Upsampling. *ACM Transactions on Graphics (Proceedings of SIGGRAPH)* 26, 3 (2007). https://doi.org/10.1145/1275808.1276497"),
    "Levin:Colorization:2004": ("Levin et al.", "2004", "Anat Levin, Dani Lischinski, and Yair Weiss. 2004. Colorization Using Optimization. *ACM Transactions on Graphics (Proceedings of SIGGRAPH)* 23, 3 (2004), 689-694. https://doi.org/10.1145/1015706.1015780"),
    "Prabhakara:RadarHD:2023": ("Prabhakara et al.", "2023", "Akarsh Prabhakara, Tao Jin, Arnav Das, Gantavya Bhatt, Lilly Kumari, Elahe Soltanaghai, Jeff Bilmes, Swarun Kumar, and Anthony Rowe. 2023. High Resolution Point Clouds from mmWave Radar. In *IEEE International Conference on Robotics and Automation (ICRA)*. 4135-4142."),
    "Rao:MIMO:2018": ("Rao", "2018", "Sandeep Rao. 2018. *MIMO Radar*. Application Report SWRA554A. Texas Instruments."),
    "Richards:Radar:2005": ("Richards", "2005", "Mark A. Richards. 2005. *Fundamentals of Radar Signal Processing*. McGraw-Hill."),
    "Vizzo:KISSICP:2023": ("Vizzo et al.", "2023", "Ignacio Vizzo, Tiziano Guadagnino, Benedikt Mersch, Louis Wiesmann, Jens Behley, and Cyrill Stachniss. 2023. KISS-ICP: In Defense of Point-to-Point ICP - Simple, Accurate, and Robust Registration If Done the Right Way. *IEEE Robotics and Automation Letters* 8, 2 (2023), 1029-1036. https://doi.org/10.1109/LRA.2023.3236571"),
    "Yang:DepthAnythingV2:2024": ("Yang et al.", "2024", "Lihe Yang, Bingyi Kang, Zilong Huang, Zhen Zhao, Xiaogang Xu, Jiashi Feng, and Hengshuang Zhao. 2024. Depth Anything V2. *arXiv:2406.09414* (2024)."),
}


def braces(s, i):
    """The text inside the brace group that opens at s[i], and the index after its closing brace."""
    assert s[i] == "{", s[i:i + 20]
    depth, j = 0, i
    while True:
        depth += (s[j] == "{") - (s[j] == "}")
        j += 1
        if depth == 0:
            return s[i + 1:j - 1], j


def command(s, name):
    """Argument of the first \\name{...} in s, or None."""
    m = re.search(r"\\" + name + r"\s*\{", s)
    return braces(s, m.end() - 1)[0] if m else None


def unwrap(s, name, left, right):
    """Replace every \\name{x} by left + x + right."""
    while True:
        m = re.search(r"\\" + name + r"\{", s)
        if not m:
            return s
        inner, j = braces(s, m.end() - 1)
        s = s[:m.start()] + left + inner + right + s[j:]


def cite(m):
    keys = [k.strip() for k in m.group(2).split(",")]
    for k in keys:
        cite.used.add(k)
    if m.group(1) == "citet":
        return ", ".join(f"{REFS[k][0]} ({REFS[k][1]})" for k in keys)
    return "(" + "; ".join(f"{REFS[k][0]} {REFS[k][1]}" for k in keys) + ")"


cite.used = set()


def inline(s, num):
    """LaTeX markup inside a paragraph, caption or table cell -> Markdown."""
    s = re.sub(r"\\ref\{([^}]*)\}", lambda m: num[m.group(1)], s)
    s = re.sub(r"\\url\{([^}]*)\}", r"<\1>", s)
    s = re.sub(r"\s*\\(citep|citet)\{([^}]*)\}", lambda m: (" " if m.group(0)[0].isspace() or m.group(0)[0] == "~" else "") + cite(m), s)
    s = re.sub(r"~\(", " (", s)
    parts = re.split(r"(\$[^$]*\$)", s)
    for i, p in enumerate(parts):
        if i % 2:                                                        # inline math
            body = p[1:-1].strip()
            simple = {r"\pm": "±", r"\times": "×", r"\mu": "µ"}
            if body in simple:
                parts[i] = simple[body]
            elif re.fullmatch(r"[+-]?[\d.]+\^\\circ", body):
                parts[i] = body.replace(r"^\circ", "°").replace("-", "−")
            elif re.fullmatch(r"[+-][\d.]+", body):
                parts[i] = body.replace("-", "−")
            else:
                parts[i] = "$`" + body + "`$"
        else:
            p = p.replace(r"\,\%", "%").replace(r"\%", "%").replace(r"\,", " ").replace("~", " ")
            p = unwrap(unwrap(unwrap(p, "emph", "*", "*"), "textbf", "**", "**"), "text", "", "")
            parts[i] = p
    return "".join(parts)


def table(tab, num):
    body = tab[tab.index("\n"):]                                         # drop the \begin{tabular}{...} line
    body = re.sub(r"\\cmidrule(\([^)]*\))?\{[^}]*\}", "", body).replace(r"\end{tabular}", "")
    head, _, rest = body.partition(r"\midrule")
    rows = lambda block: [r.strip() for r in re.sub(r"\\(toprule|midrule|bottomrule)", "", block).split(r"\\") if r.strip()]

    def cells(row):
        out = []
        for c in row.split("&"):
            m = re.match(r"\s*\\multicolumn\{(\d+)\}\{[^}]*\}\{", c)
            if m:
                text = braces(c, m.end() - 1)[0]
                out += [text] * int(m.group(1))
            else:
                out.append(c.strip())
        return [inline(c, num).replace("|", "\\|") for c in out]

    H = [cells(r) for r in rows(head)]
    header = [" ".join(x for x in col if x) for col in zip(*H)]          # two header rows are joined per column
    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    lines += ["| " + " | ".join(cells(r)) + " |" for r in rows(rest)]
    return "\n".join(lines)


def convert(tex):
    title, subtitle, author = command(tex, "title"), command(tex, "subtitle"), command(tex, "author")
    abstract = tex[tex.index(r"\begin{abstract}") + len(r"\begin{abstract}"):tex.index(r"\end{abstract}")].strip()
    body = tex[tex.index(r"\maketitle") + len(r"\maketitle"):tex.index(r"\begin{acks}")]
    acks = tex[tex.index(r"\begin{acks}") + len(r"\begin{acks}"):tex.index(r"\end{acks}")].strip()
    body = re.sub(r"(?m)^\s*%.*\n", "", body)

    # numbers of sections, figures and tables, in the order they appear
    num, sec, sub, nfig, ntab = {}, 0, 0, 0, 0
    for m in re.finditer(r"\\(section|subsection)\{[^}]*\}\s*\\label\{([^}]*)\}|\\begin\{(figure|table)\}.*?\\label\{([^}]*)\}", body, flags=re.S):
        if m.group(1) == "section":
            sec, sub = sec + 1, 0; num[m.group(2)] = str(sec)
        elif m.group(1) == "subsection":
            sub += 1; num[m.group(2)] = f"{sec}.{sub}"
        elif m.group(3) == "figure":
            nfig += 1; num[m.group(4)] = str(nfig)
        else:
            ntab += 1; num[m.group(4)] = str(ntab)

    out, pos = [], 0
    block = re.compile(r"\\begin\{(figure|table|equation)\}(\[[^\]]*\])?(.*?)\\end\{\1\}", flags=re.S)

    def prose(text):
        text = re.sub(r"\\section\{([^}]*)\}\s*\\label\{([^}]*)\}", lambda m: f"\n\n## {num[m.group(2)]}. {m.group(1)}\n\n", text)
        text = re.sub(r"\\subsection\{([^}]*)\}\s*\\label\{([^}]*)\}", lambda m: f"\n\n### {num[m.group(2)]} {m.group(1)}\n\n", text)
        text = re.sub(r"\\paragraph\{([^}]*)\}\s*", lambda m: f"**{m.group(1)}.** ", text)
        return inline(text, num)

    for m in block.finditer(body):
        out.append(prose(body[pos:m.start()])); pos = m.end()
        kind, inner = m.group(1), m.group(3)
        if kind == "equation":
            out.append("\n\n$$\n" + " ".join(l.strip() for l in inner.strip().split("\n")) + "\n$$\n\n")
            continue
        label = command(inner, "label"); caption = inline(command(inner, "caption"), num)
        if kind == "figure":
            file = re.search(r"\\fig(?:\[[^\]]*\])?\{([^}]*)\}", inner).group(1)
            out.append(f"\n\n![Figure {num[label]}](figures/{file})\n\n*Figure {num[label]}. {caption}*\n\n")
        else:
            tab = inner[inner.index(r"\begin{tabular}"):inner.index(r"\end{tabular}") + len(r"\end{tabular}")]
            out.append(f"\n\n*Table {num[label]}. {caption}*\n\n{table(tab, num)}\n\n")
    out.append(prose(body[pos:]))

    md = f"# {title}\n\n{subtitle[0].upper() + subtitle[1:]}. {author}, Carnegie Mellon University.\n\n"
    md += "This page has the same text, figures and tables as the submitted PDF. It is written from `report/report.tex` by `python -m src.report.tex_to_md`.\n\n"
    md += "## Abstract\n\n" + inline(abstract, num) + "".join(out)
    md += "\n\n## Acknowledgments\n\n" + inline(acks, num) + "\n\n## References\n\n"
    md += "\n".join(f"- {REFS[k][2]}" for k in sorted(cite.used))
    md = re.sub(r"[ \t]+\n", "\n", md)
    return re.sub(r"\n{3,}", "\n\n", md).strip() + "\n"


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--tex", default="report/report.tex"); ap.add_argument("--out", default="REPORT.md")
    a = ap.parse_args()
    md = convert(open(a.tex).read()); open(a.out, "w").write(md)
    left = sorted(set(re.findall(r"\\[a-zA-Z]+", re.sub(r"\$`.*?`\$|\$\$.*?\$\$", "", md, flags=re.S))))
    print("saved", a.out, len(md.split()), "words;", "LaTeX commands left outside math:", left or "none")


if __name__ == "__main__":
    main()
