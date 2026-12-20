"""Part C5: build the IEEE-style report from report/report_template.md and the latest results.

    py -3.14 src/report_builder.py      (run_all.py calls it as its last step)

1. {{key}} placeholders are filled from results/summary.json (numbers of the latest run) and
   {{TABLE:name}} from results/tables/name.md, so the report always matches the code.
   The filled text is saved as report/report.md.
2. report/report.docx is written with python-docx in IEEE conference style: Letter page,
   one-column title block, two-column body, Times New Roman 10 pt, numbered section headings,
   "TABLE I" captions above tables and "Fig. 1." captions below figures, and the group stamp in
   the footer of every page and under every table (figures carry it inside the image).
3. If Microsoft Word is installed, report/report.pdf is exported too.

Template syntax (one block per paragraph, blank line between blocks)
   # Title                    AUTHORS: a | b | c          ABSTRACT: text      KEYWORDS: text
   ## Section                 ### Subsection               - bullet
   TABLE: caption  (next line {{TABLE:name}})              TABLE*: = full page width
   FIG: path | caption | width-in-inches                   FIG*:   = full page width
   **bold**, *italic*, `code` inside text.
"""
import json
import re
import subprocess

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Pt, Inches, RGBColor

from config import STAMP, ROOT, REPORT, TABLES, SUMMARY_JSON

FONT = "Times New Roman"
TEMPLATE = REPORT / "report_template.md"
ROMAN = ["I", "II", "III", "IV", "V", "VI", "VII", "VIII", "IX", "X", "XI", "XII"]


# ----------------------------------------------------------------------------- 1. fill the template
def fill_template():
    values = json.loads(SUMMARY_JSON.read_text(encoding="utf-8")) if SUMMARY_JSON.exists() else {}
    text = TEMPLATE.read_text(encoding="utf-8")
    labels, n = {}, 0                              # FIG lines may end in "| label"
    for m in re.finditer(r"^FIG\*?:(.*)$", text, re.M):
        n += 1
        parts = [x.strip() for x in m.group(1).split("|")]
        if len(parts) > 3:
            labels[parts[3]] = n
    text = re.sub(r"\{\{FIG:(\w+)\}\}", lambda m: str(labels[m.group(1)]), text)
    def table(m):                                  # {{TABLE:name}} or {{TABLE:name|1,3,7}} (data rows)
        lines = (TABLES / f"{m.group(1)}.md").read_text(encoding="utf-8").strip().splitlines()
        if m.group(2):
            keep = {int(k) for k in m.group(2).split(",")}
            lines = lines[:2] + [ln for i, ln in enumerate(lines[2:], 1) if i in keep]
        return "\n".join(lines)
    text = re.sub(r"\{\{TABLE:([\w\-]+)(?:\|([\d,]+))?\}\}", table, text)
    missing = sorted(set(re.findall(r"\{\{(\w+)\}\}", text)) - set(values))
    text = re.sub(r"\{\{(\w+)\}\}", lambda m: str(values.get(m.group(1), f"[{m.group(1)}?]")), text)
    text = text.replace("{{STAMP}}", STAMP)
    (REPORT / "report.md").write_text(text, encoding="utf-8")
    return text, missing


# ----------------------------------------------------------------------------- 2. docx helpers
def style_run(run, size=10, bold=False, italic=False, mono=False, small_caps=False):
    run.font.name = "Consolas" if mono else FONT
    rpr = run._element.get_or_add_rPr()
    rfonts = rpr.find(qn("w:rFonts"))
    if rfonts is None:
        rfonts = OxmlElement("w:rFonts")
        rpr.append(rfonts)
    for attr in ("w:ascii", "w:hAnsi", "w:eastAsia", "w:cs"):
        rfonts.set(qn(attr), "Consolas" if mono else FONT)
    run.font.size = Pt(size - 1 if mono else size)
    run.bold, run.italic = bold, italic
    run.font.small_caps = small_caps


def add_inline(par, text, size=10, italic=False):
    """Add text with **bold**, *italic* and `code` spans."""
    # *italic* must not start right after a letter, so "A* search" stays plain text
    for part in re.split(r"(\*\*[^*]+\*\*|(?<![\w])\*[^*\s][^*]*?\*(?![\w])|`[^`]+`)", text):
        if not part:
            continue
        if part.startswith("**"):
            style_run(par.add_run(part[2:-2]), size, bold=True, italic=italic)
        elif part.startswith("`"):
            style_run(par.add_run(part[1:-1]), size, mono=True)
        elif part.startswith("*") and len(part) > 2:
            style_run(par.add_run(part[1:-1]), size, italic=True)
        else:
            style_run(par.add_run(part), size, italic=italic)


def para(doc, align=WD_ALIGN_PARAGRAPH.JUSTIFY, before=0, after=2, indent=0.0, keep=False):
    p = doc.add_paragraph()
    fmt = p.paragraph_format
    fmt.alignment = align
    fmt.space_before, fmt.space_after = Pt(before), Pt(after)
    fmt.first_line_indent = Inches(indent) if indent else None
    fmt.line_spacing = 1.0
    fmt.keep_with_next = keep
    return p


def set_columns(section, n, space_in=0.25):
    sect = section._sectPr
    cols = sect.find(qn("w:cols"))
    if cols is None:
        cols = OxmlElement("w:cols")
        sect.append(cols)
    cols.set(qn("w:num"), str(n))
    cols.set(qn("w:space"), str(int(space_in * 1440)))


def new_section(doc, columns):
    sec = doc.add_section(WD_SECTION.CONTINUOUS)
    set_columns(sec, columns)
    return sec


def cell_text(cell, text, size, bold=False, align=WD_ALIGN_PARAGRAPH.CENTER):
    cell.text = ""
    p = cell.paragraphs[0]
    p.paragraph_format.alignment = align
    p.paragraph_format.space_after = Pt(0)
    add_inline(p, text, size)
    if bold:
        for r in p.runs:
            r.bold = True


def shade(cell, hex_fill):
    tcpr = cell._element.get_or_add_tcPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), hex_fill)
    tcpr.append(shd)


def add_table(doc, caption, md_lines, number, wide):
    rows = [[c.strip() for c in ln.strip().strip("|").split("|")] for ln in md_lines
            if ln.strip().startswith("|") and not re.fullmatch(r"\|(\s*:?-{3,}:?\s*\|)+", ln.strip())]
    p = para(doc, WD_ALIGN_PARAGRAPH.CENTER, before=6, after=0, keep=True)
    style_run(p.add_run(f"TABLE {ROMAN[number - 1]}"), 8, small_caps=True)
    p = para(doc, WD_ALIGN_PARAGRAPH.CENTER, after=2, keep=True)
    style_run(p.add_run(caption), 8, small_caps=True)
    n_cols = len(rows[0])
    size = 7 if wide or n_cols <= 4 else 6.5
    t = doc.add_table(rows=len(rows), cols=n_cols)
    t.style = "Table Grid"
    t.alignment = WD_TABLE_ALIGNMENT.CENTER
    for i, row in enumerate(rows):
        for j in range(n_cols):
            txt = row[j] if j < len(row) else ""
            left = j == 0 or len(txt) > 40
            cell_text(t.rows[i].cells[j], txt, size, bold=(i == 0),
                      align=WD_ALIGN_PARAGRAPH.LEFT if left else WD_ALIGN_PARAGRAPH.CENTER)
            if i == 0:
                shade(t.rows[i].cells[j], "E7E9EB")
            if i < len(rows) - 1:              # keep the whole table on one page
                for cp in t.rows[i].cells[j].paragraphs:
                    cp.paragraph_format.keep_with_next = True
        trpr = t.rows[i]._tr.get_or_add_trPr()
        cant = OxmlElement("w:cantSplit")
        trpr.append(cant)
    p = para(doc, WD_ALIGN_PARAGRAPH.CENTER, before=1, after=6)
    style_run(p.add_run(STAMP), 5.5, italic=True)


def add_figure(doc, spec, number, wide):
    path, caption, width = [x.strip() for x in spec.split("|")][:3]
    p = para(doc, WD_ALIGN_PARAGRAPH.CENTER, before=4, after=0, keep=True)
    p.add_run().add_picture(str(ROOT / path), width=Inches(float(width)))
    p = para(doc, WD_ALIGN_PARAGRAPH.JUSTIFY if not wide else WD_ALIGN_PARAGRAPH.CENTER, after=6)
    style_run(p.add_run(f"Fig. {number}. "), 8)
    add_inline(p, caption, 8)


def footer(section):
    section.footer.is_linked_to_previous = False
    p = section.footer.paragraphs[0]
    p.paragraph_format.alignment = WD_ALIGN_PARAGRAPH.CENTER
    style_run(p.add_run(STAMP), 7, italic=True)
    p.runs[0].font.color.rgb = RGBColor(0x44, 0x44, 0x44)


def page_border(section, size_eighths=18):
    """Bold border around every page (2.25 pt line, 24 pt from the page edge)."""
    sect = section._sectPr
    borders = OxmlElement("w:pgBorders")
    borders.set(qn("w:offsetFrom"), "page")
    for side in ("top", "left", "bottom", "right"):
        el = OxmlElement(f"w:{side}")
        el.set(qn("w:val"), "single")
        el.set(qn("w:sz"), str(size_eighths))
        el.set(qn("w:space"), "24")
        el.set(qn("w:color"), "000000")
        borders.append(el)
    sect.find(qn("w:pgMar")).addnext(borders)


# ----------------------------------------------------------------------------- 3. build
def build_docx(text):
    doc = Document()
    sec = doc.sections[0]
    sec.page_width, sec.page_height = Inches(8.5), Inches(11)
    sec.top_margin, sec.bottom_margin = Inches(0.75), Inches(0.9)
    sec.left_margin = sec.right_margin = Inches(0.625)
    footer(sec)
    normal = doc.styles["Normal"]
    normal.font.name, normal.font.size = FONT, Pt(10)

    blocks = [b for b in re.split(r"\n\s*\n", text.strip()) if b.strip()]
    section_no, sub_no, n_tab, n_fig, two_col = 0, 0, 0, 0, False
    i = 0
    while i < len(blocks):
        b = blocks[i].strip()
        first = b.splitlines()[0]
        if b.startswith("# "):
            p = para(doc, WD_ALIGN_PARAGRAPH.CENTER, after=8)
            style_run(p.add_run(b[2:].strip()), 22)
        elif b.startswith("AUTHORS:"):
            names = [x.strip() for x in b[8:].split("|")]
            t = doc.add_table(rows=1, cols=len(names))
            t.alignment = WD_TABLE_ALIGNMENT.CENTER
            for cell, name in zip(t.rows[0].cells, names):
                cell.text = ""
                for k, line in enumerate(name.split(";")):
                    pp = cell.paragraphs[0] if k == 0 else cell.add_paragraph()
                    pp.paragraph_format.alignment = WD_ALIGN_PARAGRAPH.CENTER
                    pp.paragraph_format.space_after = Pt(0)
                    style_run(pp.add_run(line.strip()), 10 if k == 0 else 9, italic=k > 0)
            para(doc, after=6)
        elif b.startswith(("ABSTRACT:", "KEYWORDS:")):
            if not two_col:
                new_section(doc, 2)
                two_col = True
            head = "Abstract" if b.startswith("ABSTRACT:") else "Index Terms"
            p = para(doc, after=4)
            style_run(p.add_run(f"{head}—"), 9, bold=True, italic=True)
            add_inline(p, b.split(":", 1)[1].strip(), 9)
            for r in p.runs:
                r.bold = True
        elif b.startswith("## "):
            section_no += 1
            sub_no = 0
            title = b[3:].strip()
            label = title if title.lower() == "references" else f"{ROMAN[section_no - 1]}. {title}"
            p = para(doc, WD_ALIGN_PARAGRAPH.CENTER, before=8, after=4, keep=True)
            style_run(p.add_run(label), 10, small_caps=True)
        elif b.startswith("### "):
            sub_no += 1
            p = para(doc, WD_ALIGN_PARAGRAPH.LEFT, before=4, after=2, keep=True)
            style_run(p.add_run(f"{chr(64 + sub_no)}. {b[4:].strip()}"), 10, italic=True)
        elif first.startswith(("TABLE:", "TABLE*:")):
            wide = first.startswith("TABLE*:")
            caption = first.split(":", 1)[1].strip()
            lines = b.splitlines()[1:]
            if not lines and i + 1 < len(blocks):
                i += 1
                lines = blocks[i].splitlines()
            n_tab += 1
            if wide:
                new_section(doc, 1)
            add_table(doc, caption, lines, n_tab, wide)
            if wide:
                new_section(doc, 2)
        elif first.startswith(("FIG:", "FIG*:")):
            wide = first.startswith("FIG*:")
            n_fig += 1
            if wide:
                new_section(doc, 1)
            add_figure(doc, first.split(":", 1)[1], n_fig, wide)
            if wide:
                new_section(doc, 2)
        elif all(ln.strip().startswith("- ") for ln in b.splitlines()):
            for ln in b.splitlines():
                p = para(doc, after=1)
                p.paragraph_format.left_indent = Inches(0.15)
                p.paragraph_format.first_line_indent = Inches(-0.1)
                add_inline(p, "• " + ln.strip()[2:])
        elif re.match(r"^\[\d+\]", b):
            for ln in b.splitlines():
                p = para(doc, WD_ALIGN_PARAGRAPH.LEFT, after=1)
                add_inline(p, ln.strip(), 8)
        else:
            p = para(doc, indent=0.15)
            add_inline(p, " ".join(ln.strip() for ln in b.splitlines()))
        i += 1
    for s in doc.sections:
        s.footer.is_linked_to_previous = True if s is not doc.sections[0] else False
        page_border(s)
    out = REPORT / "report.docx"
    doc.save(out)
    return out, n_tab, n_fig


def export_pdf(docx_path):
    """Use Microsoft Word (if installed) to save a PDF copy. Silently skipped otherwise."""
    pdf = docx_path.with_suffix(".pdf")
    ps = (f"$w = New-Object -ComObject Word.Application; $w.Visible = $false; "
          f"$d = $w.Documents.Open('{docx_path}'); $d.SaveAs([ref]'{pdf}', [ref]17); $d.Close(); $w.Quit()")
    try:
        subprocess.run(["powershell", "-NoProfile", "-Command", ps], check=True, timeout=180,
                       capture_output=True)
        return pdf if pdf.exists() else None
    except (OSError, subprocess.SubprocessError):
        return None


def main():
    print(STAMP)
    text, missing = fill_template()
    if missing:
        print(f"WARNING - placeholders without a value (run the full pipeline first): {missing}")
    out, n_tab, n_fig = build_docx(text)
    print(f"Report written: {out.relative_to(ROOT)} ({n_tab} tables, {n_fig} figures) and report/report.md")
    pdf = export_pdf(out)
    print(f"PDF: {pdf.relative_to(ROOT)}" if pdf else "PDF export skipped (Microsoft Word not available)")
    print(STAMP)


if __name__ == "__main__":
    main()
