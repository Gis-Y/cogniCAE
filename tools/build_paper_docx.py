from pathlib import Path
import re

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.style import WD_STYLE_TYPE
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_CELL_VERTICAL_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor


ROOT = Path(__file__).resolve().parents[1]
MD_PATH = ROOT / "PAPER_DWG_SEMANTIC_BREP_DRAFT.md"
OUT_PATH = ROOT / "PAPER_DWG_SEMANTIC_BREP_DRAFT.docx"


ACCENT = RGBColor(31, 78, 121)
MUTED = RGBColor(100, 100, 100)


def set_run_font(run, size=None, bold=None, color=None, font="Arial", east_asia="Microsoft YaHei"):
    run.font.name = font
    run._element.rPr.rFonts.set(qn("w:eastAsia"), east_asia)
    if size is not None:
        run.font.size = Pt(size)
    if bold is not None:
        run.bold = bold
    if color is not None:
        run.font.color.rgb = color


def set_style_font(style, size=None, bold=None, color=None, font="Arial", east_asia="Microsoft YaHei"):
    style.font.name = font
    style._element.rPr.rFonts.set(qn("w:eastAsia"), east_asia)
    if size is not None:
        style.font.size = Pt(size)
    if bold is not None:
        style.font.bold = bold
    if color is not None:
        style.font.color.rgb = color


def shade_cell(cell, fill):
    tc_pr = cell._tc.get_or_add_tcPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:fill"), fill)
    tc_pr.append(shd)


def set_cell_margins(cell, top=100, start=120, bottom=100, end=120):
    tc = cell._tc
    tc_pr = tc.get_or_add_tcPr()
    tc_mar = tc_pr.first_child_found_in("w:tcMar")
    if tc_mar is None:
        tc_mar = OxmlElement("w:tcMar")
        tc_pr.append(tc_mar)
    for m, v in (("top", top), ("start", start), ("bottom", bottom), ("end", end)):
        node = tc_mar.find(qn(f"w:{m}"))
        if node is None:
            node = OxmlElement(f"w:{m}")
            tc_mar.append(node)
        node.set(qn("w:w"), str(v))
        node.set(qn("w:type"), "dxa")


def add_hyperlinked_text(paragraph, text):
    # Keep references readable in Word without requiring hyperlink rels.
    url_match = re.search(r"(https?://\S+)$", text)
    if not url_match:
        run = paragraph.add_run(text)
        set_run_font(run)
        return
    prefix = text[: url_match.start()].rstrip()
    url = url_match.group(1)
    if prefix:
        run = paragraph.add_run(prefix + " ")
        set_run_font(run)
    run = paragraph.add_run(url)
    set_run_font(run, color=ACCENT)
    run.underline = True


def add_code_block(doc, lines):
    para = doc.add_paragraph()
    para.style = "Code Block"
    run = para.add_run("\n".join(lines).rstrip())
    set_run_font(run, size=9, font="Consolas", east_asia="Microsoft YaHei")
    p_pr = para._p.get_or_add_pPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:fill"), "F4F6F8")
    p_pr.append(shd)


def add_markdown_table(doc, rows):
    if not rows:
        return
    cleaned = [[c.strip() for c in row.strip().strip("|").split("|")] for row in rows]
    cleaned = [r for r in cleaned if not all(re.fullmatch(r":?-{3,}:?", c or "") for c in r)]
    if not cleaned:
        return
    table = doc.add_table(rows=len(cleaned), cols=len(cleaned[0]))
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.style = "Table Grid"
    for r_idx, row in enumerate(cleaned):
        for c_idx, val in enumerate(row):
            cell = table.cell(r_idx, c_idx)
            cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
            set_cell_margins(cell)
            if r_idx == 0:
                shade_cell(cell, "EAF1F8")
            p = cell.paragraphs[0]
            p.alignment = WD_ALIGN_PARAGRAPH.CENTER if c_idx == 0 or len(val) < 12 else WD_ALIGN_PARAGRAPH.LEFT
            run = p.add_run(val)
            set_run_font(run, size=10, bold=(r_idx == 0), color=ACCENT if r_idx == 0 else None)
    doc.add_paragraph()


def add_inline_formatted(paragraph, text):
    parts = re.split(r"(`[^`]+`|\*\*[^*]+\*\*)", text)
    for part in parts:
        if not part:
            continue
        if part.startswith("`") and part.endswith("`"):
            run = paragraph.add_run(part[1:-1])
            set_run_font(run, size=10, font="Consolas", east_asia="Microsoft YaHei")
        elif part.startswith("**") and part.endswith("**"):
            run = paragraph.add_run(part[2:-2])
            set_run_font(run, bold=True)
        else:
            run = paragraph.add_run(part)
            set_run_font(run)


def configure_document(doc):
    section = doc.sections[0]
    section.top_margin = Cm(2.54)
    section.bottom_margin = Cm(2.54)
    section.left_margin = Cm(2.7)
    section.right_margin = Cm(2.7)

    styles = doc.styles
    normal = styles["Normal"]
    set_style_font(normal, size=11)
    normal.paragraph_format.line_spacing = 1.15
    normal.paragraph_format.space_after = Pt(6)

    set_style_font(styles["Title"], size=20, bold=True, color=ACCENT)
    styles["Title"].paragraph_format.alignment = WD_ALIGN_PARAGRAPH.CENTER
    styles["Title"].paragraph_format.space_after = Pt(18)

    for name, size, before, after in [
        ("Heading 1", 15, 14, 6),
        ("Heading 2", 13, 10, 4),
        ("Heading 3", 12, 8, 3),
    ]:
        set_style_font(styles[name], size=size, bold=True, color=ACCENT)
        styles[name].paragraph_format.space_before = Pt(before)
        styles[name].paragraph_format.space_after = Pt(after)

    if "Code Block" not in styles:
        code = styles.add_style("Code Block", WD_STYLE_TYPE.PARAGRAPH)
    else:
        code = styles["Code Block"]
    set_style_font(code, size=9, font="Consolas", east_asia="Microsoft YaHei")
    code.paragraph_format.left_indent = Cm(0.35)
    code.paragraph_format.right_indent = Cm(0.35)
    code.paragraph_format.space_before = Pt(4)
    code.paragraph_format.space_after = Pt(8)

    header = section.header.paragraphs[0]
    header.text = "DWG 语义规范化与 BRep 壳/曲面重建"
    header.alignment = WD_ALIGN_PARAGRAPH.CENTER
    set_run_font(header.runs[0], size=9, color=MUTED)

    footer = section.footer.paragraphs[0]
    footer.alignment = WD_ALIGN_PARAGRAPH.RIGHT
    run = footer.add_run("第 ")
    set_run_font(run, size=9, color=MUTED)
    fld = OxmlElement("w:fldSimple")
    fld.set(qn("w:instr"), "PAGE")
    footer._p.append(fld)
    run = footer.add_run(" 页")
    set_run_font(run, size=9, color=MUTED)


def build():
    text = MD_PATH.read_text(encoding="utf-8")
    doc = Document()
    configure_document(doc)

    lines = text.splitlines()
    i = 0
    in_code = False
    code_lines = []
    table_lines = []

    while i < len(lines):
        line = lines[i]
        stripped = line.strip()

        if stripped.startswith("```"):
            if in_code:
                add_code_block(doc, code_lines)
                code_lines = []
                in_code = False
            else:
                in_code = True
            i += 1
            continue

        if in_code:
            code_lines.append(line)
            i += 1
            continue

        if stripped.startswith("|") and stripped.endswith("|"):
            table_lines.append(stripped)
            i += 1
            continue
        if table_lines:
            add_markdown_table(doc, table_lines)
            table_lines = []

        if not stripped:
            i += 1
            continue

        if stripped.startswith("# "):
            para = doc.add_paragraph(style="Title")
            run = para.add_run(stripped[2:].strip())
            set_run_font(run, size=20, bold=True, color=ACCENT)
        elif stripped.startswith("## "):
            para = doc.add_paragraph(stripped[3:].strip(), style="Heading 1")
        elif stripped.startswith("### "):
            para = doc.add_paragraph(stripped[4:].strip(), style="Heading 2")
        elif re.match(r"^\d+\.\s+", stripped):
            para = doc.add_paragraph(style="List Number")
            add_inline_formatted(para, re.sub(r"^\d+\.\s+", "", stripped))
        elif stripped.startswith("- "):
            para = doc.add_paragraph(style="List Bullet")
            add_inline_formatted(para, stripped[2:].strip())
        elif re.match(r"^\[\d+\]", stripped):
            para = doc.add_paragraph()
            para.paragraph_format.left_indent = Cm(0.55)
            para.paragraph_format.first_line_indent = Cm(-0.55)
            add_hyperlinked_text(para, stripped)
        else:
            para = doc.add_paragraph()
            add_inline_formatted(para, stripped)

        i += 1

    if table_lines:
        add_markdown_table(doc, table_lines)

    doc.save(OUT_PATH)
    print(OUT_PATH)


if __name__ == "__main__":
    build()
