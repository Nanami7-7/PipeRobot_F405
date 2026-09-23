from pathlib import Path
import os
import re
import textwrap
from xml.sax.saxutils import escape

from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER, TA_LEFT
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (
    BaseDocTemplate, PageTemplate, Frame, Paragraph, Spacer, PageBreak,
    NextPageTemplate, Table, TableStyle, Preformatted, Flowable,
)
from reportlab.platypus.tableofcontents import TableOfContents

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "Docs" / "上位机电机控制通信协议_V1.0.md"
DEFAULT_OUTPUT = ROOT / "output" / "pdf" / "上位机电机控制通信协议规范_V1.0.pdf"
OUTPUT = Path(os.environ.get("HOST_MOTOR_PROTOCOL_OUTPUT", DEFAULT_OUTPUT)).resolve()
OUTPUT.parent.mkdir(parents=True, exist_ok=True)

FONT_REG = Path(r"C:\Windows\Fonts\msyh.ttc")
FONT_BOLD = Path(r"C:\Windows\Fonts\msyhbd.ttc")
if FONT_REG.exists():
    pdfmetrics.registerFont(TTFont("MSYH", str(FONT_REG), subfontIndex=0))
    pdfmetrics.registerFont(TTFont("MSYH-Bold", str(FONT_BOLD if FONT_BOLD.exists() else FONT_REG), subfontIndex=0))
    BODY_FONT, BOLD_FONT = "MSYH", "MSYH-Bold"
else:
    BODY_FONT, BOLD_FONT = "Helvetica", "Helvetica-Bold"
CODE_FONT_PATH = Path(r"C:\Windows\Fonts\consola.ttf")
if CODE_FONT_PATH.exists():
    pdfmetrics.registerFont(TTFont("Consolas", str(CODE_FONT_PATH)))
    CODE_FONT = "Consolas"
else:
    CODE_FONT = "Courier"

NAVY = colors.HexColor("#C94C3D")
NAVY_2 = colors.HexColor("#8F3D35")
TEAL = colors.HexColor("#E58A36")
PALE = colors.HexColor("#EAF3F8")
LINE = colors.HexColor("#C9D9E2")
INK = colors.HexColor("#29363E")
MUTED = colors.HexColor("#647780")
PURPLE = colors.HexColor("#72529A")
PURPLE_PALE = colors.HexColor("#F1ECF7")
RED_PALE = colors.HexColor("#FCE8E5")
CODE_BG = colors.HexColor("#202B36")
PAGE_W, PAGE_H = A4

styles = getSampleStyleSheet()
styles.add(ParagraphStyle(name="BodyCN", fontName=BODY_FONT, fontSize=8.55, leading=13.2, textColor=INK, spaceAfter=5.2, wordWrap="CJK"))
styles.add(ParagraphStyle(name="TitleCN", fontName=BOLD_FONT, fontSize=27, leading=36, textColor=NAVY, alignment=TA_LEFT, spaceAfter=12, wordWrap="CJK"))
styles.add(ParagraphStyle(name="CoverEyebrow", fontName=BOLD_FONT, fontSize=9, leading=13, textColor=TEAL, spaceAfter=7, wordWrap="CJK"))
styles.add(ParagraphStyle(name="CoverSub", fontName=BODY_FONT, fontSize=13, leading=21, textColor=NAVY_2, spaceAfter=8, wordWrap="CJK"))
styles.add(ParagraphStyle(name="CoverMeta", fontName=BODY_FONT, fontSize=9, leading=15, textColor=MUTED, wordWrap="CJK"))
styles.add(ParagraphStyle(name="H1CN", fontName=BOLD_FONT, fontSize=16.5, leading=23, textColor=NAVY, spaceBefore=4, spaceAfter=10, keepWithNext=True, wordWrap="CJK"))
styles.add(ParagraphStyle(name="H2CN", fontName=BOLD_FONT, fontSize=11.6, leading=17, textColor=NAVY_2, spaceBefore=9, spaceAfter=5.5, keepWithNext=True, wordWrap="CJK"))
styles.add(ParagraphStyle(name="H3CN", fontName=BOLD_FONT, fontSize=9.5, leading=14, textColor=TEAL, spaceBefore=7, spaceAfter=4, keepWithNext=True, wordWrap="CJK"))
styles.add(ParagraphStyle(name="SmallCN", fontName=BODY_FONT, fontSize=7.15, leading=10.2, textColor=INK, wordWrap="CJK"))
styles.add(ParagraphStyle(name="SmallHeadCN", fontName=BOLD_FONT, fontSize=7.2, leading=10, textColor=colors.white, wordWrap="CJK"))
styles.add(ParagraphStyle(name="CodeCN", fontName=CODE_FONT, fontSize=6.55, leading=9.3, textColor=colors.HexColor("#E8F2F4"), leftIndent=0, wordWrap="CJK"))
styles.add(ParagraphStyle(name="CalloutCN", fontName=BODY_FONT, fontSize=8.1, leading=12, textColor=INK, wordWrap="CJK"))
styles.add(ParagraphStyle(name="TOCTitle", fontName=BOLD_FONT, fontSize=18, leading=24, textColor=NAVY, spaceAfter=14))


def inline_markup(text):
    text = escape(text, {'"': '&quot;'})
    text = re.sub(r"`([^`]+)`", r'<font name="Consolas">\1</font>', text)
    text = re.sub(r"\*\*(.+?)\*\*", r"<b>\1</b>", text)
    text = re.sub(r"\*([^*]+)\*", r"<i>\1</i>", text)
    text = re.sub(r"\[([^\]]+)\]\(#([^\)]+)\)", r"\1", text)
    return text


class FrameDiagram(Flowable):
    """绘制帧字段示意图；不呈现设备内部驱动或总线实现结构。"""
    def __init__(self):
        super().__init__()
        self.width = 500
        self.height = 77

    def draw(self):
        c = self.canv
        parts = [("A5 5A", "帧头 2 B", NAVY), ("VER", "1 B", TEAL),
                 ("TYPE", "1 B", TEAL), ("SEQ", "2 B LE", NAVY_2),
                 ("CMD", "1 B", TEAL), ("AXIS", "1 B", TEAL),
                 ("LEN", "2 B LE", NAVY_2), ("PAYLOAD", "0..64 B", NAVY_2),
                 ("CRC16", "2 B LE", NAVY)]
        widths = [48, 35, 38, 46, 37, 37, 43, 163, 46]
        x = 0
        for (title, sub, fill), w in zip(parts, widths):
            c.setFillColor(fill)
            c.roundRect(x, 27, w-2, 37, 4, fill=1, stroke=0)
            c.setFillColor(colors.white)
            c.setFont(BOLD_FONT, 7.4)
            c.drawCentredString(x+(w-2)/2, 49, title)
            c.setFont(BODY_FONT, 6.4)
            c.drawCentredString(x+(w-2)/2, 36, sub)
            x += w
        c.setStrokeColor(TEAL)
        c.setLineWidth(1.5)
        c.line(88, 15, 454, 15)
        c.line(88, 15, 88, 21)
        c.line(454, 15, 454, 21)
        c.setFillColor(MUTED)
        c.setFont(BODY_FONT, 7)
        c.drawCentredString(270, 3, "CRC 覆盖 version 至 payload；不覆盖帧头")


class CoverArt(Flowable):
    """以命令类别展示本规范覆盖范围。"""
    def __init__(self):
        super().__init__()
        self.width = 450
        self.height = 118

    def draw(self):
        c = self.canv
        c.setFillColor(PALE)
        c.roundRect(0, 8, self.width, 98, 9, fill=1, stroke=0)
        c.setFillColor(NAVY)
        c.roundRect(0, 8, 6, 98, 3, fill=1, stroke=0)
        labels = [("01", "设备信息"), ("10/11", "使能控制"),
                  ("20-22", "运动请求"), ("30/31", "停止边界"),
                  ("40", "状态反馈")]
        x = 18
        for code, label in labels:
            c.setFillColor(colors.white)
            c.roundRect(x, 43, 76, 45, 5, fill=1, stroke=0)
            c.setStrokeColor(LINE)
            c.roundRect(x, 43, 76, 45, 5, fill=0, stroke=1)
            c.setFillColor(NAVY)
            c.setFont(CODE_FONT, 8)
            c.drawString(x+8, 70, code)
            c.setFillColor(INK)
            c.setFont(BODY_FONT, 7.4)
            c.drawString(x+8, 55, label)
            x += 84
        c.setFillColor(MUTED)
        c.setFont(BODY_FONT, 7.4)
        c.drawString(19, 23, "上位机使用规范  |  先校验、再解析  |  ACK 不等于运动完成")


class MotorDoc(BaseDocTemplate):
    def __init__(self, filename):
        super().__init__(filename, pagesize=A4, leftMargin=17*mm, rightMargin=17*mm, topMargin=19*mm, bottomMargin=17*mm, title="上位机电机控制通信协议规范 V1.0", author="PipeRobot Project")
        cover = Frame(self.leftMargin, 38*mm, PAGE_W-self.leftMargin-self.rightMargin, PAGE_H-58*mm, id="cover", leftPadding=0, rightPadding=0, topPadding=0, bottomPadding=0)
        body = Frame(self.leftMargin, self.bottomMargin, PAGE_W-self.leftMargin-self.rightMargin, PAGE_H-self.topMargin-self.bottomMargin, id="body", leftPadding=0, rightPadding=0, topPadding=0, bottomPadding=0)
        self.addPageTemplates([PageTemplate(id="Cover", frames=cover, onPage=self.cover_page), PageTemplate(id="Body", frames=body, onPage=self.body_page)])

    def cover_page(self, canvas, doc):
        canvas.saveState()
        canvas.setFillColor(colors.white)
        canvas.rect(0, 0, PAGE_W, PAGE_H, fill=1, stroke=0)
        canvas.setFillColor(NAVY)
        canvas.rect(0, PAGE_H-7*mm, PAGE_W, 7*mm, fill=1, stroke=0)
        canvas.setFillColor(TEAL)
        canvas.rect(17*mm, PAGE_H-31*mm, 27*mm, 2.2*mm, fill=1, stroke=0)
        canvas.setStrokeColor(LINE)
        canvas.setLineWidth(0.7)
        canvas.line(17*mm, 24*mm, PAGE_W-17*mm, 24*mm)
        canvas.setFillColor(MUTED)
        canvas.setFont(BODY_FONT, 8)
        canvas.drawString(17*mm, 17*mm, "PIPE ROBOT  /  HOST MOTOR CONTROL PROTOCOL")
        canvas.restoreState()

    def body_page(self, canvas, doc):
        canvas.saveState()
        canvas.setStrokeColor(LINE)
        canvas.setLineWidth(0.6)
        canvas.line(self.leftMargin, PAGE_H-12*mm, PAGE_W-self.rightMargin, PAGE_H-12*mm)
        canvas.setStrokeColor(NAVY)
        canvas.setLineWidth(1.5)
        canvas.line(self.leftMargin, PAGE_H-12*mm, self.leftMargin+19*mm, PAGE_H-12*mm)
        canvas.setFillColor(NAVY_2)
        canvas.setFont(BOLD_FONT, 7.2)
        canvas.drawString(self.leftMargin, PAGE_H-9.3*mm, "上位机电机控制通信协议")
        canvas.setFillColor(MUTED)
        canvas.setFont(BODY_FONT, 7)
        canvas.drawRightString(PAGE_W-self.rightMargin, PAGE_H-9.3*mm, "PR-MOTOR-HOST-PROTO-001  |  V1.0")
        canvas.setStrokeColor(LINE)
        canvas.line(self.leftMargin, 12*mm, PAGE_W-self.rightMargin, 12*mm)
        canvas.setFillColor(MUTED)
        canvas.setFont(BODY_FONT, 7)
        canvas.drawString(self.leftMargin, 8*mm, "上位机使用规范  |  USART1 / USB-TTL 115200 8N1")
        canvas.drawRightString(PAGE_W-self.rightMargin, 8*mm, f"第 {canvas.getPageNumber()} 页")
        canvas.restoreState()

    def afterFlowable(self, flowable):
        if isinstance(flowable, Paragraph) and getattr(flowable, "toc_level", None) is not None:
            level = flowable.toc_level
            text = flowable.toc_text
            key = f"toc-{self.page}-{abs(hash(text))}"
            self.canv.bookmarkPage(key)
            self.canv.addOutlineEntry(text, key, level=level, closed=(level > 0))
            self.notify("TOCEntry", (level, text, self.page, key))


def make_table(rows, width):
    parsed = []
    for ridx, row in enumerate(rows):
        cells = [cell.strip() for cell in row.strip().strip("|").split("|")]
        if ridx == 1 and all(re.fullmatch(r":?-{2,}:?", c.replace(" ", "")) for c in cells):
            continue
        style = styles["SmallHeadCN"] if not parsed else styles["SmallCN"]
        parsed.append([Paragraph(inline_markup(c), style) for c in cells])
    if not parsed: return Spacer(1, 1)
    n = max(len(r) for r in parsed)
    widths = [width/n] * n
    if n == 2: widths = [width*0.27, width*0.73]
    if n == 3: widths = [width*0.18, width*0.22, width*0.60]
    if n == 4: widths = [width*0.14, width*0.22, width*0.19, width*0.45]
    tbl = Table(parsed, colWidths=widths, repeatRows=1, hAlign="LEFT", splitByRow=1)
    tbl.setStyle(TableStyle([
        ("BACKGROUND", (0,0), (-1,0), NAVY), ("TEXTCOLOR", (0,0), (-1,0), colors.white),
        ("ROWBACKGROUNDS", (0,1), (-1,-1), [colors.white, PALE]), ("GRID", (0,0), (-1,-1), 0.35, LINE),
        ("VALIGN", (0,0), (-1,-1), "TOP"), ("LEFTPADDING", (0,0), (-1,-1), 5), ("RIGHTPADDING", (0,0), (-1,-1), 5),
        ("TOPPADDING", (0,0), (-1,-1), 4), ("BOTTOMPADDING", (0,0), (-1,-1), 4),
    ]))
    return tbl


def code_box(lines, width):
    output = []
    for line in lines:
        line = line.rstrip()
        if "->" in line and ":" in line:
            prefix, raw = line.split(":", 1)
            tokens = raw.strip().split()
            wrapped = textwrap.wrap(" ".join(tokens), width=62, break_long_words=False, break_on_hyphens=False)
            if wrapped:
                output.append(prefix + ": " + wrapped[0])
                output.extend("    " + part for part in wrapped[1:])
            else: output.append(prefix + ":")
        else:
            output.extend(textwrap.wrap(line, width=68) or [""])
    text = "\n".join(output)
    p = Preformatted(text, styles["CodeCN"], maxLineLength=84)
    box = Table([[p]], colWidths=[width], hAlign="LEFT")
    box.setStyle(TableStyle([("BACKGROUND", (0,0), (-1,-1), CODE_BG), ("BOX", (0,0), (-1,-1), 0.7, CODE_BG), ("LEFTPADDING", (0,0), (-1,-1), 9), ("RIGHTPADDING", (0,0), (-1,-1), 7), ("TOPPADDING", (0,0), (-1,-1), 7), ("BOTTOMPADDING", (0,0), (-1,-1), 7)]))
    return box


def callout(lines, width):
    raw = " ".join(line.lstrip("> ").strip() for line in lines)
    escaped = inline_markup(raw)
    fill, accent = PURPLE_PALE, PURPLE
    if any(word in raw for word in ("重要", "安全", "急停", "危险")): fill, accent = RED_PALE, NAVY
    if any(word in raw for word in ("提示", "建议")): fill, accent = PALE, TEAL
    p = Paragraph(escaped, styles["CalloutCN"])
    t = Table([[p]], colWidths=[width], hAlign="LEFT")
    t.setStyle(TableStyle([("BACKGROUND", (0,0), (-1,-1), fill), ("LINEBEFORE", (0,0), (0,0), 3, accent), ("LEFTPADDING", (0,0), (-1,-1), 9), ("RIGHTPADDING", (0,0), (-1,-1), 8), ("TOPPADDING", (0,0), (-1,-1), 7), ("BOTTOMPADDING", (0,0), (-1,-1), 7)]))
    return t
def section_rule(width):
    rule = Table([[""]], colWidths=[width], rowHeights=[1.15*mm], hAlign="LEFT")
    rule.setStyle(TableStyle([("BACKGROUND", (0,0), (-1,-1), TEAL), ("BOX", (0,0), (-1,-1), 0, TEAL)]))
    return rule


def build_story(source_text):
    lines = source_text.splitlines()
    width = PAGE_W - 34*mm
    title = "上位机电机控制通信协议规范"
    story = [Spacer(1, 15*mm), Paragraph("上位机使用规范  /  V1.0", styles["CoverEyebrow"]),
             Paragraph(title, styles["TitleCN"]),
             Paragraph("电机控制命令发送与设备响应接收、校验和解析", styles["CoverSub"]),
             Paragraph("文档编号：PR-MOTOR-HOST-PROTO-001  |  版本 V1.0  |  2026-09-23", styles["CoverMeta"]),
             Spacer(1, 12*mm), CoverArt(), Spacer(1, 10*mm),
             Paragraph("适用范围：上位机通过 USB-TTL 控制电机并查询状态；本文仅定义上位机收发与解析规则。", styles["CoverMeta"]),
             Spacer(1, 5*mm),
             Paragraph("链路边界：上位机 USART1 为 115200 8N1；设备内部电机侧 USART3 / RS485 为 19200 8N1。", styles["CoverMeta"]),
             Spacer(1, 5*mm),
             Paragraph("固件状态：当前工程尚未包含本文所述的 USART1 协议处理器；请先确认所用固件版本。", styles["CoverMeta"]),
             NextPageTemplate("Body"), PageBreak(), Paragraph("目录", styles["TOCTitle"])]
    toc = TableOfContents()
    toc.levelStyles = [ParagraphStyle(name="TocLevel0", fontName=BODY_FONT, fontSize=9, leading=16, leftIndent=0, firstLineIndent=0, textColor=NAVY, spaceBefore=1)]
    toc.dotsMinLevel = 0
    story += [toc, PageBreak()]
    start = next((i for i, line in enumerate(lines) if line.startswith("## 1.")), 0)
    i = start
    heading_count = 0
    while i < len(lines):
        line = lines[i].rstrip()
        if not line or line == "---":
            i += 1; continue
        if line == "<!-- pdf:pagebreak -->":
            story.append(PageBreak()); i += 1; continue
        if line.startswith("## "):
            if heading_count:
                story.append(PageBreak())
            raw = line[3:].strip()
            p = Paragraph(inline_markup(raw), styles["H1CN"])
            p.toc_level, p.toc_text = 0, raw
            story.extend([p, section_rule(width), Spacer(1, 5)])
            heading_count += 1; i += 1; continue
        if line.startswith("### "):
            raw = line[4:].strip()
            story.append(Paragraph(inline_markup(raw), styles["H2CN"])); i += 1; continue
        if line.startswith("#### "):
            story.append(Paragraph(inline_markup(line[5:].strip()), styles["H3CN"])); i += 1; continue
        if line.startswith("{{") and line.endswith("}}"):
            token = line.strip()
            if token == "{{FRAME_DIAGRAM}}": story.append(FrameDiagram())
            elif token == "{{FRAME_EXAMPLE}}":
                story.append(Paragraph("状态查询请求按字段拆分示例：", styles["SmallCN"]))
                story.append(code_box(["A5 5A | 01 | 01 | 0B 10 | 40 | 01 | 00 00 | 15 BF", "帧头 | 版本 | 请求 | 序号LE | 命令 | 轴号 | 长度LE | CRCLE"], width))
            i += 1; continue
        if line.startswith("```"):
            i += 1; block = []
            while i < len(lines) and not lines[i].startswith("```"):
                block.append(lines[i]); i += 1
            i += 1
            story.append(code_box(block, width)); story.append(Spacer(1, 4)); continue
        if line.startswith("|"):
            table_lines = []
            while i < len(lines) and lines[i].lstrip().startswith("|"):
                table_lines.append(lines[i]); i += 1
            story.append(make_table(table_lines, width)); story.append(Spacer(1, 5)); continue
        if line.startswith(">"):
            block = []
            while i < len(lines) and lines[i].lstrip().startswith(">"):
                block.append(lines[i]); i += 1
            story.append(callout(block, width)); story.append(Spacer(1, 6)); continue
        if re.match(r"^-\s+", line):
            while i < len(lines) and re.match(r"^\s*-\s+", lines[i]):
                item = re.sub(r"^\s*-\s+", "", lines[i].strip())
                story.append(Paragraph(inline_markup(item), styles["BodyCN"], bulletText="•"))
                i += 1
            continue
        if re.match(r"^\d+\.\s+", line):
            while i < len(lines) and re.match(r"^\s*\d+\.\s+", lines[i]):
                match = re.match(r"^\s*(\d+)\.\s+(.*)$", lines[i])
                story.append(Paragraph(inline_markup(match.group(2)), styles["BodyCN"], bulletText=match.group(1)+"."))
                i += 1
            continue
        para = [line]; i += 1
        while i < len(lines):
            nxt = lines[i].rstrip()
            if (not nxt or nxt == "---" or nxt.startswith(("## ", "### ", "#### ", "```", "|", ">", "{{"))
                    or re.match(r"^\s*(?:-\s+|\d+\.\s+)", nxt)):
                break
            para.append(nxt); i += 1
        story.append(Paragraph(inline_markup(" ".join(para)), styles["BodyCN"]))
    return story


def main():
    source = SOURCE.read_text(encoding="utf-8-sig")
    doc = MotorDoc(str(OUTPUT))
    doc.multiBuild(build_story(source), maxPasses=5)
    print(f"Created {OUTPUT}")
    print(f"Source bytes: {SOURCE.stat().st_size}; PDF bytes: {OUTPUT.stat().st_size}")


if __name__ == "__main__":
    main()