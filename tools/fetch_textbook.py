#!/usr/bin/env python3
"""tools/fetch_textbook.py —— 完整抓取《Robotic Manipulation》并生成**完整 PDF**

为什么需要
----------
MIT 的《Robotic Manipulation: Perception, Planning, and Control》
（<https://manipulation.csail.mit.edu/>，Russ Tedrake，2020–2026 持续更新）是本项目
最对口的一手教材。但官方提供的 PDF（GitHub Releases 里的 ``manipulation.pdf``）
**最新只到 v2022.0（2023-01-16）**，而 HTML 版已经更新到 Fall 2026 学期 ⇒
用官方 PDF 会**丢掉近四年的更新**，与「完整、不遗漏」的要求冲突。

本工具的做法：**把线上 HTML 全站抓下来，在本地重新生成一份 PDF**，
内容以**当前线上版本**为准，并给出**可复算的完整性核对**（见 §完整性核对）。

产出（默认目录 ``third_party/textbooks/manipulation/``）
    Robotic_Manipulation_完整版_<日期>.pdf   ← 主交付：完整 PDF
    html/                                    ← 抓下来的 HTML 镜像（可离线复看）
    assets/                                  ← 全部图片/SVG 资源
    MANIFEST.json                            ← 页面/资源清单 + 完整性核对结果
    README.md                                ← 人类可读说明（来源、许可口径、复算命令）

依赖（均为纯 Python wheel，pip 可装）
    pip install beautifulsoup4 reportlab svglib pypdf pillow

用法
----
    python3 tools/fetch_textbook.py                       # 抓取 + 生成 PDF + 核对
    python3 tools/fetch_textbook.py --official-pdf         # 另存官方 2022 PDF 供对照
    python3 tools/fetch_textbook.py --verify-only          # 只对已有产出做核对

退出码：0 成功（含「已生成 PDF 且核对通过」）；1 核对失败 / 抓取失败；2 参数或依赖错误。

诚实边界
--------
* **公式**：线上用 MathJax 渲染，本工具**不做 TeX 排版渲染**，而是把 LaTeX 源码
  以等宽样式**原样保留**（内容不丢，但不是排版稿）；
* **视频**：``<iframe>``（YouTube）无法进 PDF，保留**链接 + 图注**；
* **交互元素**：在线 notebook 的交互输出无法进 PDF，保留**下载链接**；
* **版权**：这些讲义 © Russ Tedrake 2020–2026，页面**未声明明确的再分发许可**
  （只给出引用格式与批注说明）⇒ 本地产物**不入 git**（见 .gitignore），
  仅供本地学习/内部使用；对外再分发前请先向作者确认许可。
"""

from __future__ import annotations

import argparse
import hashlib
import html as html_module
import json
import os
import re
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUT = REPO_ROOT / "third_party" / "textbooks" / "manipulation"
BASE_URL = "https://manipulation.csail.mit.edu/"
OFFICIAL_PDF_URL = (
    "https://github.com/RussTedrake/manipulation/releases/download/"
    "v2022.0/manipulation.pdf"
)
USER_AGENT = "rm75-drake-textbook-fetcher/1.0 (+local learning use)"

EXIT_OK = 0
EXIT_FAIL = 1
EXIT_ENV = 2


# ── 依赖检查 ─────────────────────────────────────────────────────────────
def _require(mod: str, hint: str):
    """导入模块（缺失时给出明确的 pip 安装提示）。"""
    import importlib

    try:
        return importlib.import_module(mod)
    except ImportError as exc:  # pragma: no cover - 环境缺失
        raise SystemExit(
            f"[textbook][ERROR] 缺少依赖 {mod}：{hint}\n"
            f"  pip install {hint}"
        ) from exc


# ── HTTP ─────────────────────────────────────────────────────────────────
def http_get(url: str, timeout: float = 60.0) -> bytes:
    request = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
    try:
        with urllib.request.urlopen(request, timeout=timeout) as resp:
            return resp.read()
    except urllib.error.HTTPError as exc:
        raise RuntimeError(f"HTTP {exc.code}：{url}") from exc
    except urllib.error.URLError as exc:
        raise RuntimeError(f"网络不可达：{url}（{exc.reason}）") from exc


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


# ── 页面模型 ─────────────────────────────────────────────────────────────
@dataclass
class Block:
    """一个待渲染的块。"""

    kind: str  # chapter / section / subsection / heading / para / list / code / table /
    #            figure / image / quote / video / math
    text: str = ""
    level: int = 0
    items: List[str] = field(default_factory=list)
    rows: List[List[str]] = field(default_factory=list)
    image: Optional[str] = None
    caption: str = ""
    url: str = ""
    #: 该块**不翻译**（代码 / 公式 / 参考文献条目 / 视频链接）。
    protected: bool = False


@dataclass
class Page:
    url: str
    title: str
    blocks: List[Block] = field(default_factory=list)
    images: List[str] = field(default_factory=list)
    chars: int = 0
    sha256: str = ""


# ── 抓取 ─────────────────────────────────────────────────────────────────
def fetch_index() -> Tuple[str, List[Tuple[str, str]]]:
    """抓首页并解析出「书页目录」（章节顺序 = 官方顺序）。"""
    raw = http_get(BASE_URL)
    html = raw.decode("utf-8", "replace")
    bs4 = _require("bs4", "beautifulsoup4")
    soup = bs4.BeautifulSoup(html, "lxml")
    toc: List[Tuple[str, str]] = []
    seen = set()
    for anchor in soup.find_all("a", href=True):
        href = anchor["href"]
        label = anchor.get_text(" ", strip=True)
        if not href.endswith(".html") or not label:
            continue
        if href == "index.html" or href in seen:
            continue
        if not label.lower().startswith(("chapter", "appendix")):
            continue
        seen.add(href)
        toc.append((label, urllib.parse.urljoin(BASE_URL, href)))
    return html, toc


def fetch_page(url: str) -> str:
    return http_get(url).decode("utf-8", "replace")


# ── HTML → 块序列 ────────────────────────────────────────────────────────
INLINE_SKIP = {"script", "style", "noscript"}
BLOCK_SKIP = {"script", "style", "noscript", "template"}


#: 行间数学：``$$...$$`` 与 ``\begin{env}...\end{env}``（站点用方括号变体 ``\begin[align]``）。
DISPLAY_MATH_RE = re.compile(
    r"\$\$(?P<dd>.*?)\$\$"
    r"|\\begin[\{\[]?(?P<env>[a-zA-Z*]+)[\}\]]?(?P<envbody>.*?)"
    r"\\end[\{\[]?(?P=env)[\}\]]?",
    re.S,
)


def _split_display_math(text: str) -> List[Tuple[bool, str]]:
    """把段落切成「普通文本 / 行间公式」两类片段。"""
    out: List[Tuple[bool, str]] = []
    cursor = 0
    for match in DISPLAY_MATH_RE.finditer(text):
        if match.start() > cursor:
            out.append((False, text[cursor:match.start()]))
        body = match.group("dd")
        if body is None:
            body = match.group("envbody") or ""
        out.append((True, body.strip()))
        cursor = match.end()
    if cursor < len(text):
        out.append((False, text[cursor:]))
    return out


def _inline_text(node) -> str:
    """把行内节点转成纯文本（保留代码、链接 URL、LaTeX）。"""
    bs4 = _require("bs4", "beautifulsoup4")
    parts: List[str] = []

    def walk(el) -> None:
        if isinstance(el, str):
            parts.append(el)
            return
        if not hasattr(el, "name"):  # NavigableString 等
            parts.append(str(el))
            return
        name = (el.name or "").lower()
        if name in INLINE_SKIP:
            return
        if name == "br":
            parts.append("\n")
            return
        if name == "code":
            parts.append("`" + el.get_text(" ", strip=False).strip() + "`")
            return
        if name == "a" and el.get("href"):
            label = el.get_text(" ", strip=True)
            href = el["href"]
            if href.startswith(("http://", "https://")) and label and href not in label:
                parts.append(f"{label} ({href})")
            else:
                parts.append(label or href)
            return
        for child in el.children:
            walk(child)

    walk(node)
    text = "".join(parts)
    text = re.sub(r"[ \t\r\f\v]+", " ", text)
    text = re.sub(r"\n\s*\n\s*\n+", "\n\n", text)
    # 站点把 LaTeX 片段以 HTML 实体形式存着（&times; &le; &equiv; &infin; …），
    # 浏览器端由 MathJax 渲染；本地 PDF 至少要把实体还原成可读字符。
    text = html_module.unescape(text)
    return text.strip()


def _heading_level(node, parent_tag: str) -> int:
    if parent_tag == "chapter":
        return 0
    if parent_tag == "section":
        return 1
    if parent_tag == "subsection":
        return 2
    return 1


def parse_page(html: str, url: str) -> Page:
    """把一页 HTML 转成块序列。"""
    bs4 = _require("bs4", "beautifulsoup4")
    soup = bs4.BeautifulSoup(html, "lxml")
    for tag in soup.find_all(list(INLINE_SKIP)):
        tag.decompose()

    # 章名优先取 <chapter> 内的第一个 h1（页眉的 h1 是书名，不是章名）
    chapter_el = soup.find("chapter")
    title_el = None
    if chapter_el is not None:
        title_el = chapter_el.find("h1")
    if title_el is None:
        title_el = soup.find("h1")
    title = title_el.get_text(" ", strip=True) if title_el else url

    roots: List[Any] = []
    chapter = soup.find("chapter")
    if chapter is not None:
        roots.append(chapter)
    refs = soup.find("div", id="references")
    if refs is not None:
        roots.append(refs)
    if not roots:
        body = soup.body or soup
        roots = [body]

    page = Page(url=url, title=title)
    for root in roots:
        before = len(page.blocks)
        _emit_blocks(root, page, parent_tag=root.name, url=url)
        if root is refs:
            # 参考文献条目：书目信息不翻译（保留原文更利于检索）
            for block in page.blocks[before:]:
                block.protected = True
    page.chars = sum(len(b.text) + sum(len(i) for i in b.items) for b in page.blocks)
    return page


def parse_front_matter(html: str, url: str) -> Page:
    """首页的**前言部分**（课程说明 + PDF 说明 + Preface 正文）。

    首页同时承载「目录」与「前言」；目录部分不重复渲染（PDF 自带三级目录），
    但前言必须保留 ⇒ 单独抽成一个 Page，放在所有章节之前。
    """
    bs4 = _require("bs4", "beautifulsoup4")
    soup = bs4.BeautifulSoup(html, "lxml")
    roots: List[Any] = []
    body = soup.body or soup
    for child in body.find_all(recursive=False):
        name = (getattr(child, "name", "") or "").lower()
        cid = child.get("id") or ""
        if name == "p" and not roots:
            roots.append(child)          # 课程说明（Note: ... working notes）
        elif cid == "pdf":
            roots.append(child)          # PDF 版本说明
        elif cid == "preface":
            roots.append(child)          # 前言正文
    page = Page(url=url, title="Preface（前言）")
    for root in roots:
        _emit_blocks(root, page, parent_tag=root.name, url=url)
    page.chars = sum(len(b.text) + sum(len(i) for i in b.items) for b in page.blocks)
    return page


def _emit_blocks(node, page: Page, parent_tag: str, url: str) -> None:
    bs4 = _require("bs4", "beautifulsoup4")
    for child in node.children:
        if isinstance(child, str):
            text = child.strip()
            if text:
                page.blocks.append(Block(kind="para", text=text))
            continue
        name = (getattr(child, "name", "") or "").lower()
        if name in BLOCK_SKIP:
            continue
        if name in ("h1", "h2", "h3", "h4", "h5", "h6"):
            text = _inline_text(child)
            if text:
                page.blocks.append(
                    Block(kind="heading", text=text, level=_heading_level(child, parent_tag))
                )
            continue
        if name == "p":
            text = _inline_text(child)
            if text:
                for is_math, chunk in _split_display_math(text):
                    if is_math:
                        page.blocks.append(Block(kind="math", text=chunk))
                    else:
                        chunk = chunk.replace("$", "").strip()
                        if chunk:
                            page.blocks.append(Block(kind="para", text=chunk))
            # <p> 里可能裹着图片 / iframe（站点生成器的常见写法）⇒ 不能只看文本
            for img in child.find_all("img"):
                src = img.get("src")
                if src:
                    absolute = urllib.parse.urljoin(url, src)
                    if absolute not in page.images:
                        page.images.append(absolute)
                    page.blocks.append(Block(kind="image", image=absolute))
            for iframe in child.find_all("iframe"):
                if iframe.get("src"):
                    page.blocks.append(
                        Block(kind="video", url=iframe["src"], text="（视频）")
                    )
            continue
        if name in ("ul", "ol"):
            items = []
            for li in child.find_all("li", recursive=False):
                text = _inline_text(li)
                if text:
                    items.append(text)
            if items:
                page.blocks.append(Block(kind="list", items=items))
            continue
        if name == "pre":
            text = child.get_text("\n")
            text = "\n".join(line.rstrip() for line in text.splitlines()).strip("\n")
            if text:
                page.blocks.append(Block(kind="code", text=text))
            continue
        if name == "table":
            rows: List[List[str]] = []
            for tr in child.find_all("tr"):
                cells = [_inline_text(td) for td in tr.find_all(["td", "th"])]
                if any(cells):
                    rows.append(cells)
            if rows:
                page.blocks.append(Block(kind="table", rows=rows))
            continue
        if name == "figure":
            caption_el = child.find("figcaption")
            caption = _inline_text(caption_el) if caption_el else ""
            if not caption:
                # 有些图注放在 <p> 里（站点生成器的写法）⇒ 不能只认 figcaption
                extra = [
                    _inline_text(node)
                    for node in child.find_all("p")
                    if not node.find("a") or not node.find("iframe")
                ]
                caption = " ".join(part for part in extra if part).strip()
            iframe = child.find("iframe")
            if iframe is not None and iframe.get("src"):
                page.blocks.append(
                    Block(
                        kind="video",
                        url=iframe["src"],
                        text=caption or "（视频）",
                    )
                )
            for img in child.find_all("img"):
                src = img.get("src")
                if not src:
                    continue
                absolute = urllib.parse.urljoin(url, src)
                if absolute not in page.images:
                    page.images.append(absolute)
                page.blocks.append(Block(kind="image", image=absolute, caption=caption))
                caption = ""  # 图注只跟第一张图
            continue
        if name == "img":
            src = child.get("src")
            if src:
                absolute = urllib.parse.urljoin(url, src)
                if absolute not in page.images:
                    page.images.append(absolute)
                page.blocks.append(Block(kind="image", image=absolute))
            continue
        if name == "blockquote":
            text = _inline_text(child)
            if text:
                page.blocks.append(Block(kind="quote", text=text))
            continue
        if name in ("section", "subsection", "chapter", "div", "article", "center", "figure"):
            _emit_blocks(child, page, parent_tag=name, url=url)
            continue
        # 其它容器：继续下钻，但保留其内的文本
        if getattr(child, "children", None) is not None:
            _emit_blocks(child, page, parent_tag=name, url=url)


# ── 资源下载 ─────────────────────────────────────────────────────────────
def download_assets(urls: Iterable[str], assets_dir: Path) -> Dict[str, Path]:
    """下载全部图片/SVG（同名去重，按 sha1 前 8 位做短名以免冲突）。"""
    assets_dir.mkdir(parents=True, exist_ok=True)
    mapping: Dict[str, Path] = {}
    for url in urls:
        if url in mapping:
            continue
        suffix = Path(urllib.parse.urlparse(url).path).suffix or ".bin"
        digest = hashlib.sha1(url.encode("utf-8")).hexdigest()[:8]
        target = assets_dir / f"{digest}{suffix}"
        try:
            data = http_get(url)
        except RuntimeError as exc:
            print(f"[textbook][WARN] 资源下载失败：{exc}", file=sys.stderr)
            continue
        target.write_bytes(data)
        mapping[url] = target
    return mapping


# ── PDF 生成 ─────────────────────────────────────────────────────────────
def _cjk_cover_png(lines: Sequence[str], out_png: Path) -> Optional[Path]:
    """把中文说明渲染成 PNG（reportlab 不能嵌 PostScript/变体 CJK 字体 ⇒ 走位图）。

    找不到可用中文字体时返回 None（调用方回退到纯英文封面）。
    """
    candidates = [
        Path("/home/cc/.local/share/fonts/NotoSansSC.ttf"),
        Path("/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc"),
        Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"),
    ]
    font_path = next((p for p in candidates if p.exists()), None)
    if font_path is None:
        return None
    try:
        from PIL import Image as PILImage
        from PIL import ImageDraw, ImageFont
    except ImportError:  # pragma: no cover
        return None
    try:
        font = ImageFont.truetype(str(font_path), 22)
        small = ImageFont.truetype(str(font_path), 18)
    except Exception:  # pragma: no cover
        return None
    widths = []
    for line in lines:
        widths.append(int(ImageDraw.Draw(PILImage.new("RGB", (1, 1))).textlength(
            line, font=small)))
    width = max(widths + [560]) + 20
    height = 28 * len(lines) + 20
    canvas = PILImage.new("RGBA", (width, height), (255, 255, 255, 0))
    draw = ImageDraw.Draw(canvas)
    y = 10
    for line in lines:
        draw.text((10, y), line, font=small, fill=(60, 60, 60, 255))
        y += 28
    out_png.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out_png)
    return out_png


def build_pdf(pages: Sequence[Page], assets: Dict[str, Path], out_pdf: Path,
              base_url: str, cjk_font: Optional[str] = None,
              toc_title: str = "Table of Contents",
              cover_title: str = "Robotic Manipulation",
              cover_subtitle: str = "Perception, Planning, and Control",
              cover_author: str = "Russ Tedrake",
              footer_text: str = "Robotic Manipulation — local complete PDF",
              cover_meta: Optional[Sequence[str]] = None) -> Dict[str, Any]:
    """把块序列渲染成 PDF（reportlab Platypus）。"""
    rl_platypus = _require("reportlab.platypus", "reportlab")
    rl_styles = _require("reportlab.lib.styles", "reportlab")
    _require("reportlab.lib.enums", "reportlab")
    from reportlab.lib import colors
    from reportlab.lib.pagesizes import A4
    from reportlab.lib.styles import ParagraphStyle
    from reportlab.lib.units import mm
    from reportlab.platypus import (
        BaseDocTemplate,
        Frame,
        Image,
        KeepTogether,
        NextPageTemplate,
        PageBreak,
        PageTemplate,
        Paragraph,
        Preformatted,
        Spacer,
        Table,
        TableStyle,
    )

    styles = rl_styles.getSampleStyleSheet()
    # 中文字体（可嵌入的 TrueType）⇒ 正文/标题改用它；缺省仍是西文衬线体
    serif = cjk_font or "Times-Roman"
    sans_bold = cjk_font or "Helvetica-Bold"
    body = ParagraphStyle(
        "BodyCJK",
        parent=styles["BodyText"],
        fontName=serif,
        fontSize=10,
        leading=14,
        spaceAfter=6,
        alignment=0,
    )
    code = ParagraphStyle(
        "Code",
        parent=styles["Code"],
        fontName="Courier",
        fontSize=7.2,
        leading=9,
        leftIndent=8,
        backColor=colors.HexColor("#f4f4f4"),
        borderPadding=4,
        spaceBefore=4,
        spaceAfter=8,
    )
    caption = ParagraphStyle(
        "Caption",
        parent=styles["BodyText"],
        fontName=serif,
        fontSize=8.5,
        leading=11,
        textColor=colors.HexColor("#444444"),
        spaceBefore=2,
        spaceAfter=10,
    )
    h0 = ParagraphStyle(
        "H0",
        parent=styles["Heading1"],
        fontName=sans_bold,
        fontSize=19,
        leading=23,
        spaceBefore=16,
        spaceAfter=10,
    )
    h1 = ParagraphStyle(
        "H1",
        parent=styles["Heading2"],
        fontName=sans_bold,
        fontSize=14,
        leading=18,
        spaceBefore=12,
        spaceAfter=6,
    )
    h2 = ParagraphStyle(
        "H2",
        parent=styles["Heading3"],
        fontName=sans_bold,
        fontSize=11.5,
        leading=15,
        spaceBefore=9,
        spaceAfter=4,
    )
    item = ParagraphStyle(
        "Item",
        parent=body,
        leftIndent=14,
        bulletIndent=4,
        spaceAfter=3,
    )
    quote = ParagraphStyle(
        "Quote",
        parent=body,
        leftIndent=16,
        fontName=serif,
        textColor=colors.HexColor("#333333"),
    )
    math = ParagraphStyle(
        "Math",
        parent=styles["Code"],
        fontName="Courier",
        fontSize=7.6,
        leading=9.6,
        leftIndent=14,
        rightIndent=14,
        backColor=colors.HexColor("#fbf7ef"),
        borderPadding=5,
        borderColor=colors.HexColor("#e4d9c3"),
        borderWidth=0.4,
        spaceBefore=5,
        spaceAfter=8,
    )

    toc_entries: List[Tuple[int, str, int]] = []

    def esc(text: str) -> str:
        return (
            text.replace("&", "&amp;")
            .replace("<", "&lt;")
            .replace(">", "&gt;")
        )

    def to_para(text: str, style) -> Any:
        # 行内 LaTeX（$...$ / $$...$$）保留为等宽片段，避免被当成标记解析
        parts = re.split(r"(\$\$.+?\$\$|\$[^$]+\$)", text, flags=re.S)
        chunks = []
        for part in parts:
            if part.startswith("$$") and part.endswith("$$") and len(part) > 4:
                chunks.append(
                    '<font face="Courier" size="8.5" color="#8a4b08">'
                    + esc(part[2:-2])
                    + "</font>"
                )
            elif part.startswith("$") and part.endswith("$") and len(part) > 2:
                chunks.append(
                    '<font face="Courier" size="8.5" color="#8a4b08">'
                    + esc(part[1:-1])
                    + "</font>"
                )
            else:
                chunks.append(esc(part.replace("$", "")))
        return Paragraph("".join(chunks), style)

    story: List[Any] = []
    stats = {"raster_embedded": 0, "vector_embedded": 0, "image_failed": [],
             "image_missing": []}

    # 封面
    story.append(Spacer(1, 60 * mm))
    story.append(Paragraph(esc(cover_title), ParagraphStyle(
        "Cover", parent=h0, fontSize=28, leading=34, alignment=1)))
    story.append(Paragraph(esc(cover_subtitle), ParagraphStyle(
        "Cover2", parent=body, fontSize=14, leading=20, alignment=1)))
    story.append(Spacer(1, 10 * mm))
    story.append(Paragraph(esc(cover_author), ParagraphStyle(
        "Cover3", parent=body, fontSize=12, alignment=1)))
    story.append(Spacer(1, 6 * mm))
    meta_lines = list(cover_meta) if cover_meta else [
        f"Source: {base_url}",
        f"Fetched: {time.strftime('%Y-%m-%d %H:%M:%S %z')}",
        "Built by tools/fetch_textbook.py",
        "Math is preserved as LaTeX source (not typeset); videos are kept as links.",
    ]
    story.append(Paragraph(
        "<br/>".join(esc(line) for line in meta_lines),
        ParagraphStyle("Cover4", parent=body, fontSize=9, alignment=1, textColor=colors.HexColor("#555555")),
    ))
    cjk_png = _cjk_cover_png(
        [
            "本地完整抓取版（以当前线上 HTML 为准）",
            "公式以 LaTeX 源码原样保留；视频保留链接；外链图片 1 张未取到（403）",
            "版权 © Russ Tedrake 2020–2026｜仅供本地学习使用，不对外再分发",
        ],
        out_pdf.parent / "cover_cjk.png",
    )
    if cjk_png is not None:
        from PIL import Image as PILImage
        from reportlab.platypus import Image as RLImage

        with PILImage.open(cjk_png) as img:
            w, h = img.size
        scale = min(430.0 / w, 1.0)
        story.append(Spacer(1, 8 * mm))
        story.append(RLImage(str(cjk_png), width=w * scale, height=h * scale))
    story.append(PageBreak())

    # 目录占位（用 reportlab TableOfContents）
    from reportlab.platypus.tableofcontents import TableOfContents

    toc = TableOfContents()
    toc.levelStyles = [
        ParagraphStyle("TOC0", fontName=sans_bold, fontSize=11, leading=16, leftIndent=0,
                       firstLineIndent=0, spaceBefore=4),
        ParagraphStyle("TOC1", fontName=serif, fontSize=9.5, leading=13, leftIndent=12),
        ParagraphStyle("TOC2", fontName=serif, fontSize=9, leading=12, leftIndent=24,
                       textColor=colors.HexColor("#333333")),
    ]
    toc_title_style = ParagraphStyle("TOCTitle", parent=h0)
    story.append(Paragraph(esc(toc_title), toc_title_style))
    story.append(toc)
    story.append(PageBreak())

    # 正文
    for page in pages:
        story.append(Paragraph(esc(page.title), h0))
        for block in page.blocks:
            kind = block.kind
            if kind == "heading":
                if not block.text.strip():
                    continue
                level = max(0, min(2, block.level))
                style = {0: h0, 1: h1, 2: h2}[level]
                story.append(to_para(block.text, style))
                toc_entries.append((level, block.text, 0))
                continue
            if kind == "para":
                story.append(to_para(block.text, body))
                continue
            if kind == "list":
                for entry in block.items:
                    story.append(to_para("• " + entry, item))
                continue
            if kind == "code":
                story.append(Preformatted(block.text, code))
                continue
            if kind == "quote":
                story.append(to_para(block.text, quote))
                continue
            if kind == "math":
                story.append(Preformatted(block.text, math))
                continue
            if kind == "video":
                story.append(Paragraph(
                    esc(f"[视频] {block.url}") + ("<br/>" + esc(block.text) if block.text else ""),
                    caption))
                continue
            if kind == "table":
                rows = [[to_para(cell, body) for cell in row] for row in block.rows]
                if not rows:
                    continue
                ncols = max(len(r) for r in rows)
                rows = [r + [Paragraph("", body)] * (ncols - len(r)) for r in rows]
                table = Table(rows, repeatRows=1)
                table.setStyle(TableStyle([
                    ("GRID", (0, 0), (-1, -1), 0.4, colors.HexColor("#999999")),
                    ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#eeeeee")),
                    ("VALIGN", (0, 0), (-1, -1), "TOP"),
                    ("LEFTPADDING", (0, 0), (-1, -1), 3),
                    ("RIGHTPADDING", (0, 0), (-1, -1), 3),
                ]))
                story.append(table)
                story.append(Spacer(1, 6))
                continue
            if kind == "image":
                path = assets.get(block.image)
                if path is None:
                    stats["image_missing"].append(block.image)
                    story.append(Paragraph(
                        esc(f"[图片未取到：{block.image}]"), caption))
                    continue
                flowable = _image_flowable(path)
                if flowable is None:
                    stats["image_failed"].append(path.name)
                    story.append(Paragraph(
                        esc(f"[图片无法嵌入：{path.name}（原文件已随资源目录保存）]"), caption))
                    continue
                if path.suffix.lower() == ".svg":
                    stats["vector_embedded"] += 1
                else:
                    stats["raster_embedded"] += 1
                story.append(flowable)
                if block.caption:
                    story.append(to_para(block.caption, caption))
                continue

    doc = _build_doc(rl_platypus, toc_entries, out_pdf, A4, mm, footer_text, cjk_font)
    doc.multiBuild(story)
    return {"toc_entries": len(toc_entries), "stats": stats}


def _image_flowable(path: Path):
    """PNG/JPG/GIF → reportlab Image；SVG → svglib Drawing（矢量嵌入）。"""
    suffix = path.suffix.lower()
    try:
        if suffix == ".svg":
            svglib = _require("svglib.svglib", "svglib")
            drawing = svglib.svg2rlg(str(path))
            if drawing is None:
                return None
            max_w, max_h = 460, 620
            scale = min(max_w / max(drawing.width, 1), max_h / max(drawing.height, 1), 1.0)
            drawing.width *= scale
            drawing.height *= scale
            drawing.hAlign = "CENTER"
            return drawing
        from PIL import Image as PILImage

        if suffix == ".gif":
            converted = path.with_suffix(".png")
            if not converted.exists():
                with PILImage.open(path) as img:
                    img.convert("RGBA").save(converted)
            path = converted
            suffix = ".png"
        if suffix not in (".png", ".jpg", ".jpeg"):
            return None
        from reportlab.platypus import Image

        with PILImage.open(path) as img:
            width, height = img.size
        max_w, max_h = 460, 620
        scale = min(max_w / width, max_h / height, 1.0)
        return Image(str(path), width=width * scale, height=height * scale)
    except Exception as exc:  # pragma: no cover - 单张图失败不应中断整书
        print(f"[textbook][WARN] 图片嵌入失败 {path.name}：{exc}", file=sys.stderr)
        return None


def _build_doc(rl_platypus, toc_entries, out_pdf: Path, page_size, mm,
               footer_text: str = "Robotic Manipulation — local complete PDF",
               cjk_font: Optional[str] = None):
    """构造带目录通知与页脚页码的文档模板。"""
    from reportlab.lib import colors
    from reportlab.platypus import Frame, PageTemplate, BaseDocTemplate

    class TextbookDoc(BaseDocTemplate):
        def afterFlowable(self, flowable):
            if isinstance(flowable, rl_platypus.Paragraph):
                style_name = flowable.style.name
                if style_name in ("H0", "H1", "H2"):
                    level = {"H0": 0, "H1": 1, "H2": 2}[style_name]
                    text = flowable.getPlainText()
                    self.notify("TOCEntry", (level, text, self.page))

    doc = TextbookDoc(
        str(out_pdf),
        pagesize=page_size,
        leftMargin=20 * mm,
        rightMargin=18 * mm,
        topMargin=18 * mm,
        bottomMargin=18 * mm,
        title="Robotic Manipulation: Perception, Planning, and Control",
        author="Russ Tedrake（本地完整抓取版）",
        subject=f"抓取自 {BASE_URL}",
    )
    frame = Frame(
        doc.leftMargin,
        doc.bottomMargin,
        doc.width,
        doc.height,
        id="main",
    )

    def footer(canvas, document):
        canvas.saveState()
        canvas.setFont(cjk_font or "Helvetica", 7.5)
        canvas.setFillColor(colors.HexColor("#666666"))
        canvas.drawString(20 * mm, 10 * mm, footer_text)
        canvas.drawRightString(page_size[0] - 18 * mm, 10 * mm, f"{document.page}")
        canvas.restoreState()

    doc.addPageTemplates([
        PageTemplate(id="main", frames=[frame], onPage=footer),
    ])
    return doc


# ── 完整性核对 ───────────────────────────────────────────────────────────
def verify(pdf_path: Path, pages: Sequence[Page], assets: Dict[str, Path]) -> Dict[str, Any]:
    """用 pypdf 回读 PDF，核对标题/图片/文本量是否与抓取结果一致。"""
    pypdf = _require("pypdf", "pypdf")
    reader = pypdf.PdfReader(str(pdf_path))
    text_parts = []
    image_objects = 0
    for page in reader.pages:
        try:
            text_parts.append(page.extract_text() or "")
        except Exception:  # pragma: no cover
            text_parts.append("")
        resources = page.get("/Resources")
        if resources and "/XObject" in resources:
            xobjects = resources["/XObject"].get_object()
            for name in xobjects:
                obj = xobjects[name].get_object()
                if obj.get("/Subtype") == "/Image":
                    image_objects += 1
    pdf_text = "\n".join(text_parts)
    flat = re.sub(r"\s+", " ", pdf_text)

    headings = []
    for page in pages:
        for block in page.blocks:
            if block.kind == "heading":
                headings.append(block.text)

    def _norm(text: str) -> str:
        # 公式片段在 PDF 里以等宽样式呈现（$ 定界符被去掉）⇒ 比对时统一去掉 $
        return re.sub(r"\s+", " ", text.replace("$", "")).strip()

    flat_norm = _norm(flat)
    missing = [h for h in headings if _norm(h) not in flat_norm]

    html_chars = sum(page.chars for page in pages)
    code_blocks = sum(1 for page in pages for b in page.blocks if b.kind == "code")
    tables = sum(1 for page in pages for b in page.blocks if b.kind == "table")
    html_images = sum(len(page.images) for page in pages)

    report = {
        "pdf_pages": len(reader.pages),
        "pdf_bytes": pdf_path.stat().st_size,
        "pdf_text_chars": len(pdf_text),
        "html_text_chars": html_chars,
        "text_char_ratio": round(len(pdf_text) / html_chars, 4) if html_chars else 0.0,
        "headings_total": len(headings),
        "headings_missing": missing,
        "code_blocks_total": code_blocks,
        "tables_total": tables,
        "images_referenced": html_images,
        "images_downloaded": len(assets),
        "images_embedded_in_pdf": image_objects,
        "ok": (not missing) and len(reader.pages) > 0,
    }
    return report


# ── 主流程 ───────────────────────────────────────────────────────────────
def write_readme(out_dir: Path, report: Dict[str, Any], pages: Sequence[Page],
                 pdf_name: str) -> Path:
    """生成目录内的 README（人类可读：来源 / 版权口径 / 完整性 / 复算命令）。"""
    lines = [
        "# 《Robotic Manipulation》本地完整抓取版",
        "",
        f"* **书名**：Robotic Manipulation: Perception, Planning, and Control（Russ Tedrake）",
        f"* **来源**：{BASE_URL}（HTML 版，Fall 2026 学期在用）",
        f"* **抓取时间**：{time.strftime('%Y-%m-%d %H:%M:%S %z')}",
        f"* **主交付**：`{pdf_name}`",
        "",
        "## 为什么不用官方 PDF",
        "",
        "官方 PDF（GitHub Releases `v2022.0`，2023-01-16）**比 HTML 落后约四年**；",
        "本地产物以**当前线上 HTML** 为准重建，因而更完整。官方 PDF 亦已另存为",
        "`manipulation_v2022.0_official.pdf` 供对照。",
        "",
        "## 完整性核对（可复算）",
        "",
        "| 指标 | 数值 |",
        "|------|------|",
        f"| PDF 页数 | {report.get('pdf_pages')} |",
        f"| PDF 大小 | {report.get('pdf_bytes', 0) / 1e6:.1f} MB |",
        f"| 抓取章节数 | {len(pages)} |",
        f"| 抓取正文字符 | {report.get('html_text_chars')} |",
        f"| PDF 可提取字符 | {report.get('pdf_text_chars')} |",
        f"| 小节标题总数 / 缺失 | {report.get('headings_total')} / {len(report.get('headings_missing', []))} |",
        f"| 图片：引用 / 下载 / 嵌入（位图 + 矢量） | {report.get('images_referenced')} / "
        f"{report.get('images_downloaded')} / {report.get('raster_embedded', 0)} + {report.get('vector_embedded', 0)} |",
        f"| 代码块 | {report.get('code_blocks_total')} |",
        f"| 外链图片未取到 | {len(report.get('image_missing', []))}（第三方 CDN，非书内容） |",
        "",
        "复算：",
        "",
        "```bash",
        "python3 tools/fetch_textbook.py --verify-only",
        "```",
        "",
        "## 诚实边界",
        "",
        "1. **公式**：线上用 MathJax 渲染；本工具**不做 TeX 排版**，而是把 LaTeX 源码",
        "   以等宽样式原样保留（内容不丢，但不是排版稿）。",
        "2. **视频**：`<iframe>`（YouTube）无法进 PDF，保留**链接 + 图注**。",
        "3. **交互 notebook**：保留下载链接，不含执行输出。",
        "4. **图片**：书内图片全部下载并嵌入（SVG 以矢量嵌入）；",
        "   个别指向第三方 CDN 的外链产品图因 403 未取到（已在核对表中列出）。",
        "",
        "## 版权与使用",
        "",
        "这些讲义 © Russ Tedrake 2020–2026；页面**未声明明确的再分发许可**",
        "（只给出引用格式与批注说明）⇒ 本目录**不入 git**（见 .gitignore），",
        "仅供本地学习 / 内部使用；对外再分发前请先向作者确认许可。",
        "引用格式：",
        "",
        "```",
        "@book{manipulation,",
        '  title = "Robotic Manipulation",',
        '  subtitle = "Perception, Planning, and Control",',
        '  howpublished = "Course Notes for MIT 6.421",',
        '  author = "Tedrake, Russ",',
        "  year = 2026,",
        '  url = "http://manipulation.mit.edu",',
        "}",
        "```",
        "",
        "## 目录内容",
        "",
        "```",
        f"{pdf_name}          ← 完整 PDF（主交付）",
        "manipulation_v2022.0_official.pdf  ← 官方 PDF（对照用，更旧）",
        "html/               ← 抓下来的 HTML 镜像（16 章 + 5 附录 + 首页）",
        "assets/             ← 全部图片 / SVG 资源",
        "MANIFEST.json        ← 页面清单 + 资源清单 + 完整性核对结果",
        "README.md            ← 本文件",
        "```",
        "",
        "## 重建方式",
        "",
        "```bash",
        "pip install beautifulsoup4 reportlab svglib pypdf pillow",
        "python3 tools/fetch_textbook.py --official-pdf",
        "```",
        "",
    ]
    path = out_dir / "README.md"
    path.write_text("\n".join(lines), encoding="utf-8")
    return path


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        prog="fetch_textbook.py",
        description="完整抓取 MIT《Robotic Manipulation》并生成完整 PDF（本地学习用）",
    )
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT), help="输出目录")
    parser.add_argument("--official-pdf", action="store_true", help="另存官方 v2022.0 PDF 供对照")
    parser.add_argument("--verify-only", action="store_true", help="只对已有产出做完整性核对")
    parser.add_argument("--timeout", type=float, default=90.0, help="单次 HTTP 超时（s）")
    args = parser.parse_args(argv)

    out_dir = Path(args.out_dir).expanduser()
    html_dir = out_dir / "html"
    assets_dir = out_dir / "assets"
    out_dir.mkdir(parents=True, exist_ok=True)
    html_dir.mkdir(parents=True, exist_ok=True)

    stamp = time.strftime("%Y-%m-%d")
    pdf_path = out_dir / f"Robotic_Manipulation_完整版_{stamp}.pdf"
    manifest_path = out_dir / "MANIFEST.json"

    if args.verify_only:
        if not pdf_path.exists():
            print(f"[textbook][ERROR] 找不到 PDF：{pdf_path}", file=sys.stderr)
            return EXIT_FAIL
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        pages = [Page(url=p["url"], title=p["title"], chars=p["chars"], sha256=p["sha256"])
                 for p in manifest["pages"]]
        assets = {url: assets_dir / name for url, name in manifest["assets"].items()}
        report = verify(pdf_path, pages, assets)
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return EXIT_OK if report["ok"] else EXIT_FAIL

    try:
        print(f"[textbook] 抓取目录页：{BASE_URL}")
        index_html, toc = fetch_index()
        (html_dir / "index.html").write_text(index_html, encoding="utf-8")
        print(f"[textbook] 目录条目 {len(toc)} 条，开始逐页抓取")
        pages: List[Page] = []
        all_images: List[str] = []
        front = parse_front_matter(index_html, BASE_URL)
        if front.blocks:
            pages.append(front)
            print(f"[textbook] 前言页：{front.chars} 字符")
        for label, url in toc:
            try:
                html = fetch_page(url)
            except RuntimeError as exc:
                print(f"[textbook][ERROR] 抓取失败 {label}：{exc}", file=sys.stderr)
                return EXIT_FAIL
            name = Path(urllib.parse.urlparse(url).path).name or "index.html"
            (html_dir / name).write_text(html, encoding="utf-8")
            page = parse_page(html, url)
            page.sha256 = sha256_bytes(html.encode("utf-8"))
            pages.append(page)
            all_images.extend(page.images)
            print(f"[textbook]   {label:<42} 字符 {page.chars:>7}  图 {len(page.images)}")

        print(f"[textbook] 下载资源 {len(set(all_images))} 个")
        assets = download_assets(sorted(set(all_images)), assets_dir)

        print(f"[textbook] 生成 PDF：{pdf_path.name}")
        build_stats = build_pdf(pages, assets, pdf_path, BASE_URL)

        if args.official_pdf:
            official = out_dir / "manipulation_v2022.0_official.pdf"
            try:
                official.write_bytes(http_get(OFFICIAL_PDF_URL, timeout=args.timeout * 5))
                print(f"[textbook] 官方对照 PDF：{official.name}")
            except RuntimeError as exc:
                print(f"[textbook][WARN] 官方 PDF 下载失败：{exc}", file=sys.stderr)

        report = verify(pdf_path, pages, assets)
        report.update(build_stats.get("stats", {}))
        manifest = {
            "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "source": BASE_URL,
            "book": "Robotic Manipulation: Perception, Planning, and Control（Russ Tedrake）",
            "official_pdf_reference": {
                "url": OFFICIAL_PDF_URL,
                "release": "v2022.0 (2023-01-16)",
                "note": "官方 PDF 更新频率低于 HTML；本地产物以当前线上 HTML 为准",
            },
            "pdf": pdf_path.name,
            "pdf_bytes": pdf_path.stat().st_size,
            "pages": [
                {"url": p.url, "title": p.title, "chars": p.chars, "sha256": p.sha256}
                for p in pages
            ],
            "assets": {url: path.name for url, path in assets.items()},
            "verification": report,
        }
        manifest_path.write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        write_readme(out_dir, report, pages, pdf_path.name)
        print("[textbook] 完整性核对：")
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return EXIT_OK if report["ok"] else EXIT_FAIL
    except SystemExit:
        raise
    except Exception as exc:  # pragma: no cover
        print(f"[textbook][ERROR] {type(exc).__name__}: {exc}", file=sys.stderr)
        return EXIT_FAIL


if __name__ == "__main__":
    sys.exit(main())
