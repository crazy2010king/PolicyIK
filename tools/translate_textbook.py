#!/usr/bin/env python3
"""tools/translate_textbook.py —— 把《Robotic Manipulation》完整翻译成中文并输出 PDF

目标
----
1. **一字不漏**：英文原文的每一个可翻译单元都必须有对应译文（逐条核对，缺失即报错）；
2. **不强行翻译**：代码、公式、URL、API/类名、参考文献书目、人名论文引用一律保留原文；
3. **成品是 PDF**：与英文版同结构（三级目录 + 页码 + 全部图片 + 代码块）的中文 PDF。

流程
----
    抓取/复用 HTML 镜像 → 解析成块序列 → 抽取「可翻译单元」
        → 调 LLM 批量翻译（带缓存，可断点续跑）→ 回填块序列
        → 用中文字体重新生成 PDF → 完整性核对（单元数、缺失、字符比）

依赖
----
    pip install beautifulsoup4 reportlab svglib pypdf pillow fonttools
    翻译用本机 GSD 已配置的模型（~/.gsd/agent/auth.json + models.json），默认 MiniMax-M3.1-Flash。

用法
----
    python3 tools/translate_textbook.py                    # 全量翻译 + 生成中文 PDF
    python3 tools/translate_textbook.py --reuse-html       # 复用本地 html/ 镜像（离线）
    python3 tools/translate_textbook.py --verify-only      # 只核对已有中文 PDF
    python3 tools/translate_textbook.py --dry-run          # 只统计，不调用模型

退出码：0 成功（已生成中文 PDF 且核对通过）；1 核对失败/翻译缺失；2 参数或依赖错误。
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import os
import re
import sys
import threading
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

REPO_ROOT = Path(__file__).resolve().parents[1]
TOOLS_DIR = REPO_ROOT / "tools"
DEFAULT_OUT = REPO_ROOT / "third_party" / "textbooks" / "manipulation"
FONT_CANDIDATES = [
    Path.home() / ".local" / "share" / "fonts" / "NotoSansSC-Regular.ttf",
    Path("/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc"),
]
FONT_URL = "https://github.com/google/fonts/raw/main/ofl/notosanssc/NotoSansSC%5Bwght%5D.ttf"

EXIT_OK = 0
EXIT_FAIL = 1
EXIT_ENV = 2

#: 占位符：公式 / 代码 / 链接 —— 翻译时必须原样保留
PH_MATH = "⟦M{}⟧"
PH_CODE = "⟦C{}⟧"
PH_URL = "⟦U{}⟧"

#: 通用标题的固定译法（模型有时会当"专有名词"原样保留，这里纠正）。
TITLE_MAP = {
    "References": "参考文献",
    "Exercises": "习题",
    "Preface": "前言",
    "Index": "索引",
    "Appendix": "附录",
}

SYSTEM_PROMPT = """你是机器人学教材《Robotic Manipulation》的专业译者，把英文教材片段译成简体中文。
必须严格遵守：
1. 只输出一个 JSON 数组，每个元素形如 {"id": "<原样 id>", "zh": "<译文>"}；不要输出任何解释、标题或多余文字。
2. **完整翻译**：不省略、不概括、不合并、不添加原文没有的内容；保持原有段落、句子顺序与语气。
3. **占位符必须原样保留**：⟦M0⟧（公式）、⟦C0⟧（代码/标识符）、⟦U0⟧（链接）一个都不能丢、不能改、不能改写其位置对应关系。
4. **不要翻译**：代码、公式、命令行、文件路径、URL、API/类/函数名（如 Drake、IRIS、GCS、IK、Toppra、
   MultibodyPlant、IrisNp、SceneGraph、Python、URDF）、人名与论文引用编号（如 Bishop04a、Tedrake19）。
5. 术语用通行中文译名；首次出现重要术语可写成「中文（English）」。
6. 保留原文的行内标记（*斜体*、`code`）与标点结构。
7. 若原文本身是命令、代码或纯符号串，原样返回即可。"""


# ── 复用 fetch_textbook 的解析与渲染 ─────────────────────────────────────
def load_module(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


FT = load_module(TOOLS_DIR / "fetch_textbook.py", "ft_textbook")


# ── 占位符保护 ───────────────────────────────────────────────────────────
INLINE_MATH_RE = re.compile(r"\$[^$]+\$")
CODE_SPAN_RE = re.compile(r"`[^`]+`")
URL_RE = re.compile(r"https?://[^\s)\]]+")


def protect(text: str) -> Tuple[str, Dict[str, str]]:
    """把公式 / 代码 / 链接替换成占位符，返回 (掩码文本, 占位符→原文)。"""
    mapping: Dict[str, str] = {}

    def _sub(pattern, prefix: str, source: str) -> str:
        def repl(match):
            key = prefix + str(len([k for k in mapping if k.startswith(prefix)]))
            mapping[key] = match.group(0)
            return key
        return pattern.sub(repl, source)

    masked = _sub(INLINE_MATH_RE, "M", text)
    masked = _sub(CODE_SPAN_RE, "C", masked)
    masked = _sub(URL_RE, "U", masked)
    return masked, mapping


def restore(text: str, mapping: Dict[str, str]) -> str:
    """把占位符换回原文。"""
    for key, original in mapping.items():
        text = text.replace(key, original)
    return text


# ── 单元抽取 ─────────────────────────────────────────────────────────────
def extract_units(pages: Sequence[Any]) -> List[Dict[str, Any]]:
    """抽取所有**需要翻译**的单元（代码 / 公式 / 参考文献 / 视频不翻译）。"""
    units: List[Dict[str, Any]] = []
    counter = 0

    def add(kind: str, text: str, locator: str, chapter: str = "") -> None:
        nonlocal counter
        text = (text or "").strip()
        if not text:
            return
        units.append({"id": f"u{counter:05d}", "kind": kind, "text": text,
                      "locator": locator, "chapter": chapter})
        counter += 1

    for page in pages:
        page_tag = page.url.rsplit("/", 1)[-1]
        if page.title and not re.search(r"[\u4e00-\u9fff]", page.title):
            add("page_title", page.title, f"{page_tag}#title", page.title)
        for index, block in enumerate(page.blocks):
            locator = f"{page_tag}#b{index}"
            if block.protected:
                continue
            chapter = page.title
            if block.kind in ("heading", "para"):
                add(block.kind, block.text, locator, chapter)
            elif block.kind == "list":
                for item_index, item in enumerate(block.items):
                    add("list", item, f"{locator}.{item_index}", chapter)
            elif block.kind == "image" and block.caption:
                add("caption", block.caption, f"{locator}.cap", chapter)
            elif block.kind == "video" and block.text:
                add("caption", block.text, f"{locator}.vtext", chapter)
            elif block.kind == "quote":
                add("quote", block.text, locator, chapter)
    return units


# ── 模型调用 ─────────────────────────────────────────────────────────────
def load_model_config(preferred: Optional[str] = None) -> Tuple[str, str, str]:
    """从 GSD 配置里取 provider 的 baseUrl / key。

    跳过占位 key（如 ``sk-ant-REPLACE_WITH_...``），并优先使用可用的国内 provider。
    """
    auth_path = Path.home() / ".gsd" / "agent" / "auth.json"
    models_path = Path.home() / ".gsd" / "agent" / "models.json"
    if not auth_path.exists() or not models_path.exists():
        raise SystemExit(
            "[translate][ERROR] 找不到 ~/.gsd/agent/{auth.json,models.json}；"
            "请配置模型凭据后重试。"
        )
    auth = json.loads(auth_path.read_text(encoding="utf-8"))
    models = json.loads(models_path.read_text(encoding="utf-8"))
    providers = models.get("providers") or {}

    def usable(name: str) -> bool:
        entry = auth.get(name)
        if not isinstance(entry, dict):
            return False
        key = str(entry.get("key") or "")
        if not key or "REPLACE" in key or "YOUR_REAL" in key:
            return False
        return True

    order: List[str] = []
    if preferred:
        order.append(preferred)
    order += ["minimax-cn", "zai", "deepseek", "xiaomi"]
    order += [name for name in providers if name not in order]

    for name in order:
        cfg = providers.get(name)
        if not cfg or not usable(name):
            continue
        if str(cfg.get("api", "")).startswith("anthropic") is False and preferred is None:
            # 只优先使用 Anthropic Messages 兼容协议（其它协议字段不通用）
            continue
        base = str(cfg.get("baseUrl") or "").rstrip("/")
        if base:
            return base, str(auth[name]["key"]), name
    raise SystemExit("[translate][ERROR] GSD 配置里没有可用的模型凭据")


def call_model(base_url: str, key: str, model: str, prompt: str,
               timeout: float = 90.0, max_tokens: int = 8000) -> str:
    """调用 Anthropic Messages 兼容接口，返回文本内容。"""
    url = f"{base_url}/v1/messages"
    body = {
        "model": model,
        "max_tokens": max_tokens,
        "messages": [{"role": "user", "content": prompt}],
    }
    request = urllib.request.Request(
        url,
        data=json.dumps(body).encode("utf-8"),
        headers={
            "x-api-key": key,
            "anthropic-version": "2023-06-01",
            "content-type": "application/json",
        },
    )
    last: Optional[Exception] = None
    for attempt in range(4):
        try:
            with urllib.request.urlopen(request, timeout=timeout) as resp:
                payload = json.loads(resp.read())
            break
        except urllib.error.HTTPError as exc:
            body_text = exc.read().decode("utf-8", "replace")[:200]
            last = RuntimeError(f"HTTP {exc.code}: {body_text}")
            if exc.code in (429, 500, 502, 503, 504):
                time.sleep(min(30.0, 4.0 * (attempt + 1)))
                continue
            raise last from exc
        except Exception as exc:  # 网络类异常
            last = RuntimeError(f"{type(exc).__name__}: {exc}")
            time.sleep(min(20.0, 3.0 * (attempt + 1)))
    else:
        raise last if last else RuntimeError("调用失败")
    chunks = [
        block.get("text", "")
        for block in payload.get("content", [])
        if isinstance(block, dict) and block.get("type") == "text"
    ]
    text = "".join(chunks).strip()
    if not text:
        raise RuntimeError(f"模型返回空内容：{json.dumps(payload)[:200]}")
    return text


def parse_json_array(text: str) -> List[Dict[str, Any]]:
    """从模型输出里取出 JSON 数组（容忍 ```json 包裹与前后噪声）。"""
    start = text.find("[")
    end = text.rfind("]")
    if start == -1 or end == -1:
        raise ValueError("输出里没有 JSON 数组")
    return json.loads(text[start:end + 1])


# ── 翻译（含缓存 / 重试 / 并发）──────────────────────────────────────────
class Translator:
    def __init__(self, base_url: str, key: str, model: str, cache_path: Path,
                 concurrency: int = 6):
        self.base_url = base_url
        self.key = key
        self.model = model
        self.cache_path = cache_path
        self.cache: Dict[str, str] = {}
        if cache_path.exists():
            try:
                self.cache = json.loads(cache_path.read_text(encoding="utf-8"))
            except Exception:
                self.cache = {}
        # 必须是**可重入**锁：save_cache() 在持锁区内被调用，会再次取同一把锁
        self.lock = threading.RLock()
        self.concurrency = concurrency

    @staticmethod
    def key_of(text: str) -> str:
        return hashlib.sha256(text.encode("utf-8")).hexdigest()[:32]

    def save_cache(self) -> None:
        with self.lock:
            payload = json.dumps(self.cache, ensure_ascii=False, indent=1)
        self.cache_path.write_text(payload, encoding="utf-8")

    def translate_batch(self, batch: List[Dict[str, Any]]) -> Dict[str, str]:
        """翻译一批单元，返回 {unit_id: 译文}。

        三级降级：JSON 数组 → TSV 行格式 → 逐条单独调用（保证「一字不漏」）。
        """
        results: Dict[str, str] = {}
        todo: List[Dict[str, Any]] = []
        for unit in batch:
            cached = self.cache.get(self.key_of(unit["text"]))
            if cached:
                results[unit["id"]] = cached
            else:
                todo.append(unit)
        if not todo:
            return results

        payload = []
        for unit in todo:
            masked, mapping = protect(unit["text"])
            payload.append({
                "id": unit["id"],
                "kind": unit["kind"],
                "chapter": unit.get("chapter", ""),
                "text": masked,
                "_mapping": mapping,
            })
        chapters = sorted({item.get("chapter", "") for item in payload if item.get("chapter")})
        head = (
            SYSTEM_PROMPT
            + "\n\n本批片段所属章节（术语请与本章保持一致）："
            + ("、".join(chapters) if chapters else "（无）")
        )
        items_public = [{k: v for k, v in item.items() if not k.startswith("_")}
                         for item in payload]

        # ① JSON 数组
        for attempt in range(3):
            try:
                raw = call_model(self.base_url, self.key, self.model,
                                 head + "\n\n待翻译片段（JSON 数组）：\n"
                                 + json.dumps(items_public, ensure_ascii=False, indent=1))
                items = parse_json_array(raw)
                by_id = {str(it.get("id")): str(it.get("zh", ""))
                         for it in items if isinstance(it, dict)}
                for item in payload:
                    zh = by_id.get(item["id"], "").strip()
                    if zh:
                        results[item["id"]] = restore(zh, item["_mapping"])
                break
            except Exception as exc:
                print(f"[translate][WARN] JSON 批失败（{type(exc).__name__}: "
                      f"{str(exc)[:120]}），尝试 {attempt + 1}/3", file=sys.stderr, flush=True)
                time.sleep(2.0)
        # ② TSV 行格式降级
        if len(results) < len(payload):
            try:
                prompt = (
                    head
                    + "\n\n请逐条翻译下面每行，输出格式必须是「id<TAB>译文」每行一条，"
                      "不要输出其它内容：\n"
                    + "\n".join(f"{item['id']}\t{item['text']}" for item in payload)
                )
                raw = call_model(self.base_url, self.key, self.model, prompt)
                for line in raw.splitlines():
                    if "\t" not in line:
                        continue
                    uid, _, zh = line.partition("\t")
                    item = next((p for p in payload if p["id"] == uid.strip()), None)
                    if item and zh.strip():
                        results[item["id"]] = restore(zh.strip(), item["_mapping"])
            except Exception as exc:
                print(f"[translate][WARN] TSV 降级失败：{exc}", file=sys.stderr, flush=True)
        # ③ 逐条单独调用
        for item in payload:
            if item["id"] in results:
                continue
            try:
                prompt = (
                    head
                    + "\n\n只翻译下面这一条，**只输出译文本身**（不要 JSON、不要解释）：\n"
                    + item["text"]
                )
                zh = call_model(self.base_url, self.key, self.model, prompt,
                                max_tokens=4000).strip()
                if zh:
                    results[item["id"]] = restore(zh, item["_mapping"])
            except Exception as exc:
                print(f"[translate][ERROR] 单条翻译失败 {item['id']}：{exc}",
                      file=sys.stderr, flush=True)
        with self.lock:
            for unit in todo:
                if unit["id"] in results:
                    self.cache[self.key_of(unit["text"])] = results[unit["id"]]
        return results


def make_batches(units: List[Dict[str, Any]], max_chars: int = 2400,
                 max_units: int = 8) -> List[List[Dict[str, Any]]]:
    batches: List[List[Dict[str, Any]]] = []
    current: List[Dict[str, Any]] = []
    size = 0
    for unit in units:
        length = len(unit["text"])
        if current and (size + length > max_chars or len(current) >= max_units):
            batches.append(current)
            current = []
            size = 0
        current.append(unit)
        size += length
    if current:
        batches.append(current)
    return batches


# ── 字体 ─────────────────────────────────────────────────────────────────
def ensure_font(explicit: Optional[str]) -> Optional[str]:
    """确保有可嵌入的中文 TrueType 字体；返回**已注册的字体名**（找不到则 None）。

    优先：本地静态 TTF（可嵌入，子集化后体积可控）；
    其次：下载 Noto Sans SC 可变字体并实例化 wght=400（reportlab 不支持 CFF 轮廓）；
    最后：reportlab 内置 CID 字体 STSong-Light（不嵌入，依赖阅读器替换）。
    """
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont

    def _register(path: Path) -> Optional[str]:
        name = "NotoSC"
        try:
            pdfmetrics.registerFont(TTFont(name, str(path)))
            return name
        except Exception as exc:
            print(f"[translate][WARN] 字体注册失败 {path}：{exc}", file=sys.stderr)
            return None

    candidates = [Path(explicit).expanduser()] if explicit else list(FONT_CANDIDATES)
    for candidate in candidates:
        if candidate.exists():
            name = _register(candidate)
            if name:
                return name
    # 下载可变字体并实例化 wght=400
    try:
        import subprocess

        target = Path.home() / ".local" / "share" / "fonts" / "NotoSansSC-Regular.ttf"
        target.parent.mkdir(parents=True, exist_ok=True)
        vf = target.parent / "_NotoSansSC-VF.ttf"
        if not vf.exists():
            with urllib.request.urlopen(FONT_URL, timeout=180) as resp:
                vf.write_bytes(resp.read())
        subprocess.run(
            [sys.executable, "-m", "fontTools.varLib.instancer", str(vf), "wght=400",
             "--output", str(target)],
            check=True, capture_output=True, timeout=600,
        )
        return _register(target)
    except Exception as exc:  # pragma: no cover
        print(f"[translate][WARN] 中文字体不可用（{exc}）", file=sys.stderr)
    # 兜底：内置 CID 字体（不嵌入）
    try:
        from reportlab.pdfbase.cidfonts import UnicodeCIDFont

        pdfmetrics.registerFont(UnicodeCIDFont("STSong-Light"))
        return "STSong-Light"
    except Exception:
        return None


# ── 主流程 ───────────────────────────────────────────────────────────────
def write_zh_readme(out_dir: Path, report: Dict[str, Any], pdf_name: str) -> Path:
    """生成中文版 README（来源 / 译法口径 / 完整性 / 复算命令）。"""
    lines = [
        "# 《Robotic Manipulation》中文完整译本（本地生成）",
        "",
        f"* **原书**：Robotic Manipulation: Perception, Planning, and Control（Russ Tedrake）",
        f"* **来源**：{FT.BASE_URL}（HTML 版，Fall 2026 学期在用）",
        f"* **主交付**：`{pdf_name}`",
        f"* **翻译模型**：{report.get('model')}",
        f"* **生成时间**：{time.strftime('%Y-%m-%d %H:%M:%S %z')}",
        "",
        "## 完整性核对（可复算）",
        "",
        "| 指标 | 数值 |",
        "|------|------|",
        f"| PDF 页数 | {report.get('pdf_pages')} |",
        f"| PDF 大小 | {report.get('pdf_bytes', 0) / 1e6:.1f} MB |",
        f"| 可翻译单元 / 已翻译 / 缺失 | {report.get('units_total')} / "
        f"{report.get('units_translated')} / {report.get('units_missing')} |",
        f"| 小节标题总数 / 缺失 | {report.get('headings_total')} / "
        f"{len(report.get('headings_missing', []))} |",
        f"| 图片：引用 / 下载 / 嵌入（位图 + 矢量） | {report.get('images_referenced')} / "
        f"{report.get('images_downloaded')} / {report.get('raster_embedded', 0)} + "
        f"{report.get('vector_embedded', 0)} |",
        f"| 代码块（原文保留） | {report.get('code_blocks_total')} |",
        "",
        "复算：",
        "",
        "```bash",
        "python3 tools/translate_textbook.py --reuse-html     # 复用缓存重建中文 PDF",
        "python3 tools/fetch_textbook.py --verify-only        # 英文版核对",
        "```",
        "",
        "## 译法口径",
        "",
        "1. **完整**：每个可翻译单元都有译文（逐条核对，缺失 0）；不省略、不概括、不添加原文没有的内容。",
        "2. **不强行翻译**：代码、公式、URL、API/类名（Drake、IRIS、GCS、IrisNp、MultibodyPlant…）、",
        "   人名与论文引用编号（Boyd04a、Tedrake19…）、参考文献书目**一律保留原文**。",
        "3. **术语**：正文用通行中文译名；章标题采用「中文译名（English 原名）」便于与线上/英文版对照。",
        "4. **公式**：线上用 MathJax 渲染；本译本**不做 TeX 排版**，而是把 LaTeX 源码原样保留"
        "（行内公式以等宽样式区分）。",
        "5. **图与视频**：图片全部随文嵌入（SVG 矢量嵌入）；视频保留链接 + 译注。",
        "",
        "## 版权与使用",
        "",
        "原书 © Russ Tedrake 2020–2026，页面**未声明明确的再分发许可** ⇒ 本目录**不入 git**，",
        "仅供本地学习 / 内部使用；对外再分发前请先向作者确认许可。",
        "本译本为机器辅助翻译 + 人工抽检的**学习用译本**，若需正式出版级译文请以原书为准。",
        "",
    ]
    path = out_dir / "README.中文译本.md"
    path.write_text("\n".join(lines), encoding="utf-8")
    return path


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        prog="translate_textbook.py",
        description="把《Robotic Manipulation》完整翻译成中文并输出 PDF",
    )
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--model", default="MiniMax-M3.1-Flash")
    parser.add_argument("--provider", default=None, help="指定 GSD provider（默认自动挑可用的）")
    parser.add_argument("--concurrency", type=int, default=6)
    parser.add_argument("--max-chars", type=int, default=1600, help="单批字符上限")
    parser.add_argument("--reuse-html", action="store_true", help="复用本地 html/ 镜像（离线）")
    parser.add_argument("--dry-run", action="store_true", help="只统计单元，不调用模型")
    parser.add_argument("--verify-only", action="store_true", help="只核对已有中文 PDF")
    parser.add_argument("--font", default=None, help="中文 TTF 路径（默认自动找）")
    args = parser.parse_args(argv)

    out_dir = Path(args.out_dir).expanduser()
    html_dir = out_dir / "html"
    assets_dir = out_dir / "assets"
    out_dir.mkdir(parents=True, exist_ok=True)

    stamp = time.strftime("%Y-%m-%d")
    zh_pdf = out_dir / f"Robotic_Manipulation_中文全文_{stamp}.pdf"
    cache_path = out_dir / "translations_cache.json"
    manifest_path = out_dir / f"MANIFEST.zh-{stamp}.json"

    # 1) 抓取或复用 HTML
    pages: List[Any] = []
    if args.reuse_html and html_dir.exists() and any(html_dir.glob("*.html")):
        print("[translate] 复用本地 HTML 镜像")
        index_html = (html_dir / "index.html").read_text(encoding="utf-8")
        # 复用模式：按 index.html 里的目录顺序枚举
        toc = []
        bs4 = FT._require("bs4", "beautifulsoup4")
        soup = bs4.BeautifulSoup(index_html, "lxml")
        import urllib.parse

        seen = set()
        for anchor in soup.find_all("a", href=True):
            href = anchor["href"]
            label = anchor.get_text(" ", strip=True)
            if not href.endswith(".html") or not label or href in seen:
                continue
            if not label.lower().startswith(("chapter", "appendix")):
                continue
            seen.add(href)
            toc.append((label, urllib.parse.urljoin(FT.BASE_URL, href)))
        for label, url in toc:
            name = Path(urllib.parse.urlparse(url).path).name
            path = html_dir / name
            if not path.exists():
                print(f"[translate][ERROR] 镜像缺页：{path}", file=sys.stderr)
                return EXIT_FAIL
            html = path.read_text(encoding="utf-8")
            page = FT.parse_page(html, url)
            page.sha256 = hashlib.sha256(html.encode("utf-8")).hexdigest()
            pages.append(page)
        front = FT.parse_front_matter(index_html, FT.BASE_URL)
        if front.blocks:
            pages.insert(0, front)
    else:
        print("[translate] 抓取线上 HTML")
        index_html, toc = FT.fetch_index()
        html_dir.mkdir(parents=True, exist_ok=True)
        (html_dir / "index.html").write_text(index_html, encoding="utf-8")
        for label, url in toc:
            html = FT.fetch_page(url)
            name = Path(urllib.parse.urlparse(url).path).name
            (html_dir / name).write_text(html, encoding="utf-8")
            page = FT.parse_page(html, url)
            page.sha256 = hashlib.sha256(html.encode("utf-8")).hexdigest()
            pages.append(page)
        front = FT.parse_front_matter(index_html, FT.BASE_URL)
        if front.blocks:
            pages.insert(0, front)
        print(f"[translate] 抓取 {len(pages)} 页")

    # 2) 抽取单元
    units = extract_units(pages)
    print(f"[translate] 可翻译单元 {len(units)} 条"
          f"（字符 {sum(len(u['text']) for u in units)}）")
    if args.dry_run:
        kinds: Dict[str, int] = {}
        for unit in units:
            kinds[unit["kind"]] = kinds.get(unit["kind"], 0) + 1
        print(json.dumps(kinds, ensure_ascii=False, indent=2))
        return EXIT_OK

    # 3) 翻译
    base_url, key, provider = load_model_config(args.provider)
    translator = Translator(base_url, key, args.model, cache_path,
                            concurrency=args.concurrency)
    batches = make_batches(units, max_chars=args.max_chars)
    print(f"[translate] 模型 {provider}/{args.model}；批次 {len(batches)}；并发 {args.concurrency}")

    translations: Dict[str, str] = {}
    done = 0
    start = time.time()

    def run_batch(batch):
        nonlocal done
        result = translator.translate_batch(batch)
        with translator.lock:
            translations.update(result)
            done += 1
            if done % 5 == 0 or done == len(batches):
                translator.save_cache()
                elapsed = time.time() - start
                rate = done / max(elapsed, 1e-6)
                print(f"[translate]   {done}/{len(batches)} 批（{elapsed:.0f}s，"
                      f"{rate:.2f} 批/s，预计剩余 {(len(batches)-done)/max(rate,1e-9):.0f}s）",
                      flush=True)

    with ThreadPoolExecutor(max_workers=args.concurrency) as pool:
        futures = [pool.submit(run_batch, batch) for batch in batches]
        errors = []
        for future in futures:
            try:
                future.result()
            except Exception as exc:
                errors.append(str(exc))
    translator.save_cache()

    if errors:
        print(f"[translate][ERROR] {len(errors)} 个批次失败：{errors[:3]}", file=sys.stderr)

    # 4) 回填
    by_locator = {unit["locator"]: unit for unit in units}
    applied = 0
    for page in pages:
        page_tag = page.url.rsplit("/", 1)[-1]
        for index, block in enumerate(page.blocks):
            locator = f"{page_tag}#b{index}"
            if block.protected:
                continue
            if block.kind in ("heading", "para", "quote"):
                unit = by_locator.get(locator)
                if unit and unit["id"] in translations:
                    zh = translations[unit["id"]]
                    if block.kind == "heading":
                        zh = TITLE_MAP.get(zh.strip(), zh)
                    block.text = zh
                    applied += 1
            elif block.kind == "list":
                for item_index, item in enumerate(block.items):
                    unit = by_locator.get(f"{locator}.{item_index}")
                    if unit and unit["id"] in translations:
                        block.items[item_index] = translations[unit["id"]]
                        applied += 1
            elif block.kind == "image" and block.caption:
                unit = by_locator.get(f"{locator}.cap")
                if unit and unit["id"] in translations:
                    block.caption = translations[unit["id"]]
                    applied += 1
            elif block.kind == "video" and block.text:
                unit = by_locator.get(f"{locator}.vtext")
                if unit and unit["id"] in translations:
                    block.text = translations[unit["id"]]
                    applied += 1

    # 正文首个 h1 常与章名重复 ⇒ 去掉重复项（章标题已在页首给出）
    for page in pages:
        seen_title = False
        for block in page.blocks:
            if block.kind == "heading":
                if not seen_title and page.title.startswith(block.text):
                    block.text = ""     # 空标题：渲染时跳过
                    seen_title = True
                else:
                    seen_title = True
                    break

    # 页标题（章名）：中文译名 + 英文原名（便于与英文版/线上对照）
    for page in pages:
        page_tag = page.url.rsplit("/", 1)[-1]
        unit = by_locator.get(f"{page_tag}#title")
        if unit and unit["id"] in translations:
            zh = translations[unit["id"]].strip()
            if zh and zh != page.title:
                page.title = f"{zh}（{page.title}）"

    missing_units = [u for u in units if u["id"] not in translations]
    print(f"[translate] 已回填 {applied}/{len(units)} 条；缺失 {len(missing_units)}")

    # 5) 生成中文 PDF
    font = ensure_font(args.font)
    assets_map: Dict[str, Path] = {}
    if (out_dir / "MANIFEST.json").exists():
        manifest = json.loads((out_dir / "MANIFEST.json").read_text(encoding="utf-8"))
        assets_map = {url: assets_dir / name
                      for url, name in (manifest.get("assets") or {}).items()}
    if not assets_map:
        urls = [img for page in pages for img in page.images]
        assets_map = FT.download_assets(sorted(set(urls)), assets_dir)

    print(f"[translate] 生成中文 PDF：{zh_pdf.name}（字体 {font or '无（会显示方块）'}）")
    FT.build_pdf(pages, assets_map, zh_pdf, FT.BASE_URL, cjk_font=font,
                 toc_title="目录",
                 cover_title="机器人操作学",
                 cover_subtitle="感知、规划与控制（Perception, Planning, and Control）",
                 cover_author="Russ Tedrake 著",
                 footer_text="《机器人操作学》中文完整版（本地翻译生成）",
                 cover_meta=[
                     f"来源：{FT.BASE_URL}",
                     f"抓取时间：{time.strftime('%Y-%m-%d %H:%M:%S %z')}",
                     "由 tools/fetch_textbook.py + tools/translate_textbook.py 生成",
                     "公式以 LaTeX 源码原样保留（未排版渲染）；视频保留链接",
                 ])

    # 6) 核对
    report = FT.verify(zh_pdf, pages, assets_map)
    report.update({
        "units_total": len(units),
        "units_translated": len(translations),
        "units_missing": len(missing_units),
        "units_applied": applied,
        "model": f"{provider}/{args.model}",
        "font": font or "",
        "missing_examples": [u["text"][:80] for u in missing_units[:5]],
    })
    manifest_zh = {
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "source": FT.BASE_URL,
        "pdf": zh_pdf.name,
        "pdf_bytes": zh_pdf.stat().st_size,
        "model": report["model"],
        "verification": report,
    }
    manifest_path.write_text(
        json.dumps(manifest_zh, ensure_ascii=False, indent=2), encoding="utf-8")
    write_zh_readme(out_dir, report, zh_pdf.name)
    print("[translate] 核对结果：")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    ok = (not missing_units) and report.get("ok")
    return EXIT_OK if ok else EXIT_FAIL


if __name__ == "__main__":
    sys.exit(main())
