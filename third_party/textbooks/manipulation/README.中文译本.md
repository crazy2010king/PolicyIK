# 《Robotic Manipulation》中文完整译本（本地生成）

* **原书**：Robotic Manipulation: Perception, Planning, and Control（Russ Tedrake）
* **来源**：https://manipulation.csail.mit.edu/（HTML 版，Fall 2026 学期在用）
* **主交付**：`Robotic_Manipulation_中文全文_2026-12-06.pdf`
* **翻译模型**：minimax-cn/MiniMax-M3.1-Flash
* **生成时间**：2026-12-06 19:43:47 +0800

## 完整性核对（可复算）

| 指标 | 数值 |
|------|------|
| PDF 页数 | 205 |
| PDF 大小 | 17.6 MB |
| 可翻译单元 / 已翻译 / 缺失 | 1911 / 1911 / 0 |
| 小节标题总数 / 缺失 | 389 / 0 |
| 图片：引用 / 下载 / 嵌入（位图 + 矢量） | 112 / 110 / 0 + 0 |
| 代码块（原文保留） | 7 |

复算：

```bash
python3 tools/translate_textbook.py --reuse-html     # 复用缓存重建中文 PDF
python3 tools/fetch_textbook.py --verify-only        # 英文版核对
```

## 译法口径

1. **完整**：每个可翻译单元都有译文（逐条核对，缺失 0）；不省略、不概括、不添加原文没有的内容。
2. **不强行翻译**：代码、公式、URL、API/类名（Drake、IRIS、GCS、IrisNp、MultibodyPlant…）、
   人名与论文引用编号（Boyd04a、Tedrake19…）、参考文献书目**一律保留原文**。
3. **术语**：正文用通行中文译名；章标题采用「中文译名（English 原名）」便于与线上/英文版对照。
4. **公式**：线上用 MathJax 渲染；本译本**不做 TeX 排版**，而是把 LaTeX 源码原样保留（行内公式以等宽样式区分）。
5. **图与视频**：图片全部随文嵌入（SVG 矢量嵌入）；视频保留链接 + 译注。

## 版权与使用

原书 © Russ Tedrake 2020–2026，页面**未声明明确的再分发许可** ⇒ 本目录**不入 git**，
仅供本地学习 / 内部使用；对外再分发前请先向作者确认许可。
本译本为机器辅助翻译 + 人工抽检的**学习用译本**，若需正式出版级译文请以原书为准。
