# 《Robotic Manipulation》本地完整抓取版

* **书名**：Robotic Manipulation: Perception, Planning, and Control（Russ Tedrake）
* **来源**：https://manipulation.csail.mit.edu/（HTML 版，Fall 2026 学期在用）
* **抓取时间**：2026-12-06 14:43:41 +0800
* **主交付**：`Robotic_Manipulation_完整版_2026-12-06.pdf`

## 为什么不用官方 PDF

官方 PDF（GitHub Releases `v2022.0`，2023-01-16）**比 HTML 落后约四年**；
本地产物以**当前线上 HTML** 为准重建，因而更完整。官方 PDF 亦已另存为
`manipulation_v2022.0_official.pdf` 供对照。

## 完整性核对（可复算）

| 指标 | 数值 |
|------|------|
| PDF 页数 | 213 |
| PDF 大小 | 17.2 MB |
| 抓取章节数 | 18 |
| 抓取正文字符 | 520949 |
| PDF 可提取字符 | 602213 |
| 小节标题总数 / 缺失 | 389 / 0 |
| 图片：引用 / 下载 / 嵌入（位图 + 矢量） | 112 / 110 / 84 + 30 |
| 代码块 | 7 |
| 外链图片未取到 | 1（第三方 CDN，非书内容） |

复算：

```bash
python3 tools/fetch_textbook.py --verify-only
```

## 诚实边界

1. **公式**：线上用 MathJax 渲染；本工具**不做 TeX 排版**，而是把 LaTeX 源码
   以等宽样式原样保留（内容不丢，但不是排版稿）。
2. **视频**：`<iframe>`（YouTube）无法进 PDF，保留**链接 + 图注**。
3. **交互 notebook**：保留下载链接，不含执行输出。
4. **图片**：书内图片全部下载并嵌入（SVG 以矢量嵌入）；
   个别指向第三方 CDN 的外链产品图因 403 未取到（已在核对表中列出）。

## 版权与使用

这些讲义 © Russ Tedrake 2020–2026；页面**未声明明确的再分发许可**
（只给出引用格式与批注说明）⇒ 本目录**不入 git**（见 .gitignore），
仅供本地学习 / 内部使用；对外再分发前请先向作者确认许可。
引用格式：

```
@book{manipulation,
  title = "Robotic Manipulation",
  subtitle = "Perception, Planning, and Control",
  howpublished = "Course Notes for MIT 6.421",
  author = "Tedrake, Russ",
  year = 2026,
  url = "http://manipulation.mit.edu",
}
```

## 目录内容

```
Robotic_Manipulation_完整版_2026-12-06.pdf          ← 完整 PDF（主交付）
manipulation_v2022.0_official.pdf  ← 官方 PDF（对照用，更旧）
html/               ← 抓下来的 HTML 镜像（16 章 + 5 附录 + 首页）
assets/             ← 全部图片 / SVG 资源
MANIFEST.json        ← 页面清单 + 资源清单 + 完整性核对结果
README.md            ← 本文件
```

## 重建方式

```bash
pip install beautifulsoup4 reportlab svglib pypdf pillow
python3 tools/fetch_textbook.py --official-pdf
```
