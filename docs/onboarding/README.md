# 上手与学习文档（docs/onboarding/）

本目录放**面向人**的学习/上手材料（面向机器的证据在 `docs/evidence/`，
架构口径在 `docs/architecture/`，真机事实与红线在 `docs/environment/`）。

| 文档 | 内容 | 适合谁 |
|------|------|--------|
| `Drake框架零基础到深度掌握_学习路径与实施方案.md` | Drake 的四层心智模型、权威教材/教程地图（2026-12-05 实测可达）、**阶段化学习路径（阶段 0–6）**、本仓反向索引表、10 条真实陷阱清单、5 条高效学习方法、12 周实施排期、深度掌握验收自检（12 问） | 零基础 / 新加入本仓的开发者 |
| `互联网调研方法论_如何搜到最好的经验与方法.md` | **一手源优先的检索分层**、结构化接口（GitHub/arXiv/目录页）优于搜索引擎、整棵树抓取、版本对位、把「听说」变「实测」、礼貌与合规、10 步调研配方、10 条实测坑 | 要上网查资料 / 做技术选型 / 写调研文档的人 |

## 配套教材（本地副本，不入 git）

《Robotic Manipulation: Perception, Planning, and Control》（Russ Tedrake，
<https://manipulation.csail.mit.edu/>）已**完整抓取到本地**并重建为 PDF，
并按仓库主人要求**入库**（两版 PDF + 清单 + README；中间产物 html/ 镜像、assets/ 图片、
翻译缓存仍不入库）：

```bash
pip install beautifulsoup4 reportlab svglib pypdf pillow
python3 tools/fetch_textbook.py --official-pdf     # 抓取 + 生成 PDF + 完整性核对
python3 tools/fetch_textbook.py --verify-only       # 只复核
```

产出目录 `third_party/textbooks/manipulation/`：

> **版权提醒**：原书 © Russ Tedrake 2020–2026，页面**未声明明确的再分发许可**
> （只给出引用格式与批注说明）⇒ 两版 PDF 入库仅供本项目内部学习使用；
> 对外再分发前请先向作者确认许可。引用格式（原文）：

| 文件 | 说明 |
|------|------|
| `Robotic_Manipulation_完整版_<日期>.pdf` | 英文完整版（以**当前线上 HTML** 重建：三级目录 + 页码 + 全部图片与 SVG 矢量 + 代码块；公式以 LaTeX 源码原样保留） |
| `Robotic_Manipulation_中文全文_<日期>.pdf` | **中文完整译本**（同结构，205 页）：1911 个可翻译单元**全部译出、缺失 0**；代码 / 公式 / URL / API 名 / 参考文献保留原文；章标题为「中文（English）」便于对照 |
| `manipulation_v2022.0_official.pdf` | 官方 PDF（对照用；官方最新只到 2023-01-16，**比线上旧约四年**） |
| `html/` `assets/` | 抓下来的 HTML 镜像与全部图片资源 |
| `MANIFEST.json` `MANIFEST.zh-*.json` | 英文版 / 中文版的页面+资源清单与完整性核对结果 |
| `README.md` `README.中文译本.md` | 来源、版权口径、译法口径、复算命令 |

**中文译本怎么重建**（翻译结果有缓存，可断点续跑、零重复开销）：

```bash
pip install beautifulsoup4 reportlab svglib pypdf pillow fonttools
python3 tools/translate_textbook.py --reuse-html          # 复用 html/ 镜像 → 翻译 → 生成中文 PDF → 核对
python3 tools/translate_textbook.py --reuse-html --dry-run # 只统计待译单元
```

翻译模型取本机 GSD 已配置的 provider（默认 `minimax-cn/MiniMax-M3.1-Flash`）；
中文字体为 Noto Sans SC（静态实例 wght=400，reportlab 可嵌入且自动子集化）。

**阅读约定**：

* 标 `[实测]` = 本仓或本机**真实跑过**的数字，可按文中命令复算；
* 标「本仓落点」= 该知识点在本仓的具体文件，**边学边读源码**比读教材更快；
* 所有外链均于 2026-12-05 验证可达；Drake 当前最新发布为 **v1.59.0（2026-11-17）**，
  本仓基线为 **v1.55.0（2026-07-15）**，升级评估见该文 §六。
