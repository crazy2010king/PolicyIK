# 上手与学习文档（docs/onboarding/）

本目录放**面向人**的学习/上手材料（面向机器的证据在 `docs/evidence/`，
架构口径在 `docs/architecture/`，真机事实与红线在 `docs/environment/`）。

| 文档 | 内容 | 适合谁 |
|------|------|--------|
| `Drake框架零基础到深度掌握_学习路径与实施方案.md` | Drake 的四层心智模型、权威教材/教程地图（2026-12-05 实测可达）、**阶段化学习路径（阶段 0–6）**、本仓反向索引表、10 条真实陷阱清单、5 条高效学习方法、12 周实施排期、深度掌握验收自检（12 问） | 零基础 / 新加入本仓的开发者 |

## 配套教材（本地副本，不入 git）

《Robotic Manipulation: Perception, Planning, and Control》（Russ Tedrake，
<https://manipulation.csail.mit.edu/>）已**完整抓取到本地**并重建为 PDF：

```bash
pip install beautifulsoup4 reportlab svglib pypdf pillow
python3 tools/fetch_textbook.py --official-pdf     # 抓取 + 生成 PDF + 完整性核对
python3 tools/fetch_textbook.py --verify-only       # 只复核
```

产出目录 `third_party/textbooks/manipulation/`（**已 gitignore**：讲义版权 © Russ Tedrake
2020–2026，页面未声明明确的再分发许可 ⇒ 仅本地学习使用）：

| 文件 | 说明 |
|------|------|
| `Robotic_Manipulation_完整版_<日期>.pdf` | 主交付：以**当前线上 HTML** 重建的完整 PDF（含目录页码、全部图片与 SVG 矢量、代码块；公式以 LaTeX 源码原样保留） |
| `manipulation_v2022.0_official.pdf` | 官方 PDF（对照用；官方最新只到 2023-01-16，**比线上旧约四年**） |
| `html/` `assets/` | 抓下来的 HTML 镜像与全部图片资源 |
| `MANIFEST.json` `README.md` | 页面/资源清单 + 完整性核对结果 + 版权口径 |

**阅读约定**：

* 标 `[实测]` = 本仓或本机**真实跑过**的数字，可按文中命令复算；
* 标「本仓落点」= 该知识点在本仓的具体文件，**边学边读源码**比读教材更快；
* 所有外链均于 2026-12-05 验证可达；Drake 当前最新发布为 **v1.59.0（2026-11-17）**，
  本仓基线为 **v1.55.0（2026-07-15）**，升级评估见该文 §六。
