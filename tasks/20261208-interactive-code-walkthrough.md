# 任务：20261208-interactive-code-walkthrough

- 状态：完成
- 更新时间：2026-12-08 11:20 CST
- 负责人：Codex。文件范围为全局 Skill、示例及本任务关联文档。
- 目标：按参考图做可复用的交互式代码导读 Skill，用真实代码验证源码与流程图联动。
- 当前摘要：已安装到 `/home/llx/.codex/skills/interactive-code-walkthrough`。本地示例在 `.codex_tmp/code-walkthrough/online-map-points.html`，展示在线点位导出与后续地图签名校验。
- 下一步：有新的阅读目标时用 `$interactive-code-walkthrough` 生成对应页面。未验证当前已打开的 Codex 会话是否已刷新 Skill 列表。
- 授权边界：本地 Skill 创建、源码只读分析和浏览器验收。
- [功能计划与验收](../docs/interactive-code-walkthrough/plan.md)

## 验证

- `quick_validate.py /home/llx/.codex/skills/interactive-code-walkthrough` 返回 `Skill is valid!`。
- `render.py --root . --spec .../examples/online-map-points.json --output .codex_tmp/code-walkthrough/online-map-points.html` 在 Python 3.10.12 成功。生成器另验无效路线拒绝、换行行号和多文件片段。
- Chrome 147 通过 `.codex_tmp/code-walkthrough/chrome-check.mjs` 和同目录的 `check-demo.mjs`、`check-fixture.mjs` 验证断网交互、实际行号、多文件跳转、循环路径、源码标签按文本展示和移动布局。证据见示例 HTML 和同目录 `preview.png`。无保存的提交 hash。
