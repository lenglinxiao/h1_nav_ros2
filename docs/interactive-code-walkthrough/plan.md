# 交互式代码导读 Skill

- 目标：将指定函数或调用链生成可离线打开的 HTML。源码、流程节点和解释卡双向联动。
- 范围：全局 Skill、模板、Python 生成器和本仓库的静态源码示例。依赖 Python 3 和浏览器。业务源码、机器人程序与 Web 服务不在范围内。
- 实现：按实际行号提取源码，并验证每个引用、流程连线和播放路径。模板在单文件中嵌入内容。长流程图独立滚动，当前节点的解释卡保留在图旁区域。
- 验收完成：Skill 校验通过。Chrome 断网模式通过真实源码对照、双向定位、跨文件引用、重复节点、路径切换、播放和暂停、390 px 布局检查。
- 使用：在 Codex 输入 `$interactive-code-walkthrough` 并指明阅读入口。仓库示例为 `.codex_tmp/code-walkthrough/online-map-points.html`。源码变更后需按当时行号重新生成。
- 接续与复验见 [任务记录](../../tasks/20261208-interactive-code-walkthrough.md)。
