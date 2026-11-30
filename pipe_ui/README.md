# 工作台模块

`pipe_ui/` 是当前主程序。根目录的 `启动管路工作台.cmd` 运行 `python -m pipe_ui.app`，由本地 HTTP 服务和浏览器页面组成界面。所有页面资源位于 `static/`，不依赖 CDN。

工程师操作统一见 [使用说明](../打包_工程师版/使用说明.md)，代码调用和保存格式见 [项目技术说明](../doc/项目技术说明.md)。

| 文件 | 职责 |
| --- | --- |
| `app.py` | 工作台状态、任务/API、输入切换、规划、保存与导出。 |
| `plan_worker.py` | 独立规划进程，调用 `multi_pipeline.run_multi_pipe`。 |
| `catia_environment.py`、`environment.py` | 真正装配树选择、中性几何导出、零件清单、输入签名与环境规则。 |
| `catia_references.py`、`endpoint_drafts.py`、`hanger_drafts.py` | 参考点线发现、来源身份、端点/方向和挂点草稿。 |
| `models.py` | 环境显示网格与异步准备状态。 |
| `geometry.py`、`engineering.py` | 精确曲线、工艺参数、几何/碰撞报告与导出门禁。 |
| `editing.py` | 途经点、草稿、撤销、全线重规划候选与接受前复核。 |
| `costing.py` | 实际组件材料计量、可编辑估价、价格快照和 XLSX。 |
| `static/app.js`、`viewport.js`、`interaction.js` | 页面交互、WebGL2 场景和相机/拾取/拖动。 |

当前 v3.52 无参数启动为空工程；恢复工程须主动打开 `ui_project.json`。环境模型、点来源和管路输入分开管理。方向辅助点在模型视窗中点选。旧工程先查看版本与输入完整性，不能沿用旧校核标志直接导出。

CATPart 输出遵循当前原生 Connect、G1、共面、真实空心及严格 `R > 3D` 规则。v3.2 途经点优化从起点到终点重规划整条路线，按顺序及 0.1 mm 容差复核；旧局部放宽策略不再描述当前优化行为。

`tests/` 不在启动链内。显示网格缓存和规划空间缓存是不同数据；仅显示 ready 不表示路线或 CATIA 导出已通过。几何和交互早期迁自高压线参考工程，现已落在本项目内，不依赖外部 `hvwire/` 目录。
