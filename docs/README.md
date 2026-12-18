# WUTA 文档导航

`docs/` 按 [Diátaxis](https://diataxis.fr/) 的思路组织：解释、参考、操作指南，以及单独归档的设计稿与一次性方案。项目总览和快速开始位于根目录 [README.md](../README.md)，承担教程入口。

## 目录结构

| 目录 | 类型 | 内容 |
| --- | --- | --- |
| `explanation/` | 解释 | 系统架构、数据流与 ROS 接口 |
| `reference/` | 参考 | 需要精确查询的外部事实 |
| `how-to/` | 操作指南 | 开发、构建、启动、调试与检查 |
| `proposals/` | 设计稿 / 方案 | 未实现或一次性迁移，不随代码维护 |
| `assets/` | 资源 | 图片等静态文件 |

## 解释（Explanation）

| 文档 | 内容 | 何时更新 |
| --- | --- | --- |
| [ARCHITECTURE.md](explanation/ARCHITECTURE.md) | 系统架构、数据流、节点职责、话题/服务/TF/参数 | 新增节点或包、数据流变化、任何 ROS 接口变化 |
| [WUTA_LOGS_ANALYSIS.md](explanation/WUTA_LOGS_ANALYSIS.md) | 各赛项跑动日志目录、首轮判读、状态机时间轴、日志语义与故障速查 | 运行目录结构、节点关键日志、状态机枚举、赛项完成条件或 CSV 口径变化 |

## 参考（Reference）

| 文档 | 内容 | 何时更新 |
| --- | --- | --- |
| [FSAC2026_RULES.md](reference/FSAC2026_RULES.md) | 2026 赛季赛事规则原文 | 赛季规则更新时替换 |

## 操作指南（How-to）

| 文档 | 内容 | 何时更新 |
| --- | --- | --- |
| [DEVELOPMENT.md](how-to/DEVELOPMENT.md) | 环境、构建、启动、参数、调试模式、运行检查、代码与 Git 规范 | 构建流程、启动方式、调试开关、测试命令或接口约定变化 |

## 设计稿与方案（Proposals）

| 文档 | 状态 | 内容 |
| --- | --- | --- |
| [VEHICLE_URDF_RVIZ.md](proposals/VEHICLE_URDF_RVIZ.md) | 设计稿，未实现 | 赛车 URDF + RobotModel 可视化 |
| [FSAC2027_CONE_COLORS_MIGRATION.md](proposals/FSAC2027_CONE_COLORS_MIGRATION.md) | 迁移方案 | 2027 锥桶颜色语义改造清单 |

## 维护约定

- 同一信息只写一处：接口与架构以 `explanation/ARCHITECTURE.md` 为准，其他文档只链接。
- 构建、启动与调试命令以 `how-to/DEVELOPMENT.md` 为准。
- 带日期的变更记录和回归结果不写入长期文档，放入 `proposals/` 或提交信息。
- 文档内相对链接必须可点击，改动后运行一次链接检查。
