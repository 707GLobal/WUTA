---
alwaysApply: true
scene: git_message
---

# Git 提交信息规则

采用 Conventional Commits 主流格式：标题一行说明改动，正文用中文分点补充。

## 格式

```text
<type>(<scope>): <中文摘要>

- <改动点>
- <改动点>

<可选：关联 issue 或 BREAKING CHANGE 说明>
```

## 类型

- `feat`：新增功能
- `fix`：修复缺陷
- `refactor`：重构，不改变外部行为
- `perf`：性能优化
- `docs`：文档
- `test`：测试
- `build`：构建、依赖或打包
- `ci`：持续集成配置
- `chore`：杂项维护
- `revert`：回滚

## 要求

1. 标题不超过 50 个字符，不加句号；`scope` 用受影响模块或包名，如 `mission_manager`、`cone_map_builder`、`radio_link`。
2. 正文列 1～4 条，每条一行，写清“改了什么 + 为什么或影响”，不写空话。
3. 一次提交只做一类事；跨模块改动以主要模块作 `scope`，其余在正文点明。
4. 不添加表情符号、署名或工具标记，不改写已有提交历史。
5. 破坏性变更在 `type` 后加 `!`，并在正文写明 `BREAKING CHANGE: 说明`。

## 示例

```text
feat(mission_manager): 将定位与计圈职责迁移到定位管理

- 任务机不再计算定位门槛和圈次，改为消费定位管理结论
- 新增 /system/localization_mode，保留 MissionState 兼容字段
- 地图质量改由 cone_map_builder 写入 ConeMap.quality_ok
```

```text
fix(cone_map_builder): 修正弱轨迹分离参数注释与实际含义不符

- 说明 separation_ratio 是支持度分离倍数，不是空间距离
- 不改变任何参数值和运行逻辑
```
