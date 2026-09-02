# Git 工作流

`main` 表示当前可集成版本。每位成员从最新 `main` 创建短期功能分支：

```text
main
 ├─ feature/nav-room-goals
 ├─ feature/object-counter
 └─ feature/pick-place-action
```

经 Pull Request、至少一人 review、构建与对应功能测试后合并。多人需要同时改接口时，先用一个小 PR 合并 `vector_rosbot_interfaces` 的变更，再各自更新分支，能明显减少冲突。

厂商依赖不放在这个 Git 历史里。若上游必须修改，fork 对应仓库，并在 `dependencies.repos` 中将 URL 和 version 指向团队 fork。

