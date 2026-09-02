# vector_rosbot_diagnostics

这个包不修复问题，只告诉新成员系统还缺什么。它检查配置中的话题和 TF，并发布 `/vector/diagnostics`。

```bash
ros2 service call /vector/diagnostics/check_now std_srvs/srv/Trigger "{}"
```

进入新开发阶段时更新 `config/diagnostics.yaml`。例如先做基础题时可以暂时移除机械臂 TF，但准备抓取前必须恢复检查。

