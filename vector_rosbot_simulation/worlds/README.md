# Competition worlds

群文件中的预发/正式 world 和模型可能较大或受分发限制，因此不直接提交。推荐：

1. 将本机 world 放到一个明确目录。
2. 通过 launch 参数传入绝对路径：

```bash
ros2 launch vector_rosbot_simulation rosbot_simulation.launch.py \
  gz_world:=/absolute/path/to/competition_world.sdf
```

3. 若团队确认文件可再分发且体积较小，再提交；大资源使用 Git LFS 或发布附件。
4. 正式 world 的物体位置不能写进源码。

