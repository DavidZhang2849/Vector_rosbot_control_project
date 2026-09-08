# vector_rosbot_description

ROSbot XL 与 OpenMANIPULATOR-X 的主体模型继续来自厂商包。本包只保存团队测量的安装关系，例如新增 RGB-D 相机、TCP 或传感器支架。

`sensor_frames.urdf.xacro` 是示例 macro，默认不会启动。原因是错误的静态 TF 比没有 TF 更危险：视觉目标会产生稳定但错误的抓取偏移。

接入步骤：

1. 在最终整机 Xacro 中 include 此文件并调用 macro。
2. 把示例 xyz/rpy 换成测量或标定值。
3. 确保同一 child frame 只有一个发布者。
4. 用 `view_frames` 和已知点验证 camera → base → map。

