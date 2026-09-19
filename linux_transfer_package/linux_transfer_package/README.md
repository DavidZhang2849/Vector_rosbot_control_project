# WPR YOLO Coke Refresh Linux 交付包

本目录包含使用 2026-09-11 Coke 刷新版数据集训练完成的 18 类 YOLO26n 检测模型，以及训练、测试和数据集审计报告。

## 目录

```text
linux_transfer_package/
├── README.md
├── SHA256SUMS
├── weights/
│   └── best.pt
├── config/
│   └── dataset.yaml
└── reports/
    ├── training/
    ├── test/
    └── dataset/
```

- `weights/best.pt`：Linux 推理、验证或目标平台导出使用的最佳权重。
- `config/dataset.yaml`：18 个类别的编号和名称。交付包不含训练图片，不能仅靠此文件重新训练。
- `reports/training/`：训练参数、逐轮指标、曲线和混淆矩阵。
- `reports/test/`：独立测试集曲线、混淆矩阵和预测预览。
- `reports/dataset/`：Coke 刷新数据样例、渲染审计和数据集验证报告。

## 模型信息

- 架构：YOLO26n detect
- 类别数：18
- 输入尺寸：640 × 640
- 训练轮数：50
- 最佳轮次：44
- 训练设备：Apple M4 MPS GPU
- 训练耗时：9,951 秒，约 2 小时 46 分钟
- Python：3.10.19
- PyTorch：2.14.0
- Ultralytics：8.4.143
- `best.pt` SHA-256：`43c10b9c538819b46fe3939c99874e4a7098d3e3a4506874f875509980bb36f7`

在本目录验证模型完整性：

```bash
sha256sum -c SHA256SUMS
```

## 整体指标

| 数据 | Images | Instances | Precision | Recall | mAP50 | mAP50-95 |
|---|---:|---:|---:|---:|---:|---:|
| Validation（最佳训练轮次） | 720 | 1,653 | 0.994 | 0.983 | 0.993 | 0.985 |
| Test | 360 | 785 | 0.993 | 0.991 | 0.993 | 0.981 |

## 测试集每类别指标

| Class | Precision | Recall | mAP50 | mAP50-95 |
|---|---:|---:|---:|---:|
| apple | 0.995 | 1.000 | 0.995 | 0.994 |
| banana | 0.994 | 1.000 | 0.995 | 0.984 |
| beer | 0.994 | 1.000 | 0.995 | 0.980 |
| bleach_cleanser | 0.994 | 1.000 | 0.995 | 0.981 |
| bowl | 0.996 | 1.000 | 0.995 | 0.995 |
| chips_can | 1.000 | 0.988 | 0.995 | 0.973 |
| coke_can | 0.993 | 1.000 | 0.995 | 0.993 |
| cracker_box | 0.994 | 1.000 | 0.995 | 0.992 |
| gelatin_box | 0.977 | 0.998 | 0.993 | 0.978 |
| master_chef_can | 0.993 | 0.957 | 0.975 | 0.973 |
| mustard_bottle | 1.000 | 0.993 | 0.995 | 0.978 |
| pitcher_base | 1.000 | 0.983 | 0.995 | 0.986 |
| potted_meat_can | 0.999 | 1.000 | 0.995 | 0.975 |
| pudding_box | 0.953 | 1.000 | 0.995 | 0.995 |
| sugar_box | 1.000 | 0.966 | 0.975 | 0.961 |
| tomato_soup_can | 1.000 | 0.985 | 0.995 | 0.985 |
| tuna_fish_can | 0.990 | 0.962 | 0.994 | 0.976 |
| windex_bottle | 0.996 | 1.000 | 0.995 | 0.969 |

## 训练参数

```text
model=weights/baseline.pt
data=dataset/dataset.yaml
epochs=50
imgsz=640
batch=8
device=mps
patience=10
seed=2026
name=coke_refresh_mps
```

完整参数见 `reports/training/args.yaml`。

## Linux 使用

先根据 Linux 主机的 NVIDIA 驱动和 CUDA 版本安装匹配的 PyTorch，再安装训练时使用的 Ultralytics 版本：

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install ultralytics==8.4.143
```

NVIDIA GPU 推理示例：

```bash
yolo detect predict \
  model=weights/best.pt \
  source=/path/to/image_or_video \
  imgsz=640 \
  device=0
```

CPU 推理时将 `device=0` 改为 `device=cpu`。

如果目标平台是 NVIDIA Jetson，应在 Jetson 或与目标设备相同的 Linux/CUDA/TensorRT 环境中将 `best.pt` 转换为 TensorRT engine。不要使用在 Mac 上生成的 engine。

模型和报告建议放在 ROS 2 工作区的 `src/` 之外，例如：

```text
~/perception_data/wpr_yolo/
```
