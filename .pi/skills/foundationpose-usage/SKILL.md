---
name: foundationpose-usage
description: 在 robot-perception 中直接使用一次性 robot-recognize-frame0/RecognitionClient.recognize_frame0，或使用 persistent ObjectPoseAdapter.initialize_frame0/read_object_pose 获取 KettleBlack 物体位姿。用户要求 frame0 registration、持续物体位姿或包装现有 FoundationPose 接口时使用。
---

# FoundationPose 两个使用入口

直接调用现有 wrapper，不新增识别、ROS、SE(3) 或 session 适配层。一次性 frame0 与 persistent live session 是两条不同路径。

## 共同前提

Jetson coordinator/native、D435 publisher 和匹配当前 wire schema 的 `fp107_interfaces` 已由部署方启动。当前 KettleBlack 的 D435 publisher、coordinator/native 与 Workstation client 均使用 `ROS_DOMAIN_ID=0`；client 不启动服务或相机，也不控制机器人。

### 相机启动设置

部署方启动或重配 D435 时使用以下 requested profile 和 TF 设置：

```bash
-p publish_tf:=false \
-p rgb_camera.color_profile:=848,480,60 \
-p depth_module.depth_profile:=640,480,60
```

RGB 为 848×480，Depth 为 640×480；60/60 是请求 profile，实际输入率可以波动。两路完整 `CameraInfo` 必须与当前 `kettleblack.json` 的 pinned calibration 匹配，不能只核对分辨率。出现 `full calibration mismatch` 时停止初始化并修正相机配置，不绕过校验。

D435、Jetson coordinator/native 和 Workstation client 使用相同 domain 与 RMW：

```bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

Workstation 另外使用本机 Fast DDS profile；不要把该 Workstation 路径套用到 Jetson：

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/daisy/robot-perception/config/cameras/d435/fastdds_workstation.xml
```

不要修改或停止 domain 0 的 robot/teleop。

在既有容器 `fp_scene03_trt107_isaac_ros32` 内，Jetson coordinator 使用以下 isolated install 和配置，进程以 uid/gid 1000 运行：

```bash
FP107_INSTALL=/home/nvidia/foundationpose/results/object-pose-notf-build-20261126T113142Z-executor/install
source /opt/ros/humble/setup.bash
source /home/nvidia/foundationpose/workspace/install/local_setup.bash
source "$FP107_INSTALL/local_setup.bash"

ros2 launch fp107_object_perception object_perception.launch.py \
  configuration:="$FP107_INSTALL/fp107_object_perception/share/fp107_object_perception/config/kettleblack.json"
```

该配置包含 native `publish_tf=false`。启动上述命令的 shell 同样需要 domain 0 和 Fast DDS 环境；不要启动第二个 D435 或第二个 `/fp107` coordinator。

Mask prompt 有两种显式来源，二选一，没有静默回退。Manual 模式每次初始化使用新 prompt directory，并根据本次 frozen snapshot 提供 box 或 labelled points；旧 snapshot、prompt、mask 和位姿不能作为新测量。Automatic 模式传入本地 Grounding DINO Tiny 配置，worker 在同一张 frozen RGB 上以 color-neutral 查询文本 `kettle.` 检测单个目标壶（object_id 仍为 KettleBlack），把选中的 original-pixel XYXY 直接交给同一 SAM2，不创建或轮询 prompt 文件；机制、资产要求与当前验证结果见「自动 bbox 模式」。

共享构造代码（limits 与 SAM2 配置两种模式相同）：

```python
import os

from robot_perception.object_recognition import Frame0Limits, Sam2Config

limits = Frame0Limits(timeout_s=240.0, mask_timeout_s=120.0, cleanup_timeout_s=15.0)
sam_config = Sam2Config(
    python_executable=os.environ['SAM2_PYTHON'],
    source_dir=os.environ['SAM2_SOURCE'],
    checkpoint=os.environ['SAM2_CHECKPOINT'],
    timeout_s=limits.mask_timeout_s,
)
```

Manual provider（`prompt_dir` 创建时必须尚不存在；服务冻结图像后，根据该目录中的 `snapshot.ppm` 和 `snapshot.json` 创建匹配的 `prompt.json`）：

```python
from pathlib import Path
import tempfile

from robot_perception.object_recognition import CurrentSnapshotPrompt, Sam2Provider

prompt_dir = Path(tempfile.mkdtemp(prefix='fp107-')) / 'prompt'
provider = CurrentSnapshotPrompt(Sam2Provider(sam_config), prompt_dir)
```

Automatic provider（prompt 保持默认 `None`；操作者须先将环境变量 `DETECTOR_MODEL_DIR` 设为已批准的本地 detector 资产目录）：

```python
from robot_perception.object_recognition import GroundingDinoConfig, Sam2Provider

provider = Sam2Provider(sam_config, detector=GroundingDinoConfig(model_dir=os.environ['DETECTOR_MODEL_DIR']))
```

两种 provider 都先于 client 构造：`GroundingDinoConfig` 的本地资产校验与 manual prompt directory 检查在 provider 构造时完成，失败时不存在已创建的 client。下面每个示例在 try/finally 紧邻之前构造 client，并在 finally 中 close。

## 自动 bbox 模式（资产已安装、saved-image 验证通过，live 未验证）

Automatic 模式的链路为：同一份 frozen snapshot RGB（原始分辨率，仅做必要的 BGR→RGB 转换）→ 本地 Grounding DINO Tiny detector（生产查询文本为 color-neutral `kettle.`，object_id 保持 KettleBlack，实际 API 为 Transformers 5.25.0 的 `AutoProcessor` / `AutoModelForZeroShotObjectDetection` / `post_process_grounded_object_detection`，以 `threshold`、`text_threshold` 与 `target_sizes=[(height, width)]` 取回 original-pixel XYXY 与 `text_labels`）→ 保守 candidate 筛选/拒绝 → 唯一 box 作为 `Sam2Prompt` 交给同一 SAM2 在该 frozen RGB 上生成 mask → mask 与同一 frozen RGB-D 进入既有 FoundationPose registration，client/session 契约不变。筛选拒绝零候选、越界或畸形 box、非有限 score、归一化后不精确等于 `kettle` 的 label，以及两两 IoU 未达 `duplicate_iou` 的多个不同候选；任何失败都在 SAM 与 registration 之前报错，不回退 manual，不使用旧图旧框。Detector 模型释放后才构建 SAM2。

`GroundingDinoConfig(model_dir, box_threshold=0.35, text_threshold=0.25, duplicate_iou=0.9)` 的 `model_dir` 必须是已存在的绝对路径本地 HF 目录，含 `config.json`、`preprocessor_config.json`、`tokenizer_config.json`、`model.safetensors` 与 `tokenizer.json` 或 `vocab.txt`，且为 embedded Swin Tiny backbone 的 Grounding DINO Tiny；加载固定 `local_files_only=True`、`trust_remote_code=False` 与 safetensors，不接受 Hub ID，也不下载。三个 threshold 是 provisional defaults，不是校准后的工作点。

依赖与资产已按授权安装到位。SAM2 worker 环境为 `/home/daisy/robot-perception-data/envs/sam3/bin/python`，当前安装 transformers 5.25.0、torch 2.10.0+cu128、torchvision 0.25.0+cu128、numpy 2.5.4、Pillow 13.0.0、safetensors 0.8.0、huggingface-hub 2.4.0、timm 1.0.31；选定 5.25.0 是为避免降级既有 huggingface-hub。官方 `IDEA-Research/grounding-dino-tiny`（revision `a2bb814dd30d776dcf7e30523b00659f4f141c71`）位于 `/home/daisy/robot-perception-data/models/grounding-dino-tiny`，本地加载与推理实际成功。Worker 强制 `USE_HUB_KERNELS=NO`（Transformers 5.25 默认启用 Hub kernels，该显式禁用是必要配置）、`HF_HUB_OFFLINE=1`、`TRANSFORMERS_OFFLINE=1`；processor 与 model 的两次 HF load 均固定 `local_files_only=True`、`trust_remote_code=False`，其中 model weights 为 safetensors；推理为 FP32 CUDA、无 TF32、eager attention。

生产查询已获授权改为 color-neutral `kettle.`：worker 读取 `TARGET_TEXT='kettle'` 并追加句号，object_id、KettleBlack 配置与 mesh/binding 身份不变，selector 规则与阈值 0.35/0.25/0.9 未调。Saved-image 验证已通过：真实公开 `Sam2Provider(snapshot, None, cancellation)` 在保存 snapshot 上返回同帧有效 binary mask，逐张查看 overlay 确认分割目标为壶；合成全黑负样本在 detector selection 处按预期拒绝，未返回 mask。验证只覆盖保存输入，不含 live 路径；数值记录、首轮失败与 query 对照等全部证据见 [KettleBlack 自动 bbox 识别说明](../../../docs/object_recognition/kettleblack_auto_recognition.md)，本 skill 不复制。

结论：automatic 模式已安装并在保存输入上通过 mask 生成与语义目标选择验证，但这是小规模保存图检查，没有 pixel ground truth，不能证明普遍 accuracy、精细像素边界、timing 上界、source freshness、任意摆放或碰撞安全，`kettle` 类别匹配与唯一候选也不认证任意场景中的物体/mesh 身份。Automatic 路径尚未运行 RecognitionClient、完整 recognition、live initialization、FoundationPose pose 或 30 Hz policy，默认 `timeout_s=240` 整体识别预算在该路径下未实测；物理任务成功未验证，live 使用未获授权。Manual 模式保持为已实机验证的方法。

## 一次性 frame0

用于任务初始化或一次静态测量。它执行 snapshot → SAM → registration → drain，返回 `Frame0Result`，不建立 live session。

```python
from robot_perception.object_recognition import RecognitionClient
from robot_perception.object_recognition.ros import RosTransport

client = RecognitionClient(RosTransport(namespace='/fp107'))
try:
    result = client.recognize_frame0('KettleBlack', provider, limits=limits)
    position_xyz_m = result.pose.position
    quaternion_xyzw = result.pose.quaternion_xyzw
finally:
    client.close(timeout=limits.cleanup_timeout_s)
```

不写 Python 时使用 console entry `robot-recognize-frame0`，对应 `robot_perception.object_recognition.frame0.cli:main`：

```bash
robot-recognize-frame0 \
  --namespace /fp107 \
  --prompt-dir "$FP107_PROMPT_DIR" \
  --sam-python "$SAM2_PYTHON" \
  --sam-source "$SAM2_SOURCE" \
  --sam-checkpoint "$SAM2_CHECKPOINT" \
  --timeout 240 --mask-timeout 120 --cleanup-timeout 15
```

`--prompt-dir` 与 `--detector-model-dir` 互斥且必须指定其一。Automatic 模式（已安装、saved-image 验证通过、live 未授权，见上节）：

```bash
robot-recognize-frame0 \
  --namespace /fp107 \
  --detector-model-dir /home/daisy/robot-perception-data/models/grounding-dino-tiny \
  --sam-python "$SAM2_PYTHON" \
  --sam-source "$SAM2_SOURCE" \
  --sam-checkpoint "$SAM2_CHECKPOINT" \
  --timeout 240 --mask-timeout 120 --cleanup-timeout 15
```

自动模式不创建、不等待 prompt 文件，成功 JSON 仍在 cleanup 完成后输出，错误仍返回 exit code 2。不要在 30 Hz rollout 中逐拍调用一次性 registration。

## Persistent live session

用于初始化一次后持续读取当前位姿。`initialize_frame0()` 等 first tracking 到达后返回，session 保持运行；`read_object_pose()` 只读取本地最新 Observation，不触发模型或服务端工作。

```python
from robot_perception.object_recognition import ObjectPoseAdapter, RecognitionClient, RepeatedObservation
from robot_perception.object_recognition.ros import RosTransport

client = RecognitionClient(RosTransport(namespace='/fp107'))
try:
    adapter = ObjectPoseAdapter(client, limits=limits)
    first = adapter.initialize_frame0(provider)
    current = adapter.read_object_pose()  # 可再次消费 first tracking 一次
    position_xyz_m = current.position_xyz_m
    quaternion_xyzw = current.quaternion_xyzw
    sequence = current.sequence
    # 后续每拍继续 read_object_pose()；无新 sequence 时捕获 RepeatedObservation。
    client.reset(first.result.session, timeout=limits.cleanup_timeout_s)
finally:
    client.close(timeout=limits.cleanup_timeout_s)
```

首次 read 之后的成功读取必须有更高 sequence；没有更新时抛 `RepeatedObservation`，未初始化或重测失败时抛 `Unavailable`。不得把这些异常当作返回旧位姿的理由。

## 返回与验证边界

两种路径的 position 单位均为 m，quaternion 均为 `xyzw`，坐标约定为 `base_link` / `original_mesh_origin`，`freshness_verified=False`。物体位姿不是 grasp point、精度认证或运动授权。

最小离线检查：

```bash
PYTHONNOUSERSITE=1 PYTHONPATH=src python3 -B -c \
  'from robot_perception.object_recognition import RecognitionClient, ObjectPoseAdapter, GroundingDinoConfig'
```

若 `tests/` 存在，运行当前 installed-wheel tests；不要恢复已删除测试，不默认执行 300 拍、性能验收、native rebuild 或真实硬件测量。
