# KettleBlack 自动 bbox 识别（Grounding DINO Tiny + SAM2）

本文说明 robot-perception 中 KettleBlack 的自动 bbox 与分割初始化：在同一张 frozen RGB 上用本地 Grounding DINO Tiny 检测目标壶，经保守筛选后由 SAM2 生成 mask，供既有 FoundationPose 接口消费。实际范围仅限这一初始化环节——这不是已验证的通用多物体识别，也不是 live FoundationPose 验证记录；automatic 路径的 live 初始化、完整 recognition、物体位姿与物理任务在本轮均未验证。生产查询文本为 color-neutral `kettle.`，内部 object_id 保持 `KettleBlack`，mesh/binding 身份与配置不变。

## 链路

Automatic 模式与 manual 模式共用同一条 frozen-frame 契约，区别只在 mask prompt 的来源。Manual 模式由操作者查看当次 `snapshot.ppm` 后写入携带相同 frame/hash 的 `prompt.json`；automatic 模式在同一张 frozen RGB 上本地检测，不创建、不等待 prompt 文件，失败即停且不回退 manual。两种模式的每次初始化都获取新的 frozen snapshot 与 session，旧图像、prompt、mask 或位姿不能作为新测量。

```text
frozen snapshot RGB（原始分辨率，仅必要的 BGR→RGB 转换）
  → 本地 Grounding DINO Tiny（查询文本 kettle.）
  → candidate 筛选/拒绝（失败即在 SAM 之前报错）
  → 唯一 original-pixel XYXY 作为 Sam2Prompt
  → 同一 SAM2 在该 frozen RGB 上生成 mask
  → mask 与同一 frozen RGB-D 进入既有 FoundationPose registration
```

最后一段（registration 及之后的 tracking/pose）复用既有 FoundationPose 接口，client/session 契约不变；本轮验证只覆盖到 provider 返回 mask 为止，后半段在 automatic 路径下尚无 live 验证。

## 代码位置与接口

实现集中在 `src/robot_perception/object_recognition/sam2/`，复用既有 worker/IPC/取消/超时/cleanup 机制，无新框架：

- `detector.py`：`TARGET_TEXT = 'kettle'`（worker 读取后追加句号构成 `kettle.`）、`GroundingDinoConfig` 与 `select_box()`。
- `provider.py`：`Sam2Provider(sam_config, detector=GroundingDinoConfig(model_dir=...))`；automatic 要求 `prompt=None`，且只支持 KettleBlack。
- `worker.py`：同一 worker 先运行 detector、释放后再构建 SAM2，detector 失败不会进入 SAM。
- `frame0/cli.py`：`--detector-model-dir` 与 `--prompt-dir` 显式互斥且必须指定其一，automatic 不是默认。

`select_box()` 的筛选规则：候选 box 必须合法且在原图边界内；score 必须有限且在 [0,1]；label 归一化后必须精确等于 `kettle`，`black kettle`、`water pitcher`、`ket`、`KettleBlack` 等非精确 label 均被拒绝；零候选或存在多个 distinct 可信候选都直接报错；只有当所有 eligible pair 的两两 IoU 都不低于 `duplicate_iou` 时才视为同一实例的重复框并取最高分。默认阈值 `box_threshold=0.35`、`text_threshold=0.25`、`duplicate_iou=0.9` 是 provisional defaults，不是校准后的工作点，也不构成准确率或实例身份保证。`GroundingDinoConfig` 在构造时完成本地资产校验（已存在的绝对路径目录、必需文件齐备、embedded Swin Tiny backbone），失败时不存在已创建的 client。

构造顺序保持 provider 及其本地校验先于 client，client 在 try/finally 中关闭：

```python
import os

from robot_perception.object_recognition import (
    Frame0Limits, GroundingDinoConfig, RecognitionClient, Sam2Config, Sam2Provider,
)
from robot_perception.object_recognition.ros import RosTransport

limits = Frame0Limits(timeout_s=240.0, mask_timeout_s=120.0, cleanup_timeout_s=15.0)
sam_config = Sam2Config(
    python_executable=os.environ['SAM2_PYTHON'],
    source_dir=os.environ['SAM2_SOURCE'],
    checkpoint=os.environ['SAM2_CHECKPOINT'],
    timeout_s=limits.mask_timeout_s,
)
provider = Sam2Provider(sam_config, detector=GroundingDinoConfig(model_dir=os.environ['DETECTOR_MODEL_DIR']))
client = RecognitionClient(RosTransport(namespace='/fp107'))
try:
    result = client.recognize_frame0('KettleBlack', provider, limits=limits)
finally:
    client.close(timeout=limits.cleanup_timeout_s)
```

不写 Python 时使用 console entry `robot-recognize-frame0`：

```bash
robot-recognize-frame0 \
  --namespace /fp107 \
  --detector-model-dir /home/daisy/robot-perception-data/models/grounding-dino-tiny \
  --sam-python "$SAM2_PYTHON" \
  --sam-source "$SAM2_SOURCE" \
  --sam-checkpoint "$SAM2_CHECKPOINT" \
  --timeout 240 --mask-timeout 120 --cleanup-timeout 15
```

## 依赖与资产

SAM2 worker Python 为 `/home/daisy/robot-perception-data/envs/sam3/bin/python`，当前安装 Transformers 5.25.0、torch 2.10.0+cu128、torchvision 0.25.0+cu128；实际 API 为 `AutoProcessor` / `AutoModelForZeroShotObjectDetection` / `post_process_grounded_object_detection`，以 `threshold`、`text_threshold`、`target_sizes=[(height, width)]` 取回 original-pixel XYXY 与 `text_labels`。Detector 资产为官方 `IDEA-Research/grounding-dino-tiny`（revision `a2bb814dd30d776dcf7e30523b00659f4f141c71`）的本地目录 `/home/daisy/robot-perception-data/models/grounding-dino-tiny`；SAM2 source/checkpoint 仍为 `/home/daisy/robot-perception-data/models/sam2` 与其 `checkpoints/sam2.1_hiera_large.pt`。加载固定 local-only（`local_files_only=True`、`HF_HUB_OFFLINE=1`、`TRANSFORMERS_OFFLINE=1`）、`trust_remote_code=False`、safetensors；推理为 FP32 CUDA、无 TF32、eager attention，并显式 `USE_HUB_KERNELS=NO`（Transformers 5.25 默认启用 Hub kernels，该禁用是必要配置）。完整的 ROS、相机与硬件流程见 [FoundationPose 使用 skill](../../.pi/skills/foundationpose-usage/SKILL.md)，本文不复制。

## Query 对照（固定保存图上的 detector-only 比较）

下图是同一张旧保存图在三种查询下的 detector-only 结果。Yellow 为对应 query 的完整短语检测框，cyan 为历史 manual 框（仅供比较，不参与推理）：`black kettle.` 选中了剪刀，`kettle.` 与 `water pitcher.` 选中目标壶。

![三种查询在同一张保存图上的检测框对比](assets/kettleblack_auto_recognition/input-2-queries.png)

固定三张旧保存图加一张全黑 synthetic，每个查询各做一次 detector-only forward，共 12 次，结果按 `query-comparison/results.json` 核对：

| Query | 三张真实图选中目标壶 | 全黑 synthetic |
|---|---|---|
| `black kettle.` | 1/3 | 误报（接受接近全帧的 box） |
| `kettle.` | 3/3 | 零候选，正确拒绝 |
| `water pitcher.` | 3/3 | 误报 |

这只说明 query 措辞在这批输入上影响检测结果：本轮未独立操纵实物颜色、裁切或场景上下文，不能归结为纯颜色机制；detector score 不作为实例认证。这些是复用模型的 warm detector-only forward（单次约 0.14–0.45 s，共享一次模型加载），不是完整识别时延，也不经过 SAM2/provider。

## Saved-image provider 验证（生产 query）

生产 query 改为 `kettle.` 后，在同样三张保存图与一张全黑 synthetic 上做了四次真实公开 `Sam2Provider(snapshot, None, cancellation)` 调用，结果按 `kettle-query-validation-20261202T041705Z/results.json` 核对。下图中 green 来自本次 provider 实际返回的 SAM2 mask，不是历史 mask 或 detector 框：目标壶的壶盖、壶身与手柄被覆盖，剪刀与机器人手未被选入；第三张可见手柄开口保持 background。两张图都是旧保存图的离线重放，不是 live capture，也不是 FoundationPose 位姿结果。

![保存图 2：生产 query 下 provider 返回的实际 mask](assets/kettleblack_auto_recognition/input-2-overlay.png)

![保存图 3：生产 query 下 provider 返回的实际 mask](assets/kettleblack_auto_recognition/input-3-overlay.png)

三次成功调用的 provider 全程耗时为 6.0230 / 5.9874 / 6.0592 s；synthetic 负例 4.5009 s 在 detector selection 处按预期拒绝（`Grounding DINO found no eligible kettle candidate`），未返回 mask，不计为 segmentation success。耗时包含新 worker、detector/SAM2 加载与正常 cleanup，不含外层 evaluator 启动与图像读写，未清 OS file cache；它们是 provider 级耗时，不是完整 recognition、registration 或 pose 时间，默认 120 s mask 预算与尚未实测的 240 s 完整 recognition 预算不能混淆。返回 mask 为同帧 480×848 `mono8` 二值图（值域 {0,255}），前景像素数 29512 / 29483 / 32448 仅作记录，不是质量指标。

## 验证状态与边界

静态与 CPU 检查（AST 解析、无副作用 import、`--help`、object_recognition suite 28 passed 与 5 个 opt-in ROS skipped）与真实 GPU saved-provider 验证是两类证据，互不替代；本轮无独立 review。没有 pixel ground truth；这批相关保存图加一张 synthetic negative 的小规模结果不证明一般 accuracy、精细像素边界、source freshness、任意摆放或碰撞安全，`kettle` 类别匹配与唯一候选也不认证任意场景中的物体或 mesh 身份。Automatic 路径的 live 初始化、RecognitionClient/完整 recognition、FoundationPose pose、30 Hz policy 与物理任务成功均未验证，live 使用需单独授权；本文不构成任何设备、运动或服务授权。

## 证据位置

完整原始 JSON、逐输入日志、mask 与 overlay 保留在本机结果目录 `/home/daisy/robot-perception-data/results/kettleblack-autobox-saved-20261202T032900Z/`（`query-comparison/` 与 `kettle-query-validation-20261202T041705Z/`），不随 repo 发布。repo 内仅保留上述三张插图，使 clone 后的文档仍可阅读；不新增 provenance/hash/manifest 机制。
