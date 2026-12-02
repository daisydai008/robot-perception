"""Local Grounding DINO Tiny settings and conservative single-target selection.

Inference targets Transformers 5.25.0; no model/numerical imports on the host.
Thresholds are provisional, not calibrated or proof of KettleBlack identity.
"""
from dataclasses import dataclass
import json
import math
from pathlib import Path

TARGET_TEXT = 'kettle'


@dataclass(frozen=True)
class GroundingDinoConfig:
    """Explicit HF-format Tiny directory, never a Hub ID or downloadable asset.

    Requires config/processor/tokenizer files and a single model.safetensors.
    The only supported object_id is KettleBlack, queried as color-neutral 'kettle.'.
    Near-identical boxes collapse only when EVERY eligible pair has IoU >= .9;
    otherwise initialization fails instead of selecting an arbitrary instance.
    """
    model_dir: str
    box_threshold: float = 0.35
    text_threshold: float = 0.25
    duplicate_iou: float = 0.9

    def __post_init__(self):
        for name in ('box_threshold', 'text_threshold', 'duplicate_iou'):
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(value) or not 0 < value <= 1:
                raise ValueError(f'{name} must be finite and in (0, 1]')
        root = Path(self.model_dir)
        if not root.is_absolute() or not root.is_dir():
            raise ValueError('Grounding DINO model_dir must be an existing absolute local directory')
        for name in ('config.json', 'preprocessor_config.json', 'tokenizer_config.json',
                     'model.safetensors'):
            if not (root / name).is_file():
                raise ValueError(f'Grounding DINO local asset missing: {root / name}')
        if not any((root / name).is_file() for name in ('tokenizer.json', 'vocab.txt')):
            raise ValueError('Grounding DINO local tokenizer.json or vocab.txt is required')
        config = json.loads((root / 'config.json').read_text())
        if not isinstance(config, dict):
            raise ValueError('Grounding DINO config.json must contain an object')
        backbone = config.get('backbone_config')
        # Official Tiny config omits embed_dim: SwinConfig's default is 96.
        if (config.get('model_type') != 'grounding-dino' or not isinstance(backbone, dict) or
                backbone.get('model_type') != 'swin' or backbone.get('embed_dim', 96) != 96 or
                backbone.get('depths') != [2, 2, 6, 2] or
                config.get('use_pretrained_backbone', False) or config.get('use_timm_backbone', False)):
            raise ValueError('local assets must be HF Grounding DINO Tiny with an embedded Swin Tiny backbone')


def select_box(boxes, scores, labels, width, height, config):
    """Select one original-pixel XYXY box; reject malformed or ambiguous output.

    Transformers' text_threshold controls decoded tokens. Require exactly the
    color-neutral 'kettle' label, not an object_id or a broader phrase/alias.
    All returned coordinates/scores must be valid, even for filtered candidates.
    No clipping, normalized-coordinate inference, or box/instance repair.
    """
    from .provider import Sam2Prompt

    if not len(boxes) == len(scores) == len(labels):
        raise ValueError('Grounding DINO candidate counts differ')
    eligible = []
    for box, score, label in zip(boxes, scores, labels):
        box = tuple(box)
        Sam2Prompt(box=box).validate(width, height)
        if type(score) not in (int, float) or not math.isfinite(score) or not 0 <= score <= 1:
            raise ValueError('Grounding DINO score must be finite and in [0, 1]')
        if not isinstance(label, str):
            raise ValueError('Grounding DINO decoded label must be text')
        if score >= config.box_threshold and ' '.join(label.lower().strip(' .').split()) == TARGET_TEXT:
            eligible.append((score, box))
    if not eligible:
        raise ValueError('Grounding DINO found no eligible kettle candidate')

    def iou(a, b):
        intersection = max(0, min(a[2], b[2]) - max(a[0], b[0])) * max(
            0, min(a[3], b[3]) - max(a[1], b[1]))
        area = lambda box: (box[2] - box[0]) * (box[3] - box[1])
        return intersection / (area(a) + area(b) - intersection)

    for index, (_, box) in enumerate(eligible):
        if any(iou(box, other) < config.duplicate_iou for _, other in eligible[:index]):
            raise ValueError('Grounding DINO found multiple distinct credible kettle candidates')
    # Only equivalent duplicate boxes remain, not a choice among distinct objects.
    return max(eligible, key=lambda candidate: candidate[0])[1]
