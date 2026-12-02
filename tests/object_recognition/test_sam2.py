"""Public providers and the real worker entry point; only model/CUDA dependencies are fake."""
from dataclasses import asdict, replace
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

from robot_perception.object_recognition import (
    Cancelled, CurrentSnapshotPrompt, Frame0Limits, GroundingDinoConfig, ObjectPoseAdapter,
    RecognitionClient, RecognitionError, Sam2Config, Sam2Prompt, Sam2Provider,
)
from robot_perception.object_recognition.sam2.detector import select_box
from robot_perception.object_recognition.types import Cancellation
from .object_recognition_support import FRAME, SNAPSHOT, PersistentTransport, mask_provider

PROMPT = Sam2Prompt(box=(0, 0, 3, 3), points=((.25, 1.5), (2, 2)), labels=(1, 0))
HOLE_MASK = b'\xff'*4 + b'\x00' + b'\xff'*4
REAL_POPEN = subprocess.Popen
FAKE_TORCH = '''
from contextlib import nullcontext
from types import SimpleNamespace as NS
cuda = NS(is_available=lambda: True, empty_cache=lambda: None)
float32 = 'float32'
backends = NS(cuda=NS(matmul=NS(allow_tf32=True)), cudnn=NS(allow_tf32=True))
inference_mode = nullcontext
'''
FAKE_PREDICTOR = '''
import json, os, signal, time
from pathlib import Path
import numpy as np
ROOT = Path(__file__).parent.parent
class SAM2ImagePredictor:
    def __init__(self, model, **kwargs):
        assert kwargs == dict(max_hole_area=0, max_sprinkle_area=0)
    def set_image(self, image):
        self.image = image
    def predict(self, **kwargs):
        record = dict(image=self.image.tolist(), writable=self.image.flags.writeable,
                      contiguous=self.image.flags.c_contiguous,
                      kwargs={k: v.tolist() if isinstance(v, np.ndarray) else v for k,v in kwargs.items()},
                      environment=dict(os.environ))
        (ROOT/'evidence.json').write_text(json.dumps(record))
        if (ROOT/'hang').exists():
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
            (ROOT/'ready').write_text(str(os.getpid()))
            time.sleep(60)
        mask = np.ones((1, *self.image.shape[:2]), dtype=np.uint8)
        mask[0, 1, 1] = 0
        return mask, np.array([.9]), None
'''
# Extend the existing worker fixture only: strict 5.25.0 call signatures, not
# inference evidence. No tokenizer, detector algorithm or torch tensor emulation.
FAKE_TRANSFORMERS = '''
import json, os, signal, time
from pathlib import Path
from unittest.mock import Mock
import torch
ROOT = Path(__file__).parent
class Inputs(dict):
    input_ids = (1, 2)
    def to(self, device):
        assert device == 'cuda'
        return self
class AutoProcessor:
    @classmethod
    def from_pretrained(cls, path, *, local_files_only, trust_remote_code):
        assert Path(path) == ROOT/'detector'
        assert local_files_only and not trust_remote_code
        return cls()
    def __call__(self, *, images, text, return_tensors, input_data_format):
        assert text == 'kettle.' and return_tensors == 'pt'
        assert input_data_format == 'channels_last'
        self.image = images
        return Inputs(input_ids=Inputs.input_ids)
    def post_process_grounded_object_detection(self, outputs, input_ids, *, threshold,
                                               text_threshold, target_sizes):
        assert input_ids == Inputs.input_ids
        (ROOT/'detector-evidence.json').write_text(json.dumps(dict(
            image=self.image.tolist(), text='kettle.', target_sizes=target_sizes,
            box_threshold=threshold, text_threshold=text_threshold)))
        value = json.loads((ROOT/'detections.json').read_text())
        result = dict(text_labels=value['labels'])
        for key in ('boxes', 'scores'):
            result[key] = Mock()
            result[key].detach.return_value.cpu.return_value.tolist.return_value = value[key]
        return [result]
class AutoModelForZeroShotObjectDetection:
    @classmethod
    def from_pretrained(cls, path, *, local_files_only, trust_remote_code, use_safetensors,
                        dtype, use_kernels, attn_implementation):
        assert Path(path) == ROOT/'detector'
        assert local_files_only and not trust_remote_code and use_safetensors
        assert dtype == torch.float32 and use_kernels is False
        assert attn_implementation == 'eager' and os.environ['USE_HUB_KERNELS'] == 'NO'
        assert not torch.backends.cuda.matmul.allow_tf32 and not torch.backends.cudnn.allow_tf32
        return cls()
    def to(self, *, device, dtype):
        assert device == 'cuda' and dtype == torch.float32
        return self
    def eval(self): pass
    def __call__(self, **inputs):
        if (ROOT/'detector-hang').exists():
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
            (ROOT/'ready').write_text(str(os.getpid()))
            time.sleep(60)
        return object()
    def __del__(self): (ROOT/'detector-released').touch()
'''


class Sam2Tests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='sam2-public-')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        files = {
            'sam2/__init__.py': '',
            'sam2/configs/sam2.1/sam2.1_hiera_l.yaml': 'synthetic config',
            'checkpoint': 'synthetic weights',
            'torch.py': FAKE_TORCH,
            'sam2/build_sam.py': 'def build_sam2(*args, **kwargs): return object()\n',
            'sam2/sam2_image_predictor.py': FAKE_PREDICTOR,
        }
        for name, text in files.items():
            path = self.root/name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text)
        self.config = Sam2Config(sys.executable, str(self.root), str(self.root/'checkpoint'),
                                timeout_s=3, terminate_grace_s=.05, reap_timeout_s=.5)
        self.provider = Sam2Provider(self.config)
        self.children = []
        def spawn(*args, **kwargs):
            process = REAL_POPEN(*args, **kwargs)
            self.children.append(process)
            return process
        self.popen = patch('robot_perception.object_recognition.sam2.provider.subprocess.Popen', side_effect=spawn)
        self.popen.start()
        self.addCleanup(self.popen.stop)
        self.addCleanup(self.check_reaped)

    def check_reaped(self):
        for child in self.children:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=2)
                self.fail('provider leaked an owned child')
            with self.assertRaises(ChildProcessError): os.waitpid(child.pid, os.WNOHANG)
            self.assertTrue(all(stream.closed for stream in (child.stdin, child.stdout, child.stderr)))

    def token(self): return Cancellation(time.monotonic_ns()+5_000_000_000)

    def automatic(self):
        root = self.root/'detector'
        root.mkdir(exist_ok=True)
        (root/'config.json').write_text(json.dumps(dict(model_type='grounding-dino',
            backbone_config=dict(model_type='swin', embed_dim=96, depths=[2,2,6,2]))))
        for name in ('preprocessor_config.json', 'tokenizer_config.json', 'tokenizer.json', 'model.safetensors'):
            (root/name).write_text('synthetic asset')
        (self.root/'transformers.py').write_text(FAKE_TRANSFORMERS)
        self.detections()
        (self.root/'sam2/build_sam.py').write_text('''
from pathlib import Path
ROOT = Path(__file__).parent.parent
def build_sam2(*args, **kwargs):
    assert (ROOT/'detector-released').exists(), 'SAM allocated before detector release'
    (ROOT/'sam-built').touch()
    return object()
''')
        return Sam2Provider(self.config, detector=GroundingDinoConfig(str(root)))

    def detections(self, boxes=((0, 0, 3, 3),), scores=(.8,), labels=('kettle',)):
        (self.root/'detections.json').write_text(json.dumps(dict(boxes=boxes, scores=scores, labels=labels)))

    def test_selector_filters_and_rejects_without_arbitrary_instance_selection(self):
        config = self.automatic().detector
        self.assertEqual(select_box([[0,0,3,3]], [.8], ['  Kettle.  '], 3, 3, config), (0,0,3,3))
        self.assertEqual(select_box([[0,0,3,3], [.01,0,3,3]], [.8,.9],
                                   ['kettle']*2, 3, 3, config), (.01,0,3,3))
        self.assertEqual(select_box([[0,0,1,1], [1,1,3,3]], [.34,.8],
                                   ['kettle']*2, 3, 3, config), (1,1,3,3))
        cases = [
            ([], [], []),
            ([[0,0,3,3]], [.34], ['kettle']),
            ([[0,0,3,3]], [.9], ['black kettle']),
            ([[0,0,3,3]], [.9], ['water pitcher']),
            ([[0,0,3,3]], [.9], ['ket']),
            ([[0,0,3,3]], [.9], ['black']),
            ([[0,0,3,3]], [.9], ['KettleBlack']),
            ([[0,0,3,3]], [.9], [None]),
            ([[0,0,1,1], [2,2,3,3]], [.8,.99], ['kettle']*2),
            ([[0,0,3,3], [.4,0,3,3]], [.8,.9], ['kettle']*2),
            # A-B and B-C are duplicates, but A-C are not: no transitive collapse.
            ([[0,0,2.5,3], [.1,0,2.6,3], [.2,0,2.7,3]], [.8,.9,.85], ['kettle']*3),
            ([[0,0,3,3]], [], ['kettle']),
        ]
        for box in ([0,0,0,1], [2,0,1,1], [-.1,0,3,3], [0,0,3.01,3],
                    [0,0,3,3.01], [0,0,float('nan'),3], [0,0,float('inf'),3],
                    [0,0,'3',3], [0,0,True,3], [0,0,3]):
            cases.append(([box], [.9], ['kettle']))
        for score in (float('nan'), float('inf'), -.1, 1.1, True, '0.9'):
            cases.append(([[0,0,3,3]], [score], ['kettle']))
        for boxes, scores, labels in cases:
            with self.subTest(boxes=boxes, scores=scores, labels=labels), self.assertRaises(ValueError):
                select_box(boxes, scores, labels, 3, 3, config)
        for name in ('box_threshold', 'text_threshold', 'duplicate_iou'):
            for value in (0, 1.1, float('nan'), True):
                with self.assertRaises(ValueError): replace(config, **{name: value})

    def test_automatic_worker_uses_same_original_rgb_and_no_prompt_files(self):
        provider = self.automatic()
        # Nonsquare frame and fractional coordinates distinguish WH/HW, XYXY,
        # normalized/model pixels, channel order and accidental snapshot reuse.
        for index, encoding in enumerate(('rgb8', 'bgr8')):
            snapshot = replace(SNAPSHOT, frame=replace(FRAME, rgb_encoding=encoding,
                frame_token=f'auto-{index}', width=5, height=3, rgb_step=15),
                data=bytes(range(index, index+45)))
            box = (.5 + index*.25, .25, 4.5, 2.75)
            self.detections(boxes=(box,))
            with patch('robot_perception.object_recognition.sam2.prompt.CurrentSnapshotPrompt',
                       side_effect=AssertionError('automatic mode must not use a prompt directory')):
                result = provider(snapshot, None, self.token())
            self.assertIs(result.frame, snapshot.frame)
            self.assertEqual(result.data, b'\xff'*6+b'\x00'+b'\xff'*8)
            sam = json.loads((self.root/'evidence.json').read_text())
            detector = json.loads((self.root/'detector-evidence.json').read_text())
            self.assertEqual(sam['image'], detector['image'])
            expected_rgb = snapshot.data if encoding == 'rgb8' else b''.join(
                snapshot.data[i:i+3][::-1] for i in range(0, 45, 3))
            self.assertEqual(bytes(channel for row in sam['image'] for pixel in row for channel in pixel), expected_rgb)
            self.assertEqual(detector['text'], 'kettle.')
            self.assertEqual(snapshot.frame.session.object_id, 'KettleBlack')
            self.assertEqual(detector['target_sizes'], [[3,5]])
            self.assertEqual((detector['box_threshold'], detector['text_threshold']), (.35,.25))
            self.assertEqual(sam['kwargs']['box'], list(box))
            self.assertIsNone(sam['kwargs']['point_coords'])
            self.assertTrue((self.root/'detector-released').exists())
            (self.root/'detector-released').unlink()
        self.assertFalse(list(self.root.rglob('prompt.json')))
        self.assertFalse(list(self.root.rglob('snapshot.ppm')))
        self.assertFalse(list(self.root.rglob('snapshot.json')))
        self.assertEqual(len(self.children), 2)

    def test_automatic_rejection_never_constructs_sam_or_falls_back(self):
        provider = self.automatic()
        for boxes, scores, labels, error in (
            ([], [], [], 'no eligible kettle candidate'),
            ([[0,0,1,1], [2,2,3,3]], [.9,.8], ['kettle']*2, 'multiple distinct credible kettle candidates'),
            ([[0,0,4,3]], [.9], ['kettle'], 'inside original'),
        ):
            self.detections(boxes, scores, labels)
            with self.assertRaisesRegex(RecognitionError, error): provider(SNAPSHOT, None, self.token())
            self.assertFalse((self.root/'sam-built').exists())
            self.assertFalse((self.root/'evidence.json').exists())
        with self.assertRaisesRegex(RecognitionError, 'prompt=None'): provider(SNAPSHOT, PROMPT, self.token())
        wrong = replace(SNAPSHOT, frame=replace(FRAME, session=replace(FRAME.session, object_id='Other')))
        with self.assertRaisesRegex(RecognitionError, 'only KettleBlack'): provider(wrong, None, self.token())
        canceled = self.token(); canceled.cancel()
        with self.assertRaises(Cancelled): provider(SNAPSHOT, None, canceled)
        self.assertEqual(len(self.children), 3)

    def test_automatic_assets_and_missing_dependency_fail_explicitly(self):
        for path in ('relative', str(self.root/'missing')):
            with self.assertRaisesRegex(ValueError, 'absolute local directory'): GroundingDinoConfig(path)
        provider = self.automatic()
        (self.root/'transformers.py').write_text('raise ImportError("synthetic missing dependency")\n')
        with self.assertRaisesRegex(RecognitionError, 'requires Transformers 5.25.0'):
            provider(SNAPSHOT, None, self.token())
        self.assertFalse((self.root/'sam-built').exists())
        # Validate again inside the worker if assets disappear after construction.
        (self.root/'detector/model.safetensors').unlink()
        with self.assertRaisesRegex(ValueError, 'local asset missing'): GroundingDinoConfig(provider.detector.model_dir)
        with self.assertRaisesRegex(RecognitionError, 'local asset missing'): provider(SNAPSHOT, None, self.token())
        self.assertFalse((self.root/'sam-built').exists())
        provider = self.automatic()
        (self.root/'detector/config.json').write_text('{"model_type":"other"}')
        with self.assertRaisesRegex(ValueError, 'Grounding DINO Tiny'): GroundingDinoConfig(provider.detector.model_dir)

    def test_official_tiny_config_may_omit_default_swin_embed_dim(self):
        config = self.automatic().detector
        path = Path(config.model_dir)/'config.json'
        values = json.loads(path.read_text())
        del values['backbone_config']['embed_dim']
        path.write_text(json.dumps(values))
        self.assertEqual(GroundingDinoConfig(config.model_dir), config)
        values['backbone_config']['embed_dim'] = 128
        path.write_text(json.dumps(values))
        with self.assertRaisesRegex(ValueError, 'Grounding DINO Tiny'):
            GroundingDinoConfig(config.model_dir)

    def test_automatic_retains_binary_nonempty_single_original_shape_mask_checks(self):
        provider = self.automatic()
        for mask, error in (('np.zeros((1, 3, 3))', 'empty mask'),
                            ('np.ones((2, 3, 3))', 'wrong shape or multiple'),
                            ('np.ones((1, 2, 3))', 'wrong shape or multiple'),
                            ('np.full((1, 3, 3), .5)', 'nonbinary/nonfinite'),
                            ('np.full((1, 3, 3), np.nan)', 'nonbinary/nonfinite')):
            (self.root/'sam2/sam2_image_predictor.py').write_text(
                FAKE_PREDICTOR.replace('return mask,', f'return {mask},'))
            with self.subTest(mask=mask), self.assertRaisesRegex(RecognitionError, error):
                provider(SNAPSHOT, None, self.token())

    def test_automatic_has_no_cpu_fallback(self):
        provider = self.automatic()
        (self.root/'torch.py').write_text(FAKE_TORCH.replace('is_available=lambda: True', 'is_available=lambda: False'))
        with self.assertRaisesRegex(RecognitionError, 'no CUDA device; no CPU fallback'):
            provider(SNAPSHOT, None, self.token())
        self.assertFalse((self.root/'detector-evidence.json').exists())
        self.assertFalse((self.root/'sam-built').exists())

    def test_automatic_provider_directly_serves_one_shot_and_persistent_initialization(self):
        from .test_frame0 import Frame0Transport
        provider = self.automatic()
        for persistent in (False, True):
            transport = PersistentTransport() if persistent else Frame0Transport()
            client = RecognitionClient(transport)
            limits = Frame0Limits(5., 3., 1.)
            try:
                if persistent:
                    adapter = ObjectPoseAdapter(client, limits=limits)
                    first = adapter.initialize_frame0(provider)
                    self.assertEqual(adapter.read_object_pose(), first)
                    client.reset(first.result.session, timeout=1.)
                else:
                    result = client.recognize_frame0('KettleBlack', provider, limits=limits)
                    self.assertEqual(result.frame, transport.snapshot.frame)
                self.assertEqual(transport.masks[0].data, HOLE_MASK)
                self.assertIs(transport.masks[0].frame, transport.snapshot.frame)
            finally:
                client.close(timeout=1.)
        self.assertFalse(list(self.root.rglob('prompt.json')))

    def test_current_snapshot_prompt_binds_exact_frame_and_exports_rgb(self):
        provider = Mock(side_effect=mask_provider)
        for encoding, wrong_frame in (('rgb8', False), ('bgr8', False), ('rgb8', True)):
            with self.subTest(encoding=encoding, wrong_frame=wrong_frame):
                path = self.root/f'{encoding}-{wrong_frame}'
                prompted = CurrentSnapshotPrompt(provider, path)
                snapshot = replace(SNAPSHOT, frame=replace(FRAME, rgb_encoding=encoding))
                outcome, token = [], self.token()
                def run():
                    try: outcome.append(prompted(snapshot, None, token))
                    except Exception as exc: outcome.append(exc)
                thread = threading.Thread(target=run)
                thread.start()
                try:
                    deadline = time.monotonic()+1
                    while not (path/'snapshot.json').exists() and time.monotonic()<deadline: time.sleep(.005)
                    value = json.loads((path/'snapshot.json').read_text())
                    self.assertEqual(value, dict(frame=asdict(snapshot.frame),
                        rgb_sha256=hashlib.sha256(snapshot.data).hexdigest()))
                    expected = snapshot.data if encoding == 'rgb8' else b''.join(
                        snapshot.data[i:i+3][::-1] for i in range(0,27,3))
                    self.assertEqual((path/'snapshot.ppm').read_bytes(), b'P6\n3 3\n255\n'+expected)
                    value['prompt'] = asdict(PROMPT)
                    if wrong_frame: value['frame']['frame_token'] = 'previous-frame'
                    temporary = path/'prompt.tmp'
                    temporary.write_text(json.dumps(value)); temporary.rename(path/'prompt.json')
                    thread.join(1)
                    self.assertFalse(thread.is_alive())
                    if wrong_frame:
                        self.assertIsInstance(outcome[0], ValueError)
                    else:
                        self.assertIs(outcome[0].frame, snapshot.frame)
                        self.assertEqual(provider.call_args.args[:2], (snapshot, PROMPT))
                finally:
                    token.cancel(); thread.join(1)
        self.assertEqual(provider.call_count, 2)

    def test_real_worker_preserves_identity_shape_holes_channels_and_pixel_points(self):
        for encoding in ('rgb8', 'bgr8'):
            snapshot = replace(SNAPSHOT, frame=replace(FRAME, rgb_encoding=encoding, frame_token=encoding))
            result = self.provider(snapshot, PROMPT, self.token())
            self.assertIs(result.frame, snapshot.frame)
            self.assertEqual((result.data, result.encoding, result.step), (HOLE_MASK, 'mono8', 3))
            record = json.loads((self.root/'evidence.json').read_text())
            self.assertEqual(record['image'][0][0], [0,1,2] if encoding == 'rgb8' else [2,1,0])
            self.assertTrue(record['writable'] and record['contiguous'])
            self.assertEqual(record['kwargs'], dict(point_coords=[[.25,1.5],[2,2]], point_labels=[1,0],
                box=[0,0,3,3], multimask_output=False, return_logits=False, normalize_coords=True))
            self.check_reaped()
        self.assertEqual(len(self.children), 2)

    def test_cancel_and_timeout_reap_owned_child_without_touching_other_process(self):
        self.check_cancel_and_timeout(self.provider, PROMPT, 'hang')

    def test_automatic_detector_cancel_and_timeout_reap_without_sam_or_other_process_kill(self):
        self.check_cancel_and_timeout(self.automatic(), None, 'detector-hang')
        self.assertFalse((self.root/'sam-built').exists())
        self.assertFalse((self.root/'evidence.json').exists())

    def check_cancel_and_timeout(self, provider, prompt, marker):
        (self.root/marker).touch()
        other = REAL_POPEN([sys.executable, '-c', 'import time; time.sleep(60)'])
        try:
            token, outcome = self.token(), []
            def run():
                try: outcome.append(provider(SNAPSHOT, prompt, token))
                except Exception as exc: outcome.append(exc)
            thread = threading.Thread(target=run)
            thread.start()
            try:
                deadline = time.monotonic()+2
                while not (self.root/'ready').exists() and time.monotonic()<deadline: time.sleep(.005)
                self.assertTrue((self.root/'ready').exists())
                start = time.monotonic()
                token.cancel(); thread.join(1.5)
                self.assertFalse(thread.is_alive())
                self.assertLess(time.monotonic()-start, 1.5)
                self.assertIsInstance(outcome[0], Cancelled)
                self.assertEqual(self.children[0].returncode, -signal.SIGKILL)
            finally:
                token.cancel(); thread.join(2)
            provider = Sam2Provider(replace(self.config, timeout_s=.3), detector=provider.detector)
            start = time.monotonic()
            with self.assertRaisesRegex(RecognitionError, 'deadline'): provider(SNAPSHOT, prompt, self.token())
            self.assertLess(time.monotonic()-start, 1.5)
            self.check_reaped()
            self.assertIsNone(other.poll())
        finally:
            other.terminate(); other.wait(timeout=2)

    def test_invalid_inputs_never_spawn_and_worker_environment_is_isolated(self):
        for snapshot, prompt in ((replace(SNAPSHOT, data=b'bad'), PROMPT), (SNAPSHOT, Sam2Prompt())):
            with self.assertRaises(RecognitionError): self.provider(snapshot, prompt, self.token())
        canceled = self.token(); canceled.cancel()
        with self.assertRaises(Cancelled): self.provider(SNAPSHOT, PROMPT, canceled)
        self.assertEqual(self.children, [])
        with patch.dict(os.environ, PYTHONPATH='/ros/python3.10', PYTHONHOME='/bad',
                        NVIDIA_TF32_OVERRIDE='0', USE_HUB_KERNELS='YES'):
            self.provider(SNAPSHOT, PROMPT, self.token())
        env = json.loads((self.root/'evidence.json').read_text())['environment']
        self.assertNotIn('PYTHONHOME', env)
        self.assertNotIn('NVIDIA_TF32_OVERRIDE', env)
        self.assertEqual(env['USE_HUB_KERNELS'], 'NO')
        self.assertNotIn('/ros/', env['PYTHONPATH'])
        for key in ('PYTHONNOUSERSITE', 'PYTHONDONTWRITEBYTECODE', 'HF_HUB_OFFLINE', 'TRANSFORMERS_OFFLINE'):
            self.assertEqual(env[key], '1')
