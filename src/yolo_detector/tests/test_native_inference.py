"""実モデルへ渡るテンソルの寸法と画素対応を確認する。"""

from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from yolo_detector.yolo_inference_core import configure_cpu_threads, predict_native_640x480


@pytest.mark.forked
def test_native_model_tensor_preserves_every_pixel():
    torch = pytest.importorskip('torch')
    YOLO = pytest.importorskip('ultralytics').YOLO
    torch.set_num_threads(4)
    model = YOLO(str(Path(__file__).resolve().parents[1] / 'models/tc2026_best_yolov8.pt'))
    configure_cpu_threads(model, 2)
    image = np.random.default_rng(42).integers(0, 256, (480, 640, 3), dtype=np.uint8)
    captured = []
    hook = model.model.register_forward_pre_hook(
        lambda module, args: captured.append(args[0].detach().clone()))
    try:
        result = predict_native_640x480(model, image, 0.8)
    finally:
        hook.remove()
    expected = torch.from_numpy(image[:, :, ::-1].transpose(2, 0, 1).copy()).float()[None] / 255
    assert captured and tuple(captured[-1].shape) == (1, 3, 480, 640)
    assert torch.equal(captured[-1], expected)
    assert result[0].orig_shape == (480, 640)
    assert model.names == {0: 'red', 1: 'green', 2: 'mid'}
    assert torch.get_num_threads() == 2


def test_wrong_dimensions_are_rejected_before_inference():
    def unexpected_call(*args, **kwargs):
        pytest.fail('invalid dimensions reached the model')
    with pytest.raises(ValueError, match='Expected 640x480'):
        predict_native_640x480(unexpected_call, np.zeros((240, 320, 3), np.uint8), 0.8)
