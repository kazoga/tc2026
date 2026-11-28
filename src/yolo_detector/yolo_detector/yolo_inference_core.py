"""信号画像を元の解像度で推論するための入力契約。"""

import numpy as np


def configure_cpu_threads(model, threads: int):
    """推論器の初期化後にも指定した CPU 演算スレッド数を適用する。"""
    import torch

    if threads <= 0:
        raise ValueError('cpu_threads must be positive')
    torch.set_num_threads(threads)
    model.add_callback('on_predict_start', lambda predictor: torch.set_num_threads(threads))


def predict_native_640x480(model, image: np.ndarray, confidence: float):
    """640×480 の BGR 画像を縮小・切り出し・余白追加なしで推論する。"""
    if image.shape != (480, 640, 3):
        raise ValueError(f'Expected 640x480 BGR image, received shape={image.shape}')
    return model(
        image, device='cpu', verbose=False, imgsz=(480, 640),
        rect=False, conf=confidence,
    )
