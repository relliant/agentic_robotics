"""Explicit-local-checkpoint SAM3 image adapter; no import-time model load."""
from __future__ import annotations

from pathlib import Path
import numpy as np

from atlas_harness.core.grounding import RgbdFrame, Segmentation
from .process import Sam3ProcessSegmenter
from .protocol import RgbSample


class Sam3Segmenter:
    def __init__(self, checkpoint: str | Path, *, device: str = "cuda", confidence: float = .5):
        checkpoint = Path(checkpoint).resolve(strict=True)
        if not checkpoint.is_file():
            raise ValueError("SAM3 checkpoint must be a local file")
        import torch
        from sam3.model_builder import build_sam3_image_model
        from sam3.model.sam3_image_processor import Sam3Processor
        self._torch = torch
        self._device = torch.device(device)
        self.model = build_sam3_image_model(checkpoint_path=str(checkpoint), device=device,
                                           load_from_HF=False, enable_inst_interactivity=False)
        self.model.eval().requires_grad_(False)
        self.processor = Sam3Processor(self.model, device=device, confidence_threshold=confidence)

    def segment(self, frame: RgbdFrame | RgbSample, phrase: str) -> Segmentation:
        from PIL import Image
        if not isinstance(phrase, str) or not phrase.strip():
            raise ValueError("segmentation phrase must be nonempty")
        # PIL avoids upstream's tensor/ndarray HWC-vs-CHW height/width ambiguity.
        # Upstream's fused CUDA MLP emits BF16 and expects its documented autocast context.
        with self._torch.inference_mode(), self._torch.autocast(
            self._device.type, dtype=self._torch.bfloat16, enabled=self._device.type == "cuda"
        ):
            state = self.processor.set_image(Image.fromarray(frame.rgb, mode="RGB"))
            result = self.processor.set_text_prompt(phrase, state)
        arrays = {key: result[key].detach().to(
            device="cpu", dtype=self._torch.bool if key == "masks" else self._torch.float32
        ).numpy().copy() for key in ("masks", "scores", "boxes")}
        return Segmentation(frame.frame_id, frame.episode_id, frame.spec_version, phrase,
                            np.asarray(arrays["masks"], dtype=bool), arrays["scores"], arrays["boxes"])
