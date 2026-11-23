"""SAM3 factory for the common spawned worker, sharing the root uv environment."""
from atlas_harness.adapters.sam3_client import Sam3Segmenter


class SegmentHandler:
    def __init__(self, checkpoint: str, device: str = "cuda", confidence: float = .5):
        self.segmenter = Sam3Segmenter(checkpoint, device=device, confidence=confidence)

    def __call__(self, payload):
        frame, phrase = payload
        return self.segmenter.segment(frame, phrase)
