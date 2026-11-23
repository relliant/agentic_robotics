"""Fast end-effector adaptation with bounded in-memory replay.

This package is deliberately independent of simulator, task, VLM, and ScaleBFM
objects.  The composition root exchanges immutable numeric snapshots with a
training worker and applies actor snapshots only at attempt boundaries.
"""

from .config import FastConfig, load_fast_config
from .control import ActorController, ControlOutput, HandoffState
from .learner import FastLearner, LearnerSnapshot, TrainMetrics
from .models import Actor, DynamicsEnsemble
from .replay import ReplayBuffer, ReplaySample, Transition
from .worker import FastTrainingWorker

__all__ = [
    "Actor",
    "ActorController",
    "ControlOutput",
    "DynamicsEnsemble",
    "FastConfig",
    "FastLearner",
    "FastTrainingWorker",
    "HandoffState",
    "LearnerSnapshot",
    "ReplayBuffer",
    "ReplaySample",
    "TrainMetrics",
    "Transition",
    "load_fast_config",
]
