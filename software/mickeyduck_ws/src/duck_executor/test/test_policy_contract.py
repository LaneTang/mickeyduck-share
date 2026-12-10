import json
import os
from pathlib import Path

import numpy as np
import pytest

from duck_executor.policy_runtime import JOINTS, PolicyRuntime, check_metadata, observation


@pytest.fixture
def sample():
    return json.loads(Path(__file__).with_name("trial1_sample.json").read_text())


def test_training_reference_in_reverse_servo_order(sample):
    inputs = sample["inputs"]
    for key in ("names", "position", "velocity"):
        inputs[key].reverse()
    np.testing.assert_array_equal(observation(**inputs), sample["observation"])


def test_incomplete_and_nonfinite_feedback(sample):
    inputs = sample["inputs"]
    inputs["velocity"][4] = np.nan
    with pytest.raises(ValueError, match="velocity"):
        observation(**inputs)
    inputs["names"][0] = inputs["names"][1]
    with pytest.raises(ValueError, match="exactly once"):
        observation(**inputs)


@pytest.mark.parametrize("metadata", [
    {"action_scale": "0.25"}, {"joint_names": ",".join(reversed(JOINTS))},
    {"default_joint_pos": ",".join(["0"] * 15)},
])
def test_incompatible_model(metadata):
    with pytest.raises(ValueError):
        check_metadata(metadata)


@pytest.mark.skipif("DUCK_TRIAL1_ONNX" not in os.environ, reason="requires local Trial 1 weights")
def test_trial1_targets_and_reset(sample):
    policy = PolicyRuntime(os.environ["DUCK_TRIAL1_ONNX"])
    np.testing.assert_array_equal(policy.previous, np.zeros(15))
    inputs = sample["inputs"]
    policy.previous[:] = inputs.pop("previous")
    targets = policy.targets(**inputs)
    np.testing.assert_allclose(targets, sample["targets"], atol=2e-5, rtol=0)
    policy.reset()
    np.testing.assert_array_equal(policy.previous, np.zeros(15))
