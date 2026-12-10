"""Serial-only observation and navigation action contract for an Arena PPO policy."""

import json
import math

import numpy as np


SCHEMA = "sentry-serial-nav-v1"
SERIAL_FLAGS = ("zone_status", "self_status", "is_defence", "is_rec"
"over")
FEATURES = ("hp_div_400", *SERIAL_FLAGS)
ACTIONS = ("go_central", "go_supply", "keep_target")
DECISION_INTERVAL_S = 0.5
SERIAL_TIMEOUT_S = 1.0


def encode_serial(state):
    """Use 400 as a fixed scale for HP, independent of the robot's maximum HP."""
    hp = state["hp"]
    if hp is None or not math.isfinite(hp) or hp <= 0:
        raise ValueError("A policy observation requires finite, positive HP")
    return np.asarray([hp / 400, *(float(state[name]) for name in SERIAL_FLAGS)], dtype=np.float32)


def load_ppo(checkpoint):
    from gymnasium.spaces import Box, Discrete
    from stable_baselines3 import PPO

    metadata = json.loads((checkpoint / "metadata.json").read_text())
    if not isinstance(metadata, dict):
        raise ValueError("Checkpoint metadata must be a JSON object")
    identity = (metadata.get("schema"), metadata.get("features"), metadata.get("actions"))
    expected = (SCHEMA, list(FEATURES), list(ACTIONS))
    if identity != expected:
        raise ValueError(f"Expected checkpoint metadata with schema {SCHEMA}, features {FEATURES}, and actions {ACTIONS}")
    policy = PPO.load(checkpoint / "policy.zip", device="cpu")
    obs_space, action_space = policy.observation_space, policy.action_space
    if not isinstance(obs_space, Box) or obs_space.shape != (len(FEATURES),) or obs_space.dtype != np.float32:
        raise ValueError(f"Expected a float32 Box with {len(FEATURES)} serial features")
    if not isinstance(action_space, Discrete) or action_space.n != len(ACTIONS) or action_space.start != 0:
        raise ValueError(f"Expected Discrete({len(ACTIONS)}) with actions starting at zero")
    return policy
