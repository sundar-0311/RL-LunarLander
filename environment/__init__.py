"""Gymnasium environment for the custom lunar lander (Phase 12)."""
import gymnasium as gym

from environment.lunar_lander_env import LunarLanderEnv

ENV_ID = "LunarLanderSim-v0"

if ENV_ID not in gym.registry:
    gym.register(id=ENV_ID, entry_point="environment.lunar_lander_env:LunarLanderEnv")

__all__ = ["LunarLanderEnv", "ENV_ID"]
