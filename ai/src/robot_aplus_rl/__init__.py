"""Robot Aplus Week 9: PPO vs SAC for goal-directed navigation in a simplified 2D world.

This package is a numerical (non-Gazebo) simulator; results obtained with it must not be
reported as Gazebo or physical-robot results.
"""

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from robot_aplus_rl.config import EnvConfig, load_env_config
    from robot_aplus_rl.navigation_env import Navigation2DEnv

__all__ = ["EnvConfig", "Navigation2DEnv", "load_env_config"]
__version__ = "0.9.0"


def __getattr__(name: str):
    """Keep runtime-only submodules independent of the numerical simulator."""
    if name in {"EnvConfig", "load_env_config"}:
        from robot_aplus_rl.config import EnvConfig, load_env_config

        globals().update(EnvConfig=EnvConfig, load_env_config=load_env_config)
    elif name == "Navigation2DEnv":
        from robot_aplus_rl.navigation_env import Navigation2DEnv

        globals()[name] = Navigation2DEnv
    else:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    return globals()[name]
