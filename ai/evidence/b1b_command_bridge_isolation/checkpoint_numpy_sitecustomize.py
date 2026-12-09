import sys

# NumPy 2 moved this pickle helper from numpy.core to numpy._core.
# Use the equivalent installed NumPy 1.26 helper for the pinned checkpoints.
if "robot_aplus_rl.ros_policy_worker" in sys.orig_argv:
    import numpy
    from numpy.core import numeric

    if numpy.__version__ == "1.26.4":
        sys.modules.setdefault("numpy._core.numeric", numeric)
