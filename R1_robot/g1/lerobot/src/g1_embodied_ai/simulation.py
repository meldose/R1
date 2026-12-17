from __future__ import annotations


def require_mujoco():
    try:
        import mujoco  # type: ignore
    except ImportError as exc:
        raise RuntimeError("MuJoCo is not installed; install the simulation extra") from exc
    return mujoco


def validate_embodiment(embodiment: str) -> None:
    if embodiment == "g1_23":
        raise ValueError("native LeRobot G1-23 MuJoCo simulation is not supported upstream")
    if embodiment != "g1_29":
        raise ValueError(f"unsupported simulation embodiment: {embodiment}")
