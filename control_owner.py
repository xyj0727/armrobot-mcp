"""Select which transport this process may use to change the physical arm."""

import os


def owner() -> str:
    value = os.environ.get("ARMROBOT_CONTROL_BACKEND", "sdk").lower()
    if value not in {"sdk", "ros", "none"}:
        raise ValueError("ARMROBOT_CONTROL_BACKEND must be sdk, ros or none.")
    return value


def require_owner(backend: str) -> None:
    if backend != owner():
        raise RuntimeError(
            f"Control backend is {owner()!r}. Configure {backend!r} at server startup for this command."
        )
