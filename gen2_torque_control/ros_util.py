"""Small ROS-side helpers kept free of rclpy imports so they unit-test without ROS."""

from __future__ import annotations

from typing import Any, Callable


def safe_publish(publisher: Any, msg: Any, context_ok: Callable[[], bool]) -> bool:
    """Publish from a non-executor thread without dying on shutdown.

    On Ctrl-C rclpy invalidates its context straight away, while the
    controller's control thread may still be mid-tick; publishing then raises
    (RCLError: "publisher's context is invalid"). Skip quietly once the
    context is gone; any error while it's still valid is a real one and is
    re-raised. Returns whether the message was published.
    """
    if not context_ok():
        return False
    try:
        publisher.publish(msg)
        return True
    except Exception:
        if context_ok():
            raise
        return False
