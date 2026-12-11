from __future__ import annotations

from collections.abc import Callable

from rclpy.client import Client
from std_srvs.srv import Trigger

from .ros_wait import wait_for_future


def make_reload(
    client: Client,
    *,
    service: str,
    timeout_seconds: float,
    restart_timeout_seconds: float,
    progress: Callable[..., None],
    cancelled: Callable[[], bool],
) -> Callable[[], tuple[bool, str]]:
    def reload() -> tuple[bool, str]:
        if not client.wait_for_service(timeout_sec=timeout_seconds):
            return False, f"service {service} not available"

        progress(phase="reload", progress=0.0, detail="restarting control stack")
        future = client.call_async(Trigger.Request())

        # The reload client lives in its own ReentrantCallbackGroup, so the
        # MultiThreadedExecutor can dispatch the response on a different thread
        # while this _execute call stays parked here.
        completed = wait_for_future(future, restart_timeout_seconds)
        if cancelled():
            return False, "reload cancelled"
        if not completed:
            return False, f"reload timed out after {restart_timeout_seconds}s"
        resp = future.result()
        if resp is None:
            return False, "reload service call failed"
        if not resp.success:
            return False, resp.message or "reload failed"
        progress(phase="reload", progress=1.0, detail=resp.message or "reload complete")
        return True, resp.message or "reload complete"

    return reload
