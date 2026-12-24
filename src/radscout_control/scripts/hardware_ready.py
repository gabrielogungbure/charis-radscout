#!/usr/bin/env python3
"""Before spawning: verify real simulated hardware, not just service discovery."""
import time
from build_fixture import JOINTS


def readiness(response):
    expected_commands = {f"{joint}/position" for joint in JOINTS}
    expected_states = {f"{joint}/{kind}" for joint in JOINTS for kind in ("position", "velocity")}
    commands = {i.name for i in response.command_interfaces if i.is_available}
    states = {i.name for i in response.state_interfaces if i.is_available}
    claimed = {i.name for i in response.command_interfaces if i.is_claimed}
    if claimed:
        return False, f"unexpected preclaimed interfaces: {sorted(claimed)}"
    return commands == expected_commands and states == expected_states, (
        f"available position commands {len(commands & expected_commands)}/12; "
        f"available position/velocity states {len(states & expected_states)}/24; "
        f"unexpected commands {sorted(commands - expected_commands)}; "
        f"unexpected states {sorted(states - expected_states)}")


def main():
    import rclpy
    from controller_manager_msgs.srv import ListHardwareInterfaces
    from rclpy.node import Node
    rclpy.init()
    node = Node("radscout_hardware_readiness")
    client = node.create_client(ListHardwareInterfaces, "/controller_manager/list_hardware_interfaces")
    deadline = time.monotonic() + 90.
    previous = None
    detail = "controller manager hardware service not discovered"
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec=.5):
                future = client.call_async(ListHardwareInterfaces.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=1.)
                if future.done() and not future.cancelled() and future.exception() is None:
                    ready, detail = readiness(future.result())
                    if ready:
                        print("PASS: simulated hardware ready; 12 available unclaimed position commands "
                              "and 24 available state interfaces. Activating controllers.", flush=True)
                        return 0
                    if detail.startswith("unexpected preclaimed"):
                        break
                else:
                    if not future.done():
                        client.remove_pending_request(future)
                        future.cancel()
                    detail = "waiting for hardware interface service response"
            if detail != previous:
                print(f"STARTUP: {detail}", flush=True)
                previous = detail
            time.sleep(.3)
        print(f"FAIL: controller hardware readiness: {detail}. No controllers spawned.", flush=True)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
