#!/usr/bin/env python3
"""ROS 2 shutdown service using the watch controller Pi-first helper."""

from __future__ import annotations

import os
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

from k9_system_pkg.shutdown_hosts import (
    ShutdownHostSpec,
    check_shutdown_ready,
    request_shutdown,
)


class ShutdownManagerNode(Node):
    def __init__(self) -> None:
        super().__init__('shutdown_manager')

        self.declare_parameter(
            'jetson_helper_path',
            '~/.local/share/k9-controller/host.sh',
        )
        self.declare_parameter(
            'pi_helper_path',
            '~/.local/share/k9-controller/host.sh',
        )
        self.declare_parameter('pi_user', 'hopkira')
        self.declare_parameter('pi_host', 'k9-ros2-ubuntu.local')
        self.declare_parameter('ssh_connect_timeout', 4)
        self.declare_parameter('command_timeout_seconds', 15.0)
        self.declare_parameter('dry_run', False)

        jetson_helper = str(Path(os.path.expanduser(
            str(self.get_parameter('jetson_helper_path').value)
        )))
        pi_helper = str(os.path.expanduser(
            str(self.get_parameter('pi_helper_path').value)
        ))
        self.spec = ShutdownHostSpec(
            jetson_helper_path=jetson_helper,
            pi_helper_path=pi_helper,
            pi_user=str(self.get_parameter('pi_user').value),
            pi_host=str(self.get_parameter('pi_host').value),
            ssh_connect_timeout=int(
                self.get_parameter('ssh_connect_timeout').value
            ),
            command_timeout_seconds=float(
                self.get_parameter('command_timeout_seconds').value
            ),
        )
        self.dry_run = bool(self.get_parameter('dry_run').value)

        self.create_service(
            Trigger,
            '/system/shutdown_check',
            self._check_callback,
        )
        self.create_service(
            Trigger,
            '/system/shutdown',
            self._shutdown_callback,
        )
        self.get_logger().info(
            'Shutdown manager ready: '
            f'pi={self.spec.pi_user}@{self.spec.pi_host}, '
            f'dry_run={self.dry_run}'
        )

    def _check_callback(self, request, response):
        del request
        ok, message = check_shutdown_ready(self.spec)
        response.success = bool(ok)
        response.message = message
        if not ok:
            self.get_logger().warning(
                f'Shutdown check failed: {message}'
            )
        return response

    def _shutdown_callback(self, request, response):
        del request
        if self.dry_run:
            ok, message = check_shutdown_ready(self.spec)
            if ok:
                message = f'Dry run: {message}'
            response.success = bool(ok)
            response.message = message
            return response

        ok, message = request_shutdown(self.spec)
        response.success = bool(ok)
        response.message = message
        if ok:
            self.get_logger().info(message)
        else:
            self.get_logger().warning(message)
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ShutdownManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
