"""Host command helpers for Pi/Jetson shutdown via the watch host.sh helper."""

from __future__ import annotations

from dataclasses import dataclass
import subprocess
from typing import Callable, List, Tuple


@dataclass(frozen=True)
class ShutdownHostSpec:
    jetson_helper_path: str
    pi_helper_path: str
    pi_user: str = 'hopkira'
    pi_host: str = 'k9-ros2-ubuntu.local'
    ssh_connect_timeout: int = 4
    command_timeout_seconds: float = 15.0


def build_host_command(
    spec: ShutdownHostSpec,
    role: str,
    action: str,
) -> List[str]:
    if role == 'jetson':
        return [spec.jetson_helper_path, role, action]
    if role == 'pi':
        return [
            'ssh',
            '-o',
            'BatchMode=yes',
            '-o',
            f'ConnectTimeout={int(spec.ssh_connect_timeout)}',
            '-o',
            'StrictHostKeyChecking=yes',
            f'{spec.pi_user}@{spec.pi_host}',
            spec.pi_helper_path,
            role,
            action,
        ]
    raise ValueError(f'Unknown shutdown role: {role!r}')


def run_host_action(
    spec: ShutdownHostSpec,
    role: str,
    action: str,
    runner: Callable = subprocess.run,
) -> Tuple[bool, str]:
    command = build_host_command(spec, role, action)
    try:
        result = runner(
            command,
            capture_output=True,
            text=True,
            timeout=float(spec.command_timeout_seconds),
            check=False,
        )
    except Exception as exc:
        return False, f'{role} {action} failed: {exc}'
    if result.returncode != 0:
        detail = (result.stderr or result.stdout or '').strip()
        length = min(len(detail), 160)
        message = f'{role} {action} failed'
        if detail:
            message += f': {detail[:length]}'
        return False, message
    return True, f'{role} {action} ok'


def check_shutdown_ready(
    spec: ShutdownHostSpec,
    runner: Callable = subprocess.run,
) -> Tuple[bool, str]:
    errors = []
    for role in ('pi', 'jetson'):
        ok, message = run_host_action(spec, role, 'check-off', runner)
        if not ok:
            errors.append(message)
    if errors:
        return False, '; '.join(errors)
    return True, 'Shutdown authorised on Pi and Jetson.'


def request_shutdown(
    spec: ShutdownHostSpec,
    runner: Callable = subprocess.run,
) -> Tuple[bool, str]:
    ready, message = check_shutdown_ready(spec, runner)
    if not ready:
        return False, message
    for role in ('pi', 'jetson'):
        ok, error = run_host_action(spec, role, 'off', runner)
        if not ok:
            return False, error
    return True, 'Shutdown scheduled on Pi and Jetson.'
