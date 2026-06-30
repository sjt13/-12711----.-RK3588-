import argparse
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Optional, Sequence, Tuple


TRUE_VALUES = {'1', 'true', 'yes', 'on'}
FALSE_VALUES = {'0', 'false', 'no', 'off'}


@dataclass(frozen=True)
class UsbDevice:
    path: str
    vendor_id: str
    product_id: str
    product: str
    serial: str
    speed: str
    busnum: str
    devnum: str

    @property
    def usb_id(self) -> str:
        return f'{self.vendor_id}:{self.product_id}'


class PreflightError(RuntimeError):
    pass


def parse_bool(value) -> bool:
    if isinstance(value, bool):
        return value
    text = str(value).strip().lower()
    if text in TRUE_VALUES:
        return True
    if text in FALSE_VALUES:
        return False
    raise ValueError(f'invalid boolean value: {value!r}')


def read_sys_text(path: Path) -> str:
    try:
        return path.read_text(encoding='utf-8').strip()
    except OSError:
        return ''


def list_usb_devices() -> List[UsbDevice]:
    devices: List[UsbDevice] = []
    for entry in sorted(Path('/sys/bus/usb/devices').iterdir()):
        vendor_id = read_sys_text(entry / 'idVendor').lower()
        product_id = read_sys_text(entry / 'idProduct').lower()
        if not vendor_id or not product_id:
            continue
        devices.append(
            UsbDevice(
                path=entry.name,
                vendor_id=vendor_id,
                product_id=product_id,
                product=read_sys_text(entry / 'product'),
                serial=read_sys_text(entry / 'serial'),
                speed=read_sys_text(entry / 'speed'),
                busnum=read_sys_text(entry / 'busnum'),
                devnum=read_sys_text(entry / 'devnum'),
            )
        )
    return devices


def normalize_usb_id(value: str) -> str:
    return str(value or '').strip().lower().replace('0x', '')


def find_usb_device(
    devices: Sequence[UsbDevice],
    vendor_id: str,
    product_id: str,
    expected_path: str = '',
) -> Optional[UsbDevice]:
    vendor = normalize_usb_id(vendor_id)
    product = normalize_usb_id(product_id)
    expected = str(expected_path or '').strip()
    for device in devices:
        if device.vendor_id != vendor or device.product_id != product:
            continue
        if expected and device.path != expected:
            continue
        return device
    return None


def format_devices(devices: Iterable[UsbDevice]) -> str:
    rows = [
        f'{d.path} {d.usb_id} {d.product or "-"} serial={d.serial or "-"} '
        f'speed={d.speed or "-"} bus={d.busnum or "?"} dev={d.devnum or "?"}'
        for d in devices
    ]
    return '\n'.join(rows) if rows else '(no usb devices found)'


def wait_for_usb_device(
    vendor_id: str,
    product_id: str,
    expected_path: str,
    timeout_sec: float,
    label: str,
) -> UsbDevice:
    deadline = time.monotonic() + timeout_sec
    last_devices: List[UsbDevice] = []
    while time.monotonic() <= deadline:
        last_devices = list_usb_devices()
        device = find_usb_device(last_devices, vendor_id, product_id, expected_path)
        if device is not None:
            return device
        time.sleep(0.5)

    expected = f'{vendor_id}:{product_id}'
    if expected_path:
        expected += f' at USB path {expected_path}'
    raise PreflightError(
        f'{label} not found: expected {expected}.\n'
        f'Current USB devices:\n{format_devices(last_devices)}'
    )


def check_astra(args) -> List[str]:
    messages: List[str] = []
    depth = wait_for_usb_device(
        '2bc5',
        '060f',
        args.astra_depth_usb_path,
        args.timeout_sec,
        'Astra depth sensor',
    )
    rgb = wait_for_usb_device(
        '2bc5',
        '050f',
        args.astra_rgb_usb_path,
        args.timeout_sec,
        'Astra RGB sensor',
    )
    messages.append(f'Astra depth OK: {depth.path} {depth.usb_id} speed={depth.speed or "-"}')
    messages.append(f'Astra RGB OK: {rgb.path} {rgb.usb_id} speed={rgb.speed or "-"}')
    return messages


def run_rs_enumerate(timeout_sec: float) -> Tuple[int, str]:
    try:
        completed = subprocess.run(
            ['rs-enumerate-devices'],
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout_sec,
            check=False,
        )
    except FileNotFoundError:
        return 127, 'rs-enumerate-devices not found'
    except subprocess.TimeoutExpired as exc:
        output = exc.stdout or ''
        return 124, f'rs-enumerate-devices timed out\n{output}'
    return completed.returncode, completed.stdout or ''


def run_rs_fw_list(timeout_sec: float) -> Tuple[int, str]:
    try:
        completed = subprocess.run(
            ['rs-fw-update', '--list_devices'],
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout_sec,
            check=False,
        )
    except FileNotFoundError:
        return 127, 'rs-fw-update not found'
    except subprocess.TimeoutExpired as exc:
        output = exc.stdout or ''
        return 124, f'rs-fw-update --list_devices timed out\n{output}'
    return completed.returncode, completed.stdout or ''


def rs_output_has_failure(output: str) -> bool:
    lowered = (output or '').lower()
    failure_markers = (
        'error booting t265',
        'no device detected',
        'no device connected',
        'failed to set power state',
    )
    return any(marker in lowered for marker in failure_markers)


def rs_output_reports_t265_ready(output: str) -> bool:
    lowered = (output or '').lower()
    if rs_output_has_failure(output):
        return False
    if 't265' not in lowered:
        return False
    device_markers = (
        'device info',
        'serial number',
        'firmware version',
        'intel realsense',
        'tracking module',
    )
    return any(marker in lowered for marker in device_markers)


def ensure_usbfs_memory(min_mb: int) -> str:
    path = Path('/sys/module/usbcore/parameters/usbfs_memory_mb')
    value = read_sys_text(path)
    if not value:
        return 'usbfs_memory_mb unavailable'

    try:
        current = int(value)
    except ValueError as exc:
        raise PreflightError(f'usbfs_memory_mb has invalid value: {value!r}') from exc

    if current >= min_mb:
        return f'usbfs_memory_mb OK: {current}'

    try:
        path.write_text(f'{min_mb}\n', encoding='utf-8')
    except OSError as exc:
        raise PreflightError(
            f'usbfs_memory_mb is {current}, expected at least {min_mb}. '
            'Enable the usbfs-memory systemd service or run: '
            f"echo {min_mb} | sudo tee {path}"
        ) from exc

    updated = int(read_sys_text(path) or current)
    if updated < min_mb:
        raise PreflightError(f'usbfs_memory_mb remains {updated}, expected at least {min_mb}')
    return f'usbfs_memory_mb raised: {current} -> {updated}'


def t265_ready_from_usb(
    devices: Sequence[UsbDevice],
    ready_ids: Sequence[str],
    expected_path: str = '',
) -> Optional[UsbDevice]:
    normalized_ready_ids = {usb_id.lower() for usb_id in ready_ids}
    expected = str(expected_path or '').strip()
    for device in devices:
        if device.usb_id in normalized_ready_ids:
            if expected and device.path != expected:
                continue
            return device
    return None


def t265_bootloader_devices(devices: Sequence[UsbDevice], expected_path: str = '') -> List[UsbDevice]:
    expected = str(expected_path or '').strip()
    return [
        device
        for device in devices
        if device.usb_id == '03e7:2150' and (not expected or device.path == expected)
    ]


def check_t265(args) -> List[str]:
    messages: List[str] = []
    ready_ids = [item.strip().lower() for item in args.t265_ready_usb_ids.split(',') if item.strip()]
    ready_path = str(args.t265_ready_usb_path or args.t265_usb_path or '').strip()
    bootloader_path = str(args.t265_bootloader_usb_path or '').strip()
    messages.append(ensure_usbfs_memory(args.min_usbfs_memory_mb))
    deadline = time.monotonic() + args.timeout_sec
    last_devices: List[UsbDevice] = []
    last_rs_output = ''
    last_rs_code = 1
    last_fw_output = ''
    fw_boot_attempted = False

    while time.monotonic() <= deadline:
        last_devices = list_usb_devices()
        ready_usb = t265_ready_from_usb(last_devices, ready_ids, ready_path)
        bootloaders = t265_bootloader_devices(last_devices, bootloader_path)

        if bootloaders and not fw_boot_attempted:
            fw_boot_attempted = True
            _, last_fw_output = run_rs_fw_list(min(args.rs_enumerate_timeout_sec, 8.0))
            time.sleep(3.0)
            continue

        last_rs_code, last_rs_output = run_rs_enumerate(min(args.rs_enumerate_timeout_sec, 8.0))
        if rs_output_reports_t265_ready(last_rs_output):
            last_devices = list_usb_devices()
            ready_usb = t265_ready_from_usb(last_devices, ready_ids, ready_path)
        if rs_output_reports_t265_ready(last_rs_output) and (ready_usb is not None or not ready_path):
            if ready_usb is not None:
                messages.append(
                    f'T265 USB OK: {ready_usb.path} {ready_usb.usb_id} speed={ready_usb.speed or "-"}'
                )
            if last_fw_output:
                messages.append('T265 boot helper OK: rs-fw-update --list_devices triggered/confirmed boot')
            messages.append('T265 librealsense OK: rs-enumerate-devices reports T265')
            return messages
        if ready_usb is not None and last_rs_code == 0 and not rs_output_has_failure(last_rs_output):
            messages.append(
                f'T265 USB OK: {ready_usb.path} {ready_usb.usb_id} speed={ready_usb.speed or "-"}'
            )
            if last_fw_output:
                messages.append('T265 boot helper OK: rs-fw-update --list_devices triggered/confirmed boot')
            messages.append('T265 librealsense OK')
            return messages
        time.sleep(1.0)

    wrong_path_ready = None
    if ready_path:
        wrong_path_ready = t265_ready_from_usb(last_devices, ready_ids)
    if wrong_path_ready is not None:
        raise PreflightError(
            f'T265 found on USB path {wrong_path_ready.path}, but expected fixed path '
            f'{ready_path}.\n'
            f'Current USB devices:\n{format_devices(last_devices)}'
        )

    bootloaders = t265_bootloader_devices(last_devices, bootloader_path)
    wrong_path_bootloaders = []
    if bootloader_path:
        wrong_path_bootloaders = t265_bootloader_devices(last_devices)
    if bootloaders:
        boot_text = '\n'.join(
            f'{d.path} {d.usb_id} {d.product or "Movidius"} speed={d.speed or "-"}'
            for d in bootloaders
        )
        raise PreflightError(
            f'T265 is present at bootloader USB path {bootloader_path or "(any)"} only as Movidius '
            'bootloader (03e7:2150), so librealsense cannot start the pose stream.\n'
            f'Bootloader device(s):\n{boot_text}\n'
            'Power-cycle/replug the T265 and keep it on the configured fixed USB port.\n'
            f'rs-fw-update output:\n{last_fw_output.strip()}\n'
            f'rs-enumerate-devices output:\n{last_rs_output.strip()}'
        )
    if wrong_path_bootloaders:
        boot_text = '\n'.join(
            f'{d.path} {d.usb_id} {d.product or "Movidius"} speed={d.speed or "-"}'
            for d in wrong_path_bootloaders
        )
        raise PreflightError(
            f'T265 bootloader found, but not on expected fixed USB path {bootloader_path or "(any)"}.\n'
            f'Bootloader device(s):\n{boot_text}\n'
            f'Current USB devices:\n{format_devices(last_devices)}'
        )

    raise PreflightError(
        'T265 not ready.\n'
        f'Expected ready USB path: {ready_path or "(any)"}\n'
        f'Expected bootloader USB path: {bootloader_path or "(any)"}\n'
        f'Expected one of USB IDs: {", ".join(ready_ids)} and rs-enumerate-devices reporting T265.\n'
        f'Current USB devices:\n{format_devices(last_devices)}\n'
        f'rs-fw-update output:\n{last_fw_output.strip()}\n'
        f'rs-enumerate-devices exit={last_rs_code} output:\n{last_rs_output.strip()}'
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Preflight-check fixed USB devices before uav_coop_bringup starts.'
    )
    parser.add_argument('--start-astra', default='true')
    parser.add_argument('--start-t265', default='true')
    parser.add_argument('--timeout-sec', type=float, default=25.0)
    parser.add_argument('--rs-enumerate-timeout-sec', type=float, default=8.0)
    parser.add_argument('--min-usbfs-memory-mb', type=int, default=128)
    parser.add_argument('--astra-depth-usb-path', default='1-1.2.1')
    parser.add_argument('--astra-rgb-usb-path', default='1-1.2.2')
    parser.add_argument('--t265-usb-path', default='')
    parser.add_argument('--t265-ready-usb-path', default='1-1.4')
    parser.add_argument('--t265-bootloader-usb-path', default='1-1.4')
    parser.add_argument('--t265-ready-usb-ids', default='8087:0af3,8087:0b37')
    return parser


def run_preflight(argv: Optional[Sequence[str]] = None) -> List[str]:
    args = build_parser().parse_args(argv)
    messages: List[str] = []
    if parse_bool(args.start_astra):
        messages.extend(check_astra(args))
    else:
        messages.append('Astra preflight skipped')
    if parse_bool(args.start_t265):
        messages.extend(check_t265(args))
    else:
        messages.append('T265 preflight skipped')
    return messages


def main(argv: Optional[Sequence[str]] = None) -> int:
    try:
        messages = run_preflight(argv)
    except Exception as exc:  # noqa: BLE001 - command-line tool should show the root cause.
        print(f'[FAIL] {exc}', file=sys.stderr)
        return 1
    for message in messages:
        print(f'[OK] {message}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
