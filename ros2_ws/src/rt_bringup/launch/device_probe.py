# USB cihazlarini calisma aninda tespit eden yardimci modul.
# /dev/ttyUSB0, /dev/video2 gibi takilma sirasina bagli adlar yerine cihazlar
# USB kimlikleriyle (VID/PID veya model adi) bulunur. Kimlikler config/devices.yaml'dadir.
import glob
import os

import yaml
from ament_index_python.packages import get_package_share_directory


def load_device_ids():
    config_path = os.path.join(
        get_package_share_directory('rt_bringup'), 'config', 'devices.yaml')
    with open(config_path) as f:
        return yaml.safe_load(f)


def find_serial_port(vid, pid, label):
    from serial.tools import list_ports
    for port in list_ports.comports():
        if port.vid == vid and port.pid == pid:
            return port.device
    raise RuntimeError(
        f"{label} bulunamadi (VID:PID {vid:04x}:{pid:04x}). "
        f"USB kabloyu kontrol edin; takili cihazlar: ls /dev/serial/by-id/")


def find_camera(name_match, label='Kamera'):
    matches = sorted(glob.glob(f'/dev/v4l/by-id/*{name_match}*-video-index0'))
    if not matches:
        raise RuntimeError(
            f"{label} bulunamadi (isimde '{name_match}' araniyor). "
            f"USB kabloyu kontrol edin; takili cihazlar: ls /dev/v4l/by-id/")
    return os.path.realpath(matches[0])
