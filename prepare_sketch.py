"""Create an isolated Arduino sketch; the repository has other legacy INOs."""
from pathlib import Path
import shutil


def main():
    root = Path(__file__).resolve().parent
    target = root / 'build' / 'XIAO_MAVLink_Bluetooth'
    target.mkdir(parents=True, exist_ok=True)
    shutil.copy2(root / 'XIAO_MAVLink_Bluetooth.ino', target)
    shutil.copytree(root / 'src', target / 'src', dirs_exist_ok=True)
    print(target / 'XIAO_MAVLink_Bluetooth.ino')


if __name__ == '__main__':
    main()
