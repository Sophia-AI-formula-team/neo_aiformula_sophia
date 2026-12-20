#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")"
[[ $# == 1 && "$1" == /* ]] || { echo 'Usage: bash prepare.sh /absolute/path/to/YOLOP-20261221-Threeway-37.pth'; exit 2; }
[[ "$HOME" == /home/control ]] || { echo 'Run as control, without sudo.'; exit 1; }
source /opt/ros/foxy/setup.bash
source /home/workspace/install/local_setup.bash
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
launch="$(ros2 pkg prefix launchers)/share/launchers/launch"
desktop="$(xdg-user-dir DESKTOP)"
python3 -B install.py "$1" "$launch" "$desktop"
if command -v gio >/dev/null; then
    gio set "$desktop/YOLOP.desktop" metadata::trusted true || echo 'Desktop: right click and Allow Launching.'
fi
if command -v update-desktop-database >/dev/null; then
    update-desktop-database "$HOME/.local/share/applications" || echo 'Refresh Applications cache.'
fi
"$HOME/.local/bin/yolop" --check
