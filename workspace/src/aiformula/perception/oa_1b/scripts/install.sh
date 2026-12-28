#!/usr/bin/env bash
# Prepare the new package only. Invoke as the existing vehicle user.
set -eo pipefail
if [[ $# -gt 1 ]]; then
    echo 'Usage: install.sh [path/to/main/install/setup.bash]' >&2
    exit 2
fi
src=$(cd -- "$(dirname -- "$(readlink -f -- "$0")")/.." && pwd)
repo=$(git -C "$src" rev-parse --show-toplevel)
rev=$(git -C "$repo" rev-parse HEAD)
if [[ -n "$(git -C "$src" status --porcelain --untracked-files=all -- .)" ]]; then
    echo 'Use a clean OA 1B checkout.' >&2
    exit 1
fi
setup=$(realpath -e -- "${1:-/home/workspace/install/setup.bash}")
release="$HOME/aiformula_runtime/mapassist-b/$rev"
mkdir -p -- "$release"
exec 9>"$release/install.lock"
flock -n 9 || { echo 'An OA 1B installation is already running.' >&2; exit 1; }
source /opt/ros/foxy/setup.bash
source "$setup"
launchers=$(ros2 pkg prefix launchers)
installed=()
for name in semantic_045_commissioning.launch.py semantic_vehicle_045.launch.py; do
    file="$launchers/share/launchers/launch/$name"
    source_path="workspace/src/aiformula/launchers/launch/$name"
    if ! git -C "$repo" show "$rev:$source_path" | cmp -s -- - "$file"; then
        echo "Installed launch $file differs from $rev. Use the installation built from this checkout." >&2
        exit 1
    fi
    installed+=("$file")
done
if [[ ! -f "$release/READY" ]]; then
    (cd -- "$release" && colcon --log-base "$release/log" build --base-paths "$src" --packages-select oa_1b \
         --merge-install --build-base "$release/build" --install-base "$release/install")
    install -m 755 "$src/scripts/mapassist_b" "$release/mapassist_b"
    printf '%s\n' "$setup" > "$release/vehicle-setup"
    printf '%s\n' "$launchers" > "$release/launchers-prefix"
    sha256sum -- "${installed[@]}" > "$release/launchers.sha256"
fi
cmp "$release/mapassist_b" "$src/scripts/mapassist_b"
if [[ "$setup" != "$(<"$release/vehicle-setup")" || "$launchers" != "$(<"$release/launchers-prefix")" ]]; then
    echo "Release $release is already bound to a different vehicle installation." >&2
    exit 1
fi
sha256sum --check --status "$release/launchers.sha256"
source "$release/install/local_setup.bash"
[[ "$(ros2 pkg prefix oa_1b)" == "$release/install" ]]
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
/usr/bin/python3 -m oa_1b.observer --check
printf '%s\n' "$rev" > "$release/READY"
python3 "$src/scripts/shortcut.py" "$release"
printf 'OA 1B ready: %s\n' "$release/mapassist_b"
