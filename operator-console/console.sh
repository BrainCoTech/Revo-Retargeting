#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
release=BC_Revo3_T-O_0.1.0
image=revo3-console:0.1.0
file="$release.zip"
sha=dd5a3165b38cf92ff871c1380cdd6ffd4c27b8ad107ed336123b2f8bd71fb68e
store="$HOME/docker_deploy/extras/operator-console"
base="$store/$release-runtime"
root="$base/opt/brainco"
cal=robots/revoarm_teleoperation/revoarm_hardware/Revoarm_ws/install/manus_ros2/share/manus_ros2/calibrations
data="$HOME/.brainco/operator_console"
fail() { echo "$*" >&2; exit 1; }
verify() { echo "$sha  $1" | sha256sum -c -; }

case ${1:-} in
    prepare)
        mkdir -p "$store" "$data/manus"
        tmp=$(mktemp -d "$store/.prepare.XXXXXXXX")
        trap 'rm -rf "$tmp"' EXIT
        if [[ -n ${2:-} ]]; then
            cp -- "$2" "$tmp/$file"
        elif [[ -f $store/$file ]]; then
            cp "$store/$file" "$tmp/$file"
        else
            curl -fL --retry 3 -o "$tmp/$file" \
                "https://github.com/BrainCoTech/Revo-Retargeting/releases/download/$release/$file"
        fi
        verify "$tmp/$file"
        unzip -q "$tmp/$file" -d "$tmp"
        (cd "$tmp/$release" && sha256sum -c SHA256SUMS)
        if [[ -f $store/$file ]]; then
            verify "$store/$file"
        else
            mv "$tmp/$file" "$store/$file"
        fi
        if [[ ! -d $root ]]; then
            dpkg-deb -x "$tmp/$release/$release.deb" "$tmp/runtime"
            folder="$tmp/runtime/opt/brainco/$cal"
            rmdir "$folder"
            ln -s "$data/manus" "$folder"
            mkdir -p "$base"
            mv -T "$tmp/runtime/opt" "$base/opt"
        fi
        echo "Ready: $base"
        exit ;;
    install-local)
        [[ -d $root ]] || fail 'Run console.sh prepare first.'
        bash "$here/install-deps.sh"
        export PYTHONNOUSERSITE=1
        /usr/bin/python3 -m venv --system-site-packages "$base/venv-local"
        "$base/venv-local/bin/python3" -m pip install -r "$here/requirements.txt"
        exit ;;
    docker|local) mode=$1; shift ;;
    *) fail 'Usage: console.sh prepare [FILE.zip] | install-local | {docker|local} {check|gui|calibrate left|right}' ;;
esac
[[ -d $root ]] || fail 'Run console.sh prepare first.'
case ${1:-} in
    check|gui) [[ $# == 1 ]] || fail 'Unexpected argument' ;;
    calibrate) [[ $# == 2 && $2 =~ ^(left|right)$ ]] || fail 'Specify left or right' ;;
    *) fail 'Specify check, gui or calibrate left|right' ;;
esac
if [[ $mode == local ]]; then
    export REVO_ROOT="$root" REVO_VENV="$base/venv-local"
    [[ -x $REVO_VENV/bin/python3 ]] || fail 'Run console.sh install-local first.'
    exec bash "$here/start.sh" "$@"
fi

args=(--rm --init --network none --user "$(id -u):$(id -g)" -e HOME
      -v "$root:/opt/brainco:ro" -v "$data:$data"
      -e XDG_CACHE_HOME=/tmp/cache -e ROS_HOME=/tmp/ros)
if [[ $1 != check ]]; then
    # Pass only Revo3 role devices and MANUS USB/HID nodes, never all of /dev.
    for dev in /dev/revo3_hand_{left,right} /dev/hidraw* /dev/bus/usb/*/*; do
        [[ -c $dev ]] || continue
        if [[ $dev != /dev/revo3_hand_* ]]; then
            path=/sys$(udevadm info -q path -n "$dev")
            while [[ $path == /sys/* && ! -f $path/idVendor ]]; do path=${path%/*}; done
            [[ -f $path/idVendor ]] || continue
            case "$(<"$path/idVendor"):$(<"$path/idProduct")" in
                3325:*|1915:83fd) ;;
                *) continue ;;
            esac
        fi
        args+=(--device "$(readlink -f "$dev"):$dev:rw")
        gid=$(stat -Lc %g "$dev")
        if [[ " $(id -G) " == *" $gid "* ]]; then args+=(--group-add "$gid"); fi
    done
fi
if [[ $1 == gui ]]; then
    : "${DISPLAY:?Run from a local X11 or XWayland desktop}"
    cookie=$(mktemp)
    trap 'rm -f "$cookie"' EXIT
    xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$cookie" nmerge -
    [[ -s $cookie ]] || fail 'No X11 cookie; check DISPLAY and XAUTHORITY.'
    args+=(-e DISPLAY -e XAUTHORITY=/tmp/.Xauthority -v "$cookie:/tmp/.Xauthority:ro"
           -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
elif [[ $1 == calibrate ]]; then
    args+=(-it)
fi
docker run "${args[@]}" "$image" "$@"
