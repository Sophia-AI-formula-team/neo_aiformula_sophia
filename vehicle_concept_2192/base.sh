#!/usr/bin/env bash
# Source only inside a disposable child shell.
# 复用 Jetson 11/21 实装预载顺序，只影响当前进程树。
if [[ "$(uname -m)" == aarch64 ]];then
    for lib in /lib/aarch64-linux-gnu/libGLdispatch.so.0 /lib/aarch64-linux-gnu/libgomp.so.1;do
        [[ -r "$lib" ]] || { echo "缺少 $lib";return 31; }
        case ":${LD_PRELOAD:-}:" in *":$lib:"*) ;; *) export LD_PRELOAD="$lib${LD_PRELOAD:+:$LD_PRELOAD}";; esac
    done
fi
if [[ -f .venv/bin/activate ]]; then
    source .venv/bin/activate
    export PYTHONNOUSERSITE=1
    export PYTHONPATH="$PWD/.venv/lib/python3.8/site-packages${PYTHONPATH:+:$PYTHONPATH}"
fi
source /opt/ros/foxy/setup.bash
if [[ -z "$NEO_SETUP" && -f .field-underlay ]]; then
    IFS= read -r NEO_SETUP < .field-underlay
fi
if [[ -z "$NEO_SETUP" && -f /home/workspace/install/setup.bash ]]; then
    NEO_SETUP=/home/workspace/install/setup.bash
fi
if [[ -n "$NEO_SETUP" ]]; then
    if [[ "$NEO_SETUP" != /* || ! -f "$NEO_SETUP" ]]; then
        echo "NEO_SETUP 须是车上 neo 工作区 install/setup.bash 的绝对路径" >&2
        exit 31
    fi
    source "$NEO_SETUP"
fi
ros2 pkg prefix vehicle >/dev/null && ros2 pkg prefix common_python >/dev/null && ros2 pkg prefix launchers >/dev/null || {
    echo "找不到 neo。先 source 车上 neo 的 install/setup.bash，或提供 NEO_SETUP。" >&2
    exit 32
}
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_WAIT_POLICY=PASSIVE OMP_NUM_THREADS=1
export CONCEPT_CUDA_GRAPH="${CONCEPT_CUDA_GRAPH:-1}"
if [[ -n "$NEO_SETUP" ]]; then export NEO_SETUP; fi
unset PYTHONOPTIMIZE
