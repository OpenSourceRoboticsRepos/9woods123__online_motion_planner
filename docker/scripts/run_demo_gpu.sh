#!/bin/bash
# GPU variant of run_demo.sh (image docker/Dockerfile.gpu, run with --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all).
# Option SONAR_IMAGE=1: also subscribe to the NPS sonar image, which makes the plugin run its CUDA model.
# gzserver's cameras (BlueView M450 depth camera feeding the CUDA NPS sonar plugin, RGB camera) need a
# GL context: Xvfb provides the X display and VirtualGL's EGL back end renders on the NVIDIA GPU.
RESULTS=${RESULTS:-/tmp/omp_results}; mkdir -p "$RESULTS"
Xvfb :99 -screen 0 1280x1024x24 +extension GLX +render -noreset > "$RESULTS/xvfb.log" 2>&1 &
XVFB_PID=$!
trap 'kill $XVFB_PID 2>/dev/null' EXIT
sleep 2
export DISPLAY=:99
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
export VGL_DISPLAY=${VGL_DISPLAY:-egl}
echo "[demo_gpu] $(nvidia-smi --query-gpu=name,driver_version,memory.used --format=csv,noheader 2>/dev/null || echo 'nvidia-smi not available')"
echo "[demo_gpu] OpenGL via VirtualGL: $(vglrun -d "$VGL_DISPLAY" glxinfo -B 2>&1 | grep -E 'renderer string' | sed 's/^ *//')"
echo "[demo_gpu] model: ${MODEL}"
if [ "${SONAR_IMAGE:-0}" = 1 ]; then  # optional: also run the CUDA sonar image model (see sonar_image_probe.py)
  ( source /catkin_ws/devel/setup.bash; sleep 15; exec python3 "$(dirname "$(readlink -f "$0")")/sonar_image_probe.py" ) > /dev/null 2>&1 &
  PROBE_PID=$!
fi
vglrun -d "$VGL_DISPLAY" "$(dirname "$(readlink -f "$0")")/run_demo.sh"
RC=$?
[ -n "$PROBE_PID" ] && { kill $PROBE_PID 2>/dev/null; cat "$RESULTS/sonar_image_probe.log" 2>/dev/null | tail -n 3; }
grep -a -i -E "cuda|sonar|nps" "$RESULTS/roslaunch.log" | sed 's/\x1b\[[0-9;]*m//g' | sort | uniq -c | sort -rn | head -n 8 | sed 's/^/[demo_gpu] log: /'
exit $RC
