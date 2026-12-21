set -eo pipefail
here=$PWD
cd /home/conceptws; source base.sh;source install/local_setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH" ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 CONCEPT_VISION=D19R
cd "$here"
w=/home/workspace/install/zed_wrapper/lib/zed_wrapper/zed_wrapper
cfg=/home/workspace/install/vehicle/share/vehicle/config/zedx
if [ "$1" = 6030 ];then
 export LD_LIBRARY_PATH="$PWD/install/lib:$LD_LIBRARY_PATH"
 ldd "$w" |grep "=> $PWD/install/lib/libzed_camera_component.so"
fi
date -Is
if pgrep -x 'zed_wrapper|field_drive|opti_oa|zed_node|semantic|sdk';then echo camera-busy; exit 2;fi
"$w" --ros-args -r __node:=zed_node -r __ns:=/aiformula_sensing --params-file "$cfg/common.yaml" --params-file "$cfg/zedx.yaml" -p general.grab_resolution:=HD1080 -p general.grab_frame_rate:=60 -p general.pub_downscale_factor:=3.0 -p general.pub_frame_rate:=30.0 -r '~/left/image_rect_color:=/aiformula_sensing/zed_node/left_image/undistorted' > "wrapper$1.log" 2>&1 &
pid=$!
cleanup(){ kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true; date -Is; }
trap cleanup EXIT
for i in {1..80}; do kill -0 "$pid" || exit 3; if grep -q 'Advertised on topic: .*left/image_rect_color' "wrapper$1.log";then break; fi; sleep .2;done
grep -E 'Publish framerate|Camera framerate|left_image/undistorted' "wrapper$1.log" |head
../probe /aiformula_sensing/zed_node/left_image/undistorted /aiformula_sensing/zed_node/left/camera_info 7 > "ros$1.csv"
wc -l "ros$1.csv"
date -Is
timeout -k 5 60 python3 -Bu vision.py "d$1.csv" > "vision$1.log" 2>&1 || { tail -8 "vision$1.log";exit 4; }
tail -3 "vision$1.log"
