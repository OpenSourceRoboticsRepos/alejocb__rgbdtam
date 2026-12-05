#!/bin/bash
# Headless RGBDTAM demo: TUM RGB-D sequence (folder mode, use_ros: 0) -> keyframe trajectory + PLY,
# then ATE vs. ground truth. Prints "[demo] RESULT: PASS|FAIL".
set -u
SEQ=${SEQ:-rgbd_dataset_freiburg3_long_office_household}
DATA=${DATA:-/data}
PORT=${ROS_MASTER_PORT:-11376}
ATE_MAX=${ATE_MAX:-0.10}
MAX_FRAMES=${MAX_FRAMES:-0}
TIMEOUT=${TIMEOUT:-1800}
PKG=/catkin_ws/src/rgbdtam
URL="https://cvg.cit.tum.de/rgbd/dataset/freiburg${SEQ:21:1}/${SEQ}.tgz"

mkdir -p "$DATA"
if [ ! -f "$DATA/$SEQ/groundtruth.txt" ]; then
    if [ ! -f "$DATA/$SEQ.tgz" ]; then
        echo "[demo] downloading $URL"
        curl -L --fail -o "$DATA/$SEQ.tgz.part" "$URL" && mv "$DATA/$SEQ.tgz.part" "$DATA/$SEQ.tgz" \
            || { echo "[demo] RESULT: FAIL (download)"; exit 1; }
    fi
    echo "[demo] extracting $SEQ.tgz"
    tar xzf "$DATA/$SEQ.tgz" -C "$DATA" || { echo "[demo] RESULT: FAIL (extract)"; exit 1; }
fi
SEQDIR="$DATA/$SEQ"

# image lists as expected by SemiDenseTracking::read_image_names (21-char file names)
WORK=/tmp/rgbdtam_seq; rm -rf $WORK; mkdir -p $WORK
ln -s "$SEQDIR/rgb" $WORK/rgb; ln -s "$SEQDIR/depth" $WORK/depth
(cd "$SEQDIR/rgb" && ls -1 *.png | sort) > $WORK/files_rgb.txt
(cd "$SEQDIR/depth" && ls -1 *.png | sort) > $WORK/files_depth.txt
if [ "$MAX_FRAMES" -gt 0 ]; then
    head -n "$MAX_FRAMES" $WORK/files_rgb.txt > $WORK/f && mv $WORK/f $WORK/files_rgb.txt
fi
echo "[demo] sequence $SEQ: $(wc -l < $WORK/files_rgb.txt) rgb, $(wc -l < $WORK/files_depth.txt) depth frames"

# data.yml (image copy only): folder mode instead of ROS topics; fr3 intrinsics are upstream defaults
sed -i -e 's|^use_ros:.*|use_ros: 0|' -e "s|^path_to_folder:.*|path_to_folder:\"$WORK/\"|" $PKG/src/data.yml
grep -E "^(use_ros|path_to_folder|use_kinect|cameraMatrix)" -A0 $PKG/src/data.yml

set +u
source /opt/ros/indigo/setup.bash
source /catkin_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:$PORT
roscore -p $PORT > /tmp/roscore.log 2>&1 &
RC=$!
Xvfb :99 -screen 0 1280x1024x24 > /tmp/xvfb.log 2>&1 &
XV=$!
export DISPLAY=:99
sleep 4

cd /catkin_ws
T0=$(date +%s)
timeout $TIMEOUT rosrun rgbdtam rgbdtam 2>&1 | tee /tmp/rgbdtam.log | grep -v -E "^\s*$" | \
    grep -i -E "keyframe|loop|finished|RGBDTAM|Vocabulary|error|relocal|leaving" | head -200
STATUS=${PIPESTATUS[0]}
T1=$(date +%s)
echo "[demo] rgbdtam exit status $STATUS after $((T1-T0)) s"
kill $RC $XV 2>/dev/null

OUT=$DATA/results_rgbdtam; rm -rf $OUT; mkdir -p $OUT
cp -r $PKG/src/evaluation $PKG/src/results_depth_maps $OUT/ 2>/dev/null
cp /tmp/rgbdtam.log $OUT/
ls -la $PKG/src/evaluation $PKG/src/results_depth_maps 2>/dev/null | grep -v "img.*aligned" | head -20

PLY=$PKG/src/results_depth_maps/reconstruction_after_optimization_total.ply
NPTS=0
[ -f $PLY ] && NPTS=$(grep -a -m1 "element vertex" $PLY | awk '{print $3}')
echo "[demo] reconstruction_after_optimization_total.ply vertices: ${NPTS:-0}"

python /catkin_ws/src/rgbdtam/docker/ate.py "$SEQDIR/groundtruth.txt" \
    $PKG/src/evaluation/trajectory_posegraph.txt $PKG/src/evaluation/trajectory_no_posegraph.txt \
    --max "$ATE_MAX" --min-points "${NPTS:-0}"
