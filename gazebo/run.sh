set -eu
export OPENBLAS_NUM_THREADS=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROBOT_TYPE=go2
export GZ_IP=127.0.0.1 PYTHONPATH="$PWD:$PYTHONPATH"
python3 -m zipfile -e scipy*.whl .
python3 -c "import sys, numpy, scipy;print('VERSIONS',sys.version.split()[0],numpy.__version__,scipy.__version__)"
gz sim --versions
ros2 pkg prefix ros_gz_bridge
python3 scene.py
idx=0
trial() {
    idx=$((idx+1))
    echo "TRIAL $idx $*"
    ROS_DOMAIN_ID=$((64+idx)) GZ_PARTITION=bench_$idx timeout 48 python3 -u trial.py "$@"
}
for repeat in 1 2 3; do
    echo "REPEAT $repeat"
    order="0 1"
    if [ "$repeat" = 2 ]; then order="1 0"; fi
    for scene in "0 0" "0 0.12" "0.32142857142857145 0" "0.32142857142857145 0.12" "-0.32142857142857145 -0.12"; do
        for mode in $order; do trial "$mode" $scene; done
    done
done
