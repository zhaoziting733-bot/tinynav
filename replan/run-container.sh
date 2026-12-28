set -eu
mkdir -p /tmp/tn
cd /tmp/tn
python3 -m zipfile -e scipy*.whl .
export OPENBLAS_NUM_THREADS=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=67 PYTHONPATH="/tmp/tn:$PYTHONPATH" ROBOT_TYPE=go2
python3 -c "import numpy, scipy, sys; print(sys.version.split()[0], numpy.__version__, scipy.__version__)"
python3 -m unittest discover -s tests -p test_simulator_tracking.py -v
for trial in 1 2 3; do echo RUN "$trial"; python3 -u check_ros.py; done
