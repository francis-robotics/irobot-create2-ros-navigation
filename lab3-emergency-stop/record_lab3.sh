#!/usr/bin/env bash
# Select and record a Lab 3 input. Movement starts separately with rosrun.
set -eo pipefail
test_name=${1:-}
case "$test_name" in
    baseline) example=02_forward_30cm.txt ;;
    turn) example=03_contact_turn_90deg.txt ;;
    forward) example=04_contact_forward_dq.txt ;;
    square) example=05_square_dq.txt ;;
    mimo_forward) example=06_contact_forward_mimo.txt ;;
    mimo_turn) example=07_contact_turn_mimo.txt ;;
    mimo_square) example=08_square_mimo.txt ;;
    next_goal) example=09_abort_and_next.txt ;;
    *) echo "Usage: bash record_lab3.sh baseline|turn|forward|square|mimo_forward|mimo_turn|mimo_square|next_goal" >&2; exit 1 ;;
esac

source /opt/ros/noetic/setup.bash
source "$HOME/workspace/ros/devel/setup.bash"
unset ROS_IP ROS_HOSTNAME
export ROS_MASTER_URI=http://localhost:11311
package_dir="$(rospack find lab3)"
data_dir="$package_dir/data"
rostopic list >/dev/null
if [ "$(rostopic type /bumper)" != create_msgs/Bumper ]; then
    echo "Expected /bumper of type create_msgs/Bumper. Check the driver first." >&2
    exit 1
fi

mkdir -p "$HOME/robot_recordings"
run_stamp="$(date +%Y%m%d_%H%M%S)"
run_dir="$(mktemp -d "$HOME/robot_recordings/lab3_${test_name}_${run_stamp}_XXXXXX")"
cp "$data_dir/goToPoseCreateInput.txt" "$run_dir/input_before_selection.txt"
cp "$data_dir/examples/$example" "$data_dir/goToPoseCreateInput.txt"
cp "$data_dir/goToPoseCreateInput.txt" "$run_dir/input.txt"
parameter_file="$(head -n 1 "$data_dir/goToPoseCreateInput.txt" | tr -d '\r')"
cp "$data_dir/$parameter_file" "$run_dir/parameters_used.txt"
printf '%s\n' "$parameter_file" > "$run_dir/parameter_filename.txt"
cp "$package_dir/src/foyediraImplementation.cpp" "$run_dir/"
cp "$package_dir/src/foyediraApplication.cpp" "$run_dir/"
cp "$package_dir/include/lab3/foyedira.h" "$run_dir/"
rosparam dump "$run_dir/driver_parameters.yaml" /create_driver
{
    printf 'create_driver: '; rosversion create_driver
    printf 'libcreate: '; rosversion libcreate
} > "$run_dir/versions.txt"
printf '%s\n' "$run_dir" > "$HOME/robot_recordings/current_lab3_run.txt"
echo "Recording folder: $run_dir"
echo "Wait for recording to begin, then run the Lab 3 movement command in another terminal."
exec rosbag record -O "$run_dir/run.bag" /odom /cmd_vel /bumper /rosout
