# env.sh without the rammp-interfaces workspace: sensor_msgs ships with ros-base.
here="$(git rev-parse --show-toplevel)/tools/ros2_bench"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0
MIB_IP=192.168.4.1
iface="$(route -n get "$MIB_IP" | awk '/interface:/ {print $2}')"
MIB_HOST_IP="$(ipconfig getifaddr "$iface")"
mkdir -p "$here/.pixi"
sed -e "s/MIB_HOST_IP/$MIB_HOST_IP/" -e "s/MIB_IP/$MIB_IP/" "$here/fastdds_mib.xml" > "$here/.pixi/fastdds_mib.xml"
export FASTRTPS_DEFAULT_PROFILES_FILE="$here/.pixi/fastdds_mib.xml" FASTDDS_DEFAULT_PROFILES_FILE="$here/.pixi/fastdds_mib.xml"
echo "ROS 2 on $MIB_HOST_IP ($iface), MIB at $MIB_IP" >&2
