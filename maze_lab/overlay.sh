set -e
root="$PWD/overlay"
mkdir -p "$root/share/ament_index/resource_index/packages"
for pkg in turtlebot4_description irobot_create_description; do
    touch "$root/share/ament_index/resource_index/packages/$pkg"
    cp -r /opt/ros/jazzy/share/$pkg "$root/share/"
done
sed -i '/<sensor name="rgbd_camera"/,/<\/sensor>/d' "$root/share/turtlebot4_description/urdf/sensors/oakd.urdf.xacro"
sed -i 's/update_rate="62.0"/update_rate="10.0"/;s/visualize="1"/visualize="0"/' "$root/share/turtlebot4_description/urdf/sensors/rplidar.urdf.xacro"
sed -i 's/update_rate="${update_rate}"/update_rate="2"/' "$root"/share/irobot_create_description/urdf/sensors/{cliff_sensor,ir_intensity}.urdf.xacro
