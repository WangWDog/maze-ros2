from pathlib import Path
import shutil,yaml
root=Path(__file__).resolve().parent
lab=root.parent
overlay=root/'prefix/share'
idx=overlay/'ament_index/resource_index/packages'
idx.mkdir(parents=True,exist_ok=True)
(idx/'nav2_bringup').touch()
pkg=overlay/'nav2_bringup'
shutil.copytree('/opt/ros/jazzy/share/nav2_bringup',pkg,dirs_exist_ok=True)
p=pkg/'launch/navigation_launch.py'
s=p.read_text()
i=s.index("executable='opennav_docking'")
j=s.index("remappings=remappings,",i)
s=s[:j]+s[j:].replace("remappings=remappings,", "remappings=remappings + [('cmd_vel','cmd_vel_nav')],",1)
p.write_text(s)
c=yaml.safe_load((lab/'patrol/nav.yaml').read_text())
d=c['docking_server']['ros__parameters']
d['dock_plugins']=['inspection']
del d['simple_charging_dock']
d['inspection']=dict(plugin='opennav_docking::SimpleNonChargingDock',docking_threshold=.03,staging_x_offset=-.7,
 staging_yaw_offset=0.,use_external_detection_pose=False,use_stall_detection=False)
d['controller'].update(v_linear_min=.05,v_linear_max=.15)
d['max_retries']=1
(root/'nav.yaml').write_text(yaml.safe_dump(c,sort_keys=False))
