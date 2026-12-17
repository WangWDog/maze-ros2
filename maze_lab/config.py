import yaml
from pathlib import Path
cfg=yaml.safe_load(Path('../nav2-rpp.yaml').read_text())
c=cfg['controller_server']['ros__parameters']
c['controller_plugins']=['FollowPath','DWB']
c['general_goal_checker'].update(xy_goal_tolerance=.14,yaw_goal_tolerance=.22)
c['FollowPath']['desired_linear_vel']=.26
c['DWB']={
    'plugin':'dwb_core::DWBLocalPlanner','min_vel_x':0.,'max_vel_x':.26,
    'min_vel_y':0.,'max_vel_y':0.,'max_vel_theta':1.,'min_speed_xy':0.,
    'max_speed_xy':.26,'min_speed_theta':0.,'acc_lim_x':2.5,'acc_lim_y':0.,
    'acc_lim_theta':3.2,'decel_lim_x':-2.5,'decel_lim_y':0.,'decel_lim_theta':-3.2,
    'vx_samples':18,'vy_samples':1,'vtheta_samples':32,'sim_time':1.5,
    'linear_granularity':.05,'angular_granularity':.025,'transform_tolerance':.3,
    'xy_goal_tolerance':.14,'trans_stopped_velocity':.04,'short_circuit_trajectory_evaluation':True,
    'stateful':True,'critics':['RotateToGoal','Oscillation','BaseObstacle','GoalAlign','PathAlign','PathDist','GoalDist'],
    'BaseObstacle.scale':.04,'PathAlign.scale':32.,'PathAlign.forward_point_distance':.1,
    'GoalAlign.scale':24.,'GoalAlign.forward_point_distance':.1,
    'PathDist.scale':32.,'GoalDist.scale':24.,'RotateToGoal.scale':32.,
    'RotateToGoal.slowing_factor':5.,'RotateToGoal.lookahead_time':-1.}
cfg['planner_server']['ros__parameters']['GridBased'].update(allow_unknown=False,tolerance=.1)
for key in ['global_costmap','local_costmap']:
    m=cfg[key][key]['ros__parameters']
    m['resolution']=.05
    if key=='global_costmap':m['plugins']=['static_layer','inflation_layer']
    m['inflation_layer'].update(inflation_radius=.65,cost_scaling_factor=4.)
Path('nav.yaml').write_text(yaml.safe_dump(cfg,sort_keys=False))
