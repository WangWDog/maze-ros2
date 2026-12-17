"""One fresh Gazebo trial. Ground truth is recorded, never used for control."""
import csv,json,math,os,sys,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from rclpy.time import Time
from nav2_simple_commander.robot_navigator import BasicNavigator,TaskResult
from geometry_msgs.msg import PoseStamped,PoseWithCovarianceStamped,TwistStamped
from nav_msgs.msg import Odometry,Path as RosPath
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer,TransformListener,TransformException
from astar_ws8 import AStar,Point
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from prepare_mission import wait_for_active,wait_until

assert os.environ['GZ_PARTITION'].startswith('maze_lab_nav_')
out=Path(sys.argv[1])
planner,controller=sys.argv[2:4]
assert planner in ['astar','navfn'] and controller in ['RPP','DWB']
rclpy.init()
n=BasicNavigator()
buf=Buffer(); listener=TransformListener(buf,n)
drive=n.create_publisher(TwistStamped,'/diffdrive_controller/cmd_vel',10)
init=n.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
state={}
def now():return n.get_clock().now().nanoseconds*1e-9
def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def pose(x,y,a=0.):
    m=PoseStamped();m.header.frame_id='map';m.header.stamp=n.get_clock().now().to_msg()
    m.pose.position.x=float(x);m.pose.position.y=float(y)
    m.pose.orientation.z=math.sin(a/2);m.pose.orientation.w=math.cos(a/2)
    return m
def estimate():
    try:
        z=buf.lookup_transform('map','base_link',Time()).transform
        return z.translation.x,z.translation.y,yaw(z.rotation)
    except TransformException:
        return None
def relay(m):
    if state.get('run'):
        drive.publish(m)
        state['v']=m.twist.linear.x;state['w']=m.twist.angular.z
def speed(w=0.):
    m=TwistStamped();m.header.stamp=n.get_clock().now().to_msg()
    m.twist.angular.z=float(w);drive.publish(m)
def record(m):
    t=Time.from_msg(m.header.stamp).nanoseconds*1e-9
    if t-state.get('last',-1)<.05:return
    state['last']=t
    p=m.pose.pose
    est=estimate()
    if est is not None:
        writer.writerow([t,state.get('phase','init'),p.position.x,p.position.y,yaw(p.orientation),*est,state.get('scan'),state.get('v',0),state.get('w',0)])
def scan(m):
    state['scan']=min((x for x in m.ranges if x>0),default=99)
def spin(seconds,w=None):
    end=now()+seconds
    while now()<end:
        if w is not None:speed(w)
        rclpy.spin_once(n,timeout_sec=.04)
def localize():
    wait_for_active(n,'/amcl/get_state')
    wait_until(n,lambda: now()>0 and 'scan' in state,35,'no scan')
    # Nonzero initial error and covariance; do not seed AMCL with perfect truth.
    msg=PoseWithCovarianceStamped()
    seed=pose(-2.38,2.92,.06)
    msg.header=seed.header;msg.pose.pose=seed.pose
    msg.pose.covariance[0]=msg.pose.covariance[7]=.15**2
    msg.pose.covariance[35]=.10**2
    for _ in range(12):
        msg.header.stamp=n.get_clock().now().to_msg()
        init.publish(msg);spin(.55)
        if n.initial_pose_received:break
    wait_for_active(n,'/bt_navigator/get_state')
    wait_until(n,lambda: estimate() is not None,30,'no transform')
    state['phase']='localize'
    print('Prior',seed.pose,'initial AMCL',estimate())
    for rate,secs in [(.45,1.6),(-.45,3.2),(.45,1.6),(0.,2.)]:
        spin(secs,rate)
    print('AMCL',estimate())
def make_path(start,goal):
    t0=time.perf_counter()
    if planner=='navfn':
        path=n.getPath(start,goal,'GridBased',use_start=True)
        assert path and path.poses,'NavFn failed'
    else:
        cm=n.getGlobalCostmap()
        m=cm.metadata
        grid=np.asarray(cm.data,dtype=np.uint8).reshape(m.size_y,m.size_x)
        ox,oy,r=m.origin.position.x,m.origin.position.y,m.resolution
        def pixel(p):
            q=p.pose.position
            return Point(math.floor((q.x-ox)/r),math.floor((q.y-oy)/r))
        astar=AStar(grid)
        points=astar.Run(pixel(start),pixel(goal))
        assert len(points)>1,'A* failed'
        xy=[(ox+(p.x+.5)*r,oy+(p.y+.5)*r) for p in points]
        xy[0]=(start.pose.position.x,start.pose.position.y)
        xy[-1]=(goal.pose.position.x,goal.pose.position.y)
        path=RosPath();path.header=start.header
        for (x,y),(u,v) in zip(xy,xy[1:]):
            path.poses.append(pose(x,y,math.atan2(v-y,u-x)))
        path.poses.append(goal)
        print('expanded',astar.expanded)
    elapsed=(time.perf_counter()-t0)*1000
    if planner=='navfn':
        cm=n.getGlobalCostmap()
    m=cm.metadata
    np.savez_compressed(out/'costmap.npz',grid=np.asarray(cm.data,dtype=np.uint8).reshape(m.size_y,m.size_x),
                        origin=[m.origin.position.x,m.origin.position.y],resolution=m.resolution)
    xy=np.array([(p.pose.position.x,p.pose.position.y) for p in path.poses])
    np.savetxt(out/'path.csv',xy,delimiter=',',header='x,y',comments='')
    return path,elapsed,float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum())
f=open(out/'trajectory.csv','w',buffering=1)
writer=csv.writer(f)
writer.writerow('t,phase,x,y,yaw,mx,my,myaw,min_scan,v,w'.split(','))
n.create_subscription(TwistStamped,'/warehouse/nav_cmd_vel',relay,10)
n.create_subscription(Odometry,'/sim_ground_truth_pose',record,qos)
n.create_subscription(LaserScan,'/scan',scan,qos)
try:
    localize()
    start=pose(-2.5,3.,0.);goal=pose(2.5,3.,math.pi/2)
    path,ms,length=make_path(start,goal)
    state.update(run=True,phase='navigate')
    t=now()
    assert n.followPath(path,controller_id='FollowPath' if controller=='RPP' else 'DWB')
    while not n.isTaskComplete():
        if now()-t>95:
            n.cancelTask();break
    elapsed=now()-t
    result=n.getResult().name
    state.update(run=False,phase='stop')
    spin(.8,0.)
    stats=dict(planner=planner,controller=controller,result=result,planning_service_ms=ms,planned_m=length,sim_s=elapsed,final_estimate=estimate())
    (out/'result.json').write_text(json.dumps(stats,indent=2))
    print(stats)
    if result!='SUCCEEDED':sys.exit(2)
finally:
    speed();f.close();n.destroy_node();rclpy.shutdown()
