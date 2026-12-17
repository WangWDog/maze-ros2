import math
OFFSET=.7

def staging(x,y,a):
    return (x-OFFSET*math.cos(a),y-OFFSET*math.sin(a),a)

def terminal(n,state,now,spin,speed,estimate,pose,key,x,y,a):
    state.update(run=False,phase='dock_'+key,v=0.,w=0.)
    spin(.45,0.)
    if not n.docking_client.wait_for_server(timeout_sec=10):
        raise RuntimeError('DockRobot unavailable')
    initial=estimate()
    t=now()
    state['run']=True
    try:
        print('START DOCK',key,initial,t)
        target=pose(x,y,a)
        # Request latest map -> odom transform at the staging handover.
        target.header.stamp.sec=target.header.stamp.nanosec=0
        if not n.dockRobotByPose(target,'inspection',nav_to_dock=False):
            raise RuntimeError('DockRobot rejected')
        while not n.isTaskComplete():
            if now()-t>75:
                n.cancelTask()
                raise TimeoutError('DockRobot exceeded 75 sim seconds')
        msg=n.result_future.result().result
        item=dict(key=key,start=t,seconds=now()-t,result=n.getResult().name,success=msg.success,
                  error=msg.error_code,detail=msg.error_msg,retries=msg.num_retries,
                  initial=initial,staging=staging(x,y,a),final=estimate())
        print('DOCK RESULT',item)
        return item
    finally:
        state.update(run=False,v=0.,w=0.)
        speed()
