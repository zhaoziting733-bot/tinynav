"""Run TinyNav's own CPU trajectory generator and path publisher, offline."""
import math
from types import SimpleNamespace as Msg
import sys
from unittest.mock import patch
import numpy as np
from scipy.spatial.transform import Rotation
from test_simulator_tracking import header, odom, ROBOT
from tinynav.platforms.simulator_tracking import SimulatorTracker

def stamped():
    return Msg(header=Msg(),pose=Msg(position=Msg(),orientation=Msg()))

def wallclock(*a,**kw):
    return lambda f:f

ros={
    'rclpy':Msg(),'rclpy.node':Msg(Node=object),'rclpy.executors':Msg(ExternalShutdownException=Exception),
    'rclpy.experimental.events_executor':Msg(EventsExecutor=object),'rclpy.time':Msg(Time=object),
    'geometry_msgs.msg':Msg(PoseStamped=stamped,Point32=object,TransformStamped=object),
    'nav_msgs.msg':Msg(Path=lambda:Msg(header=Msg(),poses=[]),Odometry=object,OccupancyGrid=object),
    'sensor_msgs.msg':Msg(Image=object,CameraInfo=object,PointField=object,PointCloud2=object,PointCloud=object),
    'sensor_msgs_py':Msg(point_cloud2=Msg()),'sensor_msgs_py.point_cloud2':Msg(),
    'std_msgs.msg':Msg(Header=object),'cv_bridge':Msg(CvBridge=object),'message_filters':Msg(),
    'codetiming':Msg(Timer=wallclock),'fufpy':Msg(),'tinynav.core.func':Msg(lru_cache_numpy=wallclock)
}
sys.modules.update(ros)
from tinynav.core.planning_node import PlanningNode,generate_trajectories

def generate(state):
    theta=state[2]
    camrot=Rotation.from_euler('z',theta)*Rotation.from_matrix([[0,0,1],[-1,0,0],[0,-1,0]])
    cam=np.eye(4)
    cam[:3,:3]=camrot.as_matrix()
    cam[:3,3]=np.array([state[0],state[1],0])+camrot.apply(ROBOT.cam_offset_3d)
    origin=PlanningNode.camera_to_robot_center(None,cam)
    return generate_trajectories(origin,camrot.as_quat())

def publish(stamp,trajectories,index):
    output=[]
    node=Msg(path_pub=Msg(publish=output.append))
    PlanningNode.publish_selected_path(node,trajectories,[index],header(stamp))
    return output[0]

def path(stamp,state,v,w):
    traj,params=generate(state)
    index=np.argmin(np.linalg.norm(params-[v,-w],axis=1))
    assert np.allclose(params[index],[v,-w]),(v,w,params[index])
    return publish(stamp,traj,index)

if __name__=='__main__':
    count=0
    max_error=0
    for heading in (0,math.pi-.02,-math.pi+.01,1.1):
        state=(5.6,-12.4,heading)
        traj,params=generate(state)
        for i,(v,omega) in enumerate(params):
            msg=publish(100,traj,i)
            tr=SimulatorTracker(ROBOT)
            tr.set_path(msg,0)
            tr.set_odometry(odom(100,state),0)
            cmd=tr.command(0)
            count+=1
            assert len(msg.poses)==4
            assert all(p.header.stamp==msg.header.stamp for p in msg.poses)
            error=np.max(np.abs(np.array(cmd)-[v,-omega]))
            max_error=max(max_error,error)
            assert error<1e-7, (i, cmd, v, omega)
    print('Planner -> path -> tracker for',count,'samples passed. Max absolute speed or yaw-rate error',max_error)
