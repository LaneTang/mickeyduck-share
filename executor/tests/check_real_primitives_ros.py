import sys,threading,time,json
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String
from sensor_msgs.msg import JointState,Imu
from duck_interfaces.action import Primitive
from duck_interfaces.msg import RobotState
from real_primitives import RealPrimitives
class Grounding:
 def tag(self,*args):return {'seen':False,'fresh':False}
rclpy.init()
node=Node('test_fake_executor')
pub=node.create_publisher(String,'/console/challenge',1)
ack=node.create_publisher(String,'/console/heartbeat_ack',10)
node.create_subscription(String,'/console/heartbeat',lambda m:ack.publish(m),10)
state=node.create_publisher(RobotState,'/robot_state',1)
joints=node.create_publisher(JointState,'/joint_states',1)
imu=node.create_publisher(Imu,'/imu',1)
runtime_mode='STAND'
def tick():
 pub.publish(String(data=str(time.monotonic_ns())))
 state.publish(RobotState(mode=runtime_mode,yaw=0.,tilt=0.,battery_voltage=7.5))
 joints.publish(JointState(name=['head_pitch'],position=[0.],velocity=[0.]))
 imu.publish(Imu())
node.create_timer(.02,tick)
def execute(goal):
 assert goal.request.console_session and goal.request.challenge
 if goal.request.name == 'walk':
  until = time.monotonic()+2
  while time.monotonic()<until:
   if goal.is_cancel_requested:
    goal.canceled()
    return Primitive.Result(status='cancelled',summary_json='{}')
   time.sleep(.01)
 goal.succeed()
 return Primitive.Result(status='success',summary_json=json.dumps({'delta_yaw':.2,'tilt':0.,'battery_voltage':7.5}))
server=ActionServer(node,Primitive,'/primitive',execute,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=ReentrantCallbackGroup())
ex=MultiThreadedExecutor(3);ex.add_node(node)
thread=threading.Thread(target=ex.spin);thread.start()
client=RealPrimitives({},grounding=Grounding())
try:
 result=client.execute({'name':'turn','args':{'angle':.2}},timeout=3)
 assert result['status']=='success' and result['delta_yaw_rad']==.2,result
 obs=client.observe();assert not obs['tag']['seen'] and obs['voltage']==7.5,obs
 for mode in ('FELL','SENSOR_FAULT','LOW_VOLTAGE','COMMAND_EXPIRED','ESTOP'):
  runtime_mode=mode
  deadline=time.monotonic()+2
  while True:
   obs=client.observe()
   if obs['runtime_mode']==mode:break
   assert time.monotonic()<deadline,obs
   time.sleep(.01)
  assert obs['last']['status']=='fault' and obs['last']['reason']==mode,obs
  assert obs['fell']==(mode=='FELL'),obs
 runtime_mode='STAND'
 result=client.execute({'name':'walk','args':{'speed':.1,'duration':2}},timeout=.15)
 assert result['status']=='timeout' and client.active is None,result
 print('PASS heartbeat/action/result/observation/all-runtime-faults/timeout-cancel/cleanup',flush=True)
finally:
 client.close();ex.shutdown();thread.join();node.destroy_node();rclpy.shutdown()
