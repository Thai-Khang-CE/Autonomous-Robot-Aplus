import os,signal,time,json,threading,traceback
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import LaserScan

class TraceExecutor(SingleThreadedExecutor):
    def _take_subscription(self,sub):
        started=time.monotonic_ns()
        try:
            return super()._take_subscription(sub)
        except BaseException as exc:
            emit('take_exception',topic=sub.topic_name,message_type=str(sub.msg_type),started_ns=started,exception=repr(exc),traceback=traceback.format_exc())
            raise

def emit(event,**fields):
    print(json.dumps(dict(event=event,mono_ns=time.monotonic_ns(),pid=os.getpid(),tid=threading.get_native_id(),**fields)),flush=True)

rclpy.init()
node=rclpy.create_node('subscription_shutdown_fixture')
executor=TraceExecutor();executor.add_node(node)
count=[0]
def callback(message): count[0]+=1
sub=node.create_subscription(LaserScan,'/diagnostic/scan',callback,10)
pub=node.create_publisher(LaserScan,'/diagnostic/scan',10)
msg=LaserScan();msg.ranges=[1.1]*360
node.create_timer(0.001,lambda:pub.publish(msg))
emit('subscription_created',topic=sub.topic_name,boot_id=open('/proc/sys/kernel/random/boot_id').read().strip())
def interrupt():
    time.sleep(1)
    emit('sigint_requested',received=count[0])
    os.kill(os.getpid(),signal.SIGINT)
thread=threading.Thread(target=interrupt);thread.start()
try:
    executor.spin()
except KeyboardInterrupt:
    emit('keyboard_interrupt')
except BaseException as exc:
    emit('executor_exception',exception=repr(exc),traceback=traceback.format_exc())
    raise
finally:
    emit('cleanup_start',received=count[0])
    executor.shutdown();node.destroy_node();rclpy.try_shutdown();thread.join()
    emit('cleanup_end')
