import mmap,os,struct,time
from pathlib import Path
if os.environ.get("APLUS_DIRECT_PUBLISH_STATE"):
    from rclpy.publisher import Publisher
    original=Publisher.publish
    shared=None;sequence=0
    def observed_publish(self,message):
        global shared,sequence
        if self.topic_name!="/cmd_vel":return original(self,message)
        assert all(x==0 for x in (message.linear.x,message.linear.y,message.linear.z,message.angular.x,message.angular.y,message.angular.z)), "diagnostic permits zero only"
        if shared is None:
            fd=os.open(os.environ["APLUS_DIRECT_PUBLISH_STATE"],os.O_RDWR|os.O_CREAT|os.O_EXCL,0o600)
            os.ftruncate(fd,32);shared=mmap.mmap(fd,32);os.close(fd)
        sequence+=1
        struct.pack_into("QQQQ",shared,0,os.getpid(),sequence,time.monotonic_ns(),0)
        original(self,message)
        struct.pack_into("Q",shared,24,time.monotonic_ns())
    Publisher.publish=observed_publish
