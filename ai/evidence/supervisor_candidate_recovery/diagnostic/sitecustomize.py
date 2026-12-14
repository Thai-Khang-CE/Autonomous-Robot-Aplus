import os
if os.environ.get('APLUS_TAKE_DIAGNOSTIC') == '1':
    import json,time,threading,traceback
    from rclpy.executors import Executor
    original = Executor._take_subscription
    def diagnosed_take(self, sub):
        started=time.monotonic_ns()
        try:
            return original(self,sub)
        except BaseException as exc:
            record=dict(event='subscription_take_exception', topic=sub.topic_name, message_type=str(sub.msg_type), pid=os.getpid(),tid=threading.get_native_id(),start_monotonic_ns=started,end_monotonic_ns=time.monotonic_ns(),boot_id=open('/proc/sys/kernel/random/boot_id').read().strip(),exception=repr(exc),traceback=traceback.format_exc())
            path=os.environ['APLUS_TAKE_LOG_DIR']+'/take-'+str(os.getpid())+'.jsonl'
            with open(path,'a') as stream:
                stream.write(json.dumps(record)+chr(10));stream.flush();os.fsync(stream.fileno())
            raise
    Executor._take_subscription=diagnosed_take
