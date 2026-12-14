import os,pathlib,signal,time
signal.signal(signal.SIGINT,signal.SIG_IGN)
signal.signal(signal.SIGTERM,signal.SIG_IGN)
os.fork()
pathlib.Path('/home/nvviet05/robot_aplus_ws/repo/ai/evidence/rsp_signal_diagnosis/timeout_fallback',"ready_"+str(os.getpid())).write_text(str(os.getpgrp()))
time.sleep(30)
