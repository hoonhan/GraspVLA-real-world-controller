import rospy
import sys
sys.path.append('./vla_client')
from vla_client.modes import GraspMode, DashboardMode
import argparse

arg_parser = argparse.ArgumentParser()
arg_parser.add_argument("--front-camera", type=str, help="front camera serial number")
arg_parser.add_argument("--side-camera", type=str, help="side camera serial number")
arg_parser.add_argument("--controller", default="blocking", choices=["blocking", "nonblocking"])
arg_parser.add_argument("--automatically_put_down", action='store_true', help="automatically put down the object after grasping")
arg_parser.add_argument("--extented_finger", action='store_true', help="use the extention of the finger")
arg_parser.add_argument("--server-ip", type=str)
arg_parser.add_argument("--server-port", type=int)
arg_parser.add_argument("--dashboard", action="store_true", help="start browser dashboard instead of terminal mode")
arg_parser.add_argument("--dashboard-host", type=str, default="0.0.0.0")
arg_parser.add_argument("--dashboard-port", type=int, default=8080)
arg_parser.add_argument("--history-db", type=str, default="dashboard_history.db")
arg_parser.add_argument("--max-grasp-attempts", type=int, default=10)
arg_parser.add_argument("--max-steps-per-command", type=int, default=200)
arg_parser.add_argument("--success-lift-delta", type=float, default=0.04, help="min z lift after close to count as successful grasp")
arg_parser.add_argument("--hold-width-threshold", type=float, default=0.01, help="min gripper width to treat object as held")

if __name__ == "__main__":
    args = arg_parser.parse_args()

    import pyrealsense2
    context = pyrealsense2.context()
    cameras = context.query_devices()
    for i, dev in enumerate(cameras):
        print(f"Cevice {i}: {dev}")
    print('all cameras listed')

    rospy.init_node('vla_controller', anonymous=True, disable_signals=True)
    mode = DashboardMode(args) if args.dashboard else GraspMode(args)
    mode.run()

    rospy.signal_shutdown('done')
