import rclpy
from rclpy.node import Node
import numpy as np
from feb_msgs.msg import State
from feb_msgs.msg import FebPath
from feb_msgs.msg import Map
from std_msgs.msg import Bool
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker
from all_settings.all_settings import LocalOptSettings as settings
from all_settings.all_settings import MPCSettings as mpc_settings
from sensor_msgs.msg import PointCloud
from geometry_msgs.msg import Point32
from .local_opt_compiled import CompiledLocalOpt
from .distance_cone_order import distance_cone_order
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Pose
from geometry_msgs.msg import Quaternion, Point
import matplotlib.pyplot as plt
from time import sleep, perf_counter
from .distance_cone_order import distance_cone_order
from .ConeHistory import ConeHistory
from .ConeVisualizer import ConeVisualizer
from .GifVisualizer import GifVisualizer
from .ConeOrdering import ConeOrdering
from .funny_cone_ordering import cone_ordering as funny_cone_ordering
# import matplotlib.pyplot as plt
class LocalPath(Node):
    def __init__(self):
        # plt.ion()
        # self.fig, self.ax = plt.subplots()
        super().__init__("local_path")
        self.cone_history = ConeHistory()
        self.GifVisualizer = None
        if settings.save_to_gif:
        # if True:
            self.GifVisualizer = GifVisualizer(gif_filename="local_cone_ordering.gif", fps=10)

        self.distance_cone_order = settings.distance_cone_order
        #Publishers
        self.pc_publisher = self.create_publisher(FebPath, '/path/local', 1)
        self.pointcloud_pub = self.create_publisher(PointCloud, '/path/local/viz', 5)
        self.path_pub = self.create_publisher(Path, '/path/local/vizpath', 1)
        self.cone_order_pub = self.create_publisher(Marker, '/path/local/vizconeorder', 1)

        #Subscribers
        self.pc_subscriber = self.create_subscription(Map, '/slam/map/local', self.listener_cb, 1)
        self.pc_subscriber = self.create_subscription(Map, '/slam/map/global', self.global_listener_cb, 1)
        self.pc_subscriber = self.create_subscription(Bool, '/path/finished', self.finished_cb, 1)
        self.state_subscriber = self.create_subscription(State, '/slam/state', self.state_callback, 1)
        self.g = CompiledLocalOpt(**settings)
        print("inited local opt")
        # self.g.construct_solver()
        self.g.construct_solver(generate_c=False, compile_c=False, use_c=False)
        print("constructed solver")
        self.state = np.array([0.,0.,0.,0.,0.])
        print("done")
        self.fails = -1
        self.finished = False
        self.res = None
    def finished_cb(self, msg: Bool):
        self.finished = True

    def global_listener_cb(self, msg):
        self.destroy_node() # we don't need anymore after we get the global path

    def listener_cb(self, msg: Map):
        starting_time = perf_counter()
        if self.finished:
            return
        llen = len(list(msg.left_cones_x))
        rlen = len(list(msg.right_cones_x))
        print(f'llen={llen}, rlen={rlen}')
        if ((llen==0 or rlen==0) or
            (llen==1 and rlen < 2) or
            (rlen==1 and llen < 2)):
            print('REJECTED')
            return
        print('ACCEPTED')
        # if len(list(msg.left_cones_x))<=1 and len(list(msg.right_cones_x))<=2:
        #     return

        if self.distance_cone_order:
            start = perf_counter()
            # left, right = distance_cone_order(msg, self.state)
            left, right = funny_cone_ordering(msg, self.state)
            if left is None or right is None:
                return
            co_msg = Marker()
            co_msg.header.frame_id = 'map'
            co_msg.id = 0
            co_msg.ns = 'cone_ordering'
            co_msg.action=0
            co_msg.type = Marker.LINE_LIST
            co_msg.pose = Pose()
            co_msg.scale.x = 0.1
            co_msg.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)
            print(left.shape, right.shape)
            co_msg.points = sum([[Point(x=float(l[0]), y=float(l[1]), z=0.0), Point(x=float(r[0]), y=float(r[1]), z=0.0)] for l, r in zip(left, right)], start=[])
            self.cone_order_pub.publish(co_msg)
            # self.ax.clear()
            # self.ax.scatter(*left.T, c='blue')
            # self.ax.scatter(*right.T, c='yellow')
            # self.fig.canvas.draw()
            print("TIME TAKEN FOR CONE ORDER: ", perf_counter() - start)
        else:
            left, right = ConeOrdering(msg, self.state, self.cone_history, self.GifVisualizer)

        start_solve = perf_counter()
        try:
            self.res = self.g.solve(left, right, self.state, err_ok=(self.fails>-0.5 and self.fails <=2))
            if self.res['t'][-1]<0.1:
                print('PATH TOO SHORT (<0.1s)')
                return
            self.fails=0
        except AssertionError:
            self.fails += 1
            if 1 <= self.fails <= 2 or self.res is None:
                return
        except UnboundLocalError:
            print('UNBOUND LOCAL ERROR!!!')
            return
        finish_solve = perf_counter()
        print("TIME TAKEN FOR SOLVE: ", finish_solve - start_solve)
        res = self.res
        # print("ok after solve try/except")
        states, controls = self.g.to_constant_tgrid(mpc_settings.DT*0.1, **self.res)

        print("TIME TAKEN FOR T GRID: ", perf_counter() - finish_solve)
        # print("ok converting to constant tgrid")
        # states = np.zeros((50, 4))
        path_msg = FebPath()
        # print("ok creating FebPath message")
        path_msg.x = states[:, 0].flatten().tolist()
        path_msg.y = states[:, 1].flatten().tolist()
        path_msg.psi = states[:, 2].flatten().tolist()
        path_msg.v = states[:, 3].flatten().tolist()
        path_msg.th = states[:, 4].flatten().tolist()
        path_msg.a = controls[:, 0].flatten().tolist()
        path_msg.thdot = controls[:, 1].flatten().tolist()
        # print('MAP Message About to Publish')
        # with open("sim_data.txt", "a") as f:
        #     print("---------------------------------------")
        #     print("From PNC: ")
        #     print("local path:", path_msg, file=f)
        #     print("----------------------------------------")
        self.pc_publisher.publish(path_msg)
        finishing_time = perf_counter()
        print("TOTAL TIME: ", finishing_time - starting_time)
        pc_msg = PointCloud()
        pts = []

        leftmap, rightmap = (
            np.array([list(msg.left_cones_x), list(msg.left_cones_y)]).T,
            np.array([list(msg.right_cones_x), list(msg.right_cones_y)]).T,
        )

        m = Path()
        poses = []
        for x in states:
            poses.append(PoseStamped())
            poses[-1].pose.position.x = x[0]
            poses[-1].pose.position.y = x[1]
            poses[-1].pose.position.z = 0.0
            poses[-1].header.frame_id = "map"
            poses[-1].pose.orientation.w = np.cos(x[2]/2)
            poses[-1].pose.orientation.x = 0.0
            poses[-1].pose.orientation.y = 0.0
            poses[-1].pose.orientation.z = np.sin(x[2]/2)
            # print("APPENDED:", poses[-1])

        m.poses = poses
        m.header.frame_id = "map"

        self.path_pub.publish(m)


    def state_callback(self, carstate: State):
        # self.state = [0, 0, 0, 0]
        self.state[0] = carstate.x # x value
        self.state[1] = carstate.y # y value
        ### MPC Assumes the veloccity and heading are flipped
        self.state[2] = carstate.heading # velocity
        self.state[3] = carstate.velocity # heading
        self.state[4] = carstate.theta


def main(args=None):
    rclpy.init(args=args)
    local_path_node = LocalPath()
    rclpy.spin(local_path_node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()
