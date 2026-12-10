#!/usr/bin/env python3
"""Replication monitor for the online_motion_planner headless demo.

Waits for the simulation / planner, sends one global goal on /goal (as the RViz 3D-nav-goal
tool would), then records until the goal is reached or a timeout:
  * planning / replanning events and hybrid-A* computation times (parsed from /rosout),
  * travelled path length and time (from /eca_a9/pose_gt),
  * collisions: Gazebo hull contacts (/eca_a9/hull_contacts) and the minimum vertical
    clearance to the ground-truth seabed mesh (sand_heightmap/heightmap.dae).
Prints a summary and '[demo] RESULT: PASS|FAIL'.
"""
import json, math, os, re, sys, time
import numpy as np
import rospy, rospkg
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Log
from gazebo_msgs.msg import ContactsState

ANSI = re.compile(r'\x1b\[[0-9;]*m')


def load_seabed():
    """Seabed height interpolator from the world's heightmap mesh (node scale 50, pose z=-95)."""
    from scipy.interpolate import LinearNDInterpolator
    p = os.path.join(rospkg.RosPack().get_path('uuv_gazebo_worlds'),
                     'models/sand_heightmap/meshes/heightmap.dae')
    s = open(p).read()
    m = re.search(r'<float_array id="[^"]*positions-array" count="\d+">([^<]*)', s)
    v = np.array(m.group(1).split(), float).reshape(-1, 3) * 50.0
    v[:, 2] -= 95.0
    return LinearNDInterpolator(v[:, :2], v[:, 2])


class Monitor:
    def __init__(self):
        g = [float(t) for t in os.environ.get('GOAL', '60 20 -85 0').split()]
        self.goal = np.array(g[:3]); self.goal_yaw = g[3] if len(g) > 3 else 0.0
        self.sim_timeout = float(os.environ.get('SIM_TIMEOUT', '900'))
        self.wall_timeout = float(os.environ.get('TIMEOUT', '2400'))
        self.reach_tol = float(os.environ.get('REACH_TOL', '3.0'))
        self.out = os.environ.get('RESULTS', '/tmp/omp_results')
        os.makedirs(self.out, exist_ok=True)
        self.seabed = load_seabed()
        self.pos = None; self.prev = None; self.length = 0.0
        self.traj = []
        self.min_clear = float('inf'); self.min_clear_at = None; self.closest = float('inf')
        self.contacts = 0; self.contact_names = set()
        self.costs = []; self.wall_costs = []; self.t_plan_wall = None; self.n_new = 0; self.n_replan = 0; self.n_coll_trigger = 0
        self.n_horizon_trigger = 0; self.n_fail = 0; self.reached_msg = False
        self.t_goal = None
        rospy.Subscriber('/eca_a9/pose_gt', Odometry, self.on_odom, queue_size=50)
        rospy.Subscriber('/rosout_agg', Log, self.on_log, queue_size=500)
        rospy.Subscriber('/eca_a9/hull_contacts', ContactsState, self.on_contact, queue_size=50)
        self.goal_pub = rospy.Publisher('/goal', PoseStamped, queue_size=1, latch=True)

    def on_odom(self, m):
        p = m.pose.pose.position
        x = np.array([p.x, p.y, p.z]); self.pos = x
        if self.t_goal is None:
            return
        if self.prev is not None:
            self.length += float(np.linalg.norm(x - self.prev))
        self.prev = x
        t = m.header.stamp.to_sec()
        if not self.traj or t - self.traj[-1][0] >= 0.5:
            h = float(self.seabed(p.x, p.y)) if abs(p.x) < 250 and abs(p.y) < 250 else -95.0
            c = p.z - h - 0.115  # hull radius
            self.traj.append((t, p.x, p.y, p.z, c))
            if c < self.min_clear:
                self.min_clear, self.min_clear_at = c, (p.x, p.y, p.z)

    def on_contact(self, m):
        if self.t_goal is None:
            return
        hits = [s for s in m.states if not s.collision2_name.startswith('eca_a9')]
        if hits:
            self.contacts += 1
            for s in hits:
                self.contact_names.add(s.collision2_name)

    def on_log(self, m):
        if 'online_motion_planner' not in m.name:
            return
        s = ANSI.sub('', m.msg).strip()
        if self.t_goal is None:
            return
        now = time.time()
        mm = re.search(r'hybridAStar calculation cost ([0-9.eE+-]+)s', s)
        if mm:
            # the node measures the search with ros::Time (= simulated time under use_sim_time);
            # also record the wall-clock gap between the NEWPLAN/REPLAN log and this log line
            self.costs.append(float(mm.group(1)))
            if self.t_plan_wall is not None:
                self.wall_costs.append(now - self.t_plan_wall)
                self.t_plan_wall = None
        elif s.startswith('New Plan'):
            self.n_new += 1; self.t_plan_wall = now
        elif s.startswith('REPLAN'):
            self.n_replan += 1; self.t_plan_wall = now
        elif 'Future Traj Collision' in s:
            self.n_coll_trigger += 1
        elif 'Get the Replan Horizon' in s:
            self.n_horizon_trigger += 1
        elif 'Failed to find a path' in s:
            self.n_fail += 1
        elif 'Reached Goal' in s:
            self.reached_msg = True

    def run(self):
        w0 = time.time()
        rospy.loginfo('[demo] waiting for vehicle pose and planner ...')
        while not rospy.is_shutdown() and (self.pos is None or self.goal_pub.get_num_connections() == 0):
            if time.time() - w0 > 600:
                print('[demo] ERROR: simulation/planner did not come up'); return self.finish(False, 'startup timeout')
            time.sleep(0.5)
        # let the vehicle settle and the forward sonar populate the map for a few sim seconds
        t0 = rospy.Time.now().to_sec()
        while not rospy.is_shutdown() and rospy.Time.now().to_sec() - t0 < 8.0:
            time.sleep(0.2)
        self.start = self.pos.copy()
        g = PoseStamped(); g.header.frame_id = 'world'; g.header.stamp = rospy.Time.now()
        g.pose.position.x, g.pose.position.y, g.pose.position.z = self.goal
        g.pose.orientation.z = math.sin(self.goal_yaw / 2); g.pose.orientation.w = math.cos(self.goal_yaw / 2)
        self.t_goal = rospy.Time.now().to_sec(); self.w_goal = time.time()
        self.goal_pub.publish(g)
        print('[demo] start %s  goal %s  (straight-line %.1f m)' % (np.round(self.start, 1), self.goal,
              np.linalg.norm(self.goal - self.start)), flush=True)
        last = 0; reason = 'timeout'
        stall_ref, stall_t = self.pos.copy(), 0.0
        while not rospy.is_shutdown():
            time.sleep(0.5)
            ts = rospy.Time.now().to_sec() - self.t_goal
            d = float(np.linalg.norm(self.pos - self.goal)); self.closest = min(self.closest, d)
            if np.linalg.norm(self.pos - stall_ref) > 3.0:
                stall_ref, stall_t = self.pos.copy(), ts
            elif ts - stall_t > 120.0:
                print('[demo] vehicle has not moved for 120 s (sim) -> stalled', flush=True)
                reason = 'stalled'; break
            if ts - last >= 30:
                last = ts
                print('[demo] t_sim=%5.0fs  wall=%5.0fs  pos=%s  dist_to_goal=%.1f m  plans=%d  replans=%d  min_clear=%.2f m'
                      % (ts, time.time() - self.w_goal, np.round(self.pos, 1), d, self.n_new, self.n_replan,
                         self.min_clear), flush=True)
            if self.reached_msg or d < self.reach_tol:
                time.sleep(2.0); reason = 'reached'; break
            if ts > self.sim_timeout or time.time() - self.w_goal > self.wall_timeout:
                break
        return self.finish(reason == 'reached', reason)

    def finish(self, reached, reason):
        ts = rospy.Time.now().to_sec() - self.t_goal if self.t_goal else 0.0
        d = float(np.linalg.norm(self.pos - self.goal)) if self.pos is not None else float('nan')
        straight = float(np.linalg.norm(self.goal - self.start)) if self.t_goal else float('nan')
        c = np.array(self.costs) if self.costs else np.array([np.nan])
        cw = np.array(self.wall_costs) if self.wall_costs else np.array([np.nan])
        collision_free = self.contacts == 0 and self.min_clear > 0
        res = dict(reason=reason, reached=reached, planner_reached_goal_msg=self.reached_msg,
                   final_dist_to_goal_m=d, closest_approach_m=self.closest, sim_time_s=ts, path_length_m=self.length,
                   straight_line_m=straight, path_ratio=self.length / straight if straight else None,
                   avg_speed_mps=self.length / ts if ts > 0 else None,
                   n_new_plan=self.n_new, n_replan=self.n_replan, n_collision_triggered=self.n_coll_trigger,
                   n_horizon_triggered=self.n_horizon_trigger, n_failed_search=self.n_fail,
                   n_searches=len(self.costs), plan_time_sim_mean_s=float(np.nanmean(c)),
                   plan_time_sim_max_s=float(np.nanmax(c)),
                   plan_time_wall_mean_s=float(np.nanmean(cw)), plan_time_wall_median_s=float(np.nanmedian(cw)),
                   plan_time_wall_max_s=float(np.nanmax(cw)),
                   hull_contact_msgs=self.contacts, contact_with=sorted(self.contact_names),
                   min_seabed_clearance_m=self.min_clear, min_clearance_at=self.min_clear_at,
                   collision_free=collision_free)
        json.dump(res, open(os.path.join(self.out, 'summary.json'), 'w'), indent=2, default=str)
        np.savetxt(os.path.join(self.out, 'trajectory.csv'), np.array(self.traj) if self.traj else np.zeros((0, 5)),
                   delimiter=',', header='t,x,y,z,seabed_clearance', fmt='%.3f')
        with open(os.path.join(self.out, 'plan_times.csv'), 'w') as f:
            f.write('sim_s,wall_s\n')
            for i, v in enumerate(self.costs):
                f.write('%.4f,%s\n' % (v, ('%.4f' % self.wall_costs[i]) if i < len(self.wall_costs) else ''))
        print('[demo] ===== summary =====')
        for k, v in res.items():
            print('[demo] %-26s %s' % (k, ('%.4g' % v) if isinstance(v, float) else v))
        ok = reached and collision_free
        print('[demo] RESULT: %s (goal %s, %s, %d searches, mean A* time %.3f s wall, path %.1f m)'
              % ('PASS' if ok else 'FAIL', 'reached' if reached else 'NOT reached',
                 'collision-free' if collision_free else 'COLLISION', len(self.costs),
                 float(np.nanmean(cw)), self.length), flush=True)
        return ok


if __name__ == '__main__':
    rospy.init_node('omp_demo_monitor', disable_signals=True)
    ok = Monitor().run()
    sys.exit(0 if ok else 1)
