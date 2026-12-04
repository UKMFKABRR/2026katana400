"""Desktop GUI to drive the Katana 400 simulation, on the same PC or from another PC on the network.

    ros2 run katana400_ros2 katana_gui

Cartesian tab: type a tool target (x, y, z in mm, gripper pitch), solve the inverse kinematics, look at every
solution (joint limits, FK check) and send the one you pick. Joint tab: move each joint with a slider and
watch the forward kinematics. The right-hand panel shows the robot's live joint angles and tool position from
/joint_states. For two PCs, run network_setup on both first (see the README).
"""
import math
import os
import threading
import time
import tkinter as tk
from tkinter import ttk

from katana400_ros2 import kinematics as kin

TOPIC = '/arm_controller/joint_trajectory'
READY_DEG = [0.0, 90.0, -90.0, 0.0, 0.0]
PRESETS = [  # (label, x, y, z, pitch) in mm / deg
    ('Worked Ex. (300, 200, 50)', 300.0, 200.0, 50.0, -90.0),
    ('Lab point (250, 250, 60)', 250.0, 250.0, 60.0, -90.0),
    ('Above (300, 200, 150)', 300.0, 200.0, 150.0, -90.0),
    ('Out of reach (500, 0, 50)', 500.0, 0.0, 50.0, -90.0),
]


def fmt_joints(q):
    return ', '.join(f'{v:.2f}' for v in q)


def solve(x, y, z, pitch):
    """IK result as display rows: (label, joints_deg, within_limits, fk_xyz)."""
    res = kin.ik(x, y, z, pitch)
    rows = []
    for s in res['solutions']:
        rows.append((f"{s['branch']} elbow-{s['elbow']}", s['joints_deg'], s['within_limits'], kin.fk(s['joints_deg'])))
    return res, rows


def joint_state_to_deg(names, positions):
    """Joint angles (deg) in kin.JOINT_NAMES order from a JointState, or None if a joint is missing."""
    lookup = dict(zip(names, positions))
    if not all(n in lookup for n in kin.JOINT_NAMES):
        return None
    return [math.degrees(lookup[n]) for n in kin.JOINT_NAMES]


class RosLink:
    """The ROS side: one publisher (trajectories) and one subscriber (/joint_states), spun in a thread."""

    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory
        self._rclpy = rclpy
        rclpy.init()
        self.node = Node('katana_gui')
        self.pub = self.node.create_publisher(JointTrajectory, TOPIC, 10)
        self.node.create_subscription(JointState, '/joint_states', self._on_joint_states, 10)
        self.lock = threading.Lock()
        self.joints_deg = None
        self.last_rx = 0.0
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            self._rclpy.spin(self.node)
        except Exception:  # context shut down while closing the window
            pass

    def _on_joint_states(self, msg):
        q = joint_state_to_deg(list(msg.name), list(msg.position))
        if q is not None:
            with self.lock:
                self.joints_deg = q
                self.last_rx = time.monotonic()

    def state(self):
        with self.lock:
            fresh = (time.monotonic() - self.last_rx) < 2.0
            return (list(self.joints_deg) if self.joints_deg else None), fresh

    def controller_listening(self):
        return self.pub.get_subscription_count() > 0

    def send(self, q_deg, duration):
        from katana400_ros2.ik_move import make_trajectory
        self.pub.publish(make_trajectory([q_deg], duration))

    def close(self):
        try:
            self.node.destroy_node()
            self._rclpy.try_shutdown()
        except Exception:
            pass


class KatanaGUI:
    def __init__(self, root, link):
        self.root, self.link = root, link
        self.rows = []
        root.title('Katana 400 controller (KKMM4833)')
        root.minsize(980, 640)
        style = ttk.Style(root)
        style.configure('Head.TLabel', font=('TkDefaultFont', 11, 'bold'))
        style.configure('Big.TLabel', font=('TkFixedFont', 11))

        top = ttk.Frame(root, padding=8)
        top.pack(fill='x')
        self.conn = ttk.Label(top, text='', style='Head.TLabel')
        self.conn.pack(side='left')
        net = (f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0 (default)')}   "
               f"profile={os.path.basename(os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', '')) or 'none'}")
        ttk.Label(top, text=net, foreground='#555').pack(side='right')

        body = ttk.Frame(root, padding=(8, 0, 8, 8))
        body.pack(fill='both', expand=True)
        nb = ttk.Notebook(body)
        nb.pack(side='left', fill='both', expand=True)
        nb.add(self._cartesian_tab(nb), text='  Cartesian target (IK)  ')
        nb.add(self._joint_tab(nb), text='  Joint sliders (FK)  ')
        self._live_panel(body)

        logf = ttk.LabelFrame(root, text='Log', padding=4)
        logf.pack(fill='x', padx=8, pady=(0, 8))
        self.log = tk.Text(logf, height=6, wrap='word', font=('TkFixedFont', 9))
        self.log.pack(fill='x')
        self.say('Ready. Start the simulation (Terminal 1 on the simulation PC), then solve and send targets.')
        self._tick()

    # ---------- widgets
    def _entry(self, parent, label, value, row, unit):
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky='w', pady=2)
        var = tk.StringVar(value=str(value))
        ttk.Entry(parent, textvariable=var, width=10).grid(row=row, column=1, sticky='w', padx=4)
        ttk.Label(parent, text=unit).grid(row=row, column=2, sticky='w')
        return var

    def _cartesian_tab(self, nb):
        f = ttk.Frame(nb, padding=10)
        form = ttk.LabelFrame(f, text='Tool target (world frame, z from the table)', padding=8)
        form.grid(row=0, column=0, sticky='nw')
        self.vx = self._entry(form, 'x', 300.0, 0, 'mm')
        self.vy = self._entry(form, 'y', 200.0, 1, 'mm')
        self.vz = self._entry(form, 'z', 50.0, 2, 'mm')
        self.vp = self._entry(form, 'gripper pitch', -90.0, 3, 'deg  (-90 = down)')
        self.vd = self._entry(form, 'move time', 3.0, 4, 's')
        btns = ttk.Frame(form)
        btns.grid(row=5, column=0, columnspan=3, pady=(8, 0), sticky='w')
        ttk.Button(btns, text='Solve IK', command=self.on_solve).pack(side='left')
        ttk.Button(btns, text='Send selected', command=self.on_send_selected).pack(side='left', padx=6)

        pre = ttk.LabelFrame(f, text='Lecture targets', padding=8)
        pre.grid(row=0, column=1, sticky='nw', padx=10)
        for label, x, y, z, p in PRESETS:
            ttk.Button(pre, text=label, width=26,
                       command=lambda x=x, y=y, z=z, p=p: self.set_target(x, y, z, p)).pack(anchor='w', pady=1)

        steps = ttk.LabelFrame(f, text='IK steps', padding=8)
        steps.grid(row=1, column=0, columnspan=2, sticky='we', pady=(10, 0))
        self.steps = ttk.Label(steps, text='-', style='Big.TLabel', justify='left')
        self.steps.pack(anchor='w')

        cols = ('solution', 'joints', 'limits', 'fk')
        self.table = ttk.Treeview(f, columns=cols, show='headings', height=4, selectmode='browse')
        for c, t, w in zip(cols, ('Solution', 'θ1 … θ5 (deg)', 'Joint limits', 'FK check (mm)'), (130, 270, 90, 190)):
            self.table.heading(c, text=t)
            self.table.column(c, width=w, anchor='w')
        self.table.grid(row=2, column=0, columnspan=2, sticky='we', pady=(10, 0))
        return f

    def _joint_tab(self, nb):
        f = ttk.Frame(nb, padding=10)
        self.jvars = []
        for i, (name, (lo, hi)) in enumerate(zip(kin.JOINT_NAMES, kin.LIMITS_DEG)):
            ttk.Label(f, text=f'θ{i + 1}').grid(row=i, column=0, sticky='w')
            var = tk.DoubleVar(value=READY_DEG[i])
            tk.Scale(f, from_=lo, to=hi, resolution=0.5, orient='horizontal', length=420, variable=var,
                     command=lambda _v: self.update_slider_fk()).grid(row=i, column=1, padx=6)
            ttk.Label(f, text=f'{lo:.1f} … {hi:.1f}°   {name}', foreground='#555').grid(row=i, column=2, sticky='w')
            self.jvars.append(var)
        self.slider_fk = ttk.Label(f, text='', style='Big.TLabel')
        self.slider_fk.grid(row=6, column=0, columnspan=3, sticky='w', pady=8)
        b = ttk.Frame(f)
        b.grid(row=7, column=0, columnspan=3, sticky='w')
        ttk.Button(b, text='Send joints', command=self.on_send_joints).pack(side='left')
        ttk.Button(b, text='Copy robot pose', command=self.on_copy_pose).pack(side='left', padx=6)
        ttk.Button(b, text='Ready pose', command=lambda: self.set_sliders(READY_DEG)).pack(side='left')
        ttk.Button(b, text='Zero pose', command=lambda: self.set_sliders([0.0] * 5)).pack(side='left', padx=6)
        self.update_slider_fk()
        return f

    def _live_panel(self, body):
        f = ttk.LabelFrame(body, text='Robot now (/joint_states)', padding=10)
        f.pack(side='right', fill='y', padx=(8, 0))
        self.live = ttk.Label(f, text='waiting for /joint_states …', style='Big.TLabel', justify='left')
        self.live.pack(anchor='nw')
        ttk.Button(f, text='Go to ready pose', command=lambda: self.send(READY_DEG, 'ready pose')).pack(anchor='w', pady=(12, 0))

    # ---------- actions
    def say(self, text):
        self.log.insert('end', time.strftime('%H:%M:%S  ') + text + '\n')
        self.log.see('end')

    def numbers(self):
        return float(self.vx.get()), float(self.vy.get()), float(self.vz.get()), float(self.vp.get()), float(self.vd.get())

    def set_target(self, x, y, z, p):
        for var, v in ((self.vx, x), (self.vy, y), (self.vz, z), (self.vp, p)):
            var.set(str(v))
        self.on_solve()

    def on_solve(self):
        try:
            x, y, z, p, _ = self.numbers()
        except ValueError:
            self.say('Please type numbers in every box.')
            return
        res, self.rows = solve(x, y, z, p)
        self.steps.config(text=(
            f"θ1 = atan2(y, x) = {res['th1_deg']:.2f}°    r = {res['r']:.2f} mm    h = z − D1 = {res['h']:.2f} mm\n"
            f"wrist point: r_w = {res['wrist_r']:.2f} mm, h_w = {res['wrist_h']:.2f} mm, d_w = {res['wrist_dist']:.2f} mm\n"
            f"cos θ3 = {res['c3']:.4f}  →  {'reachable' if res['reachable'] else 'OUT OF REACH (|cos θ3| > 1)'}"))
        self.table.delete(*self.table.get_children())
        first_ok = None
        for i, (label, q, ok, fk) in enumerate(self.rows):
            iid = self.table.insert('', 'end', iid=str(i),
                                    values=(label, fmt_joints(q), 'OK' if ok else 'VIOLATED', fmt_joints(fk)))
            if ok and first_ok is None:
                first_ok = iid
        if first_ok is not None:
            self.table.selection_set(first_ok)
        if not res['reachable']:
            self.say(f'({x:.1f}, {y:.1f}, {z:.1f}) is out of reach. Nothing to send.')
        else:
            n_ok = sum(1 for r in self.rows if r[2])
            self.say(f'({x:.1f}, {y:.1f}, {z:.1f}) mm: {len(self.rows)} solutions, {n_ok} inside the joint limits.')

    def on_send_selected(self):
        sel = self.table.selection()
        if not sel:
            self.say('Solve first, then select a solution in the table.')
            return
        label, q, ok, _ = self.rows[int(sel[0])]
        if not ok:
            self.say(f'{label} violates the joint limits. Not sent.')
            return
        self.send(q, label)

    def set_sliders(self, q):
        for var, v in zip(self.jvars, q):
            var.set(round(v * 2) / 2)
        self.update_slider_fk()

    def update_slider_fk(self):
        q = [v.get() for v in self.jvars]
        x, y, z = kin.fk(q)
        self.slider_fk.config(text=f'FK of the sliders: tool at ({x:.1f}, {y:.1f}, {z:.1f}) mm')

    def on_send_joints(self):
        self.send([v.get() for v in self.jvars], 'slider pose')

    def on_copy_pose(self):
        q, _ = self.link.state()
        if q is None:
            self.say('No /joint_states received yet.')
            return
        self.set_sliders(q)

    def send(self, q, label):
        try:
            duration = max(0.5, float(self.vd.get()))
        except ValueError:
            duration = 3.0
        if not kin.within_limits(q):
            self.say(f'{label}: outside the joint limits. Not sent.')
            return
        if not self.link.controller_listening():
            self.say(f'No controller is listening on {TOPIC}. Is the simulation running and on the same network/domain?')
            return
        self.link.send(q, duration)
        self.say(f'Sent {label}: [{fmt_joints(q)}] deg over {duration:.1f} s')

    def _tick(self):
        q, fresh = self.link.state()
        listening = self.link.controller_listening()
        if fresh and listening:
            self.conn.config(text='● Connected to the simulation', foreground='#2e7d32')
        elif listening or fresh:
            self.conn.config(text='● Partly connected (check the controllers)', foreground='#d35400')
        else:
            self.conn.config(text='● Not connected: no simulation found', foreground='#c62828')
        if q is not None:
            x, y, z = kin.fk(q)
            lines = [f'θ{i + 1} = {v:8.2f}°' for i, v in enumerate(q)]
            lines += ['', 'Tool (FK):', f'x = {x:8.1f} mm', f'y = {y:8.1f} mm', f'z = {z:8.1f} mm']
            if not fresh:
                lines += ['', '(no update for 2 s)']
            self.live.config(text='\n'.join(lines))
        self.root.after(250, self._tick)


def main(args=None):
    link = RosLink()
    root = tk.Tk()
    KatanaGUI(root, link)

    def close():
        link.close()
        root.destroy()
    root.protocol('WM_DELETE_WINDOW', close)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        close()


if __name__ == '__main__':
    main()
