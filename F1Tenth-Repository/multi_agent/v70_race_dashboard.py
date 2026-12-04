#!/usr/bin/env python3
"""Read-only V7.0 terminal dashboard. No ROS publishers or control services."""
import argparse
import json
import math
import sys
import time
from pathlib import Path

NAMES = ('ego_racecar', 'robot1', 'robot2', 'robot3')
LABELS = ('EGO', 'RED', 'BLUE', 'ORANGE')
COLORS = ('92', '91', '94', '38;5;208')
WIDTH = 57


def number(x):
    try:
        v = float(x)
        return v if math.isfinite(v) and v >= 0 else None
    except (TypeError, ValueError):
        return None


def seconds(x):
    v = number(x)
    return '--' if v is None else f'{v:.2f}'


def clock(x):
    v = number(x)
    if v is None:
        return '--'
    cs = round(v * 100)
    minutes, rem = divmod(cs, 6000)
    sec, hundredths = divmod(rem, 100)
    return f'{minutes:02d}:{sec:02d}.{hundredths:02d}'


def render(summary, speeds, bag='UNKNOWN', color=True, stale=False):
    def paint(s, code):
        return f'\033[{code}m{s}\033[0m' if color else s
    def name(i, width=8):
        return paint(f'{LABELS[i]:<{width}}', COLORS[i])
    rule = '─' * WIDTH
    def title(text):
        return paint(text.center(WIDTH, '═'), '1;36')
    status = summary.get('status', 'WAITING')
    vehicles = summary.get('vehicles', {})
    rows = [vehicles.get(n, {}) for n in NAMES]
    histories = [[v for x in r.get('lap_durations_s', [])[:10] if (v := number(x)) is not None] for r in rows]
    counts = [min(10, max(0, int(r.get('laps_completed', 0)))) for r in rows]
    finished = sum(c == 10 for c in counts)
    collision_count = sum(bool(x) for x in summary.get('collisions', []))
    all_times = [(v,i,j) for i,h in enumerate(histories) for j,v in enumerate(h)]
    fastest = min(all_times, default=None)
    best_text = '--' if fastest is None else f'{LABELS[fastest[1]]} {fastest[0]:.2f}s'
    elapsed = summary.get('elapsed_sim_s', 0)
    total = summary.get('all_10_laps_time_s')
    complete = status == 'COMPLETED' and finished == 4
    lines = [title(' FINAL RACE RESULTS ' if complete else ' F1TENTH RACE TRACKER ')]
    if stale:
        lines.append(paint(' WARNING: ROS summary unavailable / stale', '93'))
    if complete:
        lines += [' VEHICLE   LAPS     BEST LAP       TOTAL 10 LAPS', rule]
        for i,r in enumerate(rows):
            lines.append(f' {name(i)}  {counts[i]:2}/10     {seconds(r.get("fastest_lap_s")):>8}s       {clock(r.get("total_10_laps_time_s")):>12}')
        lines += [rule, f' Total Race Time : {clock(total)}', f' Fastest Lap     : {paint(best_text,"95")}', f' Completed       : {sum(counts)}/40', f' Collisions      : {collision_count}', ' Vehicles Stopped: 4/4 (confirmed by Bridge)', f' ROS Bag         : {bag}', '', paint('RACE COMPLETED'.center(WIDTH), '92;1')]
    else:
        status_color = '91' if status == 'ABORTED' else '93' if status in ('WAITING','BRAKING') else '92'
        lines += [f' Track: São Paulo       Status: {paint(status,status_color)}', f' Elapsed: {clock(elapsed):<13} Target: 10 Laps', '', ' VEHICLE   LAPS     LAST LAP    BEST LAP     SPEED', rule]
        for i,r in enumerate(rows):
            lines.append(f' {name(i)}  {counts[i]:2}/10    {seconds(r.get("last_lap_duration_s")):>8}    {seconds(r.get("fastest_lap_s")):>8}    {seconds(speeds.get(NAMES[i])):>7}')
        lines += [rule, f' {"LAP":<8}'+''.join(paint(f'{label:>11}',COLORS[i]) for i,label in enumerate(LABELS))]
        for j in range(10):
            cells=[]
            for i,h in enumerate(histories):
                v = h[j] if j < len(h) else None
                cell = f'{seconds(v):>11}'
                if v is not None and fastest is not None and abs(v-fastest[0]) < 1e-9:
                    cell = paint(cell,'95;1')
                elif v is not None and v == min(h):
                    cell = paint(cell,'92;1')
                cells.append(cell)
            lines.append(f' {j+1:02d}      '+''.join(cells))
        lines += [rule, f' {"TOTAL":<8}'+''.join(f'{seconds(sum(h) if h else None):>11}' for h in histories), '', f' Completed: {sum(counts):2}/40     Finished: {finished}/4', f' Collisions: {collision_count}       ROS Bag: {bag}']
        if status == 'BRAKING': lines.append(' All 10 laps complete; braking all four vehicles.')
        if status == 'ABORTED':
            import textwrap
            lines += textwrap.wrap(' Reason: '+str(summary.get('reason','')), WIDTH)
    lines.append('═'*WIDTH)
    return '\n'.join(lines)


def demo():
    # Explicitly illustrative, not measurements from simulator.
    h = [[54.32,43.15,40.12,38.45,40.08,41.21],[62.31,48.12,45.67,42.81,45.34],[58.32,47.56,44.98,42.15,44.12],[55.23,46.12,43.65,41.23,43.56]]
    return {'status':'RUNNING','elapsed_sim_s':272.58,'collisions':[False]*4,'vehicles':{n:{'laps_completed':len(l),'last_lap_duration_s':l[-1],'fastest_lap_s':min(l),'lap_durations_s':l} for n,l in zip(NAMES,h)}}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--demo',action='store_true',help='Show illustrative layout, no ROS required')
    p.add_argument('--run-dir',type=Path,help='Current V7.0 result directory, optional bag metadata check')
    args=p.parse_args()
    color=sys.stdout.isatty()
    if args.demo:
        print('DEMO / ILLUSTRATIVE DATA')
        print(render(demo(),dict(zip(NAMES,[12.45,11.21,9.65,10.82])), 'DEMO', color)); return
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry
    class Dashboard(Node):
        def __init__(self):
            super().__init__('v70_race_dashboard')
            self.summary={}; self.summary_at=None; self.speeds={}; self.speed_at={}
            self.recorder=False; self.graph_at=0.0
            self.create_subscription(String,'/race/summary',self.on_summary,10)
            for n in NAMES:
                self.create_subscription(Odometry,f'/{n}/odom',lambda msg,n=n:self.on_odom(n,msg),qos_profile_sensor_data)
        def on_summary(self,msg):
            try:
                x=json.loads(msg.data)
                if not isinstance(x,dict) or not isinstance(x.get('vehicles'),dict): return
                self.summary=x; self.summary_at=time.monotonic()
            except (ValueError,TypeError): pass
        def on_odom(self,n,msg):
            v=msg.twist.twist.linear
            self.speeds[n]=math.hypot(v.x,v.y); self.speed_at[n]=time.monotonic()
        def screen(self):
            now=time.monotonic()
            if now-self.graph_at>=1:
                self.graph_at=now
                self.recorder=any('rosbag2_recorder' in n for n in self.get_node_names())
            bag='RECORDER ON' if self.recorder else 'NOT DETECTED'
            if not self.recorder and args.run_dir and (args.run_dir/'f1tenth_run_01/metadata.yaml').is_file(): bag='METADATA SAVED'
            stale=self.summary_at is None or now-self.summary_at>2.0
            speeds={n:v for n,v in self.speeds.items() if now-self.speed_at[n]<=2.0}
            return render(self.summary,speeds,bag,color,stale)
    rclpy.init(); node=Dashboard(); previous=''; last=0.
    try:
        if color: sys.stdout.write('\033[2J\033[H\033[?25l');sys.stdout.flush()
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=0.05)
            now=time.monotonic()
            if now-last>=0.2:
                last=now; text=node.screen()
                if text!=previous:
                    if color: sys.stdout.write('\033[H'+text+'\033[J');sys.stdout.flush()
                    else: print(text,flush=True)
                    previous=text
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
    finally:
        if color: sys.stdout.write('\033[?25h\n');sys.stdout.flush()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__': main()
