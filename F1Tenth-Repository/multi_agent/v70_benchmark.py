"""V7.0 simulation lap timing. Independent of the Gym finish-zone counter."""
import csv
import json
import math
import os
from pathlib import Path
import numpy as np


class LapBenchmark:
    TARGET = 10
    def __init__(self, path, initial_xy, out_dir):
        self.xy = np.loadtxt(path, delimiter=',', skiprows=1, usecols=(0,1))
        self.vec = np.roll(self.xy,-1,axis=0)-self.xy
        self.length = np.linalg.norm(self.vec,axis=1)
        if len(self.xy)<100 or not np.all(np.isfinite(self.xy)) or np.any(self.length<0.001) or np.any(self.length>0.5):
            raise ValueError('Invalid closed centerline')
        self.s = np.r_[0.,np.cumsum(self.length[:-1])]
        self.loop = float(self.length.sum())
        self.n = len(self.xy)
        self.names = ['ego_racecar','robot1','robot2','robot3']
        self.index = np.zeros(4,dtype=int)
        self.prev_s = np.zeros(4)
        self.progress = np.zeros(4)
        self.laps = [[] for _ in range(4)]
        self.crossings = [[] for _ in range(4)]
        self.max_speed = np.zeros(4)
        self.travel = np.zeros(4)
        self.prev_xy = np.array(initial_xy,dtype=float)
        self.elapsed = 0.0
        self.all_finish_time = None
        self.stop_time = None
        self.status = 'WAITING'
        self.reason = ''
        self.collisions = [False]*4
        self.out = Path(out_dir)
        self.out.mkdir(parents=True,exist_ok=True)
        self.csv_path = self.out/'lap_results.csv'
        # refuse to overwrite evidence from a previous race
        with self.csv_path.open('x',newline='') as f:
            csv.writer(f).writerow(['vehicle','lap_number','lap_duration_s','elapsed_since_start_s','fastest_lap_s'])
        for i in range(4):
            j,s,d = self.project(initial_xy[i],np.arange(self.n))
            if d>3.0: raise ValueError('Initial pose too far from track reference')
            self.index[i],self.prev_s[i] = j,s
        self.save()

    def project(self, p, idx):
        offset=p-self.xy[idx]
        u=np.clip(np.einsum('ij,ij->i',offset,self.vec[idx])/(self.length[idx]**2),0.,1.)
        err=offset-u[:,None]*self.vec[idx]
        d2=np.einsum('ij,ij->i',err,err)
        k=int(np.argmin(d2)); j=int(idx[k])
        return j, float((self.s[j]+u[k]*self.length[j])%self.loop), float(math.sqrt(d2[k]))

    def update(self, xy, speeds, dt):
        """Signed, locally continuous arclength. One lap = one full loop from own spawn."""
        xy=np.asarray(xy,dtype=float); speeds=np.asarray(speeds,dtype=float)
        if not np.all(np.isfinite(xy)) or not np.all(np.isfinite(speeds)) or not 0.<dt<=0.05:
            raise ValueError('Invalid benchmark state')
        old_t=self.elapsed; self.elapsed+=dt
        if self.status=='WAITING': self.status='RUNNING'
        if self.all_finish_time is not None: return []
        movement=np.linalg.norm(xy-self.prev_xy,axis=1)
        if np.any(movement>0.35): raise ValueError('Unexpected pose jump')
        events=[]
        for i in range(4):
            if len(self.laps[i])>=self.TARGET: continue
            self.travel[i]+=movement[i]; self.max_speed[i]=max(self.max_speed[i],abs(float(speeds[i])))
            idx=(self.index[i]+np.arange(-15,16))%self.n
            j,s,d=self.project(xy[i],idx)
            ds=(s-self.prev_s[i]+self.loop/2)%self.loop-self.loop/2
            if d>3.0 or abs(ds)>0.60:
                raise ValueError(f'{self.names[i]}: ambiguous/off-reference projection d={d:.3f}, ds={ds:.3f}')
            old=float(self.progress[i]); new=old+ds
            self.index[i],self.prev_s[i],self.progress[i]=j,s,new
            target=(len(self.laps[i])+1)*self.loop
            if ds>0 and old<target<=new:
                t=old_t+dt*(target-old)/ds
                duration=t-(self.crossings[i][-1] if self.crossings[i] else 0.0)
                self.crossings[i].append(t); self.laps[i].append(duration)
                row=(self.names[i],len(self.laps[i]),duration,t,min(self.laps[i]))
                with self.csv_path.open('a',newline='') as f:
                    csv.writer(f).writerow([row[0],row[1],*[f'{v:.6f}' for v in row[2:]]])
                events.append(row)
        self.prev_xy=xy.copy()
        if all(len(l)==self.TARGET for l in self.laps):
            self.all_finish_time=max(c[-1] for c in self.crossings)
            self.status='BRAKING'
        if events: self.save()
        return events

    def metrics(self,i):
        l=self.laps[i]; c=self.crossings[i]; finished=len(l)==self.TARGET
        return {'laps_completed':len(l),'target_laps':self.TARGET,
                'current_lap_duration_s':0.0 if finished else max(0.,self.elapsed-(c[-1] if c else 0.)),
                'last_lap_duration_s':l[-1] if l else -1.0,
                'fastest_lap_s':min(l) if l else -1.0,
                'total_10_laps_time_s':c[-1] if finished else -1.0,
                'finished':finished,'max_speed_mps':float(self.max_speed[i]),
                'distance_m':float(self.travel[i]),'lap_durations_s':list(l)}

    def summary(self):
        return {'status':self.status,'reason':self.reason,'timing':'simulation seconds; each vehicle full loop from its own initial position',
                'reference_length_m':self.loop,'target_laps':self.TARGET,'elapsed_sim_s':self.elapsed,
                'all_10_laps_time_s':self.all_finish_time,'all_stopped_time_s':self.stop_time,
                'collisions':self.collisions,'vehicles':{name:self.metrics(i) for i,name in enumerate(self.names)}}

    def save(self):
        tmp=self.out/'race_summary.json.tmp'; tmp.write_text(json.dumps(self.summary(),indent=2,allow_nan=False)+'\n')
        os.replace(tmp,self.out/'race_summary.json')

    def halt(self,success,reason):
        self.status='COMPLETED' if success else 'ABORTED'
        self.reason=reason
        if success: self.stop_time=self.elapsed
        self.save()
