import csv
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter
import numpy as np
ROOT=Path(__file__).parent
with (ROOT/'summary.csv').open() as file: results=list(csv.DictReader(file))
with (ROOT/'replay.csv').open() as file: traces=list(csv.DictReader(file))
def metrics(name):
    selected=[row for row in results if row['scenario']==name]
    old,new=np.array([[float(row[key]) for row in selected] for key in ['before_RMSE_m','after_RMSE_m']])
    return [old.mean(), new.mean(), (1-new.mean()/old.mean())*100]
groups=['clean','lateral impulse','gain loss','mixed','replan from observation']
data={name:metrics(name) for name in groups}
rmse_diff=np.array([float(row['after_RMSE_m'])-float(row['before_RMSE_m']) for row in results])
summary={'mean_of_run_rmse_m_before_after_reduction_percent':data,'improved':int(np.sum(rmse_diff<0)),'equal':int(np.sum(rmse_diff==0)),'worse_final_error':[row for row in results if float(row['after_end_error_m'])>float(row['before_end_error_m'])]}
(ROOT/'metrics.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2))
ink='#142F41'
blue='#687F92'
green='#08765D'
plt.rcParams.update({'font.size':10,'text.color':ink,'axes.labelcolor':ink,'xtick.color':ink,'ytick.color':ink,'axes.spines.right':False,'axes.spines.top':False,'axes.spines.left':False,'axes.edgecolor':'#CBD6DB','svg.fonttype':'none'})
fig,(left,right)=plt.subplots(1,2,figsize=(13.8,5.8))
fig.subplots_adjust(left=.14,right=.965,top=.72,bottom=.25,wspace=.30)
fig.text(.035,.89,'TinyNav  /  Gazebo controller in offline replay',weight='bold',fontsize=21)
fig.text(.036,.814,'40 paired six-second runs     •     4 yaw rates     •     2 sampling schedules     •     5 scenarios',fontsize=12,color='#405d6d')
for ax in [left,right]:
    ax.set_axisbelow(True)
    ax.tick_params(length=0,pad=7)
    ax.grid(visible=True,axis='x' if ax==left else 'y',color='#E2E8EC',linewidth=.9)
values=np.array(list(data.values()))
for i,(name,color) in enumerate([('Original',blue),('Preview PID',green)]):
    bars=left.barh(np.arange(5)+(.16 if i else -.16),values[:,i],height=.28,color=color,label=name)
    left.bar_label(bars,padding=4,labels=[f'{x:.3f}' if x>=.001 else '<.001' for x in values[:,i]],fontsize=9)
left.set_yticks(range(5),['Clean','Lateral impulse','Drive gain loss','Both disturbances','Both + re-anchoring'])
left.invert_yaxis()
left.set_xlim(0,.55)
left.set_xlabel('Mean run position RMSE (m)',labelpad=10)
left.legend(loc='lower right',bbox_to_anchor=(1.01,1.015),ncol=2,frameon=False)
for mode,color in [('original',blue),('pid',green)]:
    selected=[row for row in traces if row['scenario']==groups[-1] and row['schedule']=='jitter' and row['mode']==mode and float(row['yaw_rate'])>.6]
    right.plot([float(row['time']) for row in selected],[float(row['error_m']) for row in selected],lw=2.5,color=color)
right.set(xlim=(0,6),ylim=(0,.90))
right.set_title('Tight left turn with jitter and re-anchoring',weight='bold',fontsize=12,pad=13)
right.set_xlabel('Time (s)',labelpad=10)
right.set_ylabel('Position error (m)')
fig.text(.036,.085,'The PID reduced RMSE in 38 runs and tied in 2. In the turn shown, endpoint error rose from 0.807 m to 0.857 m.',fontsize=11,weight='bold')
fig.text(.036,.035,'CPU replay with TinyNav planner trajectories, simulated drive response and stubbed ROS transport. No live Gazebo or hardware run.',fontsize=10,color='#405d6d')
fig.savefig(ROOT/'comparison.png',dpi=125)
fig.savefig(ROOT/'comparison.svg')
