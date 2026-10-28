"""Export a side-profile schematic; not a field photograph or CAD validation."""
import json
import math
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from .geometry import DATA,ROOT


def main():
    data=json.loads(DATA.read_text());p=data['measured_points_xz_m']
    fig,ax=plt.subplots(figsize=(11,5.7))
    for x,r in [(0.,.87),(2.642,.68)]:
        ax.add_patch(Circle((x,r),r,fill=False,color='.45',lw=1.5))
    ax.axhline(0,color='.2',lw=1)
    h=data['approximation']['carrier_hinge_in_model'];hinge=[h[0]+1.321,h[2]]
    ax.plot([p['A'][0],p['E'][0],hinge[0]],[p['A'][1],p['E'][1],hinge[1]],'--',color='#b12b2b',lw=5,label='Approximate arm outline / retained hinge')
    for kind,a,b,color in [('lift','C','D','#1774b6'),('tilt','E','F','#27934b')]:
        start,end=p[a],p[b];length=math.dist(start,end);barrel=data['measured_barrel_lengths_m'][kind]
        split=[start[i]+(end[i]-start[i])*barrel/length for i in range(2)]
        ax.plot([start[0],end[0]],[start[1],end[1]],color=color,lw=3)
        ax.plot([start[0],split[0]],[start[1],split[1]],color=color,lw=10,label=f'{kind.capitalize()} barrel: measured {barrel:.4f} m')
    for name,(x,z) in p.items():
        ax.scatter([x],[z],s=65,color='#222222',zorder=10)
        ax.annotate(name,(x,z),xytext=(7,8),textcoords='offset points',fontweight='bold')
    ax.scatter(*hinge,marker='D',s=65,color='#b12b2b',zorder=11)
    ax.annotate('Existing hinge (approx.)',hinge,xytext=(-140,-20),textcoords='offset points',color='#b12b2b')
    ax.scatter([0],[0],marker='+',s=100,color='black')
    ax.annotate('Rear axle ground reference',(0,0),xytext=(-.5,-.3),arrowprops={'arrowstyle':'->'})
    ax.set(xlabel='X forward from rear axle ground projection (m)',ylabel='Z above nominal ground (m)',title='L115 measured pins — lowered pose (2026-10-27)')
    ax.set_aspect('equal');ax.set_xlim(-1.05,4.8);ax.set_ylim(-.45,2.5);ax.grid(alpha=.2)
    ax.legend(loc='upper left',fontsize=9)
    fig.text(.5,.015,'Original measured coordinates retained. Side spacing, tube diameters and arm shape are approximate. No MSL or hydraulic validation.',ha='center',fontsize=8)
    fig.tight_layout(rect=(0,.04,1,1))
    output=ROOT/'docs/assets/l115_geometry_calibration.png';fig.savefig(output,dpi=160);plt.close(fig)
    print(output)


if __name__=='__main__':main()
