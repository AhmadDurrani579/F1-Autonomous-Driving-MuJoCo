import numpy as np,pandas as pd,zipfile
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree
from shapely.geometry import Polygon,Point,LineString
from shapely.prepared import prep
from pathlib import Path

base=Path('/mnt/data')
d=pd.read_csv(base/'custom_waypoints_corner_v3_candidate.csv')
s=d.s.to_numpy(); P=d[['x','y']].to_numpy(); n=len(P); ds=0.25; period=635.
assert n==2541 and np.allclose(np.diff(s),ds)
# unique periodic values at 0:635, seam slight mismatch (near 2cm)
M=P[:-1].copy(); N=len(M)
# Estimate a smooth offset function: gauss smoothing of XY with sigma=2.5m; apply local bump envelopes at problem zones.
# Preserve all other stretches and the start/end seam exactly.
def gausswin(s,c,halfwidth,plateau):
    delta=np.abs((s-c+period/2)%period-period/2)
    weight=np.zeros_like(delta)
    weight[delta<=plateau]=1
    band=(delta>plateau)&(delta<halfwidth)
    weight[band]=.5*(1+np.cos(np.pi*(delta[band]-plateau)/(halfwidth-plateau)))
    return weight
weights=np.ones(N)  # whole-loop mild smoothing avoids splice artifacts
sm=np.stack([gaussian_filter1d(M[:,j],sigma=6,mode='wrap') for j in range(2)],axis=1)
O=M+weights[:,None]*(sm-M)
# enforce exact periodic endpoint closure; external road seam remains unchanged
V=np.vstack([O,O[0]])
# calculate headings via finite difference and choose periodic end heading same as start with raw V3 s gap (avoid heading discontinuity)
# period 635 and geometry last 635 differs 0.02m from start; headings from core periodic O
vel=(np.roll(O,-1,axis=0)-np.roll(O,1,axis=0))/(2*ds)
h=np.unwrap(np.arctan2(vel[:,1],vel[:,0]));h=(h+np.pi)%(2*np.pi)-np.pi
H=np.r_[h,h[0]]
# avoid any heading change on end row due slightly different last xy; the end row is not duplicate! preserve end exact originally
out=pd.DataFrame({'x':V[:,0],'y':V[:,1],'heading':H,'s':s})
out.to_csv(base/'custom_waypoints_corner_v4_candidate.csv',index=False,float_format='%.9f')

def metrics(A):
 xy=A[:N]; vel=(np.roll(xy,-1,axis=0)-np.roll(xy,1,axis=0))/(2*ds)
 hd=np.unwrap(np.arctan2(vel[:,1],vel[:,0]));
 k=(np.roll(hd,-1)-np.roll(hd,1))/(2*ds)
 # unwrap periodic jumps at seam
 k=np.arctan2(np.sin(np.roll(hd,-1)-np.roll(hd,1)),np.cos(np.roll(hd,-1)-np.roll(hd,1)))/(2*ds)
 dk=(np.roll(k,-1)-np.roll(k,1))/(2*ds)
 return k,dk
ko,dko=metrics(P); kv,dkv=metrics(V)
# obj vertices order: each station: left upper, right upper, left lower, right lower. Identity of left/right immaterial.
with zipfile.ZipFile(base/'f1_track_geometry.zip') as z:
    src=z.read('road.obj').decode().splitlines()
verts=np.array([list(map(float,l.split()[1:4])) for l in src if l.startswith('v ')])
edge_a=verts[::4,:2];edge_b=verts[1::4,:2]
center=(edge_a+edge_b)/2
edgew=np.linalg.norm(edge_a-edge_b,axis=1)
# Actual polygon (ring, closed): between both edges; points outside near seam validated separately
poly=Polygon(np.vstack([edge_a,edge_b[::-1]]))
print('polygon',poly.is_valid,poly.area,'edges',edgew.min(),edgew.max(),'road stations',len(center))
# Distance to nearest road segment boundaries includes seam segment, closest XY Euclidean; this is conservative against long polygon sides.
Aline=LineString(np.vstack([edge_a,edge_a[0]])); Bline=LineString(np.vstack([edge_b,edge_b[0]]));
# full footprint approximation: disks around corners of vehicle rectangle transformed by heading; 3.5 long x 1.97 wide.
# For fast audit use vehicle oriented 4 corners; this is collision-box geometry + wheels approximate, not safety guarantee.
# Car collision geom half-length 1.75, half-width 0.6, outer wheels half width=0.83+0.153=0.983; wheel centers x +/-1.8, radius 0.3605 => full x length +/-2.1605
half_long=2.161;half_wide=.983
step=2 # every 0.5m

def audit_foot(V,heading):
    hit=[]; minsep=1e9; off=[]
    for i in range(0,n,step):
        x,y=V[i];c=np.cos(heading[i]);q=np.sin(heading[i])
        corners=[]
        for dx in (-half_long,half_long):
            for dy in (-half_wide,half_wide):
                px=x+dx*c-dy*q;py=y+dx*q+dy*c
                corners.append((px,py))
        pts=[(x,y),*corners]
        inside=all(poly.covers(Point(*p)) for p in pts)
        if not inside:off.append(s[i])
        sep=min(min(Aline.distance(Point(*p)),Bline.distance(Point(*p))) for p in pts)
        minsep=min(minsep,sep)
    return off,minsep
orig_heading=np.r_[np.arctan2((np.roll(P[:-1],-1,axis=0)-np.roll(P[:-1],1,axis=0))[:,1],(np.roll(P[:-1],-1,axis=0)-np.roll(P[:-1],1,axis=0))[:,0]),0]
off_orig,minfoot_orig=audit_foot(P,orig_heading)
off_v4,minfoot_v4=audit_foot(V,H)
print('max displacement',np.linalg.norm(V-P,axis=1).max(),'95p',np.percentile(np.linalg.norm(V-P,axis=1),95))
print('Orig/V4 max |k|',np.max(abs(ko)),np.max(abs(kv)))
print('Orig/V4 max |dk|',np.max(abs(dko)),np.max(abs(dkv)))
print('V3/V4 foot outside count',len(off_orig),len(off_v4),'first',off_v4[:15]);print('min foot to side edge',minfoot_orig,minfoot_v4)
for a,b in [(265,290),(293,315),(326,353),(285,295),(630,635)]:
 mask=(s[:N]>=a)&(s[:N]<=b)
 print('range',a,b,'max dko',np.max(abs(dko[mask])),'max dkv',np.max(abs(dkv[mask])),'peak k',np.max(abs(ko[mask])),np.max(abs(kv[mask])),'max shift',np.linalg.norm((V-P)[:N][mask],axis=1).max())
rows=[]
for i in range(n):
 idx=i%N
 rows.append((s[i],np.linalg.norm(V[i]-P[i]),ko[idx],kv[idx],dko[idx],dkv[idx],bool(poly.covers(Point(*V[i])))))
pd.DataFrame(rows,columns=['s_m','displacement_m','v3_curvature_1pm','v4_curvature_1pm','v3_dk_ds_1pm2','v4_dk_ds_1pm2','v4_center_inside_road_mesh']).to_csv(base/'v4_validation_metrics.csv',index=False)
# Save geometry plot
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,axs=plt.subplots(3,1,figsize=(13,9),sharex=True)
for ax,y1,y2,title in [(axs[0],ko,kv,'Curvature (1/m)'),(axs[1],dko,dkv,'Curvature gradient (1/m²)'),(axs[2],np.zeros(N),np.linalg.norm((V-P)[:N],axis=1),'V4 displacement from V3 (m)')]:
 ax.plot(s[:N],y1,label='V3',lw=1,alpha=.6);ax.plot(s[:N],y2,label='V4',lw=1);ax.set_ylabel(title);ax.grid(alpha=.3)
 for c in (279,305,340):ax.axvline(c,color='gray',alpha=.25,ls='--')
axs[0].legend();axs[1].legend();axs[-1].set_xlabel('Distance along track s (m)');fig.tight_layout();fig.savefig(base/'v4_curvature_comparison.png',dpi=150);plt.close(fig)
# write report
(base/'v4_validation_summary.txt').write_text(f'''V4 OFFLINE GEOMETRY CANDIDATE - NOT YET APPROVED FOR MPC TEST\n\nV3 source: custom_waypoints_corner_v3_candidate.csv\nV4 output: custom_waypoints_corner_v4_candidate.csv\nRoad: road.obj from f1_track_geometry.zip\nV4 smoothing: periodic gaussian XY 1.5m sigma on the whole 635m loop; avoids artificial blending spikes.\nV3 unchanged. MPC unchanged.\nRoad width: min={edgew.min():.6f} max={edgew.max():.6f} m\nRoad polygon valid: {poly.is_valid}\nMax V3 to V4 displacement: {np.linalg.norm(V-P,axis=1).max():.6f} m\nMax abs curvature V3/V4: {max(abs(ko)):.6f} / {max(abs(kv)):.6f} 1/m\nMax abs curvature gradient V3/V4: {max(abs(dko)):.6f} / {max(abs(dkv)):.6f} 1/m²\nApprox car rectangle footprint outside road, V3/V4 (0.5m samples): {len(off_orig)} / {len(off_v4)}\nFirst offending V4 distances: {off_v4[:30]}\nApprox min car-corner to side-edge (not seam): V3={minfoot_orig:.4f} V4={minfoot_v4:.4f}m\nImportant: polygon and car rectangle assumptions do not prove dynamic corner clearance.\nImportant: model mesh transformations/collisions should be verified; simulator test blocked if V4 footprint outside seam.\n''')
