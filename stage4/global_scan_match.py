import json, math, numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from pathlib import Path
p=Path('stage4/results/2026-11-27-global-match')
a=np.asarray(Image.open(p/'map.pgm'))[::-1]; scan=json.loads((p/'scan.json').read_text()); res=.05; ox=-8.738189175154453; oy=-.8387394806685743
wall=a<90; free=a>240; dist=distance_transform_edt(~wall)*res
ys,xs=np.where(free & (dist>.16)); sel=(xs%2==0)&(ys%2==0); xs=xs[sel];ys=ys[sel]
r=np.array(scan['ranges'])[::10]; angles=scan['angle_min']+np.arange(0,len(scan['ranges']),10)*scan['angle_increment']; good=np.isfinite(r)&(r>=scan['range_min'])&(r<scan['range_max']);r=r[good];angles=angles[good]
rows=[]
for deg in range(-180,180,10):
 theta=math.radians(deg); px=.035*np.cos(theta)+r*np.cos(angles+theta);py=.035*np.sin(theta)+r*np.sin(angles+theta)
 score=np.zeros(len(xs),dtype=np.int32)
 for dx,dy in zip(np.rint(px/res).astype(int),np.rint(py/res).astype(int)):
  ix=xs+dx; iy=ys+dy; valid=(ix>=0)&(ix<a.shape[1])&(iy>=0)&(iy<a.shape[0]); idx=np.where(valid)[0];score[idx]+=(dist[iy[idx],ix[idx]]<=.15)
 inds=np.argpartition(score,-min(30,len(score)))[-30:]
 for i in inds:rows.append([int(score[i])/len(r),float(ox+(xs[i]+.5)*res),float(oy+(ys[i]+.5)*res),deg])
rows.sort(reverse=True); unique=[]
for row in rows:
 if all(math.hypot(row[1]-z[1],row[2]-z[2])>.35 or abs((row[3]-z[3]+180)%360-180)>30 for z in unique):unique.append(row)
 if len(unique)==15:break
out={'method':'10 cm positions, 10 degree yaw, free cell and 16 cm wall distance; fraction of sampled endpoints within 15 cm occupied cell; outside map counts miss','sampled_endpoints':len(r),'positions':len(xs),'candidates_score_x_y_yaw_deg':unique,'stamp':scan['stamp']}
(p/'match.json').write_text(json.dumps(out,indent=2));print(json.dumps(out))
