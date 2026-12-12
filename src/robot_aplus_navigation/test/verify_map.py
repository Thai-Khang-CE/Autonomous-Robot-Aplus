#!/usr/bin/env python3
"""Rasterize the indoor world's stationary robot-height box collisions and compare the map."""
import argparse
import csv
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np
from PIL import Image
import yaml


def rectangles(world):
    for model in ET.parse(world).findall('./world/model'):
        if model.findtext('static') != 'true':
            continue
        for link in model.findall('link'):
            for c in link.findall('collision'):
                if c.find('geometry/plane') is not None and model.get('name') == 'floor':
                    continue
                pose = np.zeros(6)
                for item in (model, link, c):
                    assert item.find('pose') is None or 'relative_to' not in item.find('pose').attrib
                    pose += np.fromstring(item.findtext('pose', '0 0 0 0 0 0'), sep=' ')
                if np.any(pose[3:]) or c.find('geometry/box/size') is None:
                    raise ValueError(f'Unsupported collision in {model.get("name")}')
                w,h,t = map(float, c.findtext('geometry/box/size').split())
                if pose[2]+t/2 >= 0 and pose[2]-t/2 <= .210:
                    yield model.get('name'), pose[0]-w/2, pose[1]-h/2, w, h


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('world', type=Path)
    ap.add_argument('map', type=Path)
    ap.add_argument('out', type=Path)
    args=ap.parse_args()
    cfg=yaml.safe_load(args.map.read_text())
    grid=np.array(Image.open(args.map.parent/cfg['image']).convert('L'))
    assert cfg['resolution']==.05 and cfg['origin']==[-5.5,-4.5,0] and grid.shape==(180,220)
    assert cfg['negate']==0 and cfg['mode']=='trinary'
    r=cfg['resolution']
    xs=-5.5+(np.arange(220)+.5)*r
    ys=4.5-(np.arange(180)+.5)*r
    x,y=np.meshgrid(xs,ys)
    out=np.where((abs(x)<5)&(abs(y)<4),254,205).astype('uint8')
    boxes=list(rectangles(args.world))
    args.out.mkdir(exist_ok=True,parents=True)
    with (args.out/'landmarks.csv').open('w') as f:
        writer=csv.writer(f)
        writer.writerow(['name','xmin','ymin','width','height','max_edge_error_m'])
        for name,l,b,w,h in boxes:
            mask=(x+r/2>l+1e-8)&(x-r/2<l+w-1e-8)&(y+r/2>b+1e-8)&(y-r/2<b+h-1e-8)
            out[mask]=0
            error=max(abs(x[mask].min()-r/2-l),abs(x[mask].max()+r/2-l-w),
                      abs(y[mask].min()-r/2-b),abs(y[mask].max()+r/2-b-h))
            writer.writerow([name,l,b,w,h,round(error,6)])
    Image.fromarray(out).save(args.out/'regenerated.png')
    fig,axes=plt.subplots(1,3,figsize=(13,4.5),layout='constrained')
    for i,(ax,title) in enumerate(zip(axes,['Collision theo SDF','Occupancy grid','Chồng hai lớp'])):
        if i: ax.imshow(grid,cmap='gray',vmin=0,vmax=255,extent=(-5.5,5.5,-4.5,4.5),interpolation='nearest')
        if i!=1:
            for name,l,b,w,h in boxes:
                ax.add_patch(Rectangle((l,b),w,h,fill=i==0,edgecolor='#dd572b',facecolor='#ddd0b1',linewidth=.8))
                if name in ('desk','column','west_partition'):ax.text(l,b,name,fontsize=7)
        ax.plot(0,0,'b+',label='Spawn / gốc')
        ax.set(xlim=(-5.5,5.5),ylim=(-4.5,4.5),xlabel='x (m)',ylabel='y (m)',aspect='equal',title=title)
    axes[0].legend(loc='lower left')
    fig.savefig(args.out/'map-comparison.png',dpi=150)
    print('different pixels:',np.count_nonzero(grid!=out),'pixel counts:',np.unique(grid,return_counts=True))
    assert np.array_equal(grid,out)
    assert all((v==0 and (1-v/255)>cfg['occupied_thresh']) or
               (v==254 and (1-v/255)<cfg['free_thresh']) or
               (v==205 and cfg['free_thresh']<1-v/255<cfg['occupied_thresh']) for v in np.unique(grid))


if __name__=='__main__':
    main()
