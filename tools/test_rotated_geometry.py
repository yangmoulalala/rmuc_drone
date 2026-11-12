"""Check geometry against independently rendered rotated/projective targets."""
from pathlib import Path
import sys,subprocess,itertools,argparse,tempfile
import numpy as np
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'tools'))
from live_preview import parse_header,make_jpeg

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output-dir',type=Path,help='keep rendered test frames here')
args=parser.parse_args()
temporary=tempfile.TemporaryDirectory(prefix='drone-geometry-') if args.output_dir is None else None
out=args.output_dir or Path(temporary.name)
out.mkdir(parents=True,exist_ok=True)
binary=root/'onboard/build/native/drone_shadow'
angles=sorted(set(range(-180,181,5))|{-91,-89,89,91})
errors=[]
for perspective,shear in itertools.product([0.0,0.002],[0.0,0.35]):
    for degrees in angles:
        rad=np.deg2rad(degrees); c,s=np.cos(rad),np.sin(rad)
        K=np.array([[.65+160*perspective,.65*shear,160],
                    [120*perspective,.65,120],[perspective,0,1.]])
        R=np.array([[c,-s,160-c*160+s*120],
                    [s,c,120-s*160-c*120],[0,0,1.]])
        H=R@K
        yy,xx=np.indices((240,320)); pix=np.stack([xx.ravel(),yy.ravel(),np.ones(76800)])
        obj=np.linalg.inv(H)@pix
        ox=(obj[0]/obj[2]).reshape(240,320); oy=(obj[1]/obj[2]).reshape(240,320)
        board=(abs(ox)<=67.5)&(abs(oy)<=62.5)
        halo=(abs(abs(ox)-67.5)<8)&(abs(oy)<=31)
        core=(abs(abs(ox)-67.5)<=2.5)&(abs(oy)<=28)
        y=np.full((240,320),150,dtype=np.uint8); y[board]=25;y[halo]=70;y[core]=250
        u=np.full((240,320),128,dtype=np.uint8);u[halo]=175;u[core]=128
        uv=np.full((120,160,2),128,dtype=np.uint8)
        uv[:,:,0]=u.reshape(120,2,160,2).mean(axis=(1,3)).astype(np.uint8)
        path=out/f'roll_{degrees}_persp_{perspective}_shear_{shear}.nv12'
        frame=y.tobytes()+uv.tobytes();path.write_bytes(frame)
        result=subprocess.check_output([str(binary),
            '--input',str(path),'--stream-every','1','--log',str(out/'geometry-test.log')])
        header,payload=result.split(b'\n',1);meta=parse_header(header)
        assert meta['valid'] and meta['lamp_pair'],(degrees,perspective,shear,header)
        corners=np.array([[-67.5,-62.5,1],[67.5,-62.5,1],
                          [67.5,62.5,1],[-67.5,62.5,1]]).T
        projected=H@corners;expected=(projected[:2]/projected[2]).T
        actual=np.array(meta['board_quad']).reshape(4,2)
        error=min(np.max(np.linalg.norm(actual-perm,axis=1)) for perm in itertools.permutations(expected))
        assert error<4.0,(degrees,perspective,shear,error,actual,expected)
        errors.append(error)
        assert len(payload)==115200
        if degrees==30 and perspective:
            (out/'perspective-preview.jpg').write_bytes(make_jpeg(frame,meta))
print('Synthetic geometry:',len(errors),'cases PASS; maximum corner error',round(max(errors),3),'pixels')

for folder in [root/'onboard/fixtures']:
    paths=sorted(folder.glob('*.nv12'))
    if not paths:
        continue
    good=0
    for path in paths:
        result=subprocess.check_output([str(binary),
              '--input',str(path),'--stream-every','1','--log',str(out/'geometry-test.log')])
        h,payload=result.split(b'\n',1);meta=parse_header(h)
        assert meta['valid'] and meta['lamp_pair'] and len(meta['board_quad'])==8,path
        assert len(payload)==115200
        good+=1
        if good==len(paths)//2:
            (out/(folder.name+'.jpg')).write_bytes(make_jpeg(payload,meta))
    print(folder.name,good,'/',len(paths),'real frames PASS')
