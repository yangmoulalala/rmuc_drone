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
width,height=640,480
center_x,center_y=width/2,height/2
frame_bytes=width*height*3//2
angles=sorted(set(range(-180,181,5))|{-91,-89,89,91})
errors=[]
for perspective,shear in itertools.product([0.0,0.002],[0.0,0.35]):
    for degrees in angles:
        rad=np.deg2rad(degrees); c,s=np.cos(rad),np.sin(rad)
        K=np.array([[.65+center_x*perspective,.65*shear,center_x],
                    [center_y*perspective,.65,center_y],[perspective,0,1.]])
        R=np.array([[c,-s,center_x-c*center_x+s*center_y],
                    [s,c,center_y-s*center_x-c*center_y],[0,0,1.]])
        H=R@K
        yy,xx=np.indices((height,width)); pix=np.stack([xx.ravel(),yy.ravel(),np.ones(width*height)])
        obj=np.linalg.inv(H)@pix
        with np.errstate(divide="ignore",invalid="ignore"):
            ox=(obj[0]/obj[2]).reshape(height,width); oy=(obj[1]/obj[2]).reshape(height,width)
        board=(abs(ox)<=67.5)&(abs(oy)<=62.5)
        halo=(abs(abs(ox)-67.5)<8)&(abs(oy)<=31)
        core=(abs(abs(ox)-67.5)<=2.5)&(abs(oy)<=28)
        y=np.full((height,width),150,dtype=np.uint8); y[board]=25;y[halo]=70;y[core]=250
        u=np.full((height,width),128,dtype=np.uint8);u[halo]=95;u[core]=128
        v=np.full((height,width),128,dtype=np.uint8);v[halo]=205;v[core]=128
        uv=np.full((height//2,width//2,2),128,dtype=np.uint8)
        uv[:,:,0]=u.reshape(height//2,2,width//2,2).mean(axis=(1,3)).astype(np.uint8)
        uv[:,:,1]=v.reshape(height//2,2,width//2,2).mean(axis=(1,3)).astype(np.uint8)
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
        assert len(payload)==frame_bytes
        if degrees==30 and perspective:
            (out/'perspective-preview.jpg').write_bytes(make_jpeg(frame,meta))
print('Synthetic geometry:',len(errors),'cases PASS; maximum corner error',round(max(errors),3),'pixels')

for folder in [root/'onboard/fixtures']:
    paths=sorted(folder.glob('*.nv12'))
    if not paths:
        continue
    good=0
    for path in paths:
        source=path.read_bytes()
        # Legacy fixtures are 320x240 purple-lamp captures. First verify the
        # raw purple fixture is rejected, then map its purple chroma into red
        # (U/V swap) to preserve real-camera tilt/roll/shear geometry coverage.
        if len(source)==320*240*3//2:
            y=np.full((height,width),150,dtype=np.uint8)
            uv=np.full((height//2,width//2,2),128,dtype=np.uint8)
            x0,y0=(width-320)//2,(height-240)//2
            y[y0:y0+240,x0:x0+320]=np.frombuffer(source[:76800],dtype=np.uint8).reshape(240,320)
            src_uv=np.frombuffer(source[76800:],dtype=np.uint8).reshape(120,160,2)
            uv[y0//2:y0//2+120,x0//2:x0//2+160]=src_uv
            legacy=out/(path.stem+'-purple-640.nv12');legacy.write_bytes(y.tobytes()+uv.tobytes())
            rej=subprocess.check_output([str(binary),
                  '--input',str(legacy),'--stream-every','1','--log',str(out/'geometry-test.log')])
            assert not parse_header(rej.split(b'\n',1)[0])['valid'],('legacy purple accepted',path)
            uv[y0//2:y0//2+120,x0//2:x0//2+160]=src_uv[:,:,::-1]
            current=out/(path.stem+'-red-640.nv12');current.write_bytes(y.tobytes()+uv.tobytes())
        else:
            current=path
        result=subprocess.check_output([str(binary),
              '--input',str(current),'--stream-every','1','--log',str(out/'geometry-test.log')])
        h,payload=result.split(b'\n',1);meta=parse_header(h)
        assert meta['valid'] and meta['lamp_pair'] and len(meta['board_quad'])==8,path
        assert len(payload)==frame_bytes
        good+=1
        if good==len(paths)//2:
            (out/(folder.name+'.jpg')).write_bytes(make_jpeg(payload,meta))
    print(folder.name,good,'/',len(paths),'real frames PASS')
