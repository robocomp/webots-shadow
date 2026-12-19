"""ThreeRooms furnishings, collision shapes and moving doors from Webots."""
import hashlib
import re
from pathlib import Path
from math import sin, cos, pi
import numpy as np
from PIL import Image


def fmt(v):
    return ' '.join(f'{x:.7g}' for x in v)


def cached(url):
    return Path.home()/'.cache/Cyberbotics/Webots/assets'/hashlib.sha1(url.encode()).hexdigest()


def indexed_faces(proto, scale):
    shared = {}
    for part in proto.split('geometry IndexedFaceSet {')[1:]:
        coords = re.search(r'coord\s+(?:DEF\s+\w+\s+)?Coordinate\s*\{\s*point\s*\[([^]]+)', part.split('geometry ')[0])
        indices = re.search(r'coordIndex\s*\[([^]]+)', part)
        definition = re.search(r'coord\s+DEF\s+(\w+)',part)
        reference = re.search(r'coord\s+USE\s+(\w+)',part)
        if reference and not coords:
            coords = shared.get(reference[1])
        elif definition and coords:
            shared[definition[1]]=coords
        if not coords or not indices:
            continue
        v = np.fromstring(coords[1].replace(',', ' '), sep=' ').reshape(-1, 3)*scale
        faces = []
        for face in indices[1].replace(',', ' ').split('-1'):
            ids = [int(x)+1 for x in face.split()]
            faces.extend((ids[0], ids[i], ids[i+1]) for i in range(1,len(ids)-1))
        if faces and np.linalg.matrix_rank(v-v.mean(0)) == 3:
            yield ''.join('v '+fmt(x)+'\n' for x in v)+''.join('f %d %d %d\n'%f for f in faces)


def furnish(world, dest):
    source = Path(__file__).resolve().parents[3]/'worlds/piso'
    dest.mkdir(exist_ok=True)
    assets, geoms = [], []
    def field(block,key,default):
        m = re.search(r'(?m)^\s*'+key+r'[ \t]+([^\n]+)',block)
        return list(map(float,m[1].split())) if m else default

    def texture(name,path,repeat=1):
        with Image.open(path) as im:
            im.thumbnail((1024,1024))
            im.convert("RGB").save(dest/(name+'.png'))
        assets.append(f'<texture name="{name}" type="2d" file="../assets/apartment/{name}.png"/>')
        assets.append(f'<material name="{name}" texture="{name}" texrepeat="{repeat} {repeat}" specular="0.05"/>')

    textures=source/'textures'
    texture('oak', next((textures/'laminate_floor').glob('*diff*')),0.42)
    texture('poster',textures/'robolab/poster_robolab.png')
    texture('dock_tag',textures/'apriltag/tag36h11_id00.png')
    texture('night',next((textures/'painted_wooden_nightstand').glob('*diff*')))
    texture('fridge',next((textures/'fridge').glob('*BaseColor*')))
    for i in range(1,5):
        texture('work'+str(i),next((textures/f'worktop_{i}').glob('*BaseColor*')))
    urls={Path(url).stem:url for url in re.findall(r'EXTERNPROTO "([^"]+)"',world)}
    bed=urls['Bed'].rsplit('/',1)[0]+'/Bed/'
    texture('duvet',cached(bed+'textures/duvet.jpg'))
    meshes=set()
    white='.95 .94 .91'
    steel='.54 .58 .62'
    dark='.09 .105 .14'
    wood='.62 .36 .18'
    hidden='0 0 0 0.01'
    def geom(kind,p,s,color,angle=0,visual=False,extra='',pitch=0,roll=0):
        x,y,z=p
        pos=fmt((X+x*cos(yaw)-y*sin(yaw),Y+x*sin(yaw)+y*cos(yaw),Z+z))
        if len(color.split())==3:
            color += " 1"
        style = f'material="{color}"' if ' ' not in color else f'rgba="{color}"'
        if visual:
            extra+=' contype="0" conaffinity="0" group="2"'
        if s is not None:
            extra+=f' size="{fmt(s)}"'
        rotation=f'euler="0 0 {yaw+angle}"'
        if pitch or roll:
            c,sn=cos(yaw/2),sin(yaw/2)
            a,b=cos((pitch or roll)/2),sin((pitch or roll)/2)
            q=(c*a,-sn*b,c*b,sn*a) if pitch else (c*a,c*b,sn*b,sn*a)
            rotation=f'quat="{fmt(q)}"'
        geoms.append(f'<geom type="{kind}" pos="{pos}" {rotation} {style} {extra}/>')

    def fixture(name,start):
        # These WBT solids contain one primitive per Pose and a separate
        # boundingObject. Keep the latter for contacts and both LiDARs.
        solid=world[start:].split('\n}',1)[0]
        shapes,bounds=solid.split('boundingObject Pose {',1)
        def part(pose,label,visual):
            pos=field(pose,'translation',[0,0,0])
            rx,ry,rz,a=field(pose,'rotation',[0,0,1,0])
            color=fmt(field(pose,'baseColor',[1,1,1])) if visual else hidden
            if 'Cylinder {' in pose:
                kind='cylinder'
                size=(field(pose,'radius',[])[0],field(pose,'height',[])[0]/2)
            elif 'Box {' in pose:
                kind='box'
                size=np.array(field(pose,'size',[]))/2
            else:
                raise ValueError(f'Unsupported bathroom fixture {label}')
            geom(kind,pos,size,color,rz*a,visual,f'name="{label}"',pitch=ry*a,roll=rx*a)
        for i,pose in enumerate(shapes.split('Pose {')[1:]):
            part(pose,f'{name}_{i}',True)
        part(bounds,name+'_bounds',False)
    def proto_boxes(kind):
        bounds=cached(urls[kind]).read_text().split('boundingObject',1)[1]
        poses=bounds.split('Pose {')[1:]
        if not poses or len(poses)!=bounds.count('Box {'):
            raise ValueError(f'Unsupported {kind} collision model')
        for pose in poses:
            rx,ry,rz,a=field(pose,'rotation',[0,1,0,0])
            if rx or rz:
                raise ValueError(f'Unexpected {kind} collision axis')
            dims=field(pose,'size',[])
            if len(dims)!=3: raise ValueError(f'Missing {kind} box dimensions')
            geom('box',field(pose,'translation',[0,0,0]),np.array(dims)/2,hidden,pitch=ry*a)
    def box(p,d,c=hidden,angle=0):
        geom('box',p,[x/2 for x in d],c,angle)
    def cyl(z,r,h,c):
        geom('cylinder',(0,0,z),(r,h/2),c,visual=True)
    def mesh(name,file,color,tilt=False):
        if name not in meshes:
            assets.append(f'<mesh name="{name}" file="{file}"/>')
            meshes.add(name)
        geom('mesh',(0,0,0),None,color,visual=True,extra=f'mesh="{name}"')
        if tilt:
            # Apply the world yaw after the Y-up conversion.
            geoms[-1]=re.sub('euler="[^"]+"',f'quat="{fmt(np.array([cos(yaw/2),cos(yaw/2),sin(yaw/2),sin(yaw/2)])/2**.5)}"',geoms[-1])
    def obj(name,src,col):
        if name not in meshes:
            (dest/(name+'.obj')).write_text(src)
        mesh(name,'apartment/'+name+'.obj',col)

    def panel(name,x,z,w,h,material):
        # Front face points west. Give the panel thickness for MuJoCo's hull.
        points = [(a,b,c) for a in (x,x+.001) for b,c in
                  [(w/2,z-h/2),(-w/2,z-h/2),(-w/2,z+h/2),(w/2,z+h/2)]]
        data = ''.join('v '+fmt(v)+'\n' for v in points)
        data += 'vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\n'
        data += 'f 1/1 2/2 3/3\nf 1/1 3/3 4/4\nf 5/1 7/3 6/2\nf 5/1 8/4 7/3\n'
        obj(name,data,material)

    X=Y=Z=yaw=0
    geom('box',(-3.4,6.8,3.025),(5.4,7,.025),white,extra='name="ceiling" group="4"')
    box((-.13,4,1.5),(.012,3,1.2),hidden,-.0312)
    X,Y,yaw=-.13,4,-.0312
    panel('poster_face',-.007,1.5,3,1.2,'poster')
    X=Y=yaw=0
    box((-4.257,.8,1.5),(.06,.14,3),steel)
    for x,w in [(-3.725,.99),(-4.77,.88)]:
        box((x,.8,1.5),(w,.02,3),'.57 .7 .8 .22')
        for z in (1,2): box((x,.8,z),(w,.05,.06),steel)
    box((-1.65,7.146,1.4),(2.08,.03,1.08),white)
    box((1.4365,9.709,.43),(.497,1.211,.86))
    X,Y,yaw=1.4365,9.709,-pi/2
    obj('vanity',(source/'meshes/vanity_white.obj').read_text(),white)
    X=Y=yaw=0
    box((1.68,9.709,1.45),(.02,.94,.84),'.57 .68 .76')
    box((-8.225,4.9,.905),(.35,.48,.29),steel)
    box((-8.045,4.85,.905),(.012,.33,.2),dark)
    box((-8.15,5.7,1.75),(.16,.475,.55),steel)
    box((-8.15,5.7,1.5),(.51,.68,.09),steel)
    for x in (-6.8,-1.89):
        box((x,.18,.4),(1.5,.116,.8))
    for x in (-8.31,-.310883):
        box((x,1.075,1.5),(.25,.4,3),white)

    # BookshelfCubes is an unnamed Solid (no DEF). Webots draws five panels
    # per cubby and uses one closed collision box for each of them.
    before,after=world.split('name "BookshelfCubes"',1)
    shelf=before.rsplit('Solid {',1)[1]
    bounds=after.split('\n    }',1)[0].split('boundingObject Group {',1)[1]
    X,Y,Z=field(shelf,'translation',[])
    _,_,axis,a=field(shelf,'rotation',[])
    yaw=axis*a
    sizes={key:np.fromstring(dims,sep=' ')/2 for key,dims in
           re.findall(r'geometry DEF (\w+) Box\s*\{\s*size ([^\n]+)',shelf)}
    cubes={}
    instances=re.split(r'\n        Pose \{',shelf)[1:]
    collisions=bounds.split('Pose {')[1:]
    if not instances or len(instances)!=len(collisions):
        raise ValueError('BookshelfCubes visual and collision counts differ')
    for i,(instance,collision) in enumerate(zip(instances,collisions)):
        center=np.array(field(instance,'translation',[]))
        key=re.search(r'(?:DEF|USE) (CUBE_\w+)',instance)[1]
        if 'DEF '+key in instance:
            panels=[]
            for board in instance.split('Pose {')[1:]:
                shape=re.search(r'geometry (?:DEF|USE) (\w+)',board)[1]
                panels.append((field(board,'translation',[]),sizes[shape]))
            if len(panels)!=5:
                raise ValueError(f'Incomplete shelf {key}')
            cubes[key]=fmt(field(instance,'baseColor',[])),panels
        paint,panels=cubes[key]
        for j,(offset,size) in enumerate(panels):
            geom('box',center+offset,size,paint,visual=True,extra=f'name="shelf_{i}_{j}"')
        geom('box',field(collision,'translation',[]),np.array(field(collision,'size',[]))/2,
             hidden,extra=f'name="shelf_{i}_bounds"')

    for match in re.finditer(r'(?m)^\s*DEF (\w+) (\w+) \{([^{}]*)',world):
        name,kind,block=match.groups()
        X,Y,Z=field(block,'translation',[0,0,0])
        _,_,axis,a=field(block,'rotation',[0,0,1,0])
        yaw=axis*a
        color=fmt(field(block,'color',[.5,.5,.5]))
        if name.startswith('CABINET_') or name=='FRIDGE_0':
            i=int(name[-1])
            model='fridge' if name=='FRIDGE_0' else f'encimera{i+1}'
            mesh(model,'scenario/'+model+'.obj','fridge' if model=='fridge' else f'work{i+1}',True)
            path=dest.parent/'scenario'/(model+'.obj')
            v=np.array([[float(x) for x in row.split()[1:4]] for row in path.read_text().splitlines() if row.startswith('v ')])
            v=v[:,[0,2,1]]*[1,-1,1]
            box((v.min(0)+v.max(0))/2,np.ptp(v,axis=0))
        elif kind in ('Sofa','Armchair','Chair','Bathtube','Toilet','Monitor','PottedTree'):
            scale={'Toilet':.2,'Monitor':1.5}.get(kind,1)
            palette={'Chair':[steel,color],'Toilet':[white,steel,white,white,white],
                     'Bathtube':[white,steel,white],'Monitor':[dark,steel,dark],
                     'PottedTree':[wood,'.21 .52 .17']}.get(kind,[color])
            proto=cached(urls[kind]).read_text()
            for i,data in enumerate(indexed_faces(proto,scale)):
                if kind=='Bathtube' and i==3:
                    # The faucet mesh is local to a rotated Pose inside Bathtube.proto.
                    pose=proto.split('COORDS_ME_GRIFO',1)[0].rsplit('Pose {',1)[1]
                    pos=field(pose,'translation',[])
                    angle=field(pose,'rotation',[])[3]
                    (dest/'bath_faucet.obj').write_text(data)
                    assets.append('<mesh name="bath_faucet" file="apartment/bath_faucet.obj"/>')
                    geom('mesh',pos,None,'.85 .86 .88',angle,True,'mesh="bath_faucet" name="bath_faucet"')
                    continue
                if kind=='PottedTree' and i>0: break
                obj(kind+str(i),data,palette[min(i,len(palette)-1)])
            if kind in ('Sofa','Armchair','Chair','Bathtube','Toilet'):
                proto_boxes(kind)
            elif kind=='PottedTree':
                box((0,0,.25),(.33,.33,.5))
                for j in range(16):
                    a=j*2.4
                    geom('ellipsoid',(.14*cos(a),.14*sin(a),.85+.037*j),(.19,.084,.085),['.2 .44 .12','.32 .56 .17'][j%2],a,True)
            elif kind=='Monitor': box((0,0,.34),(.1,.68,.43))
        elif kind=='Bed':
            for part in ('mattress','blanket','frame','front_pillows','back_pillows'):
                obj(part,cached(bed+'meshes/'+part+'.obj').read_text(),
                    {'blanket':'duvet','frame':wood}.get(part,white))
            proto_boxes(kind)
        elif name.startswith('NIGHTSTAND'):
            obj('nightstand',(source/'meshes/painted_wooden_nightstand.obj').read_text(),'night')
            box((0,0,.31),(.5,.5,.62))
        elif name.startswith('NIGHTLAMP'):
            cyl(.02,.09,.04,steel)
            cyl(.15,.017,.26,steel)
            cyl(.3,.115,.17,'1 .84 .54')
        elif kind=='Table':
            d,w,h=field(block,'size',[])
            box((0,0,h-.025),(d,w,.05),wood)
            for x in (-d/2+.065,d/2-.065):
                for y in (-w/2+.065,w/2-.065): box((x,y,h/2),(.06,.06,h),dark)
        elif name=='TABLE_ROUND':
            for z,r,h in ((.725,.6,.03),(.37,.065,.68),(.015,.36,.03)):
                geom('cylinder',(0,0,z),(r,h/2),white)
        elif kind=='Door':
            # Door.proto uses a left hinge and a 1 mm clearance at the jamb.
            angle=field(block,'position',[0])[0]
            depth,width,_=field(block,'size',[])
            height=field(block,'frameHeight',[2])[0]
            u,v=depth/2+.05,-(width-.05)/2
            anchor=fmt((X+u*cos(yaw)-v*sin(yaw),Y+u*sin(yaw)+v*cos(yaw),Z+height/2))
            geoms.extend([
                f'<site name="{name}_frame" pos="{X} {Y} {Z}" euler="0 0 {yaw}" size=".001" rgba="0 0 0 0"/>',
                f'<body name="{name}" pos="{anchor}" euler="0 0 {yaw+angle}">',
                f'<joint name="{name}_hinge" type="hinge" axis="0 0 1" ref="{angle}" '
                'range="-3.14 .01" limited="true" damping="10" armature="0"/>',
                f'<geom name="{name}_leaf" type="box" pos=".026 {-v} 0" '
                f'size=".025 {-v} {(height-.025)/2}" density="200" rgba=".532 .747 .481 1" contype="2"/>',
            ])
            # Door.proto mounts DoorLever 40% of the width from the centre.
            # The stock lever has canTurn FALSE, so all four parts share the leaf body.
            y=-v+.4*width
            # Distribute the Webots 0.7 kg across the support and three capsules.
            volume=pi*.0375**2*.075 + pi*.0125**2*(.18+2*.12+4*.0125)
            metal=f'rgba=".72 .74 .77 1" contype="2" density="{.7/volume}"'
            geoms.append(f'<geom name="{name}_rose" type="cylinder" pos=".026 {y} 0" '
                         f'euler="0 1.57079633 0" size=".0375 .0375" {metal}/>')
            geoms.append(f'<geom name="{name}_spindle" type="capsule" '
                         f'fromto="-.064 {y} 0 .116 {y} 0" size=".0125" {metal}/>')
            for side,x in (("back",-.064),("front",.116)):
                geoms.append(f'<geom name="{name}_{side}_lever" type="capsule" '
                             f'fromto="{x} {y} 0 {x} {y-.12} 0" size=".0125" {metal}/>')
            geoms.append('</body>')
            for y in (v,-v):
                geom('box',(0,y,height/2),(u,.025,height/2),white,extra='contype="4"')
            geom('box',(0,0,height-.025),(u,width/2-.05,.025),white,extra='contype="4"')
        elif kind=='Cabinet':
            box((.29,0,.98),(.58,1.6,1.96),white)
            for y in (-.4,.4):
                for z,h in ((.11,.21),(.33,.21),(.64,.39),(1.39,1.09)):
                    box((.59,y,z),(.025,.79,h),'.84 .8 .71')
                    box((.61,y,z),(.03,.14,.025),steel)
        elif name=='CHARGER_0':
            solid=world[match.start():]
            solid=solid[:solid.find('\nDEF ',1)]
            dock=solid.split('DEF CHARGER_0_TAG')[0]
            # Collide only what Webots collides: the parts repeated in the Solid's boundingObject
            # (dock body + post). The floor plate and its rails are visual in Webots, so the robot
            # drives onto them there; as collision boxes they wedge the casters on a 1 cm step.
            bounding=solid.split('boundingObject',1)[1] if 'boundingObject' in solid else ''
            solid_parts={tuple(field(pose,'translation',[])) for pose in bounding.split('Pose {')[1:]}
            for pose in dock.split('Pose {')[1:]:
                t,d=field(pose,'translation',[]),field(pose,'size',[])
                c=fmt(field(pose,'baseColor',[1,1,1]))
                if tuple(t) in solid_parts: box(t,d,c)
                else: geom('box',t,[x/2 for x in d],c,visual=True)
            panel('tag_face',-.0315,.85,.2,.2,'dock_tag')
        elif name=='TV_0':
            box((0,0,.02),(.28,.5,.04),dark)
            box((0,0,.1),(.05,.09,.17),dark)
            box((0,0,.5),(.055,1.16,.68),dark)
        elif kind=='Keyboard': box((0,0,.015),(.15,.45,.03),dark)
        elif name in ('SINK_0','FAUCET_0','TOWELBAR_SINK','TOWELBAR_BATH','PAPER_HOLDER_0'):
            fixture(name,match.start())
        elif kind in ('Plate','BeerBottle','WaterBottle','Glass','Wineglass') or 'CUP' in name:
            if kind=='Plate': cyl(.01,.105,.02,white)
            elif 'Bottle' in kind:
                c='.35 .19 .08' if kind=='BeerBottle' else '.4 .72 .86'
                cyl(.1,.034,.2,c)
                cyl(.235,.016,.07,c)
            else: cyl(.055,.035,.11,'.68 .8 .83' if 'glass' in kind.lower() else white)
        elif kind in ('Knife','Fork','Spoon'): box((0,0,.004),(.18,.018,.008),steel)
    return '\n'.join(assets),'\n'.join(geoms)
