"""Verify the native PITBOX timeline. Blender 4.5.18 LTS, no add-ons."""
import bpy, os, sys, json, math, hashlib, csv, struct
from pathlib import Path
from mathutils import Vector
from bpy_extras.object_utils import world_to_camera_view
s=bpy.context.scene
root=Path(bpy.data.filepath).resolve().parents[1]
argv=sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
alter=argv[0] if len(argv)==1 and argv[0].startswith('test-') else ''
def ok(b,m):
    if not b:raise RuntimeError(m)
    print('PASS',m,flush=True)
if alter=='test-cut':s.timeline_markers.remove(s.timeline_markers[1])
if alter=='test-format':s.render.image_settings.color_depth='8'
if alter=='test-short':s.frame_end=472
if alter=='test-grip':bpy.data.objects['FN . grip.L'].location.x+=.2
if alter=='test-socket':bpy.data.objects['RN | TIP'].location.x+=.1
if alter=='test-light':bpy.data.objects['Signal | release'].animation_data_clear();bpy.data.objects['Signal | release'].scale=(1,1,1)
ok(s.name.startswith('PITBOX') and bpy.app.version[:2]==(4,5) and s.frame_start==1 and s.frame_end==720 and s.render.fps==24 and s.render.fps_base==1 and s.unit_settings.system=='METRIC' and s.unit_settings.scale_length==1,'01 timeline and units')
im=s.render.image_settings
print('SETTINGS',im.file_format,im.color_depth,im.color_mode,s.render.resolution_x,s.render.resolution_y,s.render.resolution_percentage,s.render.engine,s.eevee.taa_render_samples,s.view_settings.view_transform,s.render.filepath,flush=True)
ok(im.file_format=='PNG' and im.color_depth=='16' and im.color_mode=='RGB' and (s.render.resolution_x,s.render.resolution_y,s.render.resolution_percentage)==(1280,720,100) and s.render.engine=='BLENDER_EEVEE_NEXT' and s.eevee.taa_render_samples==8 and s.view_settings.view_transform=='Standard' and s.render.filepath.replace(chr(92),"/")=='//../04_render/SH01/####','02 RGB16 and EEVEE settings')
ok(not bpy.data.libraries and not list(bpy.utils.blend_paths(absolute=False,packed=False)) and not any(a.animation_data and len(a.animation_data.drivers) for a in s.objects) and not any(z.type in {'CLOTH','SOFT_BODY','FLUID','NODES','DYNAMIC_PAINT'} for o in s.objects for z in o.modifiers) and not s.rigidbody_world,'03 self contained and keyed')
shots=list(csv.DictReader((root/'shotlist.csv').open(encoding='utf8')))
markers=sorted(s.timeline_markers,key=lambda m:m.frame)
ok(len(shots)==len(markers)==4 and len(bpy.data.cameras)==4 and all(m.frame==i*180+1 and m.camera and m.camera.name==r['camera'] and m.name.startswith(r['shot']) and int(r['frame_in'])==m.frame and int(r['frame_out'])==m.frame+179 and m.camera.animation_data for i,(m,r) in enumerate(zip(markers,shots))),'04 bound cameras vs shotlist')
def byname(n):return s.objects[n]
arms=[byname('RIG_'+n) for n in ['FN','RN','FF','RF']]
ok(len(bpy.data.armatures)==4 and all(len(a.pose.bones)==15 and a.animation_data and sum(1 for b in a.pose.bones if b.parent)==14 for a in arms) and all(sum(1 for x in s.objects if x.parent==a and x.parent_type=='BONE')==15 for a in arms),'05 four 15-bone rigs with bound geometry')
def matrix(tag,n):return byname(tag+' . '+n).matrix_world
def point(tag,n):return matrix(tag,n).translation
tags=['FN','RN','FF','RF']
stagger=[0,8,5,11]
def loc(n):return byname(n).matrix_world.translation
def shift(tag,n):return loc(tag+' | '+n)
def offset(tag,n,v):return byname(tag+' | '+n).matrix_world@Vector(v)
contacts=[];sockets=[];handles=[];rot=[];visible=[];take=[];feet=[];marks=[];qprev=None;dprev=None;steps=[];pprint=[];headroom=[];axles=[];docks=[];signal=[];heights=[];across=[];radial=[];back=[]
names=[a.name+" "+b.name for a in arms for b in a.pose.bones]
for f in range(1,721):
    s.frame_set(f)
    i=(f-1)//180;cam=s.camera
    if cam!=markers[i].camera:raise RuntimeError('Camera mismatch at '+str(f))
    if f in [i*180+1,(i+1)*180]:take.append(cam.matrix_world.translation.copy())
    car=loc('PIT24 | chassis')
    cp=world_to_camera_view(s,cam,car+Vector((0,0,.385)))
    if i!=1:across.append((f,cp.z>0 and .02<cp.x<.98 and .02<cp.y<.98))
    green=byname('Signal | release').scale.x
    red=byname('Signal | stop').scale.x
    signal.append((f,green>.5,red>.5))
    for j,t in enumerate(tags):
        v=f-stagger[j]
        p=world_to_camera_view(s,cam,point(t,'head'))
        if i==2:visible.append((f,j,p.z>0 and .025<p.x<.975 and .025<p.y<.975,p.x,p.y))
        side=-1 if j<2 else 1
        width=.147 if j%2==0 else .168
        axle=shift(t,'SPINDLE')-Vector((0,(width+.034)*side,0))
        for k in 'RL':
            feet.append((min((matrix(t,'shoe.'+k)@Vector((x,y,-.108))).z for x in [-.110,.206]for y in [-.084,.084]),t,f,k))
        used=shift(t,'USED');fresh=shift(t,'FRESH')
        for pos in [used,fresh]:
            d=point(t,'head')-pos
            headroom.append((math.hypot(max(0,d.xz.length-.341),max(0,abs(d.y)-width))-.213,t,f))
            heights.append((pos.z,t,f))
        if v<=255:axles.append(((used-axle).length,f,j))
        if v>=478:axles.append(((fresh-axle).length,f,j))
        if 347<=v<=395:
            docks.append((used.z,fresh.z,fresh.x-used.x,abs(used.y),abs(fresh.y)))
        if f<=135 or f>=606:
            wheel='USED' if f<=135 else 'FRESH'
            radial.append((abs(byname(t+' | '+wheel).rotation_euler.y*.341-car.x),f,t))
        if 249<=v<=344 or 396<=v<=479:
            pos=used if v<=344 else fresh
            for k,direction in [('R',-1),('L',1)]:
                goal=pos+Vector((direction*side*.236,side*(width-.019),.204))
                contacts.append(((point(t,'grip.'+k)-goal).length,f,t,k))
        if 180<=v<=212 or 505<=v<=535:
            sockets.append(((shift(t,'TIP')-shift(t,'SPINDLE')).length,f,t))
            handles.append(((point(t,'grip.R')-shift(t,'GUN')).length,f,t))
        if 605<=f<=630:back.append((abs(point(t,'hips').y),f,j))
    mats=[bone.matrix.to_quaternion() for a in arms for bone in a.pose.bones]
    if qprev:rot.extend((min(360-deg,deg),f,names[k]) for k,deg in enumerate(math.degrees(v.rotation_difference(w).angle) for v,w in zip(qprev,mats)))
    vloc=[a.matrix_world@b.head for a in arms for b in a.pose.bones]
    if dprev:steps.extend(((v-w).length,f,names[k]) for k,(v,w) in enumerate(zip(vloc,dprev)))
    dprev=vloc;qprev=mats
    marks.append((car.x,car.z,shift('FN','USED').y,shift('FN','FRESH').y))
    if f in [1,135,174,181,260,330,361,396,450,478,541,598,606,720]:pprint.append((f,cam.name,[round(x,4) for x in marks[-1]]))
print('META',len(bpy.data.objects),len(bpy.data.materials),len(bpy.data.actions),len(visible),[a for a in visible if not a[2]][:3],min(feet),min(headroom),min(heights),flush=True)
print('READ',pprint,flush=True)
print('EXTREMES',sorted(rot,reverse=True)[:4],sorted(steps,reverse=True)[:4],flush=True)
print('CATCH',max(contacts),len(contacts),'TIP',max(sockets),len(sockets),'GUN',max(handles),'HUB',max(axles),'ANGLE',max(radial),'CLEAR',min(back),flush=True)
ok(len(contacts)==1440 and max(contacts)[0]<.0001,'06 two hands on used and fresh wheel at four stations')
ok(len(sockets)==256 and max(sockets)[0]<.0001 and max(handles)[0]<.0001,'07 grip, impact wrench and axle alignment')
ok(max(axles)[0]<.0001 and min(heights)[0]>.3409 and max(radial)[0]<.0001 and len(docks)==196 and all(abs(a-.341)<.0001 and abs(b-.341)<.0001 and abs(c-1.672)<.0001 and min(d,e)>1.46 for a,b,c,d,e in docks),'08 wheels mounted, stored and rolling')
ok(marks[0][0]<-17 and marks[-1][0]>21 and min(r[1] for r in marks[173:570])>.101 and max(abs(r[0]) for r in marks[134:606])<.0001 and all(a==(f>=598) and b==(f<598) for f,a,b in signal) and min(back)[0]>2.6,'09 stopped, lifted, released on green after crew pulls back')
ok(all(r[2] for r in visible) and all(r[1] for r in across) and all((take[j]-take[j+1]).length>.03 for j in range(0,8,2)),'10 four camera moves, overhead crew and car framing')
ok(min(feet)[0]>.003 and min(headroom)[0]>.019 and max(rot)[0]<47 and max(steps)[0]<.17,'11 helmet distance, soles and motion continuity')
if argv==['images']:
    images=sorted((root/'04_render').glob('SH*/*.png'))
    ok(len(images)==720 and all(p.relative_to(root).as_posix()=='04_render/SH%02d/%04d.png'%((i-1)//180+1,i) and p.open('rb').read(26)==b'\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR'+struct.pack('>IIBB',1280,720,16,2)for i,p in enumerate(images,1)),'12 720 numbered RGB16 PNG frames')
s.frame_set(1)
print('VERIFIED PITBOX')
