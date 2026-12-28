"""Offline acceptance tests for Loop58.blend. Blender 5.2.1 LTS; no external imports or network."""
import bpy,bmesh,json,math,sys
from mathutils import Vector,Matrix
from mathutils.bvhtree import BVHTree
from collections import Counter
O=bpy.data.objects
ctrl=O['LOOP | ADJUST HERE']
props=sorted(ctrl.keys())
base=[0,260,0,0,52,0,-8]
old=[ctrl[k] for k in props]
log={'version':bpy.app.version_string}
def show(**values):
    for i,n in enumerate(props):ctrl[n]=float(values.get('p'+str(i+1),base[i]))
    ctrl.update_tag();bpy.context.view_layer.update()
def at(key):return O[key].matrix_world.translation.copy()
def almost(a,b):return abs(a-b)<.000003
def bm_of(o):
    e=o.evaluated_get(bpy.context.evaluated_depsgraph_get());me=e.to_mesh()
    bm=bmesh.new();bm.from_mesh(me);bm.transform(e.matrix_world);bm.normal_update();e.to_mesh_clear()
    return bm
def hull(key):
    bm=bm_of(O[key]);t=BVHTree.FromBMesh(bm);bm.free();return t
def run():
    show()
    obs=[o for o in bpy.context.scene.objects if o.type in ('MESH','CURVE') and not o.name.startswith('Stage')]
    count=Counter(o.type for o in obs)
    ds=[d for o in bpy.context.scene.objects if o.animation_data for d in o.animation_data.drivers]
    assert all(d.driver.is_simple_expression and d.is_valid and d.driver.variables[0].targets[0].id==ctrl for d in ds)
    assert len(props)==7 and len(ds)==14,(len(props),len(ds))
    log['objects']=dict(count);log['drivers']=len(ds)
    log['modifiers']=dict(Counter(m.type for o in obs for m in o.modifiers))
    log['materials']=len({s.material.name for o in obs for s in o.material_slots if s.material})
    log['external_references']=len(bpy.utils.blend_paths(packed=False))
    assert not log['external_references'] and not bpy.data.libraries and not bpy.data.actions
    assert not any(t.use_module for t in bpy.data.texts)
    assert not any(i.source in {'FILE','MOVIE','TILED','SEQUENCE'} and not i.packed_file for i in bpy.data.images)
    bad=[];tri=0;extrema=[];wheels=[]
    for ob in obs:
        bm=bm_of(ob); tri+=sum(len(f.verts)-2 for f in bm.faces)
        extrema.extend(v.co.copy() for v in bm.verts)
        if ob.name.endswith(' | tire'):
            wheels.append(ob.name)
            assert abs(min(v.co.z for v in bm.verts))<.000005
        if any(e.calc_length()<1e-8 or not e.is_manifold or not e.is_contiguous for e in bm.edges) or any(f.calc_area()<1e-13 for f in bm.faces):bad.append(ob.name)
        bm.free()
    log['envelope_mm']=[round(1000*(max(p[i] for p in extrema)-min(p[i] for p in extrema)),3) for i in range(3)]
    log['triangles']=tri;log['topology_issues']=bad;log['tires_at_floor']=len(wheels)
    assert len(wheels)==8
    assert not bad,bad
    # The two sides of the extension must follow different stroke ratios.
    log['lift']=[]
    rail=[at(s+' | intermediate') for s in ['L','R']]
    grip=at('Handle | bridge');pin=at('Handle | pushbutton');anchor=at('Rear | rigid floor')
    for v in [0,35,120,180,260,317,350]:
        show(p2=v)
        dz=(v-base[1])*.001
        for j,s in enumerate(['L','R']):
            dr=at(s+' | intermediate')-rail[j]
            assert almost(dr.z,dz*.5) and almost(dr.x,0) and almost(dr.y,0),('lift',s,v)
        assert almost(at('Handle | bridge').z-grip.z,dz)
        assert (at('Rear | rigid floor')-anchor).length<.000002
        log['lift'].append([v,round(dr.z*1000,3),round((at('Handle | bridge').z-grip.z)*1000,3)])
    for v in [0,1.5,2.5]:
        show(p6=v)
        assert almost(at('Handle | pushbutton').z-pin.z,-v*.001) and (at('Handle | bridge')-grip).length<.000002
    show()
    point=at('Lid | brass plate');axis=at('01 | hinge axis')
    fixed=['Rear | rolled surround','Rear | rigid floor','Rear | binding','Handle | side loop','Clasp | female']
    moving=['Front | rolled surround','Front | rigid floor','Lid | binding','Lid | inside pocket']
    trees={q:hull(q) for q in fixed}
    log['lid']=[]
    for a in [0,1,16,45,72,90,120,156,171,176]:
        show(p1=a)
        expected=axis+Matrix.Rotation(-math.radians(a),3,'Z')@(point-axis)
        assert (at('Lid | brass plate')-expected).length<.000005
        assert (at('Rear | rigid floor')-anchor).length<.000002
        hits=[]
        for k in moving:
            hh=hull(k)
            for j in fixed:
                if hh.overlap(trees[j]):hits.append((k,j))
        assert not hits,(a,hits)
        log['lid'].append([a,len(moving)*len(fixed),len(hits)])
    for v in [0,52,177,248]:
        show(p1=171,p5=v)
        local=O['Lid | origin'].matrix_world.inverted()@at('Pocket | pull slide')
        assert almost(local.x,.124-v*.001)
    assert next(m for m in O['Pocket | teeth'].modifiers if m.type=='ARRAY').count==73
    show();tag=at('07 | name tag');sun=at('Tag | sun')
    for v in [-33,0,33]:
        show(p7=v)
        assert (at('Tag | sun')-(tag+Matrix.Rotation(math.radians(v+8),3,'Y')@(sun-tag))).length<.000003
    show();witness=at('LF-L | travel mark');core=at('LF | 04 axle');fork=at('LF | 03 swivel')
    log['wheel_tests']=[]
    for yaw in [-170,-15,0,45,170]:
        for roll in [-180,0,90,180]:
            show(p3=yaw,p4=roll)
            local=O['LF | 04 axle'].matrix_world.inverted()@at('LF-L | travel mark')
            assert (local-Vector((-.0225,0,.0108))).length<.000003
            expected=Matrix.Rotation(math.radians(yaw),3,'Z')@(core-fork)+fork
            assert (expected-at('LF | 04 axle')).length<.000005
            assert almost(O['LF | 04 axle'].rotation_euler.x,math.radians(roll))
            for name in wheels:
                bm=bm_of(O[name]);z=min(v.co.z for v in bm.verts);bm.free()
                assert abs(z)<.000005,(name,z)
            log['wheel_tests'].append([yaw,roll,len(wheels)])
    log['passed']=True
try:
    if '--wrong-lift' in sys.argv:
        O['02 | intermediate carriage'].animation_data.drivers.find('location',index=2).driver.expression='v * 0.001'
    run()
finally:
    for key,v in zip(props,old):ctrl[key]=v
    ctrl.update_tag();bpy.context.view_layer.update()
    print('LOOP_REPORT='+json.dumps(log,sort_keys=True),flush=True)

