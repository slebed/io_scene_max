# SPDX-License-Identifier: GPL-3.0-or-later

"""Recover circle surface edits when a final Attach contains a matching rigid duplicate."""
import math
import struct
import bpy
from mathutils import Vector, Matrix
from .face_replay import selected, raise_region
from .connect_poly import op_records, parameters


def circle_points(radius, steps):
    # Max SDK circle.cpp: CIRCLE_VECTOR_LENGTH and standard cubic interpolation.
    points = []
    handle = 0.5517861843
    for quadrant in range(4):
        rotation = Matrix.Rotation(quadrant * math.pi / 2, 3, 'Z')
        for i in range(steps + 1):
            t = i / (steps + 1)
            u = 1 - t
            x = radius * (u**3 + 3*u*u*t + 3*u*t*t*handle)
            y = radius * (3*u*u*t*handle + 3*u*t*t + t**3)
            points.append(rotation @ Vector((x,y,0)))
    return points


def face_records(reader, operand):
    vertex_chunk = operand.get_first(0x100)
    polygon_chunk = operand.get_first(0x11a)
    if not vertex_chunk or not polygon_chunk or len(vertex_chunk.data)<4:
        return
    count=struct.unpack_from('<I',vertex_chunk.data)[0]
    if not 3<=count<=20000 or len(vertex_chunk.data)!=4+16*count:
        return
    verts=[Vector(x[1:]) for x in struct.iter_unpack('<I3f',vertex_chunk.data[4:])]
    try:
        records=reader.calc_point_3d(polygon_chunk)
    except (ValueError,struct.error,IndexError):
        return
    if not all(math.isfinite(c) for v in verts for c in v) or any(
            len(r.points)<3 or min(r.points)<0 or max(r.points)>=count or len(set(r.points))!=len(r.points)
            for r in records):
        return
    if len(polygon_chunk.data)<4 or len(records)!=struct.unpack_from('<I',polygon_chunk.data)[0]:
        return
    return verts,[tuple(r.points) for r in records]


def find_duplicate(reader, base, local):
    refs=reader.get_references(base)
    if len(refs)!=3 or not all(refs):
        return
    radius=reader.recovery_old_paramblock(refs[1]).get(0)
    steps=reader.recovery_old_paramblock(refs[2])
    if not radius or not isinstance(radius,float) or not math.isfinite(radius) or radius<=0:
        return
    if steps.get(1)!=1 or steps.get(2)!=0 or not isinstance(steps.get(0),int) or not 0<=steps[0]<=64:
        return
    ring=circle_points(radius,steps[0])
    ops=op_records(local)
    if not 2<=len(ops)<=64 or ops[-1][0]!=58 or any(op[0] not in (32,38,68) for op in ops[:-1]):
        return
    attach=ops[-1]
    if len(attach)!=3 or attach[-1].types!=0x238:
        return
    saved=attach[-1]
    if [c.types for c in saved.children]!=[0xe04,0xe08,0xe00,0xe0c]:
        return
    if any(saved.get_first(tag).data!=struct.pack('<I',n) for tag,n in ((0xe04,1),(0xe08,0),(0xe0c,0))):
        return
    data=face_records(reader,saved.get_first(0xe00))
    if not data:
        return
    attached,faces=data
    n=len(ring)
    if len(attached)<n:
        return
    # Establish a proper rotation from the known first ring, avoiding a
    # reflection across the original flat circle. The remainder of the
    # operand must independently match the saved modeling operations.
    quarter=n//4
    origin=(attached[0]+attached[quarter]+attached[2*quarter]+attached[3*quarter])/4
    x=(attached[0]-attached[2*quarter]).normalized()
    y0=(attached[quarter]-attached[3*quarter]).normalized()
    z=x.cross(y0).normalized()
    y=z.cross(x)
    if min(x.length,y.length,z.length)<.999 or abs(x.dot(y0))>1e-4:
        return
    inverse=Matrix((x,y,z))
    template=[inverse@(p-origin) for p in attached]
    if max((p-q).length for p,q in zip(template[:n],ring))>radius*1e-4:
        return
    stages=[]
    count=1
    smooth_angle=None
    for op_index,op in enumerate(ops[:-1]):
        basic,params=parameters(op)
        if len(op)!=2 or not basic or params is None:
            return
        sel=selected(basic)
        if not sel or sel[0]!=count or not sel[1]:
            return
        def value(key):
            return struct.unpack('<f',struct.pack('<i',params[key]))[0]
        if op[0]==68:
            if set(params)!={55} or len(sel[1])!=count:
                return
            smooth_angle=value(55)
            if not 0<=smooth_angle<=math.pi:
                return
            continue
        if op[0]==32 and set(params)=={38,39,40} and params[38]==0:
            inset,height=-value(40),value(39)
        elif op[0]==38 and set(params)=={41,42} and params[41]==0:
            inset,height=value(42),0
        else:
            return
        if not math.isfinite(inset+height):
            return
        stages.append(dict(start=count,ids=sel[1],inset=inset,height=height))
        # The next operation records the post-edit face count.
        next_op=ops[op_index+1]
        if next_op[0]==58:
            count=len(faces)
        else:
            next_sel=selected(parameters(next_op)[0])
            if not next_sel:
                return
            count=next_sel[0]
        stages[-1]['end']=count
    if not stages or count!=len(faces) or smooth_angle is None:
        return
    # Reverse topological extrusion: each appended quad records the two
    # original boundary vertices and their two new counterparts. Verify that
    # only the faces selected by the saved operation contain those new IDs.
    current=faces
    vert_count=len(template)
    for stage in reversed(stages):
        start,end=stage['start'],stage['end']
        before=vert_count-(end-start)
        if before<n or not start<end<=len(current):
            return
        mapping={}
        for wall in current[start:end]:
            if len(wall)!=4 or max(wall[:2])>=before or min(wall[2:])<before:
                return
            for new,old in ((wall[2],wall[1]),(wall[3],wall[0])):
                if new in mapping and mapping[new]!=old:
                    return
                mapping[new]=old
        if set(mapping)!=set(range(before,vert_count)) or len(set(mapping.values()))!=len(mapping):
            return
        ids=set(stage['ids'])
        if any(i not in ids and max(f)>=before for i,f in enumerate(current[:start])):
            return
        previous=[tuple(mapping.get(v,v) for v in face) for face in current[:start]]
        stage.update(previous=previous,after=current,vertex_map=mapping,before=before)
        current=previous
        vert_count=before
    if vert_count!=n or len(current)!=1 or any((v+1)%n!=current[0][(i+1)%n] for i,v in enumerate(current[0])):
        return
    # Independently replay the group bevels/insets using the decoded face
    # topology. Max's corner miter and local normal math can differ by small
    # amounts; require close agreement with the attached mesh.
    verts=list(ring)
    for stage in stages:
        old_faces=list(stage['previous'])
        ids=stage['ids']
        if not raise_region(verts,old_faces,ids,stage['inset'],stage['height']):
            return
        mapping=stage['vertex_map']
        before=stage['before']
        if len(verts)!=before+len(mapping):
            return
        # raise_region appends in face-corner order. Recover its old-to-new
        # pairs from the newly constructed side faces.
        generated={}
        for wall in old_faces[stage['start']:]:
            generated[wall[0]]=wall[3]
            generated[wall[1]]=wall[2]
        if set(generated)!=set(mapping.values()):
            return
        new_verts=list(verts[:before])+[None]*len(mapping)
        for new,old in mapping.items():
            new_verts[new]=verts[generated[old]]
        # Reindex the independently replayed faces and check winding and
        # connectivity against every stored polygon in this stage.
        remap={generated[old]:new for new,old in mapping.items()}
        def canonical(face):
            i=face.index(min(face))
            return face[i:]+face[:i]
        replayed=[tuple(remap.get(v,v) for v in f) for f in old_faces]
        if any(canonical(a)!=canonical(b) for a,b in zip(replayed[:stage['start']],stage['after'][:stage['start']])):
            return
        if sorted(canonical(f) for f in replayed[stage['start']:])!=sorted(canonical(f) for f in stage['after'][stage['start']:]):
            return
        verts=new_verts
    error=max((a-b).length for a,b in zip(verts,template))
    # Local corner offsets differ slightly from Max's undocumented
    # OutlineDir implementation. Require the entire mesh to match the replay
    # within 4% of the radius and at least 80% of vertices within 0.1%.
    close=sum((a-b).length<=radius*.001 for a,b in zip(verts,template))
    if error>radius*.04 or close < len(template)*.8:
        return
    # The final selections encode mesh sizes, including the duplicate.
    counts=[]
    for tag in (0x200,0x210,0x220):
        c=local.get_first(tag);bits=c.get_first(0x2700) if c else None
        if not bits or len(bits.data)<4:
            return
        counts.append(struct.unpack_from('<I',bits.data)[0])
    if counts[0]!=2*len(template) or counts[2]!=2*len(faces):
        return
    return template+attached,faces+[tuple(v+len(template) for v in f) for f in faces],counts,smooth_angle,error


def replay(reader,obj,base,slot,context,settings,node,material):
    if obj.type!='CURVE' or reader.get_guid(base)!=0x1999 or len(obj.data.splines)!=1 or not obj.data.splines[0].use_cyclic_u:
        return None
    local=slot.get_first(0x2512);bounds=slot.get_first(0x2511);tm=slot.get_first(0x2510)
    if not local or not bounds or not tm or tuple(tm.data[:9])!=(1,0,0,0,1,0,0,0,1):
        return None
    refs=reader.get_references(base)
    if len(refs)!=3:
        return None
    radius=reader.recovery_old_paramblock(refs[1]).get(0)
    if not isinstance(radius,float) or not math.isfinite(radius) or radius<=0:
        return None
    expected=(-radius,-radius,0,radius,radius,0)
    if len(bounds.data)!=6 or max(abs(a-b) for a,b in zip(bounds.data,expected)) > radius*1e-4:
        return None
    data=find_duplicate(reader,base,local)
    if not data:
        return None
    verts,faces,counts,angle,error=data
    mesh=bpy.data.meshes.new(obj.name+' Edit Poly')
    mesh.from_pydata(verts,[],faces);mesh.update()
    if len(mesh.edges)!=counts[1] or mesh.validate() or any(p.area<1e-9 for p in mesh.polygons):
        bpy.data.meshes.remove(mesh)
        return None
    mesh.set_sharp_from_angle(angle=angle)
    for face in mesh.polygons:face.use_smooth=True
    name=obj.name
    new=bpy.data.objects.new(name+'_edited',mesh)
    context.view_layer.active_layer_collection.collection.objects.link(new)
    for key in obj.keys():new[key]=obj[key]
    if 'MATERIAL' in settings[1] and material:
        reader.adjust_material(settings[0],settings[2],new,material)
    bpy.data.objects.remove(obj,do_unlink=True)
    new.name=name
    new['max_recovery']='Edit Poly circle face operations and rigid duplicate Attach; topology checked, auto smooth approximate, UVs unrecovered'
    new['max_edit_poly_attach_validation_error']=error
    return new
