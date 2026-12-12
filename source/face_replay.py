# SPDX-License-Identifier: GPL-3.0-or-later

"""Static Edit Poly replay on two indexable Max primitive conversions."""
import math
import struct
import bpy
from mathutils import Vector, Matrix
if __package__:
    from .connect_poly import op_records, parameters
else:
    from connect_poly import op_records, parameters


def box_input(reader, base):
    refs = reader.get_references(base)
    params = reader.recovery_old_paramblock(refs[0]) if refs else {}
    if any(params.get(i) != 1 for i in (3,4,5)):
        return
    length,width,height = [params.get(i) for i in range(3)]
    if not all(isinstance(x,float) and math.isfinite(x) and x>0 for x in (length,width,height)):
        return
    verts = [Vector((x*width/2,y*length/2,z*height)) for z in (0,1) for y in (-1,1) for x in (-1,1)]
    # Max 2014 BoxObject::BuildPolyBox emits bottom, top, front, right, back, left.
    return verts, [(0,2,3,1),(4,5,7,6),(0,1,5,4),(1,3,7,5),(3,2,6,7),(2,0,4,6)]


def lathe_input(reader, base, lathe, slot, count):
    refs = reader.get_references(lathe)
    if len(refs)!=2 or not all(refs):
        return
    params = reader.recovery_old_paramblock(refs[1])
    steps = params.get(1)
    if (params.get(0)!=360 or not isinstance(steps,int) or not 3<=steps<=512 or
            params.get(5)!=1 or params.get(6)!=1):
        return
    axis_tm=reader.create_matrix(refs[0])
    axis=axis_tm.to_3x3() @ Vector((0,0,1))
    if (axis-Vector((0,1,0))).length>1e-5 or axis_tm.translation.length>1e-5:
        return
    ctx=slot.get_first(0x2510)
    if not ctx or tuple(ctx.data[:9])!=(1,0,0,0,1,0,0,0,1):
        return
    origin=-Vector(ctx.data[9:12])
    curves=[]
    def visit(c):
        if getattr(c,'children',None):
            knots=c.get_first(0x290a)
            if knots:
                closed=c.get_first(0x290d)
                if not closed or not any(closed.data) or len(knots.data)%52:
                    curves.append([])
                else:
                    curves.append([Vector(record[3:6]) for record in struct.iter_unpack('<iif9fI',knots.data)])
            for child in c.children:
                visit(child)
    visit(base)
    if len(curves)!=1 or not 3<=len(curves[0])<=512:
        return
    profile=list(reversed(curves[0]))
    if any(abs(p.z-origin.z)>1e-4 or p.x<origin.x-1e-4 for p in profile):
        return
    verts=[];rings=[];poles={}
    for j in range(steps):
        turn=Matrix.Rotation(math.tau*j/steps,3,axis)
        ring=[]
        for i,p in enumerate(profile):
            pole=abs(p.x-origin.x)<1e-4
            if pole and i in poles:
                ring.append(poles[i])
            else:
                ring.append(len(verts))
                if pole:poles[i]=len(verts)
                verts.append(origin+turn @ (p-origin))
        rings.append(ring)
    faces=[]
    for j,row in enumerate(rings):
        following=rings[(j+1)%steps]
        for i in range(len(row)):
            k=(i+1)%len(row)
            loop=tuple(dict.fromkeys((row[i],following[i],following[k],row[k])))
            if len(loop)>=3:
                faces.append(loop)
    if len(faces)==count:
        return verts,faces


def selected(basic):
    sel=basic.get_first(0x400)
    bits=sel.get_first(0x2700) if sel else None
    if not bits or len(bits.data)<4:return
    size=struct.unpack_from('<I',bits.data)[0]
    if size>200000 or len(bits.data)!=4+(size+7)//8:return
    return size,[i for i in range(size) if bits.data[4+i//8]&(1<<(i%8))]


def normal(verts, face):
    a=verts[face[0]]
    return sum(((verts[face[k]]-a).cross(verts[face[k+1]]-a) for k in range(1,len(face)-1)),Vector((0,0,0))).normalized()


def raise_region(verts,faces,ids,inset,height):
    # Preserve the selected face IDs. New side faces and vertices append.
    directions={}
    walls={}
    for idx in ids:
        face=faces[idx]
        n=normal(verts,face)
        if n.length<.99:return False
        for u,v in zip(face,face[1:]+face[:1]):
            if (v,u) in walls:del walls[v,u]
            else:walls[u,v]=n
            directions[u]=directions.get(u,Vector((0,0,0)))+n
    sides={}
    for (u,v),n in walls.items():
        inward=n.cross(verts[v]-verts[u]).normalized()
        for k in (u,v):sides.setdefault(k,[]).append(inward)
    if not walls or any(len(pair)!=2 for pair in sides.values()):return False
    new={}
    for k in directions:
        if k not in sides:
            if height:verts[k]=verts[k]+directions[k].normalized()*height
            continue
        a,b=sides[k];denom=1+a.dot(b)
        if denom<1e-5:return False
        new[k]=len(verts)
        verts.append(verts[k]+(a+b)*(inset/denom)+directions[k].normalized()*height)
    for u,v in walls:
        faces.append((u,v,new[v],new[u]))
    for idx in ids:faces[idx]=tuple(new.get(k,k) for k in faces[idx])
    return True


def replay(reader,obj,base,mods,slots,index,with_uv):
    if obj.type!='MESH' or obj.data.users!=1 or obj.data.shape_keys:return False
    is_box=index==len(mods)-1 and reader.get_guid(base)==0x10 and not obj.modifiers
    is_lathe=(index==len(mods)-2 and reader.get_guid(mods[index+1])==0xb0 and
              len(obj.modifiers)==1 and obj.modifiers[0].type=='SCREW')
    if not (is_box or is_lathe):return False
    local=slots[index].get_first(0x2512)
    if not local:return False
    ops=op_records(local)
    if not ops or ops[0][0]!=38 or len(ops)>128:return False
    b,_=parameters(ops[0])
    first=selected(b) if b else None
    if not first:return False
    data=box_input(reader,base) if is_box else lathe_input(reader,base,mods[index+1],slots[index+1],first[0])
    if not data:return False
    verts,faces=data
    bounds=slots[index].get_first(0x2511);ctx=slots[index].get_first(0x2510)
    if not bounds or not ctx or tuple(ctx.data[:9])!=(1,0,0,0,1,0,0,0,1):return False
    measured=[fn(p[i] for p in verts)+ctx.data[9+i] for fn in (min,max) for i in range(3)]
    if max(abs(x-y) for x,y in zip(measured,bounds.data))>.01:return False
    base_count=len(faces)
    if any(op[0]==53 for op in ops):
        # The bottom quad of a one-segment Box has a documented corner order.
        # Only its first inset has verified indices for subsequent vertex moves.
        if not is_box or first!=(6,[0]) or any(op[0]!=53 for op in ops[1:max(
                i for i, op in enumerate(ops) if op[0]==53)+1]):
            return False
    for op in ops:
        kind=op[0]; basic,params=parameters(op)
        if not basic:return False
        if kind==53:
            if not is_box or len(op)!=3 or params!={14:0,71:0}:return False
            count=op[2].get_first(0x12c3);raw=op[2].get_first(0x12c4)
            if not count or count.data!=struct.pack('<I',len(verts)) or not raw or len(raw.data)!=12*len(verts):return False
            for i,xyz in enumerate(struct.iter_unpack('<3f',raw.data)):verts[i]+=Vector(xyz)
            continue
        sel=selected(basic)
        if not sel or sel[0]!=len(faces) or not sel[1] or max(sel[1])>=base_count:return False
        if len(op)!=2:return False
        def value(k):return struct.unpack('<f',struct.pack('<i',params[k]))[0]
        if kind==38 and set(params)=={41,42} and params[41] in (0,1):
            individual=params[41]==1; inset=value(42); height=0
        elif kind==32 and set(params)=={38,39,40} and params[38]==2:
            individual=True;inset=-value(40);height=value(39)
        elif kind==41 and set(params)=={36,37} and params[36] in (0,1,2):
            individual=params[36]==2;inset=0;height=value(37)
            if params[36]==0 and len(sel[1])!=1:return False
        else:return False
        if not math.isfinite(inset+height):return False
        for region in ([[i] for i in sel[1]] if individual else [sel[1]]):
            if not raise_region(verts,faces,region,inset,height):return False
    counts=[]
    for tag in (0x200,0x210,0x220):
        sel=local.get_first(tag);bits=sel.get_first(0x2700) if sel else None
        if not bits or len(bits.data)<4:return False
        counts.append(struct.unpack_from('<I',bits.data)[0])
    if len(verts)!=counts[0] or len(faces)!=counts[2] or any(not math.isfinite(x) for v in verts for x in v):return False
    mesh=bpy.data.meshes.new(obj.name+' Edit Poly')
    try:
        mesh.from_pydata(verts,[],faces);mesh.update()
        if len(mesh.edges)!=counts[1] or mesh.validate() or any(p.area<1e-8 for p in mesh.polygons):return False
        for mat in obj.data.materials:mesh.materials.append(mat)
        if with_uv:
            # Planar UV fallback for generated faces; original Max mapping is unverified.
            uv=mesh.uv_layers.new()
            lo=[min(v[i] for v in verts) for i in range(3)]
            span=[max(v[i] for v in verts)-lo[i] for i in range(3)]
            for p in mesh.polygons:
                axis=max(range(3),key=lambda i:abs(p.normal[i]))
                axes=[i for i in range(3) if i!=axis]
                for loop in p.loop_indices:
                    co=verts[mesh.loops[loop].vertex_index]
                    uv.data[loop].uv=tuple((co[i]-lo[i])/max(span[i],1e-9) for i in axes)
        if is_lathe:
            mesh.set_sharp_from_angle(angle=math.radians(30))
            for polygon in mesh.polygons:
                polygon.use_smooth=True
            obj.modifiers.remove(obj.modifiers[0])
        old=obj.data;obj.data=mesh
        if not old.users:bpy.data.meshes.remove(old)
        obj['max_recovery']='Edit Poly face history on reconstructed primitive; UVs approximate'
        obj['max_edit_poly_face_operations']=len(ops)
        return True
    finally:
        if not mesh.users:bpy.data.meshes.remove(mesh)
