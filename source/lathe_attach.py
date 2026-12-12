# SPDX-License-Identifier: GPL-3.0-or-later

"""Replay first Attach operations on an index-validated axial spline lathe."""
import math
import struct
import bpy
from mathutils import Vector, Matrix, geometry
from .connect_poly import op_records,parameters
from .face_replay import selected


def read_operands(reader, op):
    if len(op)!=3 or op[2].types!=0x238:
        return
    local=op[2]
    count=local.get_first(0xe04); limits=local.get_first(0xe0c)
    if not count or len(count.data)!=4 or not limits:return
    n=struct.unpack('<I',count.data)[0]
    if not 1<=n<=64 or len(limits.data)!=n*4:return
    chunks=local.children
    if len(chunks)!=2*n+2:return
    meshes=[]
    for i in range(n):
        index,operand=chunks[1+2*i:3+2*i]
        if index.types!=0xe08 or index.data!=struct.pack('<I',i) or operand.types!=0xe00:
            return
        v=operand.get_first(0x100);f=operand.get_first(0x11a)
        if not v or not f or len(v.data)<4 or len(f.data)<4:return
        nv=struct.unpack_from('<I',v.data)[0]
        nf=struct.unpack_from('<I',f.data)[0]
        if not (3<=nv<=100000 and 1<=nf<=100000 and len(v.data)==4+16*nv):return
        verts=[Vector(x[1:]) for x in struct.iter_unpack('<I3f',v.data[4:])]
        faces=[tuple(x.points) for x in reader.calc_point_3d(f)]
        if len(faces)!=nf or not all(math.isfinite(x) for p in verts for x in p) or any(
                len(p)<3 or len(p)!=len(set(p)) or min(p)<0 or max(p)>=nv for p in faces):
            return
        meshes.append((verts,faces))
    return meshes


def build_lathe(reader,base,modifier,slot,count):
    refs=reader.get_references(modifier)
    if len(refs)!=2 or not all(refs):return
    p=reader.recovery_old_paramblock(refs[1]);steps=p.get(1)
    if p.get(0)!=360 or not isinstance(steps,int) or not 3<=steps<=512 or p.get(5)!=1 or p.get(6)!=1:
        return
    axis=reader.create_matrix(refs[0])
    axis_dir=axis.to_3x3()@Vector((0,0,1))
    if (axis_dir-Vector((0,1,0))).length>1e-5 or axis.translation.length>1e-5:return
    ctx=slot.get_first(0x2510)
    if not ctx or tuple(ctx.data[:9])!=(1,0,0,0,1,0,0,0,1):return
    origin=-Vector(ctx.data[9:12])
    # Look for the actual stored closed/open BezierShape, ignoring render mesh settings.
    records=[]
    def visit(c):
        if not getattr(c,'children',None):return
        knot=c.get_first(0x290a)
        if knot:
            closed=c.get_first(0x290d)
            if not closed or closed.data!=bytes(4) or len(knot.data)%52:return
            records.append(list(struct.iter_unpack('<iif9fI',knot.data)))
        for child in c.children:visit(child)
    visit(base)
    if len(records)!=1 or not 2<=len(records[0])<=512:return
    knots=records[0]
    # The input is an open profile terminating on the revolution axis. A single
    # welded pole is allocated in the first segment. Derive the interpolation
    # sample count independently from the saved vertex selection size.
    if (count-1)%steps:return
    expected=(count-1)//steps
    vectors=[tuple(Vector(r[i:i+3]) for i in (3,6,9)) for r in knots]
    if abs(vectors[-1][0].x-origin.x)>1e-4 or any(abs(v[0].z-origin.z)>1e-4 for v in vectors):return
    if any(v[0].x>=origin.x-1e-4 for v in vectors[:-1]):return
    curved=[]
    for (a,_,aout),(b,bin_,_) in zip(vectors,vectors[1:]):
        d=b-a
        if d.length<1e-5:return
        curved.append(max(d.cross(aout-a).length,d.cross(bin_-a).length)/d.length>1e-4)
    ncurved=sum(curved)
    extras=expected+1-len(vectors)
    if not ncurved or extras<0 or extras%ncurved:return
    subdivisions=extras//ncurved+1
    if not 2<=subdivisions<=64:return
    profile=[]
    for i,((a,_,aout),(b,bin_,_)) in enumerate(zip(vectors,vectors[1:])):
        if curved[i]:
            profile.extend(geometry.interpolate_bezier(a,aout,bin_,b,subdivisions+1)[:-1])
        else:profile.append(a)
    profile.append(vectors[-1][0])
    if len(profile)!=expected+1:return
    verts=[]
    rings=[]
    for i in range(steps):
        rot=Matrix.Rotation(2*math.pi*i/steps,3,'Y')
        row=[]
        for q in profile[:-1]:
            row.append(len(verts));verts.append(origin+rot@(q-origin))
        if i==0:
            pole=len(verts);verts.append(profile[-1])
        row.append(pole)
        rings.append(row)
    faces=[]
    for i,a in enumerate(rings):
        b=rings[(i+1)%steps]
        for j in range(len(a)-1):
            f=tuple(dict.fromkeys((a[j],b[j],b[j+1],a[j+1])))
            faces.append(f)
    if len(verts)!=count:return
    return verts,faces,rings,pole


def finish_radial_history(verts,faces,rings,original_faces,original_pole,ops,done,local):
    """Replay two complete radial dissolves, an inset cap, edge extrusion and chamfer."""
    sides=len(rings)
    if [op[0] for op in ops[done:]]!=[50,50,38,40,34]:
        return None
    # Max records the polygon sides beginning at the third corner of the
    # lathe's four-corner grid face. This preserves its edge registration
    # order through the pole collapse; all selected edges must form a strip.
    edges={}
    for f in original_faces:
        offset=2 % len(f)
        f=f[offset:]+f[:offset]
        for a,b in zip(f,f[1:]+f[:1]):
            edges.setdefault(tuple(sorted((a,b))),None)
    keys=[tuple(v-(v>original_pole) for v in edge) for edge in edges if original_pole not in edge]
    logical_edges=len({tuple(sorted((a,b))) for f in faces for a,b in zip(f,f[1:]+f[:1])})
    logical_faces=len(faces)
    width=len(rings[0])-1
    for op in ops[done:done+2]:
        basic,params=parameters(op);sel=selected(basic) if basic else None
        if params!={} or not sel or sel[0]!=logical_edges or len(sel[1])!=sides or max(sel[1])>=len(keys):
            return None
        picked=[keys[i] for i in sel[1]]
        # Only dissolve coplanar rings. Blender keeps the quads as a
        # tessellation of the annulus because n-gons cannot store holes.
        bands={(a%width,b%width) for a,b in picked}
        if len(bands)!=1:return None
        a,b=next(iter(bands))
        if b!=a+1 or any(u//width!=v//width for u,v in picked):
            return None
        if len({u//width for u,v in picked})!=sides:
            return None
        if max(abs(verts[u].y-verts[v].y) for u,v in picked)>1e-4:
            return None
        discarded=set(sel[1][:-1])
        keys=[edge for i,edge in enumerate(keys) if i not in discarded]
        logical_edges-=sides-1
        logical_faces-=sides-1
    def decode(op,expected):
        basic,params=parameters(op)
        sel=selected(basic) if basic else None
        if params is None or set(params)!=expected or not sel:return None
        return params,sel
    inset=decode(ops[done+2],{41,42})
    if not inset:return None
    p,sel=inset
    cap_index=width-1
    if p[41]!=0 or sel!=(logical_faces,[cap_index]):
        return None
    cap=faces[cap_index]
    if len(cap)!=sides:return None
    def floating(p,key):return struct.unpack('<f',struct.pack('<i',p[key]))[0]
    inset=floating(p,42)
    edge_first=logical_edges
    logical_edges+=2*sides
    logical_faces+=sides
    extrusion=decode(ops[done+3],{33,34})
    if not extrusion:return None
    p,sel=extrusion
    expected=list(range(edge_first,edge_first+sides))
    if sel!=(logical_edges,expected):return None
    height,base_width=floating(p,33),floating(p,34)
    logical_edges+=4*sides
    logical_faces+=2*sides
    chamfer=decode(ops[done+4],{35,86,101})
    if not chamfer:return None
    p,sel=chamfer
    if p[86]!=1 or p[101]!=0 or sel!=(logical_edges,expected):return None
    amount=floating(p,35)
    if not all(math.isfinite(v) for v in (inset,height,base_width,amount)) or min(inset,base_width,amount)<=0 or height>=0:return None
    coords=[verts[i] for i in cap]
    center=sum(coords,Vector((0,0,0)))/sides
    radii=[(v-center).length for v in coords]
    radius=sum(radii)/sides
    if max(abs(v.y-center.y) for v in coords)>1e-4 or max(abs(r-radius) for r in radii)>1e-3:return None
    # Radius changes are perpendicular to a polygon edge, so convert them
    # to the matching vertex miter. Edge extrusion creates a two-sided
    # ridge; the chamfer cuts the ridge at the specified slope distance.
    miter=1/math.cos(math.pi/sides)
    middle=radius-inset*miter
    outer=middle+base_width*miter
    inner=middle-base_width*miter
    slope=math.hypot(base_width,height)
    bevel=amount*base_width/slope*miter
    raised=center.y+height-amount*height/slope
    if not 0<inner<middle-bevel<middle+bevel<outer<radius or amount>=slope:return None
    # Check saved final selection array sizes against the modeled topology,
    # including the two logical annulus faces.
    counts=[]
    for tag in (0x200,0x210,0x220):
        c=local.get_first(tag);bits=c.get_first(0x2700) if c else None
        if not bits or len(bits.data)<4:return None
        counts.append(struct.unpack_from('<I',bits.data)[0])
    if counts != [len(verts)+4*sides,logical_edges+2*sides,logical_faces+sides]:
        return None
    result_verts=list(verts)
    result_faces=list(faces)
    previous=list(cap)
    for r,y in ((outer,center.y),(middle+bevel,raised),(middle-bevel,raised),(inner,center.y)):
        row=[]
        for p in coords:
            q=center+(p-center)*(r/radius);q.y=y
            row.append(len(result_verts));result_verts.append(q)
        for j,u in enumerate(previous):
            k=(j+1)%sides
            result_faces.append((u,previous[k],row[k],row[j]))
        previous=row
    result_faces[cap_index]=tuple(previous)
    return result_verts,result_faces,counts


def replay(reader,obj,base,mods,slots,index,with_uv):
    if obj.type!='MESH' or index!=len(mods)-2 or reader.get_guid(base)!=0x1040 or reader.get_guid(mods[index+1])!=0xb0:
        return 0,0
    if len(obj.modifiers)!=1 or obj.modifiers[0].type!='SCREW':return 0,0
    local=slots[index].get_first(0x2512)
    if not local:return 0,0
    ops=op_records(local)
    if not ops or ops[0][0]!=58:return 0,len(ops)
    attached=[]
    done=0
    for op in ops:
        if op[0]!=58:break
        basic,params=parameters(op)
        if not basic or params != {}:return 0,len(ops)
        operand=read_operands(reader,op)
        if not operand:return 0,len(ops)
        attached.extend(operand);done+=1
    if done>=len(ops) or ops[done][0]!=49:return 0,len(ops)
    sel=selected(parameters(ops[done])[0])
    if not sel or len(sel[1])!=1:return 0,len(ops)
    n=sel[0]-sum(len(v) for v,f in attached)
    data=build_lathe(reader,base,mods[index+1],slots[index+1],n)
    if not data:return 0,len(ops)
    verts,faces,rings,pole=data
    if sel[1]!=[pole]:return 0,len(ops)
    bounds=slots[index].get_first(0x2511)
    ctx=slots[index].get_first(0x2510)
    if not bounds or not ctx or tuple(ctx.data[:9])!=(1,0,0,0,1,0,0,0,1):return 0,len(ops)
    measured=[fn(v[j] for v in verts)+ctx.data[9+j] for fn in (min,max) for j in range(3)]
    if max(abs(x-y) for x,y in zip(measured,bounds.data))>.01:return 0,len(ops)
    # Remove the single selected pole and merge its triangle fan into one cap.
    # The index remains consistent with all later attached vertices.
    original_faces=list(faces)
    at_pole=[i for i,f in enumerate(faces) if pole in f]
    if len(at_pole)!=len(rings) or len(faces[at_pole[0]])!=3:return 0,len(ops)
    cap=tuple(r[-2] for r in rings)
    faces[at_pole[0]]=cap
    dead=set(at_pole[1:])
    faces=[tuple(v-(v>pole) for v in f) for i,f in enumerate(faces) if i not in dead]
    del verts[pole]
    # Attach caches are in destination-local coordinates per LocalAttachData::AppendNode.
    for points,polys in attached:
        offset=len(verts);verts.extend(points)
        faces.extend(tuple(i+offset for i in f) for f in polys)
    done+=1
    completed=finish_radial_history(verts,faces,rings,original_faces,pole,ops,done,local)
    if completed:
        verts,faces,counts=completed
        done=len(ops)
    mesh=bpy.data.meshes.new(obj.name+' Lathe Attach')
    mesh.from_pydata(verts,[],faces);mesh.update()
    if mesh.validate() or any(f.area<1e-10 for f in mesh.polygons):
        bpy.data.meshes.remove(mesh);return 0,len(ops)
    old=obj.data
    for material in old.materials:mesh.materials.append(material)
    mesh.set_sharp_from_angle(angle=math.radians(30))
    for p in mesh.polygons:p.use_smooth=True
    obj.modifiers.remove(obj.modifiers[0]);obj.data=mesh
    if not old.users:bpy.data.meshes.remove(old)
    obj['max_recovery']='Lathe from saved spline; attached operand meshes decoded; radial edge operations approximate' if completed else 'Lathe reconstructed from saved spline; attached operand meshes decoded; pole fan collapsed'
    obj['max_edit_poly_attach_count']=len(attached)
    return done,len(ops)

