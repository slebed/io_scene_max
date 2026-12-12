# SPDX-License-Identifier: GPL-3.0-or-later

"""Partial Edit Poly replay for disjoint Connect strips on a cached triangle mesh."""
import math
import struct
from collections import defaultdict
import bmesh
import bpy
from mathutils import Vector


def edge_groups(records):
    adjacent = defaultdict(list)
    parents = list(range(len(records)))

    def root(i):
        while parents[i] != i:
            parents[i] = parents[parents[i]]
            i = parents[i]
        return i

    for i, (a,b,c,_,flags,_) in enumerate(records):
        for j,(u,v) in enumerate(((a,b),(b,c),(c,a))):
            adjacent[tuple(sorted((u,v)))].append((i,u,v,bool(flags & (1<<j))))
    edges = []
    for edge, pair in adjacent.items():
        if len(pair)!=2:
            return None
        (i,u,v,vis),(j,w,x,other) = pair
        if u!=x or v!=w or vis!=other:
            return None
        a,b=root(i),root(j)
        # Native MakePolyMesh processes edges in registration order. A hidden
        # seam whose two sides are already one face survives as a bridge.
        if not vis and a!=b:
            parents[b]=a
        else:
            edges.append(edge)
    groups=defaultdict(list)
    for i in range(len(records)):
        groups[root(i)].append(i)
    return edges,adjacent,[root(i) for i in range(len(records))],groups


def op_records(local):
    ops=[]
    for c in local.children:
        if c.types==0x230:
            if len(c.data)!=4:
                return []
            ops.append([struct.unpack('<i',c.data)[0]])
        elif ops:
            ops[-1].append(c)
    return ops


def parameters(op):
    basic=op[1].get_first(0x600) if len(op)>1 and op[1].types==0x234 else None
    if not basic:
        return None,None
    params={}
    for c in basic.children:
        if c.types==0x410:
            if len(c.data)!=8:
                return None,None
            key,value=struct.unpack('<ii',c.data)
            params[key]=value
    return basic,params


def connect_prefix(obj, slot, base):
    if obj.type!='MESH' or not obj.get('max_recovery','').startswith('ProBoolean stored mesh cache'):
        return 0,0
    mesh=obj.data
    cache=base.get_first(0x150)
    local=slot.get_first(0x2512)
    if not cache or not local or mesh.users!=1 or mesh.shape_keys or obj.modifiers:
        return 0,0
    ops=op_records(local)
    if not ops or ops[0][0]!=43:
        return 0,len(ops)
    faces=cache.get_first(0x912)
    points=cache.get_first(0x914)
    if not faces or not points or len(faces.data)!=4+20*len(mesh.polygons) or len(points.data)!=4+12*len(mesh.vertices):
        return 0,len(ops)
    if len(mesh.polygons)>200000 or len(mesh.vertices)>200000:
        return 0,len(ops)
    records=list(struct.iter_unpack('<IIIIHH',faces.data[4:]))
    if any(tuple(p.vertices)!=r[:3] for p,r in zip(mesh.polygons,records)):
        return 0,len(ops)
    coords=struct.iter_unpack('<fff',points.data[4:])
    if any((v.co-Vector(co)).length>1e-5 for v,co in zip(mesh.vertices,coords)):
        return 0,len(ops)
    data=edge_groups(records)
    if not data:
        return 0,len(ops)
    edges,adjacent,roots,groups=data
    count=len(edges)
    seen=set()
    used_faces=set()
    batches=[]
    for op in ops:
        if op[0]!=43:
            break
        basic,params=parameters(op)
        if len(op)!=2 or params!={31:2,91:0,92:0}:
            return 0,len(ops)
        sel=basic.get_first(0x400)
        bits=sel.get_first(0x2700) if sel else None
        if not bits or len(bits.data)!=4+(count+7)//8 or struct.unpack_from('<I',bits.data)[0]!=count:
            return 0,len(ops)
        ids=[i for i in range(count) if bits.data[4+i//8] & (1<<(i%8))]
        if not ids or max(ids)>=len(edges):
            return 0,len(ops)
        selected=[edges[i] for i in ids]
        if seen.intersection(selected):
            return 0,len(ops)
        seen.update(selected)
        touches=defaultdict(list)
        for edge in selected:
            for i,*_ in adjacent[edge]:
                touches[roots[i]].append(edge)
        quads=[]
        for g,pair in touches.items():
            if len(pair)==1:
                continue
            if len(pair)!=2 or len(groups[g])!=2 or len(set(pair[0]+pair[1]))!=4 or g in used_faces:
                return 0,len(ops)
            tri_ids=groups[g]
            if set(records[tri_ids[0]][:3]) | set(records[tri_ids[1]][:3]) != set(pair[0]+pair[1]):
                return 0,len(ops)
            quads.append((tri_ids,pair))
            used_faces.add(g)
        if len(quads)!=len(selected)-1:
            return 0,len(ops)
        count+=2*(len(selected)+len(quads))
        batches.append((selected,quads))
    done=len(batches)
    original=len(mesh.vertices)
    n=original+sum(2*len(es) for es,_ in batches)
    offsets=[Vector((0,0,0)) for _ in range(n)]
    # Vertex order within each new strip is not yet proven. Only accept moves
    # uniform across its newly inserted vertices, to float32 rounding tolerance.
    for op in ops[done:]:
        basic,params=parameters(op)
        if op[0]!=53 or params!={14:0,71:0} or len(op)!=3 or op[2].types!=0x238:
            break
        raw=op[2].get_first(0x12c4)
        num=op[2].get_first(0x12c3)
        if not raw or not num or num.data!=struct.pack('<I',n) or len(raw.data)!=12*n:
            break
        values=list(struct.iter_unpack('<3f',raw.data))
        if not all(math.isfinite(c) for v in values for c in v):
            break
        pos=original
        for selected,_ in batches:
            block=values[pos:pos+2*len(selected)]
            if any(max(col)-min(col)>0.0005 for col in zip(*block)):
                break
            pos+=len(block)
        if pos!=n:
            break
        for i,p in enumerate(values):
            offsets[i]+=Vector(p)
        done+=1
    if done==len(batches):
        return 0,len(ops)
    bm=bmesh.new()
    result=None
    try:
        bm.from_mesh(mesh)
        bm.verts.ensure_lookup_table()
        bm.faces.ensure_lookup_table()
        vertices=list(bm.verts)
        triangles=list(bm.faces)
        for selected,quads in batches:
            joined=[]
            for tri_ids,pair in quads:
                a,b=(triangles[i] for i in tri_ids)
                if a.material_index!=b.material_index:
                    return 0,len(ops)
                shared=set(a.edges).intersection(b.edges)
                if len(shared)!=1:
                    return 0,len(ops)
                seam=next(iter(shared))
                for uv in bm.loops.layers.uv.values():
                    for v in seam.verts:
                        uv_a=next(l[uv].uv for l in a.loops if l.vert==v)
                        uv_b=next(l[uv].uv for l in b.loops if l.vert==v)
                        if (uv_a-uv_b).length>1e-5:
                            return 0,len(ops)
                winding=[(l.vert.index,l.link_loop_next.vert.index) for face in (a,b) for l in face.loops]
                oriented=[k if k in winding else k[::-1] for k in pair]
                joined.append((bmesh.utils.face_join([a,b],True),oriented))
            splits={}
            for a,b in selected:
                va,vb=vertices[a],vertices[b]
                edge=bm.edges.get((va,vb))
                if edge is None:
                    return 0,len(ops)
                _,one=bmesh.utils.edge_split(edge,va,1/3)
                _,two=bmesh.utils.edge_split(bm.edges.get((one,vb)),one,.5)
                splits[a,b]=(one,two)
                splits[b,a]=(two,one)
                vertices.extend((one,two))
            for face,(left,right) in joined:
                if face is None:
                    return 0,len(ops)
                va,vb=splits[left]
                vd,vc=splits[right]
                other,_=bmesh.utils.face_split(face,va,vc)
                target=next((f for f in (face,other) if vb in f.verts and vd in f.verts),None)
                if target is None:
                    return 0,len(ops)
                bmesh.utils.face_split(target,vb,vd)
        for v,offset in zip(vertices,offsets):
            v.co+=offset
        bm.normal_update()
        if len(bm.verts)!=n or any(not e.is_manifold or not e.is_contiguous for e in bm.edges) or any(f.calc_area()<1e-9 for f in bm.faces):
            return 0,len(ops)
        result=mesh.copy()
        bm.to_mesh(result)
        result.update()
        if result.validate():
            return 0,len(ops)
        obj.data=result
        obj['max_edit_poly_connect_count']=len(batches)
        obj['max_edit_poly_transform_count']=done-len(batches)
        obj['max_recovery']='ProBoolean cache with approximate Edit Poly Connect and Transform prefix'
    finally:
        bm.free()
        if result is not None and not result.users:
            bpy.data.meshes.remove(result)
    if not mesh.users:
        bpy.data.meshes.remove(mesh)
    return done,len(ops)

