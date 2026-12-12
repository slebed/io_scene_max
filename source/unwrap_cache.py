# SPDX-License-Identifier: GPL-3.0-or-later

"""Decode Max 2014 Unwrap UVW's saved mesh and texture-point records.

Layout corroborated by SDK MeshTopoData::SaveTVVerts/SaveGeoVerts,
UVW_TVFaceClass::SaveFace and UnwrapMod::SaveLocalData.
"""
import struct
import math

def read_cache(mod, slot):
    local = slot.get_first(0x2512) if slot else None
    if not local: return None
    channel = mod.get_first(0x260)
    if not channel or not isinstance(channel.data, bytes) or len(channel.data)!=4: return None
    channel = struct.unpack('<i', channel.data)[0]
    channel = 1 if channel==0 else 0 if channel==1 else channel
    if not 1<=channel<=99: return None
    chunks=[local.get_first(t) for t in (0x860,0x870,0x330)]
    if not all(chunks): return None
    tex,face,geo=[c.data for c in chunks]
    if not all(isinstance(c,bytes) and len(c)>=4 for c in (tex,face,geo)):return None
    nt,nf,ng=[struct.unpack_from('<i',c)[0] for c in (tex,face,geo)]
    if not all(0<n<=2000000 for n in (nt,nf,ng)):return None
    if len(tex)!=4+24*nt or len(geo)!=4+12*ng:return None
    uvs=[struct.unpack_from('<3f',tex,4+24*i) for i in range(nt)]
    points=list(struct.iter_unpack('<3f',geo[4:]))
    if not all(math.isfinite(p) for v in (*uvs,*points) for p in v):return None
    records=[];offset=4
    for _ in range(nf):
        if offset+4>len(face):return None
        degree=struct.unpack_from('<i',face,offset)[0];offset+=4
        if not 0<=degree<=1024 or offset+8*degree+12>len(face):return None
        idx=struct.unpack_from('<'+'i'*degree,face,offset);offset+=4*degree
        source_id,material,flags=struct.unpack_from('<3i',face,offset);offset+=12
        verts=struct.unpack_from('<'+'i'*degree,face,offset);offset+=4*degree
        if flags & 32:
            if offset+24*degree>len(face):return None
            offset+=24*degree
            if not flags & 1:return None # curved patch mapping is not polygon mapping
        if flags & 1:continue # dead faces do not belong to the mesh
        if degree<3:return None
        if min(verts)<0 or max(verts)>=ng or min(idx)<0 or max(idx)>=nt:return None
        # Blender validation drops polygons repeating a geometric vertex.
        # Matching requires every surviving polygon; geometry checkpoint
        # recovery below still rejects caches with any dropped records.
        if len(set(verts))!=degree:continue
        if not 0<=material<=65535:return None
        records.append((verts,idx,material,source_id))
    if offset!=len(face) or not records:return None
    return channel,points,uvs,records

def uv_name(channel):
    return 'UVMap' if channel==1 else 'UVMap_%d' % (channel-1)


def cache_bounds_match(cache, slot):
    """The SDK stores local geomPoints in object space, bounds in mod context."""
    from mathutils import Matrix, Vector
    a = slot.get_first(0x2510) if slot else None
    b = slot.get_first(0x2511) if slot else None
    if not a or not b or not isinstance(a.data, tuple) or len(a.data)<12 or not isinstance(b.data,tuple) or len(b.data)!=6:return False
    v=a.data
    tm=Matrix(((v[0],v[3],v[6],v[9]),(v[1],v[4],v[7],v[10]),(v[2],v[5],v[8],v[11]),(0,0,0,1)))
    pts=[tm @ Vector(p) for p in cache[1]]
    bounds=tuple(min(p[i] for p in pts) for i in range(3))+tuple(max(p[i] for p in pts) for i in range(3))
    tol=max(1e-4,max(bounds[i+3]-bounds[i] for i in range(3))*2e-5)
    return all(math.isfinite(x) for x in b.data) and max(abs(x-y) for x,y in zip(bounds,b.data))<=tol

def correspond(mesh, cache):
    """Match every live polygon and corner, independent of numbering/order.

    Exact index matching is preferred. Coordinate remapping is accepted only
    for a unique complete face partition, with matching cyclic order. Returns
    per-corner UVs, saved material IDs, and the number of reversed faces.
    """
    from mathutils import Vector
    from mathutils.kdtree import KDTree
    channel,points,uvs,records=cache
    if len(mesh.polygons)!=len(records) or not mesh.vertices:return None
    extent=max(max(p[j] for p in points)-min(p[j] for p in points) for j in range(3))
    tol=max(1e-5,extent*1e-6)
    # When the original face order survives but vertex numbering changed
    # (e.g. mirrored coincident vertices), exact cyclic coordinate matching
    # is stronger than assuming a unique vertex-index remap.
    direct_loops=[None]*len(mesh.loops);direct_mats=[];rev=0
    for p,r in zip(mesh.polygons,records):
        verts,tids,mat,_=r
        n=len(verts)
        if len(p.vertices)!=n:break
        loc=[mesh.vertices[i].co for i in p.vertices]
        fits=[]
        for sign in (1,-1):
            for start in range(n):
                if (loc[0]-Vector(points[verts[start]])).length>tol:continue
                ids=[(start+sign*i)%n for i in range(n)]
                if all((loc[i]-Vector(points[verts[idx]])).length<=tol for i,idx in enumerate(ids)):
                    fits.append((sign,tuple(uvs[tids[i]][:2] for i in ids)))
        if len(fits)!=1:break
        sign,coords=fits[0];rev+=int(sign==-1)
        direct_mats.append(mat)
        for i,uv in zip(p.loop_indices,coords):direct_loops[i]=uv
    if len(direct_mats)==len(mesh.polygons) and not any(x is None for x in direct_loops):
        return direct_loops,direct_mats,rev
    # Only face-used vertices are relevant; the UV cache can keep orphaned points.
    used=set(v for r in records for v in r[0])
    current=set(v for p in mesh.polygons for v in p.vertices)
    index_mode=(max(used,default=-1)<len(mesh.vertices) and
                all((mesh.vertices[i].co-Vector(points[i])).length<=tol for i in used)
                and current==used)
    if index_mode:
        src={i:i for i in used};dst=src
    else:
        # Collapse only coincident positions to a common key. The individual
        # face correspondence still must be unique and all corners must match.
        tree=KDTree(len(current))
        for i in current:tree.insert(mesh.vertices[i].co,i)
        tree.balance()
        src={}
        for i in used:
            co,idx,dist=tree.find(Vector(points[i]))
            if dist>tol:return None
            src[i]=idx
        dst={}
        for i in current:
            co,idx,dist=tree.find(mesh.vertices[i].co)
            if dist>tol:return None
            dst[i]=idx
    byface={}
    for verts,tids,material,source_id in records:
        keys=tuple(src[i] for i in verts)
        k=tuple(sorted(keys))
        if len(set(keys))!=len(keys) or k in byface:return None
        byface[k]=(keys,tids,material)
    loops=[None]*len(mesh.loops);mats=[None]*len(mesh.polygons);reversed_count=0
    for p in mesh.polygons:
        keys=tuple(dst[i] for i in p.vertices)
        record=byface.pop(tuple(sorted(keys)),None)
        if record is None:return None
        rkeys,tids,material=record
        try:ids=[rkeys.index(i) for i in keys]
        except ValueError:return None
        degree=len(ids)
        forward=all((ids[(i+1)%degree]-ids[i])%degree==1 for i in range(degree))
        backward=all((ids[(i+1)%degree]-ids[i])%degree==degree-1 for i in range(degree))
        if not(forward or backward):return None
        reversed_count+=bool(backward)
        for loop,idx in zip(p.loop_indices,ids):loops[loop]=uvs[tids[idx]][:2]
        mats[p.index]=material
    if byface or any(x is None for x in loops+mats):return None
    return loops,mats,reversed_count

def store_uv(mesh, cache, result, assign_materials=False, include_uv=True):
    channel=cache[0]
    name=uv_name(channel)
    if include_uv:
        layer=mesh.uv_layers.get(name) or mesh.uv_layers.new(name=name,do_init=False)
        flat=[a for uv in result[0] for a in uv]
        layer.data.foreach_set('uv',flat)
        if channel==1:
            mesh.uv_layers.active=layer
            layer.active_render=True
    attr=mesh.attributes.get('max_source_material_id') or mesh.attributes.new('max_source_material_id','INT','FACE')
    attr.data.foreach_set('value',result[1])
    if assign_materials and mesh.materials and max(result[1],default=-1)<len(mesh.materials):
        mesh.polygons.foreach_set('material_index',result[1])
    mesh.update()

def recover_uv(obj,mod,slot,cache,context,assign_materials=False,include_uv=True):
    if obj.type!='MESH':return False
    result=correspond(obj.data, cache)
    if not result:return False
    # Earlier geometry-changing modifier means cached loop data cannot safely
    # be installed on this base unless its evaluated geometry still matches.
    if obj.modifiers:
        context.view_layer.update()
        ev=obj.evaluated_get(context.evaluated_depsgraph_get())
        evaluated=correspond(ev.data,cache)
        if not evaluated:return False
        if result[2]==0 and evaluated[2]==len(ev.data.polygons):
            # The source snapshot contains winding AFTER the saved Normal
            # operation. If it exactly matches the base, and only one Normal
            # flip accounts for the discrepancy, leave that live modifier
            # disabled instead of applying it twice.
            flips=[m for m in obj.modifiers if m.type=='NODES' and m.name.startswith('MAX Normal flip') and m.show_viewport]
            if len(flips)==1 and cache_bounds_match(cache,slot) and all(m==flips[0] or m.name.startswith('MAX UVW Map') for m in obj.modifiers):
                flips[0].show_viewport=False;flips[0].show_render=False
                obj['max_normal_flip_cache_validated']=True
            else:return False
        elif result[2]!=evaluated[2] and evaluated[2]!=0:return False
        # A previous live UV projection targeting this same channel would
        # overwrite the subsequent saved unwrap in Blender. Leave it disabled
        # (with its parameters retained) when it has no other output channel.
        for m in obj.modifiers:
            if m.name.startswith('MAX UVW Map') and m.type=='NODES' and m.node_group:
                targets=[n.inputs['Name'].default_value for n in m.node_group.nodes if n.bl_idname=='GeometryNodeStoreNamedAttribute']
                if uv_name(cache[0]) in targets:
                    if len(targets)!=1:return False
                    m.show_viewport=False;m.show_render=False
    store_uv(obj.data,cache,result,assign_materials,include_uv)
    obj['max_unwrap_cache_faces']=len(cache[3])
    obj['max_unwrap_cache_channel']=cache[0]
    obj['max_unwrap_cache_winding_reversed']=result[2]
    return True

def recover_geometry(obj,cache,slot,context,assign_materials=False,include_uv=True):
    """A validated checkpoint after an unsupported geometry operation.

    Uses only serialized vertices/faces/UV/material IDs. This is the saved
    result at Unwrap, NOT a replay of prior operations or smoothing groups.
    """
    import bpy
    if obj.type not in ('MESH','CURVE') or not cache_bounds_match(cache,slot):return None
    channel,points,uvs,records=cache
    face=slot.get_first(0x2512).get_first(0x870).data
    if len(records)!=struct.unpack_from('<i',face)[0]:return None # dead/unselected faces could omit geometry
    if len({tuple(sorted(r[0])) for r in records})!=len(records):return None
    mesh=bpy.data.meshes.new(obj.name+' MAX Unwrap cache')
    mesh.from_pydata(points,[],[r[0] for r in records])
    if mesh.validate(verbose=False) or len(mesh.polygons)!=len(records):
        bpy.data.meshes.remove(mesh);return None
    mesh.update()
    mapping=correspond(mesh,cache)
    if not mapping or mapping[2]:
        bpy.data.meshes.remove(mesh);return None
    # Preserve material slots and source object metadata, but do not run
    # operations below the cache checkpoint again.
    for m in obj.data.materials:
        if m is None:
            bpy.data.meshes.remove(mesh);return None
        mesh.materials.append(m)
    store_uv(mesh,cache,mapping,assign_materials,include_uv)
    # Reuse the same object when possible; convert a curve checkpoint to mesh.
    name=obj.name
    if obj.type=='MESH':
        old=obj.data
        for m in list(obj.modifiers):obj.modifiers.remove(m)
        obj.data=mesh
        if not old.users:bpy.data.meshes.remove(old)
        replacement=obj
    else:
        replacement=bpy.data.objects.new(name+' checkpoint',mesh)
        context.collection.objects.link(replacement)
        replacement.matrix_world=obj.matrix_world.copy()
        for k in obj.keys():replacement[k]=obj[k]
        bpy.data.objects.remove(obj,do_unlink=True)
        replacement.name=name
    replacement['max_unwrap_cache_geometry']=True
    replacement['max_unwrap_cache_faces']=len(records)
    replacement['max_unwrap_cache_channel']=channel
    replacement['max_unwrap_cache_note']='Saved Unwrap geometry checkpoint; preceding operations not replayed; smoothing groups and other map channels not guaranteed'
    return replacement
