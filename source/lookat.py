# SPDX-License-Identifier: GPL-3.0-or-later

"""Static reconstruction of Max LookAt rotation constraints.

3ds Max 2014 SDK lookat_cnstrnt.cpp: source/target direction plus projected
source-to-upnode vector or upnode axis. Preserve parent and scale. Animated,
multi-target or relative-offset constraints stay explicitly unresolved.
"""
import struct
from mathutils import Matrix,Vector

def controller(importer,node):
    prs,*_=importer.get_matrix_mesh_material(node)
    if not prs or importer.get_guid(prs)!=0x2005:return None
    refs=importer.get_references(prs)
    return refs[1] if len(refs)>=2 and refs[1] and importer.get_guid(refs[1])==0x2021 else None

def decode(importer,ctrl):
    refs=importer.get_references(ctrl)
    if len(refs)!=1 or not refs[0]:return None
    block=refs[0]
    params={};target_count=None;weight=None
    for c in block.children:
        raw=c.data
        if c.types!=0x100e or not isinstance(raw,bytes) or len(raw)<15:continue
        key,kind=struct.unpack_from('<HI',raw)
        if len(raw)==19 and kind in (1,4):params[key]=struct.unpack_from('<i',raw,15)[0]
        if key==1 and len(raw)==20 and kind==0x811 and raw[19]==0x40:
            target_count=struct.unpack_from('<I',raw,15)[0]
        if key==0 and len(raw)==24 and kind==0x800 and raw[19]==0xc0:
            if struct.unpack_from('<I',raw,15)[0]==1:weight=struct.unpack_from('<f',raw,20)[0]
    if target_count!=1 or weight is None or weight<=0 or params.get(2)!=0:return None
    axis,flip,upaxis,world,sourceup,upflip,upcontrol=(params.get(i) for i in (5,6,7,8,10,11,13))
    if axis not in (0,1,2) or sourceup not in (0,1,2) or axis==sourceup or upaxis not in (0,1,2):return None
    if any(p not in (0,1) for p in (flip,world,upflip,upcontrol)):return None
    quat=ctrl.get_first(0x1004)
    if not quat or not isinstance(quat.data,bytes) or len(quat.data)!=16:return None
    x,y,z,w=struct.unpack('<4f',quat.data)
    if max(abs(x),abs(y),abs(z),abs(abs(w)-1))>1e-5:return None
    nodes=importer.get_references(block)
    if len(nodes)!=(1 if world else 2) or not all(nodes):return None
    return nodes[0],None if world else nodes[1],axis,flip,upaxis,sourceup,upflip,upcontrol

def static_basis(source,target,up,axis,flip,sourceup,upflip):
    direct=target-source
    if direct.length<1e-8:return None
    direct.normalize()
    if flip:direct.negate()
    up=up-direct*up.dot(direct)
    if up.length<1e-8:return None
    up.normalize()
    if upflip:up.negate()
    cols=[None]*3;cols[axis]=direct;cols[sourceup]=up
    missing=3-axis-sourceup
    cols[missing]=cols[(missing+1)%3].cross(cols[(missing+2)%3]).normalized()
    return Matrix(cols).transposed()

def reconstruct(importer,context,nodes,imported,mscale):
    candidates=[]
    for node in nodes:
        ctrl=controller(importer,node)
        objs=imported.get(id(node),())
        if not ctrl or not objs:continue
        info=decode(importer,ctrl)
        if not info:
            for o in objs:o['max_lookat_status']='Unsupported or nonliteral LookAt constraint'
            continue
        candidates.append((node,objs,info))
    pending={id(node) for node,_,_ in candidates}
    context.view_layer.update()
    for _ in range(len(candidates)+1):
        progress=False
        for node,objs,info in candidates:
            if id(node) not in pending:continue
            target,upnode,axis,flip,upaxis,sourceup,upflip,upcontrol=info
            parent=importer.get_node_parent(node)
            if any(n is not None and id(n) in pending for n in (target,upnode,parent)):continue
            targetobjs=imported.get(id(target),())
            upobjs=imported.get(id(upnode),()) if upnode else ()
            if not targetobjs or (upnode and not upobjs):
                for o in objs:o['max_lookat_status']='Target/upnode not imported'
                pending.remove(id(node));progress=True;continue
            t=targetobjs[0];u=upobjs[0] if upobjs else None
            for o in objs:
                old=o.matrix_world.copy();position=old.translation
                scales=old.to_scale()
                if old.to_3x3().determinant()<=0 or not old.to_3x3().is_orthogonal_axis_vectors or max(scales)-min(scales)>max(scales)*1e-4:
                    o['max_lookat_status']='Nonuniform or reflected world transform requires further evaluation';continue
                if o.parent and not o.parent.matrix_world.to_3x3().is_orthogonal_axis_vectors:
                    o['max_lookat_status']='Sheared parent not supported';continue
                if upcontrol:
                    up=(u.matrix_world.to_3x3() if u else mscale.to_3x3()) @ Vector(tuple(float(i==upaxis) for i in range(3)))
                else:
                    up=(u.matrix_world.translation if u else Vector((0,0,0)))-position
                basis=static_basis(position,t.matrix_world.translation,up,axis,flip,sourceup,upflip)
                if basis is None:
                    o['max_lookat_status']='Degenerate target/up vectors';continue
                world=Matrix.LocRotScale(position,basis.to_quaternion(),scales)
                o.matrix_world=world
                context.view_layer.update()
                actual=o.matrix_world.to_3x3()
                if (actual.col[axis].normalized()-basis.col[axis]).length>1e-4:
                    o.matrix_world=old;context.view_layer.update()
                    o['max_lookat_status']='World rotation could not be represented with existing parent';continue
                o['max_lookat_status']='Static pose reconstructed from target and upnode'
                o['max_lookat_target']=t.name
                o['max_lookat_upnode']=u.name if u else 'World'
                o['max_lookat_axis']='XYZ'[axis]
            pending.remove(id(node));progress=True
        if not progress:break
    for node,objs,info in candidates:
        if id(node) in pending:
            for o in objs:o['max_lookat_status']='Unresolved LookAt dependency cycle'
