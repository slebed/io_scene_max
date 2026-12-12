# SPDX-License-Identifier: GPL-3.0-or-later

"""Translate Max's stored 32-bit smoothing groups to Blender face/edge shading."""
import math

ATTRIBUTE = 'max_smoothing_groups'

def install_groups(mesh, groups):
    if len(groups)!=len(mesh.polygons) or not groups:
        return False
    attr=mesh.attributes.get(ATTRIBUTE) or mesh.attributes.new(ATTRIBUTE,'INT','FACE')
    # Max group bit 31 is legal; Blender INT attributes use signed int32.
    attr.data.foreach_set('value',[g if g<0x80000000 else g-0x100000000 for g in groups])
    return True

def apply_groups(mesh):
    attr=mesh.attributes.get(ATTRIBUTE)
    if not attr or attr.domain!='FACE' or len(attr.data)!=len(mesh.polygons) or not mesh.polygons:
        return False
    masks=[0]*len(attr.data);attr.data.foreach_get('value',masks)
    masks=[g & 0xffffffff for g in masks]
    mesh.polygons.foreach_set('use_smooth',[bool(g) for g in masks])
    first=[-1]*len(mesh.edges)
    seen=[0]*len(mesh.edges)
    sharp=[False]*len(mesh.edges)
    for p in mesh.polygons:
        g=masks[p.index]
        for li in p.loop_indices:
            i=mesh.loops[li].edge_index
            if seen[i]:
                if seen[i]>1 or (first[i] & g)==0:sharp[i]=True
            else:first[i]=g
            seen[i]+=1
    mesh.edges.foreach_set('use_edge_sharp',sharp)
    mesh.update()
    mesh['max_smoothing_groups_recovered']=True
    return True

def angle_group():
    import bpy
    from pathlib import Path
    name='Smooth by Angle'
    group=bpy.data.node_groups.get(name)
    if group and group.bl_idname=='GeometryNodeTree' and group.get('max_smooth_angle_asset'):return group
    # Prefer Blender's installed Essentials asset, not a copied proprietary asset.
    root=bpy.utils.system_resource('DATAFILES',path='assets')
    if root:
        candidates=sorted(Path(root).rglob('*smooth*angle*.blend'))+sorted(Path(root).rglob('geometry_nodes_essentials.blend'))
        for path in candidates:
            try:
                with bpy.data.libraries.load(str(path),assets_only=True) as (source,dest):
                    target=next((n for n in source.node_groups if n.lower()=='smooth by angle'),None)
                    if target:dest.node_groups=[target]
                if target and dest.node_groups and dest.node_groups[0]:
                    group=dest.node_groups[0];group['max_smooth_angle_asset']=True
                    return group
            except (OSError,RuntimeError):pass
    # Portable equivalent preserving existing sharp edges.
    group=bpy.data.node_groups.new('MAX Smooth by Angle','GeometryNodeTree')
    group.interface.new_socket(name='Geometry',in_out='INPUT',socket_type='NodeSocketGeometry')
    angle=group.interface.new_socket(name='Angle',in_out='INPUT',socket_type='NodeSocketFloat')
    angle.default_value=math.radians(30);angle.min_value=0;angle.max_value=math.pi
    group.interface.new_socket(name='Geometry',in_out='OUTPUT',socket_type='NodeSocketGeometry')
    n,l=group.nodes,group.links
    inp=n.new('NodeGroupInput');out=n.new('NodeGroupOutput')
    smooth=n.new('GeometryNodeSetShadeSmooth');smooth.domain='FACE'
    smooth.inputs['Shade Smooth'].default_value=True
    l.new(inp.outputs['Geometry'],smooth.inputs['Geometry'])
    edge=n.new('GeometryNodeInputMeshEdgeAngle');test=n.new('ShaderNodeMath');test.operation='GREATER_THAN'
    l.new(edge.outputs['Unsigned Angle'],test.inputs[0]);l.new(inp.outputs['Angle'],test.inputs[1])
    sharp=n.new('GeometryNodeInputNamedAttribute');sharp.data_type='BOOLEAN';sharp.inputs['Name'].default_value='sharp_edge'
    union=n.new('FunctionNodeBooleanMath');union.operation='OR';l.new(sharp.outputs['Attribute'],union.inputs[0]);l.new(test.outputs[0],union.inputs[1])
    store=n.new('GeometryNodeStoreNamedAttribute');store.data_type='BOOLEAN';store.domain='EDGE';store.inputs['Name'].default_value='sharp_edge'
    l.new(smooth.outputs['Geometry'],store.inputs['Geometry']);l.new(union.outputs[0],store.inputs['Value']);l.new(store.outputs['Geometry'],out.inputs['Geometry'])
    group['max_smooth_angle_asset']=True
    return group

def add_fallback(objs, angle):
    """Only unknown normals/smoothing; explicit flat source groups stay flat."""
    group=None
    count=0
    for o in objs:
        if o.type!='MESH' or o.data.has_custom_normals or o.get('max_torus_knot_parameters'):continue
        if o.data.attributes.get(ATTRIBUTE) or o.data.get('max_smoothing_groups_recovered'):continue
        if not o.data.polygons and not o.modifiers:continue
        if group is None:group=angle_group()
        mod=o.modifiers.new('Smooth by Angle (MAX fallback)','NODES');mod.node_group=group
        for socket in group.interface.items_tree:
            if socket.item_type=='SOCKET' and socket.in_out=='INPUT':
                value=angle if socket.name.lower()=='angle' else False if 'ignore sharp' in socket.name.lower() else None
                if value is not None:
                    if hasattr(mod,'properties') and hasattr(mod.properties,'inputs'):
                        getattr(mod.properties.inputs,socket.identifier).value=value
                    else:mod[socket.identifier]=value
        o['max_smoothing_method']='Angle fallback; no saved smoothing groups on recovered mesh'
        count+=1
    return count
