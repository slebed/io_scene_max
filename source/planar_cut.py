# SPDX-License-Identifier: GPL-3.0-or-later

import bpy
import math
from mathutils import Vector, geometry


def planar_cap_cuts(obj, cuts):
    """Constrain a generated planar cap to saved coplanar, unsplit cut segments."""
    mesh = obj.data
    if not cuts or obj.type != 'MESH' or 'max_bevel_bounds_error' not in obj:
        return False
    if mesh.users != 1 or mesh.shape_keys or mesh.uv_layers or obj.modifiers:
        return False
    # This path rebuilds the generated linear bevel. Other meshes may have
    # per-corner data or face selections which depend on the original indexing.
    if not obj.get('max_recovery', '').startswith('Approximate linear Bevel'):
        return False
    z = max(v.co.z for v in mesh.vertices)
    tol = 0.0001
    if any(c['start_level'] != 1 or abs(c['normal'][2]) < .5 or
           any(abs(p[2]-z)>tol for p in (c['start'],c['end'])) for c in cuts):
        return False
    top = [f for f in mesh.polygons if all(abs(mesh.vertices[i].co.z-z)<tol for i in f.vertices)]
    cap_attr = mesh.attributes.get("max_edit_poly_cap")
    top = [f for f in top if cap_attr.data[f.index].value] if cap_attr else top
    if (not cap_attr and sum(len(f.vertices)>4 for f in top)!=1) or not top or any(f.normal.z < .999 or f.material_index or f.use_smooth for f in top):
        return False
    boundary = set()
    for f in top:
        vertices = list(f.vertices)
        for edge in zip(vertices, vertices[1:]+vertices[:1]):
            reverse = edge[::-1]
            if reverse in boundary:
                boundary.remove(reverse)
            else:
                boundary.add(edge)
    successor = dict(boundary)
    if not boundary or len(successor)!=len(boundary):
        return False
    ring = []
    i = start = min(successor)
    while i in successor:
        ring.append(i)
        i = successor.pop(i)
    if successor or i!=start or len(ring)<3 or len(ring)>4096:
        return False
    ring_edges = list(zip(ring,ring[1:]+ring[:1]))
    marked = mesh.attributes.get('max_edit_poly_cut')
    existing = [tuple(e.vertices) for e in mesh.edges if marked and marked.data[e.index].value]
    support_attr = mesh.attributes.get('max_edit_poly_support')
    if support_attr:
        support = [tuple(e.vertices) for e in mesh.edges if support_attr.data[e.index].value]
    else:
        support = sorted({edge for f in top for edge in f.edge_keys} -
                         {tuple(sorted(edge)) for edge in ring_edges})
    existing = support + existing
    ids = ring + sorted(set(i for pair in existing for i in pair)-set(ring))
    planar_ids = {v:i for i,v in enumerate(ids)}
    points = [mesh.vertices[v].co.xy.copy() for v in ids]
    boundary_points = points[:len(ring)]
    segments = [(planar_ids[a],planar_ids[b]) for a,b in existing]
    for cut in cuts:
        ends = []
        for co in (cut['start'],cut['end']):
            p = Vector(co[:2])
            nearest = min(range(len(points)), key=lambda i:(points[i]-p).length_squared)
            if (points[nearest]-p).length <= tol:
                ends.append(nearest)
                continue
            for j,a in enumerate(boundary_points):
                b = boundary_points[(j+1)%len(ring)]
                q,t = geometry.intersect_point_line(p,a,b)
                if 0 < t < 1 and (q-p).length <= tol:
                    p=q
                    break
            ends.append(len(points))
            points.append(p)
        if ends[0]==ends[1]:
            return False
        segments.append(tuple(ends))
    edges = [(i,(i+1)%len(ring)) for i in range(len(ring))]+segments
    coords, result_edges, tris, vert_orig, edge_orig, _ = geometry.delaunay_2d_cdt(points,edges,[],0,3e-5)
    coords_map = {}
    verts = [tuple(v.co) for v in mesh.vertices]
    for i,orig in enumerate(vert_orig):
        matches = [ids[j] for j in orig if j<len(ids)]
        if len(matches)>1:
            return False
        if matches:
            coords_map[i]=matches[0]
        else:
            coords_map[i]=len(verts)
            verts.append((*coords[i],z))
    children = [[] for _ in edges]
    for edge, origins in zip(result_edges,edge_orig):
        for origin in origins:
            children[origin].append(tuple(edge))
    if any(not parts for parts in children):
        return False
    adjacency = {}
    for t, tri in enumerate(tris):
        for j,i in enumerate(tri):
            adjacency[i,tri[(j+1)%3]]=t
    perimeter=set()
    todo=[]
    inserts={}
    for j,(a,b) in enumerate(ring_edges):
        direction=boundary_points[(j+1)%len(ring)]-boundary_points[j]
        chain=sorted({v for e in children[j] for v in e}, key=lambda v:direction.dot(coords[v]-boundary_points[j]))
        if coords_map[chain[0]]!=a or coords_map[chain[-1]]!=b:
            return False
        inserts[b,a]=[coords_map[v] for v in reversed(chain[1:-1])]
        for u,v in zip(chain,chain[1:]):
            if (u,v) not in adjacency:
                return False
            todo.append(adjacency[u,v])
            perimeter.add(tuple(sorted((u,v))))
    inside=set()
    while todo:
        t=todo.pop()
        if t in inside:
            continue
        inside.add(t)
        tri=tris[t]
        for j,i in enumerate(tri):
            k=tri[(j+1)%3]
            if tuple(sorted((i,k))) not in perimeter and (k,i) in adjacency:
                todo.append(adjacency[k,i])
    support_edges = {tuple(sorted((coords_map[u],coords_map[v]))) for parts in children[len(ring):len(ring)+len(support)] for u,v in parts}
    cut_edges=set()
    for parts in children[len(ring)+len(support):]:
        for u,v in parts:
            if adjacency.get((u,v)) not in inside or adjacency.get((v,u)) not in inside:
                return False
            cut_edges.add(tuple(sorted((coords_map[u],coords_map[v]))))
    faces=[]
    top_ids={p.index for p in top}
    for p in mesh.polygons:
        if p.index in top_ids:
            continue
        face=[]
        corners=list(p.vertices)
        for i,j in zip(corners,corners[1:]+corners[:1]):
            face.append(i)
            face.extend(inserts.get((i,j),()))
        faces.append(face)
    cap_start=len(faces)
    faces.extend(tuple(coords_map[i] for i in tris[t]) for t in sorted(inside))
    result=bpy.data.meshes.new(mesh.name+' Cut')
    try:
        result.from_pydata(verts,[],faces)
        result.update()
        if result.validate() or any(p.area<=1e-10 for p in result.polygons):
            return False
        input_area=sum(p.area for p in top)
        if abs(sum(p.area for p in list(result.polygons)[cap_start:])-input_area)>input_area*1e-5:
            return False
        for material in mesh.materials:
            result.materials.append(material)
        for dst,src in zip(result.polygons,(p for p in mesh.polygons if p.index not in top_ids)):
            dst.material_index=src.material_index
            dst.use_smooth=src.use_smooth
        cap_attr=result.attributes.new('max_edit_poly_cap','BOOLEAN','FACE')
        for p in list(result.polygons)[cap_start:]:
            cap_attr.data[p.index].value=True
        support_attr=result.attributes.new('max_edit_poly_support','BOOLEAN','EDGE')
        for edge in result.edges:
            support_attr.data[edge.index].value=tuple(sorted(edge.vertices)) in support_edges
        attr=result.attributes.new('max_edit_poly_cut','BOOLEAN','EDGE')
        for edge in result.edges:
            attr.data[edge.index].value=tuple(sorted(edge.vertices)) in cut_edges
        import bmesh
        bm = bmesh.new()
        try:
            bm.from_mesh(result)
            # Keep the cut lines and discard triangulation diagonals wherever
            # merging the two polygons still gives a simple face boundary.
            cap_layer = bm.faces.layers.bool.get('max_edit_poly_cap')
            cut_layer = bm.edges.layers.bool.get('max_edit_poly_cut')
            candidates = [e for e in bm.edges if not e[cut_layer] and not e[bm.edges.layers.bool.get("max_edit_poly_support")] and len(e.link_faces)==2 and
                          all(f[cap_layer] for f in e.link_faces)]
            for edge in candidates:
                if not edge.is_valid or len(edge.link_faces)!=2:
                    continue
                a,b=edge.link_faces
                if len(set(a.verts).intersection(b.verts))==2:
                    bmesh.ops.dissolve_edges(bm,edges=[edge],use_verts=False,use_face_split=False)
            if any(not e.is_manifold or not e.is_contiguous for e in bm.edges) or any(
                    f.calc_area()<1e-9 for f in bm.faces) or any(not v.link_faces for v in bm.verts):
                return False
            bm.to_mesh(result)
        finally:
            bm.free()
        obj.data=result
    finally:
        if not result.users:
            bpy.data.meshes.remove(result)
    if not mesh.users:
        bpy.data.meshes.remove(mesh)
    return True
