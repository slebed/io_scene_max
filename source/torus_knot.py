# SPDX-License-Identifier: GPL-3.0-or-later

"""Static Max 2014 Torus Knot (class ID 0x720), decoded from knot.dlo."""
import math
import struct
from mathutils import Vector

def f32(x):
    return struct.unpack('<f', struct.pack('<f', x))[0]

def mesh_geometry(params):
    if set(range(20)) - params.keys() or not all(math.isfinite(params[i]) for i in range(20)):
        raise ValueError("Torus Knot has missing or nonfinite parameters")
    radius, tube_radius, lump_offset, twist = (params[i] for i in range(4))
    segments, sides, smooth = (params[i] for i in (4,5,6))
    p,q,ecc,lumps,lump_height = (params[i] for i in range(7,12))
    base_curve = params[12]
    warp_height, warp_count = params[18],params[19]
    if not (4<=segments<=2000 and 3<=sides<=200 and radius>0 and tube_radius>0 and ecc>0 and base_curve in (0,1)):
        raise ValueError("Unsupported Torus Knot parameter range")
    closed = abs(p-int(p))<1e-5 and abs(q-int(q))<1e-5 and (base_curve==0 or abs(warp_count-int(warp_count))<=1e-5)
    def center(t):
        if base_curve==0:
            r = 2*radius/(2.2-math.sin(q*t))
            return Vector((r*math.cos(p*t),r*math.sin(p*t),r*math.cos(q*t)))
        r = radius*(1+warp_height*(.5-.5*math.cos(warp_count*t)))
        return Vector((r*math.cos(t),r*math.sin(t),0))
    verts=[]
    t=0.0
    step=f32(f32(math.tau)/segments)
    side_step=f32(f32(math.tau)/sides)
    for i in range(segments if closed else segments+1):
        c=center(t)
        following=center(f32(t+f32(.0006283185)))
        tangent=following-c
        b=tangent.cross(following+c).normalized()
        n=b.cross(tangent).normalized()
        if b.length < .99 or n.length < .99:
            raise ValueError("Degenerate Torus Knot centerline")
        radius_at_t=tube_radius*(1+lump_height*(.5-.5*math.cos((lump_offset+t)*lumps)))
        twist_angle=twist*t
        angle=0.
        for j in range(sides):
            sx=math.sin(angle)*ecc*radius_at_t
            sy=math.cos(angle)/ecc*radius_at_t
            x=sx*math.cos(twist_angle)-sy*math.sin(twist_angle)
            y=sx*math.sin(twist_angle)+sy*math.cos(twist_angle)
            point=c+n*x+b*y
            if not all(math.isfinite(v) for v in point):
                raise ValueError("Nonfinite Torus Knot geometry")
            verts.append(tuple(point))
            angle=f32(angle+side_step)
        t=f32(t+step)
    faces=[]
    uv=[]
    for i in range(segments):
        k=(i+1)%segments if closed else i+1
        for j in range(sides):
            next_side=(j+1)%sides
            faces.append((i*sides+j,k*sides+j,k*sides+next_side,i*sides+next_side))
            uv.append(((i/segments,j/sides),((i+1)/segments,j/sides),((i+1)/segments,(j+1)/sides),(i/segments,(j+1)/sides)))
    return verts,faces,uv

def configure_surface(mesh, params, texcoords, generate_uv):
    if params[6] in (1, 2):
        for face in mesh.polygons:
            face.use_smooth = True
        if params[6] == 1:
            for edge in mesh.edges:
                a, b = edge.vertices
                edge.use_edge_sharp = a % params[5] == b % params[5]
    if generate_uv:
        uv = mesh.uv_layers.new(name='UVMap')
        for face, coords in zip(mesh.polygons, texcoords):
            for loop, (u, v) in zip(face.loop_indices, coords):
                uv.data[loop].uv = (u*params[14]+params[16], v*params[15]+params[17])
