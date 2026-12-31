"""Joint operation -- solid boolean operations with chamfer & fillet finishes.

Install this single Python file in one IngeTrazo plugins folder,
restart IngeTrazo and choose Extensions > Joint operation...

The plugin recognises closed solids inside the loose mesh by
connected face components sharing vertices, without needing a
group or component. Select faces or edges belonging to the loose
solids first: Detect solids lists only the selected solids.
Add selected solids accumulates more selected solids in the list,
and Remove selected solids takes selected solids (or the highlighted
list row) out of it. Choose Solid A and Solid B, an operation
(Union, Subtract A-B or Intersect), and an optional finish
(None, Chamfer or Fillet with size, segments, edge angle and target),
then Execute operation runs the boolean and the finishing together
and replaces the two loose solids by the result in one undo step
when the native history is available.

Supported finishing modes:
- Convex solids & convex boolean results (e.g. Intersect): exact
  half-space clipping for Chamfer and circular Fillet.
- Concave engastes / seam joints (e.g. Union and Subtract): exact
  concave Chamfer/Fillet bead prisms generated right along the
  concave intersection seams, keeping every piece closed and
  manifold.
- Live result preview in the panel showing the boolean + finish
  geometry before committing to the scene.

Copyright (C) 2026 Arthur and contributors.
SPDX-License-Identifier: GPL-3.0-or-later
"""

from __future__ import annotations
import math

PLUGIN_NAME = "Joint operation"
PLUGIN_ID = "joint_operation"
OPERATIONS = ("Union", "Subtract", "Intersect")
FINISH_TYPES = ("None", "Chamfer", "Fillet")
FINISH_TARGETS = (
    "Auto (Engastes + Result)",
    "Engastes (concave seams only)",
    "Result (post-boolean)",
    "Solid A & B (pre-boolean)",
    "Solid A only",
    "Solid B only",
)
_EPS = 1e-9

class _Face(list):
    """Polygon points carrying the source face style and optional holes."""
    def __init__(self,points=(),style=None):
        super().__init__(points)
        self.style=dict(style or {})
        self.holes=[]

def _style_of(face):
    return dict(getattr(face,"style",{}) or {})

def _styled(points,style=None):
    return _Face(points,style)

def _reversed_face(face):
    out=_Face(list(reversed(face)),_style_of(face))
    out.holes=[list(reversed(_as_points(h))) for h in _face_holes(face)]
    return out

def _style_key(style):
    return tuple(sorted((str(k),repr(v)) for k,v in (style or {}).items()))

def _source_style(owner):
    style={}
    attrs=getattr(owner,"attrs",None)
    if isinstance(attrs,dict):
        for k,v in attrs.items():
            try: style[k]=dict(v) if isinstance(v,dict) else list(v) if isinstance(v,list) else tuple(v) if isinstance(v,tuple) else v
            except Exception: style[k]=v
    for name in ("material","color","opacity","layer","finish",
                 "reflectivity","texture"):
        if name in style: continue
        value=getattr(owner,name,None)
        if callable(value):
            try: value=value()
            except Exception: value=None
        if value is not None:
            style["_"+name]=value
    return style

def _apply_style(face,style):
    if face is None or not style: return
    attrs=getattr(face,"attrs",None)
    plain={k:v for k,v in style.items() if not str(k).startswith("_")}
    if isinstance(attrs,dict):
        attrs.update(plain)
    elif plain:
        try: face.attrs=dict(plain)
        except Exception: pass
    for k,v in style.items():
        if str(k).startswith("_"):
            name=str(k)[1:]
            try: setattr(face,name,v)
            except Exception: pass
            if isinstance(getattr(face,"attrs",None),dict) and name in ("color","opacity","material","layer"):
                face.attrs.setdefault(name,v)

def _cmd(name):
    try:
        import core.history as h
        return getattr(h, name, None)
    except Exception:
        return None

SnapshotImport = _cmd("SnapshotImport")

# ---------- vector helpers (tuples) ----------
def sub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def add(a,b): return (a[0]+b[0],a[1]+b[1],a[2]+b[2])
def mul(a,s): return (a[0]*s,a[1]*s,a[2]*s)
def dot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def cross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def vlen(a): return math.sqrt(dot(a,a))
def norm(a):
    l=math.sqrt(dot(a,a)); return mul(a,1.0/l) if l>_EPS else (0.0,0.0,0.0)
def centroid(pts):
    n=float(len(pts)); return tuple(sum(p[i] for p in pts)/n for i in range(3))

def _point(obj):
    p=getattr(obj,"position",obj)
    if callable(p):
        try: p=p()
        except Exception: pass
    vals=[]
    for a in ("x","y","z"):
        v=getattr(p,a,None)
        if callable(v): v=v()
        vals.append(v)
    if all(v is not None for v in vals):
        return tuple(float(v) for v in vals)
    try: return (float(p[0]),float(p[1]),float(p[2]))
    except Exception: return None

def face_points(face):
    verts=getattr(face,"vertices",None)
    if callable(verts):
        try: verts=verts()
        except Exception: verts=None
    if not verts:
        loop=getattr(face,"loop",None)
        verts=getattr(loop,"vertices",loop) if loop is not None else None
        if callable(verts):
            try: verts=verts()
            except Exception: verts=None
    pts=[]
    for v in verts or ():
        p=_point(v)
        if p is not None: pts.append(p)
    if len(pts)>1 and max(abs(pts[0][i]-pts[-1][i]) for i in range(3))<1e-9:
        pts.pop()
    return pts

def _as_points(loop):
    pts=[]
    for item in loop or ():
        p=_point(item)
        if p is not None: pts.append(p)
    if len(pts)>1 and max(abs(pts[0][i]-pts[-1][i]) for i in range(3))<1e-9:
        pts.pop()
    return pts

def _face_holes(face):
    """Hole loops of a host Face or internal _Face as point lists."""
    holes=getattr(face,"holes",None)
    if holes is None:
        holes=getattr(face,"hole_loops",None)
    out=[]
    if holes:
        for loop in holes:
            pts=[]
            for item in loop or ():
                if isinstance(item,tuple) and len(item)==3 and isinstance(item[0],(int,float)):
                    pts.append(item)
                else:
                    p=_point(item)
                    if p is not None: pts.append(p)
            if len(pts)>=3:
                if len(pts)>1 and max(abs(pts[0][i]-pts[-1][i]) for i in range(3))<1e-9:
                    pts.pop()
                if len(pts)>=3: out.append(pts)
    return out

def _ring_points(face):
    if isinstance(face,(list,tuple)):
        return list(face)
    return face_points(face)

def _all_face_points(face):
    pts=_ring_points(face)
    for h in _face_holes(face):
        pts.extend(h)
    return pts

def _face_rings(face):
    return [list(_ring_points(face))]+_face_holes(face)

def _key(p): return tuple(round(c,7) for c in p)

def signed_volume(faces):
    total=0.0
    for f in faces:
        for ring in _face_rings(f):
            n=len(ring)
            if n<3: continue
            x0,y0,z0=ring[0]
            sx=sy=sz=0.0
            for i in range(1,n-1):
                x1,y1,z1=ring[i]; x2,y2,z2=ring[i+1]
                sx+=y1*z2-z1*y2
                sy+=z1*x2-x1*z2
                sz+=x1*y2-y1*x2
            total+=x0*sx+y0*sy+z0*sz
    return total/6.0

def _face_signature(face):
    return frozenset(_key(p) for p in _all_face_points(face))

def _selection_marks(selection):
    marks={"ids":set(),"faces":set(),"edges":set(),"points":set(),
           "count":0,"groups":0}
    def mark_face(face):
        marks["ids"].add(id(face))
        if len(face_points(face))>=3:
            marks["faces"].add(_face_signature(face))
    def mark_edge(edge):
        pts=[]
        for name in ("vertices","endpoints","points"):
            verts=_resolved_edge(getattr(edge,name,None))
            if verts:
                pts=[_point(v) for v in verts]; break
        if not pts:
            for name in ("a","b","start","end","v1","v2","vertex1","vertex2"):
                pt=_point(getattr(edge,name,None))
                if pt is not None: pts.append(pt)
        pts=[pt for pt in pts if pt is not None]
        if len(pts)>=2:
            marks["edges"].add(tuple(sorted((_key(pts[0]),_key(pts[1])))))
        for pt in pts: marks["points"].add(_key(pt))
    def _resolved_edge(value):
        if callable(value):
            try: value=value()
            except Exception: return None
        return value
    for item in selection or ():
        marks["count"]+=1
        mesh=getattr(item,"mesh",None)
        if mesh is not None and getattr(mesh,"faces",None) is not None \
                and len(face_points(item))<3:
            marks["groups"]+=1
            for face in getattr(mesh,"faces",()) or ():
                mark_face(face)
        elif len(face_points(item))>=3:
            mark_face(item)
        elif _point(item) is not None and not hasattr(item,"loop"):
            if any(hasattr(item,n) for n in ("vertices","endpoints","a","b","start","end")):
                mark_edge(item)
            else:
                marks["points"].add(_key(_point(item)))
        else:
            mark_edge(item)
    return marks

def _solid_selected(solid,marks):
    for owner,face in zip(solid["owners"],solid["faces"]):
        if id(owner) in marks["ids"]: return True
        if _face_signature(face) in marks["faces"]: return True
        for ring in _face_rings(face):
            keys=[_key(p) for p in ring]
            if any(k in marks["points"] for k in keys): return True
            for a,b in zip(keys,keys[1:]+keys[:1]):
                if tuple(sorted((a,b))) in marks["edges"]: return True
    return False

def detect_solids(mesh,selection=None):
    faces=list(getattr(mesh,"faces",()) or ())
    polys=[]; owners=[]
    for f in faces:
        pts=face_points(f)
        if len(pts)>=3:
            poly=_Face(pts,_source_style(f))
            poly.holes=_face_holes(f)
            polys.append(poly); owners.append(f)
    parent=list(range(len(polys)))
    def find(x):
        while parent[x]!=x:
            parent[x]=parent[parent[x]]; x=parent[x]
        return x
    def union(a,b):
        ra,rb=find(a),find(b)
        if ra!=rb: parent[rb]=ra
    by_vertex={}
    for i,face in enumerate(polys):
        for p in _all_face_points(face):
            k=_key(p)
            if k in by_vertex: union(i,by_vertex[k])
            else: by_vertex[k]=i
    comps={}
    for i in range(len(polys)): comps.setdefault(find(i),[]).append(i)
    solids=[]
    for idxs in comps.values():
        comp=[polys[i] for i in idxs]
        edges={}
        for face in comp:
            for pts in _face_rings(face):
                for a,b in zip(pts,pts[1:]+pts[:1]):
                    if _key(a)==_key(b): continue
                    e=tuple(sorted((_key(a),_key(b))))
                    edges[e]=edges.get(e,0)+1
        closed=all(v==2 for v in edges.values()) and len(comp)>=4
        vol=signed_volume(comp)
        if closed and abs(vol)>_EPS:
            if vol<0:
                comp=[_reversed_face(f) for f in comp]; vol=-vol
            pts=[p for f in comp for p in _all_face_points(f)]
            solids.append({
                "faces":comp,"owners":[owners[i] for i in idxs],
                "volume":vol,"centre":centroid(pts),
                "bounds":tuple((min(p[i] for p in pts),max(p[i] for p in pts)) for i in range(3)),
                "face_count":len(comp),
                "key":frozenset(_face_signature(f) for f in comp)})
    if selection is not None:
        marks=_selection_marks(selection)
        solids=[s for s in solids if _solid_selected(s,marks)]
    solids.sort(key=lambda s:-s["volume"])
    for i,s in enumerate(solids,1): s["name"]="Solid %d"%i
    return solids

def _planes(faces):
    planes=[]
    for f in faces:
        # Newell normal uses the whole ring; the first-3-points cross
        # amplified float32 noise on narrow/rotated faces.
        n=_poly_normal(f)
        if dot(n,n)>0: planes.append((n,dot(n,f[0])))
    return planes

def _planes_with_style(faces):
    out=[]
    for f in faces:
        n=_poly_normal(f)
        if dot(n,n)>0: out.append((n,dot(n,f[0]),_style_of(f)))
    return out

def _faces_is_convex(faces,tol=1e-7):
    if not faces: return False
    for f in faces:
        if _face_holes(f): return False
    # Shared vertices arrive as float32; rotated geometry has rounding
    # noise proportional to the coordinate magnitude. An absolute 1e-7
    # tolerance wrongly rejected convex solids after rotation/tilting.
    scale=1.0
    for f in faces:
        for p in f:
            for c in p:
                a=abs(float(c))
                if a>scale: scale=a
    tol=max(tol,1e-6*scale)
    for n,d in _planes(faces):
        for f in faces:
            for p in f:
                if dot(n,p)>d+tol: return False
    return True

def is_convex(solid):
    return _faces_is_convex(solid["faces"])

def _clip_polygon(poly,n,d,keep_inside=True):
    if not poly: return []
    nx,ny,nz=n
    sign=-1.0 if keep_inside else 1.0
    lim=1e-9
    out=[]
    prev=poly[-1]
    wp=sign*(nx*prev[0]+ny*prev[1]+nz*prev[2]-d)
    pin=wp>=-lim
    for cur in poly:
        wc=sign*(nx*cur[0]+ny*cur[1]+nz*cur[2]-d)
        cin=wc>=-lim
        if cin:
            if not pin:
                den=wp-wc
                t=wp/den if abs(den)>1e-300 else 0.0
                out.append((prev[0]+(cur[0]-prev[0])*t,
                            prev[1]+(cur[1]-prev[1])*t,
                            prev[2]+(cur[2]-prev[2])*t))
            out.append(cur)
        elif pin:
            den=wp-wc
            t=wp/den if abs(den)>1e-300 else 0.0
            out.append((prev[0]+(cur[0]-prev[0])*t,
                        prev[1]+(cur[1]-prev[1])*t,
                        prev[2]+(cur[2]-prev[2])*t))
        prev,wp,pin=cur,wc,cin
    return out

def _cap(points,n):
    uniq=[]; seen=set()
    for p in points:
        k=(round(p[0],9),round(p[1],9),round(p[2],9))
        if k in seen: continue
        seen.add(k); uniq.append(p)
    if len(uniq)<3: return None
    c=centroid(uniq)
    axis=(1.0,0.0,0.0) if abs(n[0])<0.9 else (0.0,1.0,0.0)
    u=norm(cross(n,axis)); v=cross(n,u)
    cx,cy,cz=c; ux,uy,uz=u; vx,vy,vz=v
    uniq.sort(key=lambda p: math.atan2(
        (p[0]-cx)*vx+(p[1]-cy)*vy+(p[2]-cz)*vz,
        (p[0]-cx)*ux+(p[1]-cy)*uy+(p[2]-cz)*uz))
    return uniq

def clip_solid(faces,n,d,keep_inside=True,cap_style=None):
    if not faces: return []
    nx,ny,nz=n
    tol=1e-9
    # Quick global range: a plane that misses the whole solid is a no-op
    # (or empties it), which avoids rebuilding every face on every clip.
    vmin=1e300; vmax=-1e300
    for f in faces:
        for p in f:
            v=nx*p[0]+ny*p[1]+nz*p[2]-d
            if v<vmin: vmin=v
            if v>vmax: vmax=v
    if keep_inside:
        if vmax<=tol: return faces
        if vmin>tol: return []
    else:
        if vmin>=-tol: return faces
        if vmax<-tol: return []
    out=[]; cap_pts=[]
    cap_n=n if keep_inside else (-nx,-ny,-nz)
    already_capped=False
    for f in faces:
        fmin=1e300; fmax=-1e300
        for p in f:
            v=nx*p[0]+ny*p[1]+nz*p[2]-d
            if v<fmin: fmin=v
            if v>fmax: fmax=v
        if keep_inside:
            if fmax<=tol:
                out.append(f)
                if not already_capped and fmin>=-1e-6:
                    fn=_poly_normal(f)
                    if dot(fn,cap_n)>1.0-1e-6: already_capped=True
                continue
            if fmin>tol: continue
        else:
            if fmin>=-tol:
                out.append(f)
                if not already_capped and fmax<=1e-6:
                    fn=_poly_normal(f)
                    if dot(fn,cap_n)>1.0-1e-6: already_capped=True
                continue
            if fmax<-tol: continue
        clipped=_clip_polygon(f,n,d,keep_inside)
        if len(clipped)>=3:
            out.append(_Face(clipped,_style_of(f)))
            for p in clipped:
                if abs(nx*p[0]+ny*p[1]+nz*p[2]-d)<1e-7: cap_pts.append(p)
    if not out: return []
    if not already_capped and cap_pts:
        cap=_cap(cap_pts,cap_n)
        if cap:
            out.append(_Face(cap,cap_style if cap_style is not None else _style_of(faces[0])))
    vol=signed_volume(out)
    if abs(vol)<=_EPS: return []
    if vol<0: out=[_reversed_face(f) for f in out]
    return out

def operation_pieces(a_faces,b_faces,operation):
    """Result as list of convex pieces (each list of polygons)."""
    b_planes=_planes_with_style(b_faces)
    if operation=="Intersect":
        result=a_faces
        for n,d,style in b_planes:
            result=clip_solid(result,n,d,True,cap_style=style)
            if not result: return []
        return [result]
    if operation=="Subtract":
        pieces=[]; remaining=a_faces
        for n,d,style in b_planes:
            outside=clip_solid(remaining,n,d,False,cap_style=style)
            if outside: pieces.append(outside)
            remaining=clip_solid(remaining,n,d,True,cap_style=style)
            if not remaining: break
        return pieces
    if operation=="Union":
        return [a_faces]+operation_pieces(b_faces,a_faces,"Subtract")
    raise ValueError("unknown operation "+operation)

# ---------- chamfer & fillet finishing (convex half-space + concave engastes) ----------
def _sharp_edges_info(faces,min_angle_deg=15.0):
    edge_map={}
    for face in faces:
        n=_poly_normal(face)
        if dot(n,n)<=_EPS: continue
        style=_style_of(face)
        for ring in _face_rings(face):
            poly=_dedupe_poly(ring)
            if len(poly)<3: continue
            d=dot(n,poly[0])
            for a,b in zip(poly,poly[1:]+poly[:1]):
                ka,kb=_key(a),_key(b)
                if ka==kb: continue
                ek=tuple(sorted((ka,kb)))
                edge_map.setdefault(ek,[]).append((a,b,n,d,style))
    out=[]
    min_rad=math.radians(max(0.5,min(179.0,float(min_angle_deg))))
    for items in edge_map.values():
        if len(items)!=2: continue
        (a1,b1,n1,d1,s1),(a2,b2,n2,d2,s2)=items
        cos_ang=max(-1.0,min(1.0,dot(n1,n2)))
        angle_rad=math.acos(cos_ang)
        if angle_rad<min_rad or angle_rad>math.radians(179.5):
            continue
        p=mul(add(a1,b1),0.5)
        out.append((n1,d1,n2,d2,p,angle_rad,s1))
    return out

def _bevel_planes_for_edge(n1,n2,p,angle_rad,finish_type,size,segments,style):
    edge_dir=norm(cross(n1,n2))
    if dot(edge_dir,edge_dir)<=_EPS:
        return []
    t1=norm(cross(n1,edge_dir))
    if dot(t1,t1)<=_EPS:
        return []
    if dot(n2,t1)>0.0:
        t1=mul(t1,-1.0)
    if finish_type=="Chamfer":
        n_mid=norm(add(n1,n2))
        if dot(n_mid,n_mid)<=_EPS:
            return []
        q1=add(p,mul(t1,float(size)))
        dc=dot(n_mid,q1)
        return [(n_mid,dc,style)]
    if finish_type=="Fillet":
        seg=max(2,int(segments))
        r=float(size)
        half_alpha=0.5*angle_rad
        tan_ha=math.tan(half_alpha)
        if tan_ha<=_EPS:
            return []
        d_tan=r*tan_ha
        q1=add(p,mul(t1,d_tan))
        centre=add(q1,mul(n1,-r))
        u=n1
        v=norm(sub(n2,mul(n1,dot(n1,n2))))
        if dot(v,v)<=_EPS:
            return []
        planes=[]
        for k in range(seg):
            phi=((k+0.5)/float(seg))*angle_rad
            nk=norm(add(mul(u,math.cos(phi)),mul(v,math.sin(phi))))
            dk=dot(nk,centre)+r
            planes.append((nk,dk,style))
        return planes
    return []

def _outward_fillet_convex(faces,radius,segments=4):
    """Expand a convex solid with an outward (negative) fillet.

    The rounded offset is intersected from its supporting tangent planes:
    every original face moves out by r, every convex edge gets rounded
    tangent strips and every vertex a matching cap.  Clipping a bounding
    box by those half-spaces keeps the result strictly convex, manifold
    and free of inside-out corner facets that a hand-built sphere patch
    would produce.
    """
    r=float(radius)
    if r<=_EPS or not faces:
        return None,"invalid-size"
    src=list(faces)
    if signed_volume(src)<0:
        src=[_reversed_face(f) for f in src]
    normals=[]; rings=[]; styles=[]
    for face in src:
        n=_poly_normal(face)
        if dot(n,n)<=_EPS:
            return None,"non-convex"
        poly=_dedupe_poly(face)
        if len(poly)<3:
            return None,"non-convex"
        normals.append(n); rings.append(poly); styles.append(_style_of(face))
    edge_map={}
    vert_index={}
    verts=[]
    for fi,poly in enumerate(rings):
        for a,b in zip(poly,poly[1:]+poly[:1]):
            ka,kb=_key(a),_key(b)
            if ka==kb: continue
            ek=tuple(sorted((ka,kb)))
            edge_map.setdefault(ek,[]).append(fi)
            for k,p in ((ka,a),(kb,b)):
                if k not in vert_index:
                    vert_index[k]=len(verts); verts.append(p)
    for items in edge_map.values():
        if len(items)!=2:
            return None,"non-manifold"
    seg=max(2,int(segments))
    def support(u):
        return max(dot(u,v) for v in verts)
    planes=[]; seen=set()
    def add_plane(u,style,offset):
        n=norm(u)
        if dot(n,n)<=_EPS: return
        d=offset(n)
        key=(round(n[0],6),round(n[1],6),round(n[2],6),round(d,6))
        if key in seen: return
        seen.add(key); planes.append((n,d,style))
    def support_offset(u):
        return support(u)+r
    # Shifted original faces.
    for fi,n in enumerate(normals):
        add_plane(n,styles[fi],support_offset)
    # Rounded edge strips: tangent directions between adjacent face normals.
    for ek,items in edge_map.items():
        fi,fj=items
        ni=normals[fi]; nj=normals[fj]
        for k in range(1,seg):
            u=_slerp_unit(ni,nj,k/float(seg))
            add_plane(u,styles[fi],support_offset)
    # Vertex caps: one central tangent plane plus slight blends around it.
    vertex_faces={}
    for fi,poly in enumerate(rings):
        for p in poly:
            vertex_faces.setdefault(_key(p),set()).add(fi)
    for vk,fs in vertex_faces.items():
        if len(fs)<3: continue
        ns=[normals[fi] for fi in sorted(fs)]
        s=(0.0,0.0,0.0)
        for n in ns: s=add(s,n)
        if dot(s,s)<=_EPS: continue
        centre=norm(s)
        style=styles[min(fs)]
        add_plane(centre,style,support_offset)
        for n in ns:
            u=add(mul(centre,2.0),n)
            if dot(u,u)>_EPS:
                add_plane(u,style,support_offset)
    # Bounding box that contains the offset body.
    xs=[v[0] for v in verts]; ys=[v[1] for v in verts]; zs=[v[2] for v in verts]
    pad=r+1e-4
    x0,x1=min(xs)-pad,max(xs)+pad
    y0,y1=min(ys)-pad,max(ys)+pad
    z0,z1=min(zs)-pad,max(zs)+pad
    box=[
        [(x0,y0,z0),(x0,y1,z0),(x1,y1,z0),(x1,y0,z0)],
        [(x0,y0,z1),(x1,y0,z1),(x1,y1,z1),(x0,y1,z1)],
        [(x0,y0,z0),(x1,y0,z0),(x1,y0,z1),(x0,y0,z1)],
        [(x1,y1,z0),(x0,y1,z0),(x0,y1,z1),(x1,y1,z1)],
        [(x1,y0,z0),(x1,y1,z0),(x1,y1,z1),(x1,y0,z1)],
        [(x0,y1,z0),(x0,y0,z0),(x0,y0,z1),(x0,y1,z1)],
    ]
    result=[_Face(pts,styles[0]) for pts in box]
    for n,d,style in planes:
        result=clip_solid(result,n,d,True,cap_style=style)
        if not result:
            return None,"invalid-size"
    result=_weld_faces(result)
    result=[f for f in result if len(f)>=3 and _poly_area(f)>1e-12]
    if not result or not _is_manifold(result):
        return None,"non-manifold"
    if signed_volume(result)<0:
        result=[_reversed_face(f) for f in result]
    return result,"ok"

def _outward_offset_convex(faces,finish_type,radius,segments=4):
    """Expand a convex solid outwards: the negative-size finish.

    Each face moves out by the radius; every convex edge gets a rounded
    cylindrical strip (Fillet, or a flat bevel strip for Chamfer) and every
    vertex gets a matching spherical/chamfer cap.  The result is exact
    Minkowski-style expansion with no self-intersection for a convex solid.
    """
    r=float(radius)
    if r<=_EPS or not faces:
        return None,"invalid-size"
    src=list(faces)
    if signed_volume(src)<0:
        src=[_reversed_face(f) for f in src]
    normals=[]
    rings=[]
    styles=[]
    for face in src:
        n=_poly_normal(face)
        if dot(n,n)<=_EPS:
            return None,"non-convex"
        rings.append(_dedupe_poly(face))
        normals.append(n)
        styles.append(_style_of(face))
    nf=len(src)
    # Map every undirected edge to its two incident faces.
    edge_map={}
    for fi,poly in enumerate(rings):
        if len(poly)<3:
            return None,"non-convex"
        for a,b in zip(poly,poly[1:]+poly[:1]):
            ka,kb=_key(a),_key(b)
            if ka==kb: continue
            ek=tuple(sorted((ka,kb)))
            edge_map.setdefault(ek,[]).append((fi,a,b))
    for items in edge_map.values():
        if len(items)!=2:
            return None,"non-manifold"
    rounded=(finish_type=="Fillet")
    seg=max(2,int(segments)) if rounded else 1
    faces_out=[]
    # Shifted copies of the original faces.
    for fi,poly in enumerate(rings):
        n=normals[fi]
        pts=[add(p,mul(n,r)) for p in poly]
        if len(pts)>=3 and _poly_area(pts)>1e-12:
            faces_out.append(_Face(pts,styles[fi]))
    # Rounded / bevelled strips along every original edge.
    for items in edge_map.values():
        (fi,a,b),(fj,_a2,_b2)=items
        ni=normals[fi]; nj=normals[fj]
        dirs=[]
        for k in range(seg+1):
            if rounded:
                if k==0: d=ni
                elif k==seg: d=nj
                else: d=_slerp_unit(ni,nj,k/float(seg))
            else:
                d=ni if k==0 else nj
            dirs.append(d)
        style=styles[fi]
        for k in range(seg):
            d0=dirs[k]; d1=dirs[k+1]
            p00=add(a,mul(d0,r)); p10=add(b,mul(d0,r))
            p01=add(a,mul(d1,r)); p11=add(b,mul(d1,r))
            quad=[p00,p10,p11,p01]
            if _poly_area(quad)>1e-12:
                faces_out.append(_Face(quad,style))
    # Vertex caps: fan around the sum of the incident face normals.
    vertex_faces={}
    vertex_pos={}
    for fi,poly in enumerate(rings):
        for p in poly:
            k=_key(p)
            vertex_pos.setdefault(k,p)
            vertex_faces.setdefault(k,{})[fi]=True
    for vk,faces_at in vertex_faces.items():
        if len(faces_at)<3: continue
        v=vertex_pos[vk]
        adj={fi:[] for fi in faces_at}
        for ek,items in edge_map.items():
            if vk!=ek[0] and vk!=ek[1]: continue
            fi=items[0][0]; fj=items[1][0]
            if fi in adj and fj in adj:
                adj[fi].append(fj); adj[fj].append(fi)
        start=next(iter(faces_at))
        cycle=[start]
        prev=None; cur=start
        for _step in range(len(faces_at)+2):
            nbs=adj.get(cur,[])
            if not nbs: break
            nxt=nbs[0] if nbs[0]!=prev else (nbs[1] if len(nbs)>1 else None)
            if nxt is None or nxt==start:
                break
            if nxt in cycle:
                break
            cycle.append(nxt); prev,cur=cur,nxt
        if len(cycle)!=len(faces_at):
            continue
        boundary=[]
        m=len(cycle)
        for idx in range(m):
            fi=cycle[idx]; fj=cycle[(idx+1)%m]
            ni=normals[fi]; nj=normals[fj]
            if rounded:
                for k in range(seg):
                    if k==0: d=ni
                    else: d=_slerp_unit(ni,nj,k/float(seg))
                    boundary.append(add(v,mul(d,r)))
            else:
                boundary.append(add(v,mul(ni,r)))
        if len(boundary)<3: continue
        if rounded:
            s=(0.0,0.0,0.0)
            for fi in cycle: s=add(s,normals[fi])
            if dot(s,s)<=_EPS:
                s=(0.0,0.0,0.0)
                for fi in cycle: s=add(s,normals[fi])
            ln=vlen(s)
            centre=add(v,mul(norm(s),r)) if ln>_EPS else centroid(boundary)
        else:
            centre=(0.0,0.0,0.0)
            for p in boundary: centre=add(centre,p)
            centre=mul(centre,1.0/len(boundary))
        style=styles[cycle[0]]
        for k in range(len(boundary)):
            tri=[centre,boundary[k],boundary[(k+1)%len(boundary)]]
            if _poly_area(tri)>1e-12:
                faces_out.append(_Face(tri,style))
    if not faces_out:
        return None,"invalid-size"
    # Orient every face outward relative to an interior point.
    all_pts=[p for face in faces_out for p in face]
    if not all_pts:
        return None,"invalid-size"
    centre=(0.0,0.0,0.0)
    for p in all_pts: centre=add(centre,p)
    centre=mul(centre,1.0/len(all_pts))
    oriented=[]
    for face in faces_out:
        n=_poly_normal(face)
        if dot(n,n)<=_EPS: continue
        fc=centroid(face)
        if dot(n,sub(fc,centre))<0:
            face=_reversed_face(face)
        oriented.append(face)
    result=_weld_faces(oriented)
    result=[f for f in result if len(f)>=3 and _poly_area(f)>1e-12]
    if not result or not _is_manifold(result):
        return None,"non-manifold"
    if signed_volume(result)<0:
        result=[_reversed_face(f) for f in result]
    return result,"ok"

def _detect_convex_seams(faces,min_angle_deg=15.0):
    """Find convex sharp seam edges on a closed manifold mesh.

    Mirror of _detect_concave_seams: returns edge dicts where moving into
    face 1 goes behind plane 2 (dot(n2, t1) < 0 and dot(n1, t2) < 0).
    """
    if signed_volume(faces)<0:
        faces=[_reversed_face(f) for f in faces]
    edge_map={}
    for fi,face in enumerate(faces):
        n=_poly_normal(face)
        if dot(n,n)<=_EPS: continue
        style=_style_of(face)
        for raw in _face_rings(face):
            poly=_dedupe_poly(raw)
            if len(poly)<3: continue
            c=centroid(poly)
            for a,b in zip(poly,poly[1:]+poly[:1]):
                ka,kb=_key(a),_key(b)
                if ka==kb: continue
                ek=tuple(sorted((ka,kb)))
                edge_map.setdefault(ek,[]).append((a,b,n,c,style,fi))
    min_rad=math.radians(max(0.5,min(179.0,float(min_angle_deg))))
    seams=[]
    for items in edge_map.values():
        if len(items)!=2: continue
        (a1,b1,n1,c1,s1,fi1),(a2,b2,n2,c2,s2,fi2)=items
        length=vlen(sub(b1,a1))
        if length<=1e-6: continue
        cos_ang=max(-1.0,min(1.0,dot(n1,n2)))
        angle_rad=math.acos(cos_ang)
        if angle_rad<min_rad or angle_rad>math.radians(179.5):
            continue
        t1=_inward_face_dir(a1,b1,n1,c1)
        t2=_inward_face_dir(a2,b2,n2,c2)
        if t1 is None or t2 is None:
            continue
        # Convex edge: moving into face 1 goes behind plane 2.
        if dot(n2,t1)<-1e-4 and dot(n1,t2)<-1e-4:
            seams.append({
                "p0":a1,"p1":b1,"length":length,
                "n1":n1,"n2":n2,"t1":t1,"t2":t2,
                "angle_rad":angle_rad,"style":s1 or s2,
                "style1":s1,"style2":s2,
                "f1":fi1,"f2":fi2,
            })
    return seams

def _identify_cap_wall_loops(faces,min_angle_deg=15.0):
    """Detect closed convex rim loops separating a single flat cap face
    from a ring of lateral wall faces (e.g. cylinder/prism intersected with a box).

    Groups seams per candidate cap face first so shallow vertical seams
    between adjacent cylinder facets (which can equal min_angle_deg on
    24-sided cylinders) never branch into or break the cap rim loops.

    Returns list of (cap_face_index, oriented_chain) where side 1 is always
    the flat cap face and side 2 is the lateral wall face.
    """
    seams=_detect_convex_seams(faces,min_angle_deg=min_angle_deg)
    if not seams:
        return []
    by_face={}
    for s in seams:
        by_face.setdefault(s["f1"],[]).append(dict(s))
        sw=dict(s)
        sw["n1"],sw["n2"]=s["n2"],s["n1"]
        sw["t1"],sw["t2"]=s["t2"],s["t1"]
        sw["f1"],sw["f2"]=s["f2"],s["f1"]
        sw["style1"],sw["style2"]=s.get("style2"),s.get("style1")
        by_face.setdefault(s["f2"],[]).append(sw)
    candidates=[]
    for ci,f_seams in by_face.items():
        wall_set={s["f2"] for s in f_seams}
        if len(wall_set)<5:
            continue
        chains=_chain_concave_seams(f_seams)
        if len(chains)!=1:
            continue
        chain,closed=chains[0]
        if not closed or len(chain)<5:
            continue
        cap_edge_count=len(_dedupe_poly(faces[ci]))
        if len(chain)!=cap_edge_count:
            continue
        avg_ang=sum(s["angle_rad"] for s in chain)/float(len(chain))
        if avg_ang<math.radians(30.0):
            continue
        candidates.append((ci,chain,wall_set))
    if not candidates:
        return []
    cap_faces={ci for ci,_ch,_ws in candidates}
    filtered=[]
    for ci,ch,ws in candidates:
        if ws & cap_faces:
            continue
        filtered.append((ci,ch,ws))
    if not filtered:
        return []
    used_edges=set()
    result=[]
    for ci,ch,ws in filtered:
        edge_keys=[tuple(sorted((_key(s["p0"]),_key(s["p1"])))) for s in ch]
        if any(ek in used_edges for ek in edge_keys):
            return []
        used_edges.update(edge_keys)
        result.append((ci,ch))
    return result

def _outward_spool_flare(faces,finish_type,radius,segments=4,min_angle_deg=15.0):
    """Expand a cylinder/prism-like convex solid like a spool (carretel) when
    using a negative finish size.

    Builds ONE single clean, watertight, manifold solid with zero internal
    faces:
      - each flat cap face stays coplanar and expands radially outward;
      - each lateral wall face shortens cleanly back to the tangent line;
      - smooth concave fillet arcs (or straight bevels for Chamfer) connect
        each shortened wall directly to its expanded cap plane.
    """
    r=float(radius)
    if r<=_EPS or not faces:
        return None,"invalid-size"
    src=list(faces)
    if signed_volume(src)<0:
        src=[_reversed_face(f) for f in src]
    loops=_identify_cap_wall_loops(src,min_angle_deg=min_angle_deg)
    if not loops:
        return None,"no-rim"
    wall_touch={}
    for ci,chain in loops:
        for s in chain:
            wall_touch.setdefault(s["f2"],set()).add(ci)
    seg=max(2,int(segments))
    cap_indices={ci for ci,_ch in loops}
    # Map (face_index, vertex_key) -> new q_wall point so lateral walls shorten
    # cleanly without leaving any T-junctions or internal faces.
    wall_vertex_remap={}
    new_faces=[]
    for ci,chain in loops:
        max_dist=None
        for s in chain:
            wf=s["f2"]
            t_wall=s["t2"]
            v0=s["p0"]
            wall_poly=_all_face_points(src[wf])
            if not wall_poly:
                continue
            span=max(dot(sub(p,v0),t_wall) for p in wall_poly)
            if span<=1e-6:
                continue
            share=0.5 if len(wall_touch.get(wf,()))>=2 else 0.98
            avail=span*share
            if max_dist is None or avail<max_dist:
                max_dist=avail
        n_edges=len(chain)
        cap_style=_style_of(src[ci])
        cap_normal=_poly_normal(src[ci])
        wall_style=chain[0].get("style2") or cap_style
        q_caps=[]
        q_walls=[]
        arcs=[]
        for i in range(n_edges):
            s_prev=chain[(i-1)%n_edges]
            s_next=chain[i]
            v=s_next["p0"]
            d_out_prev=mul(s_prev["t1"],-1.0)
            d_out_next=mul(s_next["t1"],-1.0)
            d_out_sum=add(d_out_prev,d_out_next)
            d_out=norm(d_out_sum) if vlen(d_out_sum)>_EPS else d_out_next
            c_out=max(0.35,min(1.0,dot(d_out,d_out_next)))
            miter_out=1.0/c_out
            t_wall_sum=add(s_prev["t2"],s_next["t2"])
            t_wall=norm(t_wall_sum) if vlen(t_wall_sum)>_EPS else s_next["t2"]
            c_wall=max(0.35,min(1.0,dot(t_wall,s_next["t2"])))
            miter_wall=1.0/c_wall
            angle_rad=0.5*(s_prev["angle_rad"]+s_next["angle_rad"])
            if finish_type=="Chamfer":
                d_tan=r
            else:
                gamma=max(0.05,min(math.pi-0.05,math.pi-angle_rad))
                half_g=0.5*gamma
                tan_hg=math.tan(half_g)
                if tan_hg<=1e-5:
                    return None,"no-rim"
                d_tan=r/tan_hg
            if max_dist is not None and d_tan>max_dist:
                d_tan=max_dist
            if d_tan<=_EPS:
                return None,"no-rim"
            q_cap=add(v,mul(d_out,d_tan*miter_out))
            q_wall=add(v,mul(t_wall,d_tan*miter_wall))
            q_caps.append(q_cap)
            q_walls.append(q_wall)
            vk=_key(v)
            wall_vertex_remap[(s_prev["f2"],vk)]=q_wall
            wall_vertex_remap[(s_next["f2"],vk)]=q_wall
            if finish_type=="Chamfer":
                arcs.append([q_wall,q_cap])
            else:
                half_g=0.5*max(0.05,min(math.pi-0.05,math.pi-angle_rad))
                w=math.cos(half_g)
                arcs.append([_rational_quad_bezier(q_wall,v,q_cap,k/float(seg),w) for k in range(seg+1)])
        # Expanded flat cap face (keep exact outward normal of original cap).
        cap_poly=list(q_caps)
        if dot(_poly_normal(cap_poly),cap_normal)<0:
            cap_poly.reverse()
        new_faces.append(_Face(cap_poly,cap_style))
        # Outer flare skirt / concave fillet quads oriented outward.
        m_arc=len(arcs[0])
        # Determine outward direction for each strip using average wall outward normal.
        for i in range(n_edges):
            a_i=arcs[i]
            a_j=arcs[(i+1)%n_edges]
            w_n=chain[i]["n2"]
            for k in range(m_arc-1):
                quad=[a_i[k],a_j[k],a_j[k+1],a_i[k+1]]
                if len(_dedupe_poly(quad))>=3 and _poly_area(quad)>1e-10:
                    out_hint=sub(w_n,cap_normal)
                    if dot(_poly_normal(quad),out_hint)<0:
                        quad.reverse()
                    new_faces.append(_Face(quad,wall_style))
    # Add untouched faces and shortened lateral wall faces.
    for fi,face in enumerate(src):
        if fi in cap_indices:
            continue
        style=_style_of(face)
        pts=[]
        for p in _dedupe_poly(face):
            pts.append(wall_vertex_remap.get((fi,_key(p)),p))
        pts=_dedupe_poly(pts)
        if len(pts)>=3 and _poly_area(pts)>1e-10:
            orig_n=_poly_normal(face)
            if dot(_poly_normal(pts),orig_n)<0:
                pts.reverse()
            new_faces.append(_Face(pts,style))
    result=_weld_faces(new_faces)
    result=[f for f in result if len(f)>=3 and _poly_area(f)>1e-10]
    if not result or abs(signed_volume(result))<=_EPS:
        return None,"no-rim"
    if signed_volume(result)<0:
        result=[_reversed_face(f) for f in result]
    if not _is_manifold(result):
        return None,"non-manifold"
    return result,"ok"

def _identify_hole_wall_loops(faces,min_angle_deg=15.0):
    """Detect closed convex rim loops where a flat face's hole ring meets
    a cylindrical/prismatic inner tunnel wall (e.g. Box - Cylinder).

    Returns list of (cap_face_index, hole_index, oriented_chain) where
    side 1 is always the flat box face (t1 points radially outward into the
    solid box material, away from the hole) and side 2 is the inner tunnel
    wall face (t2 points along the tunnel into the box).
    """
    seams=_detect_convex_seams(faces,min_angle_deg=min_angle_deg)
    if not seams:
        return []
    # Index seams oriented so each candidate face sits on side 1.
    by_face={}
    for s in seams:
        by_face.setdefault(s["f1"],[]).append(dict(s))
        sw=dict(s)
        sw["n1"],sw["n2"]=s["n2"],s["n1"]
        sw["t1"],sw["t2"]=s["t2"],s["t1"]
        sw["f1"],sw["f2"]=s["f2"],s["f1"]
        sw["style1"],sw["style2"]=s.get("style2"),s.get("style1")
        by_face.setdefault(s["f2"],[]).append(sw)
    results=[]
    for ci,face in enumerate(faces):
        holes=_face_holes(face)
        if not holes:
            continue
        f_seams=by_face.get(ci)
        if not f_seams:
            continue
        for hi,hole in enumerate(holes):
            h_ring=_dedupe_poly(hole)
            if len(h_ring)<5:
                continue
            h_keys={_key(p) for p in h_ring}
            h_seams=[s for s in f_seams
                     if _key(s["p0"]) in h_keys and _key(s["p1"]) in h_keys]
            if len(h_seams)!=len(h_ring):
                continue
            wall_set={s["f2"] for s in h_seams}
            if len(wall_set)<5:
                continue
            chains=_chain_concave_seams(h_seams)
            if len(chains)!=1:
                continue
            chain,closed=chains[0]
            if not closed or len(chain)!=len(h_ring):
                continue
            avg_ang=sum(s["angle_rad"] for s in chain)/float(len(chain))
            if avg_ang<math.radians(30.0):
                continue
            results.append((ci,hi,chain))
    return results

def _subtract_spool_excavation(faces,finish_type,radius,segments=4,min_angle_deg=15.0):
    """Carve a spool-shaped (carretel) excavation around cylindrical/prismatic
    through-hole rims on a non-convex solid (e.g. Box - Cylinder) when using a
    negative finish size.

    Builds ONE single clean, watertight, manifold solid with zero internal
    faces:
      - each box face's hole ring widens radially outward in the same plane;
      - each inner tunnel wall face shortens cleanly back to the tangent line;
      - smooth concave fillet arcs (or straight bevels for Chamfer) flare
        from the shortened tunnel wall directly to the widened hole opening.
    """
    r=float(radius)
    if r<=_EPS or not faces:
        return None,"invalid-size"
    src=list(faces)
    if signed_volume(src)<0:
        src=[_reversed_face(f) for f in src]
    loops=_identify_hole_wall_loops(src,min_angle_deg=min_angle_deg)
    if not loops:
        return None,"no-hole-rim"
    wall_touch={}
    for ci,hi,chain in loops:
        for s in chain:
            wall_touch.setdefault(s["f2"],set()).add((ci,hi))
    seg=max(2,int(segments))
    # Map (face_index, vertex_key) -> new q_wall on the inner tunnel wall.
    wall_vertex_remap={}
    # Map (cap_face_index, hole_index) -> widened hole polygon.
    hole_remap={}
    new_flare_faces=[]
    for ci,hi,chain in loops:
        max_dist=None
        for s in chain:
            wf=s["f2"]
            t_wall=s["t2"]
            v0=s["p0"]
            wall_poly=_all_face_points(src[wf])
            if not wall_poly:
                continue
            span=max(dot(sub(p,v0),t_wall) for p in wall_poly)
            if span<=1e-6:
                continue
            share=0.5 if len(wall_touch.get(wf,()))>=2 else 0.98
            avail=span*share
            if max_dist is None or avail<max_dist:
                max_dist=avail
        # Also keep the widened hole inside the outer box face boundary.
        cap_face=src[ci]
        cap_normal=_poly_normal(cap_face)
        u,v_ax=_plane_basis(cap_normal)
        outer_ring=_dedupe_poly(cap_face)
        outer_edges=[]
        for a,b in zip(outer_ring,outer_ring[1:]+outer_ring[:1]):
            inward=_inward_face_dir(a,b,cap_normal)
            if inward is not None:
                outer_edges.append((a,inward))
        n_edges=len(chain)
        cap_style=_style_of(cap_face)
        wall_style=chain[0].get("style2") or cap_style
        # First compute safe d_tan clamped against both wall height & box face edge.
        safe_d_cap=None
        for i in range(n_edges):
            s_prev=chain[(i-1)%n_edges]
            s_next=chain[i]
            v=s_next["p0"]
            d_out_sum=add(s_prev["t1"],s_next["t1"])
            d_out=norm(d_out_sum) if vlen(d_out_sum)>_EPS else s_next["t1"]
            c_out=max(0.35,min(1.0,dot(d_out,s_next["t1"])))
            miter_out=1.0/c_out
            for ea,ein in outer_edges:
                margin=dot(sub(v,ea),ein)
                rate=dot(d_out,ein)*miter_out
                if rate<-1e-6 and margin>0.0:
                    lim=(margin*0.95)/(-rate)
                    if safe_d_cap is None or lim<safe_d_cap:
                        safe_d_cap=lim
        q_caps=[]
        arcs=[]
        for i in range(n_edges):
            s_prev=chain[(i-1)%n_edges]
            s_next=chain[i]
            v=s_next["p0"]
            # For a hole ring in CCW outward box face, t1 already points radially
            # outward into the solid box material (away from the hole).
            d_out_sum=add(s_prev["t1"],s_next["t1"])
            d_out=norm(d_out_sum) if vlen(d_out_sum)>_EPS else s_next["t1"]
            c_out=max(0.35,min(1.0,dot(d_out,s_next["t1"])))
            miter_out=1.0/c_out
            t_wall_sum=add(s_prev["t2"],s_next["t2"])
            t_wall=norm(t_wall_sum) if vlen(t_wall_sum)>_EPS else s_next["t2"]
            c_wall=max(0.35,min(1.0,dot(t_wall,s_next["t2"])))
            miter_wall=1.0/c_wall
            angle_rad=0.5*(s_prev["angle_rad"]+s_next["angle_rad"])
            if finish_type=="Chamfer":
                d_tan=r
            else:
                gamma=max(0.05,min(math.pi-0.05,math.pi-angle_rad))
                half_g=0.5*gamma
                tan_hg=math.tan(half_g)
                if tan_hg<=1e-5:
                    return None,"no-hole-rim"
                d_tan=r/tan_hg
            if max_dist is not None and d_tan>max_dist:
                d_tan=max_dist
            if safe_d_cap is not None and d_tan>safe_d_cap:
                d_tan=safe_d_cap
            if d_tan<=_EPS:
                return None,"no-hole-rim"
            q_cap=add(v,mul(d_out,d_tan*miter_out))
            q_wall=add(v,mul(t_wall,d_tan*miter_wall))
            q_caps.append(q_cap)
            vk=_key(v)
            wall_vertex_remap[(s_prev["f2"],vk)]=q_wall
            wall_vertex_remap[(s_next["f2"],vk)]=q_wall
            if finish_type=="Chamfer":
                arcs.append([q_wall,q_cap])
            else:
                half_g=0.5*max(0.05,min(math.pi-0.05,math.pi-angle_rad))
                w=math.cos(half_g)
                arcs.append([_rational_quad_bezier(q_wall,v,q_cap,k/float(seg),w) for k in range(seg+1)])
        # Keep hole ring CW relative to cap_normal.
        widened=list(q_caps)
        if _signed_area_2d(widened,u,v_ax)>0:
            widened.reverse()
        hole_remap[(ci,hi)]=widened
        # Flare quads oriented strictly into the hole cavity (w_n + cap_normal).
        m_arc=len(arcs[0])
        for i in range(n_edges):
            a_i=arcs[i]
            a_j=arcs[(i+1)%n_edges]
            w_n=chain[i]["n2"]
            out_hint=add(w_n,cap_normal)
            for k in range(m_arc-1):
                quad=[a_i[k],a_j[k],a_j[k+1],a_i[k+1]]
                if len(_dedupe_poly(quad))>=3 and _poly_area(quad)>1e-10:
                    if dot(_poly_normal(quad),out_hint)<0:
                        quad.reverse()
                    new_flare_faces.append(_Face(quad,wall_style))
    out_faces=[]
    for fi,face in enumerate(src):
        style=_style_of(face)
        pts=[]
        for p in _dedupe_poly(face):
            pts.append(wall_vertex_remap.get((fi,_key(p)),p))
        pts=_dedupe_poly(pts)
        if len(pts)<3 or _poly_area(pts)<=1e-10:
            continue
        orig_n=_poly_normal(face)
        if dot(_poly_normal(pts),orig_n)<0:
            pts.reverse()
        nf=_Face(pts,style)
        for hi,hole in enumerate(_face_holes(face)):
            if (fi,hi) in hole_remap:
                nf.holes.append(hole_remap[(fi,hi)])
            else:
                nf.holes.append(list(hole))
        out_faces.append(nf)
    out_faces.extend(new_flare_faces)
    result=_weld_faces(out_faces)
    result=[f for f in result if len(f)>=3 and _poly_area(f)>1e-10]
    if not result or abs(signed_volume(result))<=_EPS:
        return None,"no-hole-rim"
    if signed_volume(result)<0:
        result=[_reversed_face(f) for f in result]
    if not _is_manifold(result):
        return None,"non-manifold"
    return result,"ok"

def apply_finish(faces,finish_type,size,segments=4,min_angle_deg=15.0):
    """Apply exact Chamfer or Fillet half-space clipping to a convex solid."""
    if not faces or finish_type in (None,"","None"):
        return faces,"none"
    try:
        size=float(size)
    except Exception:
        return None,"invalid-size"
    if abs(size)<=_EPS:
        return None,"invalid-size"
    if not _faces_is_convex(faces):
        return None,"non-convex"
    if size<0.0:
        flare,fst=_outward_spool_flare(
            faces,finish_type,-size,segments=segments,min_angle_deg=min_angle_deg)
        if fst=="ok" and flare:
            return flare,"ok"
        if finish_type=="Fillet":
            return _outward_fillet_convex(faces,-size,segments=segments)
        return _outward_offset_convex(faces,finish_type,-size,segments=segments)
    edges=_sharp_edges_info(faces,min_angle_deg=min_angle_deg)
    if not edges:
        return faces,"ok"
    planes=[]
    seen=set()
    for n1,_d1,n2,_d2,p,angle_rad,style in edges:
        for pn,pd,pstyle in _bevel_planes_for_edge(
                n1,n2,p,angle_rad,finish_type,size,segments,style):
            key=(round(pn[0],5),round(pn[1],5),round(pn[2],5),round(pd,5))
            if key in seen: continue
            seen.add(key)
            planes.append((pn,pd,pstyle))
    result=list(faces)
    if signed_volume(result)<0:
        result=[_reversed_face(f) for f in result]
    for pn,pd,pstyle in planes:
        # clip_solid already rejects zero-volume results and returns a
        # positively oriented solid, so no second volume scan is needed.
        result=clip_solid(result,pn,pd,True,cap_style=pstyle)
        if not result:
            return None,"too-large"
    result=_split_t_junctions(_merge_coplanar(_weld_faces(result)))
    result=[f for f in result if len(f)>=3 and _poly_area(f)>1e-10]
    if not result or abs(signed_volume(result))<=_EPS:
        return None,"too-large"
    if signed_volume(result)<0:
        result=[_reversed_face(f) for f in result]
    return result,"ok"

def _weld_coords(faces,tol=None):
    """Return a dict mapping each coordinate tuple to a welded representative.

    Vertices read from the scene are float32; clipping rotated solids can
    leave the same geometric vertex computed from different faces a few
    1e-7 apart. The round(7) key then treated them as distinct, producing
    micro edges and non-manifold fillets after rotation. Union-find over a
    spatial grid merges those duplicates consistently.
    """
    pts=[]; seen=set()
    scale=1.0
    for f in faces:
        for p in _all_face_points(f):
            t=(float(p[0]),float(p[1]),float(p[2]))
            if t not in seen:
                seen.add(t); pts.append(t)
            for c in t:
                a=abs(c)
                if a>scale: scale=a
    if len(pts)<2:
        return {p:p for p in pts}
    if tol is None:
        tol=max(1e-7,2e-6*scale)
    parent=list(range(len(pts)))
    def find(x):
        while parent[x]!=x:
            parent[x]=parent[parent[x]]; x=parent[x]
        return x
    def union(a,b):
        ra,rb=find(a),find(b)
        if ra!=rb: parent[rb]=ra
    cell=max(tol,1e-12)
    grid={}
    for i,p in enumerate(pts):
        cx=math.floor(p[0]/cell); cy=math.floor(p[1]/cell); cz=math.floor(p[2]/cell)
        for dx in (-1,0,1):
            for dy in (-1,0,1):
                for dz in (-1,0,1):
                    for j in grid.get((cx+dx,cy+dy,cz+dz),()):
                        q=pts[j]
                        if (abs(p[0]-q[0])<=tol and abs(p[1]-q[1])<=tol
                                and abs(p[2]-q[2])<=tol):
                            union(i,j)
        grid.setdefault((cx,cy,cz),[]).append(i)
    rep={}; mapping={}
    for i,p in enumerate(pts):
        r=find(i)
        if r not in rep: rep[r]=p
        mapping[p]=rep[r]
    return mapping

def _apply_weld(faces,mapping):
    def weld_ring(ring):
        poly=[]
        for p in ring:
            t=(float(p[0]),float(p[1]),float(p[2]))
            q=mapping.get(t,t)
            if not poly or q!=poly[-1]:
                poly.append(q)
        if len(poly)>1 and poly[0]==poly[-1]:
            poly.pop()
        return poly
    out=[]
    for f in faces:
        poly=weld_ring(f)
        if len(poly)<3 or _poly_area(poly)<=1e-10:
            continue
        nf=_Face(poly,_style_of(f))
        for h in _face_holes(f):
            hw=weld_ring(h)
            if len(hw)>=3 and _poly_area(hw)>1e-10:
                nf.holes.append(hw)
        out.append(nf)
    return out

def _weld_faces(faces,tol=None):
    if not faces: return faces
    return _apply_weld(faces,_weld_coords(faces,tol))

def _inward_face_dir(edge_a,edge_b,face_normal,_face_centroid=None):
    """Unit vector in the face plane perpendicular to directed edge (a->b).

    For a CCW outward-oriented polygon with unit normal n, cross(n, b - a)
    always points strictly into the face interior -- even for C-shaped or
    pierced faces where the centroid lies outside the face or inside a hole.
    """
    ed=norm(sub(edge_b,edge_a))
    if dot(ed,ed)<=_EPS:
        return None
    perp=norm(cross(face_normal,ed))
    if dot(perp,perp)<=_EPS:
        return None
    return perp

def _detect_concave_seams(faces,min_angle_deg=15.0):
    """Find concave seam edges (engastes) on a closed manifold mesh.

    Returns list of dicts with edge endpoints, adjacent outward normals,
    in-plane directions pointing away from the seam into each face,
    dihedral angle and source style.
    """
    if signed_volume(faces)<0:
        faces=[_reversed_face(f) for f in faces]
    edge_map={}
    for fi,face in enumerate(faces):
        n=_poly_normal(face)
        if dot(n,n)<=_EPS: continue
        style=_style_of(face)
        for raw in _face_rings(face):
            poly=_dedupe_poly(raw)
            if len(poly)<3: continue
            c=centroid(poly)
            for a,b in zip(poly,poly[1:]+poly[:1]):
                ka,kb=_key(a),_key(b)
                if ka==kb: continue
                ek=tuple(sorted((ka,kb)))
                edge_map.setdefault(ek,[]).append((a,b,n,c,style,fi))
    min_rad=math.radians(max(0.5,min(179.0,float(min_angle_deg))))
    seams=[]
    for items in edge_map.values():
        if len(items)!=2: continue
        (a1,b1,n1,c1,s1,fi1),(a2,b2,n2,c2,s2,fi2)=items
        length=vlen(sub(b1,a1))
        if length<=1e-6: continue
        cos_ang=max(-1.0,min(1.0,dot(n1,n2)))
        angle_rad=math.acos(cos_ang)
        if angle_rad<min_rad or angle_rad>math.radians(179.5):
            continue
        t1=_inward_face_dir(a1,b1,n1,c1)
        t2=_inward_face_dir(a2,b2,n2,c2)
        if t1 is None or t2 is None:
            continue
        # Concave edge: moving into face 1 goes outside (in front of) plane 2.
        if dot(n2,t1)>1e-4 and dot(n1,t2)>1e-4:
            seams.append({
                "p0":a1,"p1":b1,"length":length,
                "n1":n1,"n2":n2,"t1":t1,"t2":t2,
                "angle_rad":angle_rad,"style":s1 or s2,
                "f1":fi1,"f2":fi2,
            })
    return seams

def _slerp_unit(u,w,t):
    cos_a=max(-1.0,min(1.0,dot(u,w)))
    omega=math.acos(cos_a)
    if omega<1e-6:
        return norm(add(mul(u,1.0-t),mul(w,t)))
    s=math.sin(omega)
    return norm(add(mul(u,math.sin((1.0-t)*omega)/s),
                    mul(w,math.sin(t*omega)/s)))

def _rational_quad_bezier(p0,p1,p2,t,w):
    """Exact rational quadratic Bezier arc (circular for equal offsets,
    smoothly adaptive elliptical for mitered corners / offset-reduction loops).
    """
    mt=1.0-t
    c0=mt*mt
    c1=2.0*w*t*mt
    c2=t*t
    denom=c0+c1+c2
    if abs(denom)<=_EPS:
        return p1
    return (
        (c0*p0[0]+c1*p1[0]+c2*p2[0])/denom,
        (c0*p0[1]+c1*p1[1]+c2*p2[1])/denom,
        (c0*p0[2]+c1*p1[2]+c2*p2[2])/denom,
    )

def _orient_seam_faces_consistent(chain):
    """Ensure every consecutive seam in a chain keeps face1 on the same side
    and face2 on the opposite side (so larger/smaller offset loops never twist).
    """
    if not chain:
        return chain
    out=[dict(chain[0])]
    for prev,cur in zip(out,chain[1:]):
        s=dict(cur)
        # Match by closest normal/tangent continuity.
        same=(dot(prev["n1"],s["n1"])+dot(prev["n2"],s["n2"])
              +dot(prev["t1"],s["t1"])+dot(prev["t2"],s["t2"]))
        swap=(dot(prev["n1"],s["n2"])+dot(prev["n2"],s["n1"])
              +dot(prev["t1"],s["t2"])+dot(prev["t2"],s["t1"]))
        if swap>same:
            s["n1"],s["n2"]=s["n2"],s["n1"]
            s["t1"],s["t2"]=s["t2"],s["t1"]
            if "f1" in s and "f2" in s:
                s["f1"],s["f2"]=s["f2"],s["f1"]
        out.append(s)
    return out

def _chain_concave_seams(seams):
    """Group concave seam edges into continuous ordered open chains or closed loops."""
    if not seams:
        return []
    pending=list(seams)
    # Build vertex -> list of pending seam indices
    def adj_map(items):
        m={}
        for idx,s in enumerate(items):
            for k in (_key(s["p0"]),_key(s["p1"])):
                m.setdefault(k,[]).append(idx)
        return m
    chains=[]
    while pending:
        # Start from a degree-1 endpoint if available (for open chains), else any edge (closed loop).
        am=adj_map(pending)
        start_idx=0
        for idx,s in enumerate(pending):
            if len(am[_key(s["p0"])])==1 or len(am[_key(s["p1"])])==1:
                start_idx=idx; break
        first=pending.pop(start_idx)
        k0,k1=_key(first["p0"]),_key(first["p1"])
        am=adj_map(pending)
        if len(am.get(k0,()))==0 and len(am.get(k1,()))>0:
            pass
        elif len(am.get(k1,()))==0 and len(am.get(k0,()))>0:
            first=dict(first); first["p0"],first["p1"]=first["p1"],first["p0"]
        chain=[first]
        closed=False
        # Extend forward from chain[-1]["p1"]
        while True:
            cur_k=_key(chain[-1]["p1"])
            if len(chain)>=3 and cur_k==_key(chain[0]["p0"]):
                closed=True; break
            nxt_idx=None
            for i,s in enumerate(pending):
                if _key(s["p0"])==cur_k or _key(s["p1"])==cur_k:
                    nxt_idx=i; break
            if nxt_idx is None:
                break
            nxt=dict(pending.pop(nxt_idx))
            if _key(nxt["p1"])==cur_k:
                nxt["p0"],nxt["p1"]=nxt["p1"],nxt["p0"]
            chain.append(nxt)
            if _key(chain[-1]["p1"])==_key(chain[0]["p0"]):
                closed=True; break
        chain=_orient_seam_faces_consistent(chain)
        chains.append((chain,closed))
    return chains

def _miter_profile(v,s_prev,s_next,finish_type,size,segments):
    """Compute one adaptive mitered cross-section profile at joint vertex v.

    Produces shared vertices between adjacent segments so there are ZERO
    gaps (diastemas) around curved or polygonal engaste loops.
    """
    r=float(size)
    if s_prev is None:
        t1=s_next["t1"]; t2=s_next["t2"]
        d1=d2=None
        angle_rad=s_next["angle_rad"]
        miter1=miter2=1.0
    elif s_next is None:
        t1=s_prev["t1"]; t2=s_prev["t2"]
        d1=d2=None
        angle_rad=s_prev["angle_rad"]
        miter1=miter2=1.0
    else:
        t1_sum=add(s_prev["t1"],s_next["t1"])
        t2_sum=add(s_prev["t2"],s_next["t2"])
        t1=norm(t1_sum) if vlen(t1_sum)>_EPS else s_next["t1"]
        t2=norm(t2_sum) if vlen(t2_sum)>_EPS else s_next["t2"]
        c1=max(0.35,min(1.0,dot(t1,s_next["t1"])))
        c2=max(0.35,min(1.0,dot(t2,s_next["t2"])))
        miter1=1.0/c1
        miter2=1.0/c2
        angle_rad=0.5*(s_prev["angle_rad"]+s_next["angle_rad"])

    if finish_type=="Chamfer":
        q1=add(v,mul(t1,r*miter1))
        q2=add(v,mul(t2,r*miter2))
        return [v,q1,q2]
    # Fillet: adaptive rational quadratic Bezier arc
    seg=max(2,int(segments))
    gamma=max(0.05,min(math.pi-0.05,math.pi-angle_rad))
    half_g=0.5*gamma
    tan_hg=math.tan(half_g)
    if tan_hg<=1e-5:
        return None
    d_tan=r/tan_hg
    q1=add(v,mul(t1,d_tan*miter1))
    q2=add(v,mul(t2,d_tan*miter2))
    w=math.cos(half_g)
    arc=[_rational_quad_bezier(q1,v,q2,k/float(seg),w) for k in range(seg+1)]
    return [v]+arc

def _face_edge_walls(faces,seam_edges):
    """Clip walls from the real boundary of every face.

    For each sharp boundary edge of a face that is not itself a concave seam
    edge, the plane through the edge perpendicular to the face keeps the
    collar inside the face extent (e.g. the box sides around the top/bottom
    face) even when the seam runs along only part of that boundary.
    Edges shared with a nearly-coplanar neighbour (the next facet of a
    cylindrical wall) are skipped so the collar can wrap around smoothly.
    """
    normals=[_poly_normal(f) for f in faces]
    edge_faces={}
    for fi,face in enumerate(faces):
        for ring in _face_rings(face):
            poly=_dedupe_poly(ring)
            if len(poly)<3: continue
            for a,b in zip(poly,poly[1:]+poly[:1]):
                ka,kb=_key(a),_key(b)
                if ka==kb: continue
                edge_faces.setdefault(tuple(sorted((ka,kb))),[]).append(fi)
    walls=[[] for _ in faces]
    for fi,face in enumerate(faces):
        n=normals[fi]
        if dot(n,n)<=_EPS: continue
        seen=set()
        for ring in _face_rings(face):
            poly=_dedupe_poly(ring)
            if len(poly)<3: continue
            for a,b in zip(poly,poly[1:]+poly[:1]):
                ka,kb=_key(a),_key(b)
                if ka==kb: continue
                ek=tuple(sorted((ka,kb)))
                if ek in seam_edges or ek in seen: continue
                seen.add(ek)
                smooth=False
                for gi in edge_faces.get(ek,()):
                    if gi==fi: continue
                    ng=normals[gi]
                    if dot(ng,ng)>_EPS and dot(n,ng)>0.342:
                        smooth=True; break
                if smooth: continue
                t=_inward_face_dir(a,b,n)
                if t is None: continue
                # Keep points on the inward side: (p-a).t >= 0
                nn=(-t[0],-t[1],-t[2]); d=dot(nn,a)
                walls[fi].append((nn,d))
    return walls

def _collar_planes_for(seams,walls):
    planes=[]; seen=set()
    for s in seams:
        for key in ("f1","f2"):
            fi=s.get(key)
            if fi is None or fi<0 or fi>=len(walls): continue
            for n,d in walls[fi]:
                pk=(round(n[0],5),round(n[1],5),round(n[2],5),round(d,5))
                if pk in seen: continue
                seen.add(pk); planes.append((n,d))
    return planes

def _flatten_profile(prof,faces):
    """Flatten collar vertices that crossed a reference face back onto it.

    The mitered cross-section at a convex corner of a faceted solid can lean
    into the neighbouring face plane.  Project those passing vertices onto
    the reference plane (outside side = face normal) instead of letting the
    collar pierce the solid; repeating a few passes settles points that
    violate two faces at once onto their common edge.
    """
    if not faces or not prof: return prof
    out=[list(p) for p in prof]
    for _pass in range(4):
        moved=False
        for p in out:
            for n,d in faces:
                w=d-dot(n,p)
                if w>1e-12:
                    p[0]+=n[0]*w; p[1]+=n[1]*w; p[2]+=n[2]*w
                    moved=True
        if not moved: break
    return [tuple(p) for p in out]

def _taper_profile(prof,v,planes):
    """Narrow the collar profile as it approaches a face boundary so it
    tapers to the edge instead of overflowing past the face."""
    if not planes: return prof
    f=1.0
    for n,d in planes:
        nv=dot(n,v)
        s=d-nv
        if s<0.0: s=0.0
        for p in prof:
            delta=dot(n,p)-nv
            if delta>1e-12:
                ratio=s/delta
                if ratio<f: f=ratio
        if f<=1e-9: break
    if f<=1e-9: return [v for _ in prof]
    if f>=1.0-1e-12: return prof
    return [add(v,mul(sub(p,v),f)) for p in prof]

def _build_concave_chain_solid(chain,closed,finish_type,size,segments=4,face_walls=None,face_planes=None):
    """Loft one continuous, watertight, manifold chamfer/fillet collar solid
    along an ordered chain or closed loop of concave engaste edges.
    """
    if not chain:
        return None
    style=chain[0].get("style") or {}
    n_edges=len(chain)
    profiles=[]

    def _profile(v,s_prev,s_next):
        prof=_miter_profile(v,s_prev,s_next,finish_type,size,segments)
        if prof is not None:
            near=[s for s in (s_prev,s_next) if s is not None]
            if face_planes is not None and near:
                fp=[]
                for s in near:
                    for key in ("f1","f2"):
                        fi=s.get(key)
                        if fi is not None and 0<=fi<len(face_planes) and face_planes[fi] is not None:
                            fp.append(face_planes[fi])
                if fp:
                    prof=_flatten_profile(prof,fp)
            if face_walls is not None and near:
                planes=_collar_planes_for(near,face_walls)
                if planes:
                    prof=_taper_profile(prof,v,planes)
        return prof

    if closed:
        for i in range(n_edges):
            s_prev=chain[(i-1)%n_edges]
            s_next=chain[i]
            prof=_profile(s_next["p0"],s_prev,s_next)
            if prof is None: return None
            profiles.append(prof)
    else:
        for i in range(n_edges+1):
            if i==0:
                prof=_profile(chain[0]["p0"],None,chain[0])
            elif i==n_edges:
                prof=_profile(chain[-1]["p1"],chain[-1],None)
            else:
                prof=_profile(chain[i]["p0"],chain[i-1],chain[i])
            if prof is None: return None
            profiles.append(prof)

    m=len(profiles[0])
    n_prof=len(profiles)
    faces=[]
    if not closed:
        faces.append(_Face(list(profiles[0]),style))
        faces.append(_Face(list(reversed(profiles[-1])),style))
    span=n_edges if closed else n_edges
    for i in range(span):
        pA=profiles[i]
        pB=profiles[(i+1)%n_prof] if closed else profiles[i+1]
        for j in range(m):
            jn=(j+1)%m
            faces.append(_Face([pA[j],pB[j],pB[jn],pA[jn]],style))
    faces=[f for f in faces if len(_dedupe_poly(f))>=3 and _poly_area(f)>1e-9]
    if not faces:
        return None
    vol=signed_volume(faces)
    if abs(vol)<=_EPS:
        return None
    if vol<0:
        faces=[_reversed_face(f) for f in faces]
    return faces

def apply_concave_seam_finish(faces,finish_type,size,segments=4,min_angle_deg=15.0):
    """Detect concave engastes on a closed manifold mesh, chain them into
    continuous loops/chains, and build seamless mitered fillet/chamfer collars
    with ZERO diastemas between segments.

    Returns (solids, seam_count) where solids is a list of closed manifold collars.
    """
    if not faces or finish_type not in ("Chamfer","Fillet"):
        return [],0
    try:
        size=float(size)
    except Exception:
        return [],0
    if size<=_EPS:
        return [],0
    if signed_volume(faces)<0:
        faces=[_reversed_face(f) for f in faces]
    seams=_detect_concave_seams(faces,min_angle_deg=min_angle_deg)
    if not seams:
        return [],0
    chains=_chain_concave_seams(seams)
    seam_edges=set()
    for s in seams:
        ka,kb=_key(s["p0"]),_key(s["p1"])
        if ka!=kb: seam_edges.add(tuple(sorted((ka,kb))))
    face_walls=_face_edge_walls(faces,seam_edges)
    face_planes=[]
    for face in faces:
        n=_poly_normal(face)
        if dot(n,n)<=_EPS:
            face_planes.append(None); continue
        pts=_all_face_points(face)
        if not pts:
            face_planes.append(None); continue
        face_planes.append((n,dot(n,pts[0])))
    solids=[]
    for chain,closed in chains:
        solid=None
        if len(chain)>1:
            solid=_build_concave_chain_solid(chain,closed,finish_type,size,
                                             segments=segments,face_walls=face_walls,
                                             face_planes=face_planes)
            if solid is None:
                solid=_build_concave_chain_solid(chain,closed,finish_type,size,
                                                 segments=segments,face_planes=face_planes)
            if solid is None:
                solid=_build_concave_chain_solid(chain,closed,finish_type,size,
                                                 segments=segments)
        else:
            raw=_build_concave_chain_solid(chain,closed,finish_type,size,
                                           segments=segments)
            if raw is not None:
                solid=raw
                for n,d in _collar_planes_for(chain,face_walls):
                    solid=clip_solid(solid,n,d,True)
                    if not solid: break
                if not solid: solid=raw
        if solid:
            solids.append(solid)
    return solids,len(seams)

# ---------- fuse pieces into one clean manifold surface ----------
def _poly_normal(poly):
    if not poly: return (0.0,0.0,0.0)
    nx=ny=nz=0.0
    px,py,pz=poly[-1]
    for qx,qy,qz in poly:
        nx+=(py-qy)*(pz+qz)
        ny+=(pz-qz)*(px+qx)
        nz+=(px-qx)*(py+qy)
        px,py,pz=qx,qy,qz
    l=math.sqrt(nx*nx+ny*ny+nz*nz)
    if l<=_EPS: return (0.0,0.0,0.0)
    return (nx/l,ny/l,nz/l)

def _poly_area(poly):
    if len(poly)<3: return 0.0
    nx=ny=nz=0.0
    px,py,pz=poly[-1]
    for qx,qy,qz in poly:
        nx+=(py-qy)*(pz+qz)
        ny+=(pz-qz)*(px+qx)
        nz+=(px-qx)*(py+qy)
        px,py,pz=qx,qy,qz
    return 0.5*math.sqrt(nx*nx+ny*ny+nz*nz)

def _split_by_plane(poly,n,d):
    inside=_clip_polygon(poly,n,d,True)
    outside=_clip_polygon(poly,n,d,False)
    return [q for q in (inside,outside) if len(q)>=3 and _poly_area(q)>1e-10]

def _point_in_piece(point,planes,strict=False):
    tol=-1e-7 if strict else 1e-7
    return all(dot(n,point)-d<=tol for n,d in planes)

def _dedupe_poly(poly):
    out=[]
    for p in poly:
        if not out or max(abs(p[i]-out[-1][i]) for i in range(3))>1e-9:
            out.append(p)
    if len(out)>1 and max(abs(out[0][i]-out[-1][i]) for i in range(3))<=1e-9:
        out.pop()
    return out

def _remove_collinear(poly):
    changed=True
    while changed and len(poly)>3:
        changed=False
        for i in range(len(poly)):
            a,b,c=poly[i-1],poly[i],poly[(i+1)%len(poly)]
            if math.sqrt(dot(cross(sub(b,a),sub(c,b)),
                             cross(sub(b,a),sub(c,b))))<=1e-9:
                del poly[i]; changed=True; break
    return poly

def _stitch_loops(polys):
    edges={}
    points={}
    for poly in polys:
        poly=_dedupe_poly(poly)
        for a,b in zip(poly,poly[1:]+poly[:1]):
            ka,kb=_key(a),_key(b)
            if ka==kb: continue
            points[ka]=a; points[kb]=b
            if (kb,ka) in edges:
                edges[(kb,ka)]-=1
                if edges[(kb,ka)]==0: del edges[(kb,ka)]
            else:
                edges[(ka,kb)]=edges.get((ka,kb),0)+1
    # Index outgoing edges by start vertex: tracing a loop is O(E)
    # instead of scanning the whole pending list at every step.
    branches={}
    order=[]
    for (ka,kb),count in edges.items():
        if ka not in branches:
            branches[ka]=[]
            order.append(ka)
        branches[ka].extend([kb]*count)
    loops=[]
    nrm=_poly_normal(polys[0])
    order_idx=0
    while True:
        start=None
        while order_idx<len(order):
            k=order[order_idx]
            if branches.get(k):
                start=k; break
            order_idx+=1
        if start is None:
            break
        cur=branches[start].pop()
        loop=[start]
        while cur!=start:
            loop.append(cur)
            nxt=branches.get(cur)
            if not nxt:
                return None
            if len(nxt)>1 and len(loop)>=2:
                prev=points[loop[-2]]; here=points[cur]
                back=sub(prev,here)
                def turn(end):
                    step=sub(points[end],here)
                    return math.atan2(
                        dot(cross(back,step),nrm),
                        dot(back,step))
                best=0; bestv=None
                for idx,end in enumerate(nxt):
                    ang=turn(end)
                    if bestv is None or ang>bestv:
                        bestv=ang; best=idx
                cur=nxt.pop(best)
            else:
                cur=nxt.pop()
            if len(loop)>len(points)+2:
                return None
        if len(loop)>=3:
            loops.append(_remove_collinear(
                _dedupe_poly([points[k] for k in loop])))
    if not loops or any(len(l)<3 for l in loops):
        return None
    return loops

def _plane_basis(normal):
    axis=(1.0,0.0,0.0) if abs(normal[0])<0.9 else (0.0,1.0,0.0)
    u=norm(cross(normal,axis)); return u,cross(normal,u)

def _signed_area_2d(loop,u,v):
    pts=[(dot(p,u),dot(p,v)) for p in loop]
    return 0.5*sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(pts,pts[1:]+pts[:1]))

def _point_in_loop_2d(point,loop,u,v):
    x,y=dot(point,u),dot(point,v); inside=False
    pts=[(dot(p,u),dot(p,v)) for p in loop]
    for a,b in zip(pts,pts[1:]+pts[:1]):
        if (a[1]>y)!=(b[1]>y):
            t=(y-a[1])/(b[1]-a[1])
            if x<a[0]+t*(b[0]-a[0]): inside=not inside
    return inside

def _segments_cross_2d(a,b,c,d,u,v):
    def pt(p): return (dot(p,u),dot(p,v))
    a,b,c,d=pt(a),pt(b),pt(c),pt(d)
    def orient(p,q,r):
        return (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    o1,o2,o3,o4=orient(a,b,c),orient(a,b,d),orient(c,d,a),orient(c,d,b)
    return ((o1>1e-10)!=(o2>1e-10) and (o3>1e-10)!=(o4>1e-10)
            and abs(o1)>1e-10 and abs(o2)>1e-10
            and abs(o3)>1e-10 and abs(o4)>1e-10)

def _arc(loop,start,end):
    out=[]; i=start
    while True:
        out.append(loop[i])
        if i==end: break
        i=(i+1)%len(loop)
    return out

def _split_pierced_face(outer,hole,normal,style):
    u,v=_plane_basis(normal)
    if _signed_area_2d(outer,u,v)<0: outer=list(reversed(outer))
    if _signed_area_2d(hole,u,v)>0: hole=list(reversed(hole))
    target=_poly_area(outer)-_poly_area(hole)
    if target<=1e-10: return None
    hole_pairs=[]
    for i in range(len(hole)):
        for j in range(i+1,len(hole)):
            hole_pairs.append((dot(sub(hole[i],hole[j]),sub(hole[i],hole[j])),i,j))
    hole_pairs.sort(reverse=True)
    def bridge_ok(a,b):
        for loop in (outer,hole):
            for c,d in zip(loop,loop[1:]+loop[:1]):
                if _key(c) in (_key(a),_key(b)) or _key(d) in (_key(a),_key(b)):
                    continue
                if _segments_cross_2d(a,b,c,d,u,v): return False
        return True
    for _dist,ha,hb in hole_pairs[:80]:
        outer_a=sorted(range(len(outer)),
            key=lambda i:dot(sub(outer[i],hole[ha]),sub(outer[i],hole[ha])))[:6]
        outer_b=sorted(range(len(outer)),
            key=lambda i:dot(sub(outer[i],hole[hb]),sub(outer[i],hole[hb])))[:6]
        candidates=[]
        for oa in outer_a:
            for ob in outer_b:
                if oa==ob: continue
                length=(math.sqrt(dot(sub(outer[oa],hole[ha]),sub(outer[oa],hole[ha])))
                        +math.sqrt(dot(sub(outer[ob],hole[hb]),sub(outer[ob],hole[hb]))))
                candidates.append((length,oa,ob))
        for _length,oa,ob in sorted(candidates):
            if not bridge_ok(outer[oa],hole[ha]): continue
            if not bridge_ok(outer[ob],hole[hb]): continue
            if _segments_cross_2d(outer[oa],hole[ha],outer[ob],hole[hb],u,v):
                continue
            face1=_Face(_remove_collinear(_dedupe_poly(
                _arc(outer,oa,ob)+_arc(hole,hb,ha))),style)
            face2=_Face(_remove_collinear(_dedupe_poly(
                _arc(outer,ob,oa)+_arc(hole,ha,hb))),style)
            if len(face1)<3 or len(face2)<3: continue
            if _signed_area_2d(face1,u,v)<=1e-10: continue
            if _signed_area_2d(face2,u,v)<=1e-10: continue
            if abs(_poly_area(face1)+_poly_area(face2)-target)>1e-7:
                continue
            return [face1,face2]
    return None

def _loops_to_faces(loops,normal,style):
    if not loops: return None
    u,v=_plane_basis(normal)
    depth=[]
    for i,loop in enumerate(loops):
        depth.append(sum(1 for j,other in enumerate(loops)
                         if i!=j and _point_in_loop_2d(loop[0],other,u,v)))
    out=[]; used=set()
    for i,loop in enumerate(loops):
        if depth[i]%2==1: continue
        holes=[j for j in range(len(loops))
               if depth[j]==depth[i]+1
               and _point_in_loop_2d(loops[j][0],loop,u,v)]
        outer=list(loop)
        if _signed_area_2d(outer,u,v)<0: outer.reverse()
        face=_Face(outer,style)
        for j in holes:
            ring=list(loops[j])
            if _signed_area_2d(ring,u,v)>0: ring.reverse()
            if len(ring)<3 or _poly_area(ring)<=1e-10: continue
            face.holes.append(ring); used.add(j)
        out.append(face); used.add(i)
    if len(used)!=len(loops): return None
    return out

def _merge_coplanar(faces):
    groups={}
    for poly in faces:
        n=_poly_normal(poly); d=dot(n,poly[0])
        key=(tuple(round(c,6) for c in n),round(d,6),
             _style_key(_style_of(poly)))
        # Keep collinear vertices while stitching: they are the matching
        # edge endpoints between neighbouring boundary fragments. The
        # stitched loop drops them afterwards in _remove_collinear.
        groups.setdefault(key,[]).append(
            _Face(_dedupe_poly(poly),_style_of(poly)))
    merged=[]
    for ((nx,ny,nz),_d,_style),polys in groups.items():
        polys=[p for p in polys if len(p)>=3 and _poly_area(p)>1e-10]
        if not polys: continue
        style=_style_of(polys[0]); normal=(nx,ny,nz)
        if len(polys)>1:
            whole=_stitch_loops(polys)
            if whole is not None:
                faces_out=_loops_to_faces(whole,normal,style)
                if faces_out is not None:
                    merged.extend(faces_out); continue
            changed=True
            while changed and len(polys)>1:
                changed=False
                for i in range(len(polys)):
                    done=False
                    for j in range(i+1,len(polys)):
                        loops=_stitch_loops([polys[i],polys[j]])
                        if loops is None or len(loops)!=1:
                            continue
                        if abs(_poly_area(loops[0])
                               -_poly_area(polys[i])
                               -_poly_area(polys[j]))>1e-7:
                            continue
                        polys[i]=_Face(loops[0],style); del polys[j]
                        changed=True; done=True; break
                    if done: break
        merged.extend(polys)
    return [f for f in merged if len(f)>=3 and _poly_area(f)>1e-10]

def _split_t_junctions(faces):
    points={}
    for face in faces:
        for ring in _face_rings(face):
            for p in ring:
                points[_key(p)]=p
    pts=list(points.values())
    def split_ring(ring):
        poly=_dedupe_poly(ring)
        new=[]
        n_poly=len(poly)
        for i in range(n_poly):
            a=poly[i]; b=poly[(i+1)%n_poly]
            new.append(a)
            ax,ay,az=a; bx,by,bz=b
            abx=bx-ax; aby=by-ay; abz=bz-az
            l2=abx*abx+aby*aby+abz*abz
            if l2<=_EPS*_EPS: continue
            lo_x=(ax if ax<bx else bx)-1e-7; hi_x=(ax if ax>bx else bx)+1e-7
            lo_y=(ay if ay<by else by)-1e-7; hi_y=(ay if ay>by else by)+1e-7
            lo_z=(az if az<bz else bz)-1e-7; hi_z=(az if az>bz else bz)+1e-7
            on=[]
            for p in pts:
                px,py,pz=p
                if px<lo_x or px>hi_x or py<lo_y or py>hi_y or pz<lo_z or pz>hi_z:
                    continue
                t=((px-ax)*abx+(py-ay)*aby+(pz-az)*abz)/l2
                if t<=1e-9 or t>=1.0-1e-9: continue
                dx=ax+abx*t-px; dy=ay+aby*t-py; dz=az+abz*t-pz
                if (dx if dx>=0 else -dx)<=1e-7 and (dy if dy>=0 else -dy)<=1e-7 and (dz if dz>=0 else -dz)<=1e-7:
                    on.append((t,p))
            if on:
                on.sort()
                for _t,p in on:
                    new.append(p)
        return _dedupe_poly(new)
    out=[]
    for face in faces:
        style=_style_of(face)
        nf=_Face(split_ring(face),style)
        for h in _face_holes(face):
            hw=split_ring(h)
            if len(hw)>=3: nf.holes.append(hw)
        out.append(nf)
    return out

def _split_subs(subs,style,m,dm):
    """Split a list of convex polygons by a plane, only where it crosses."""
    if not subs: return subs
    mx,my,mz=m
    if len(subs)==1:
        poly=subs[0]
        lo=1e300; hi=-1e300
        for p in poly:
            v=mx*p[0]+my*p[1]+mz*p[2]-dm
            if v<lo: lo=v
            if v>hi: hi=v
        if lo>=-1e-9 or hi<=1e-9: return subs
        parts=_split_by_plane(poly,m,dm)
        if len(parts)>1:
            return [_Face(q,style) for q in parts]
        return subs
    nxt=[]; changed=False
    for poly in subs:
        lo=1e300; hi=-1e300
        for p in poly:
            v=mx*p[0]+my*p[1]+mz*p[2]-dm
            if v<lo: lo=v
            if v>hi: hi=v
        if lo>=-1e-9 or hi<=1e-9:
            nxt.append(poly); continue
        parts=_split_by_plane(poly,m,dm)
        if len(parts)>1:
            changed=True
            for q in parts: nxt.append(_Face(q,style))
        else:
            nxt.append(poly)
    return nxt if changed else subs

def clean_pieces(pieces):
    pieces=[p for p in pieces if p and abs(signed_volume(p))>_EPS]
    if not pieces: return []
    pieces=[p if signed_volume(p)>0 else [_reversed_face(f) for f in p]
            for p in pieces]
    # Fragments from clipped rotated solids can hold the same boundary
    # vertex with tiny float differences; weld them consistently before
    # matching opposite faces and stitching coplanar fragments.
    wmap=_weld_coords([f for p in pieces for f in p])
    pieces=[_apply_weld(p,wmap) for p in pieces]
    pieces=[p for p in pieces if p]
    if not pieces: return []
    piece_planes=[_planes(p) for p in pieces]
    piece_bounds=[]
    for p in pieces:
        allpts=[pt for f in p for ring in _face_rings(f) for pt in ring]
        xs=[pt[0] for pt in allpts]
        ys=[pt[1] for pt in allpts]
        zs=[pt[2] for pt in allpts]
        piece_bounds.append((min(xs),min(ys),min(zs),max(xs),max(ys),max(zs)))
    # Group faces by oriented plane. A face only needs splitting where an
    # opposite coplanar face from another piece overlaps it: its boundaries
    # are the edge planes of those opposite faces. Outer boundary faces with
    # no opposite face stay whole (no fragment explosion).
    records=[]; on_plane={}
    for pi,piece in enumerate(pieces):
        for face in piece:
            n=_poly_normal(face)
            if dot(n,n)<=0.25: continue
            verts=_dedupe_poly(face)
            if len(verts)<3: continue
            d=n[0]*verts[0][0]+n[1]*verts[0][1]+n[2]*verts[0][2]
            key=(round(n[0],6),round(n[1],6),round(n[2],6),round(d,6))
            rec=(pi,n,d,verts,_style_of(face))
            records.append((key,rec))
            on_plane.setdefault(key,[]).append(rec)
    kept=[]
    for key,(pi,n,d,verts,style) in records:
        opps=on_plane.get((round(-n[0],6),round(-n[1],6),round(-n[2],6),round(-d,6)))
        if not opps:
            kept.append(_Face(verts,style)); continue
        fx0=min(p[0] for p in verts); fx1=max(p[0] for p in verts)
        fy0=min(p[1] for p in verts); fy1=max(p[1] for p in verts)
        fz0=min(p[2] for p in verts); fz1=max(p[2] for p in verts)
        subs=[_Face(verts,style)]
        cand=[]
        seen_q=set()
        for qj,qn,qd,gverts,gstyle in opps:
            if qj==pi or qj in seen_q: continue
            gx0=min(p[0] for p in gverts); gx1=max(p[0] for p in gverts)
            if gx1<fx0-1e-6 or gx0>fx1+1e-6: continue
            gy0=min(p[1] for p in gverts); gy1=max(p[1] for p in gverts)
            if gy1<fy0-1e-6 or gy0>fy1+1e-6: continue
            gz0=min(p[2] for p in gverts); gz1=max(p[2] for p in gverts)
            if gz1<fz0-1e-6 or gz0>fz1+1e-6: continue
            seen_q.add(qj); cand.append(qj)
            ng=len(gverts)
            for i in range(ng):
                a=gverts[i]; b=gverts[(i+1)%ng]
                ex=b[0]-a[0]; ey=b[1]-a[1]; ez=b[2]-a[2]
                mx=n[1]*ez-n[2]*ey; my=n[2]*ex-n[0]*ez; mz=n[0]*ey-n[1]*ex
                ml=math.sqrt(mx*mx+my*my+mz*mz)
                if ml<=1e-12: continue
                mx/=ml; my/=ml; mz/=ml
                dm=mx*a[0]+my*a[1]+mz*a[2]
                subs=_split_subs(subs,style,(mx,my,mz),dm)
                if not subs: break
            if not subs: break
        if not subs: continue
        if not cand:
            kept.extend(subs); continue
        for poly in subs:
            if _poly_area(poly)<=1e-10: continue
            c=centroid(poly)
            ox=c[0]+n[0]*1e-6; oy=c[1]+n[1]*1e-6; oz=c[2]+n[2]*1e-6
            internal=False
            for qi in cand:
                b=piece_bounds[qi]
                if ox<b[0]-1e-5 or ox>b[3]+1e-5 or oy<b[1]-1e-5 or oy>b[4]+1e-5 or oz<b[2]-1e-5 or oz>b[5]+1e-5:
                    continue
                if _point_in_piece((ox,oy,oz),piece_planes[qi],strict=True):
                    internal=True; break
            if not internal:
                kept.append(poly)
    uniq=[]; seen=set()
    for poly in kept:
        keys=tuple(_key(p) for p in _dedupe_poly(poly))
        rev=tuple(reversed(keys))
        canon=min(keys[i:]+keys[:i] for i in range(len(keys)))
        canon_r=min(rev[i:]+rev[:i] for i in range(len(rev)))
        tag=min(canon,canon_r)
        if tag in seen: continue
        seen.add(tag); uniq.append(poly)
    # Align T-junctions between boundary fragments BEFORE stitching
    # coplanar ones, so their shared edges cancel exactly in _stitch_loops.
    aligned=_split_t_junctions(uniq)
    faces=_merge_coplanar(aligned)
    faces=_split_t_junctions(faces)
    if signed_volume(faces)<0:
        faces=[_reversed_face(f) for f in faces]
    return faces

def _is_manifold(faces):
    edges={}
    for face in faces:
        for ring in _face_rings(face):
            keys=[_key(p) for p in _dedupe_poly(ring)]
            for a,b in zip(keys,keys[1:]+keys[:1]):
                if a==b: continue
                e=tuple(sorted((a,b))); edges[e]=edges.get(e,0)+1
    return bool(edges) and all(v==2 for v in edges.values())

def pieces_volume(pieces):
    return sum(abs(signed_volume(p)) for p in pieces)

def _qvector(p):
    try:
        from PySide6.QtGui import QVector3D
        return QVector3D(p[0],p[1],p[2])
    except Exception:
        return p

def _pt(v):
    q=getattr(v,"position",v)
    try: return (round(float(q.x()),6),round(float(q.y()),6),round(float(q.z()),6))
    except Exception:
        try: return tuple(round(float(x),6) for x in q)
        except Exception: return None

def _edge_key(e):
    pts=[]
    for a in ("a","b","v1","v2","start","end","p1","p2"):
        v=getattr(e,a,None)
        if v is not None: pts.append(_pt(v))
    if len(pts)<2:
        vs=getattr(e,"vertices",None) or getattr(e,"ends",None) or ()
        pts=[_pt(v) for v in vs]
    pts=[x for x in pts if x]
    return tuple(sorted(pts[:2])) if len(pts)>=2 else None

def _owner_face_rings(f):
    rings=[]
    loop=getattr(f,"loop",None) or getattr(f,"vertices",None) or ()
    pts=[_pt(v) for v in loop]; pts=[x for x in pts if x]
    if pts: rings.append(pts)
    for h in _face_holes(f):
        hp=[_pt(v) for v in h]; hp=[x for x in hp if x]
        if hp: rings.append(hp)
    return rings

def _prune_residual(mesh,solids,pieces):
    # Result edge keys must survive; every other operand edge is residual.
    keep=set()
    for piece in pieces:
        for poly in piece:
            for ring in _face_rings(poly):
                keys=[tuple(round(float(x),6) for x in q) for q in ring]
                for a,b in zip(keys,keys[1:]+keys[:1]):
                    if a!=b: keep.add(tuple(sorted((a,b))))
    operand=set()
    for s in solids:
        for f in s["owners"]:
            for pts in _owner_face_rings(f):
                for a,b in zip(pts,pts[1:]+pts[:1]):
                    if a!=b: operand.add(tuple(sorted((a,b))))
    # Edges belonging to no remaining face are orphan wireframe.
    faced=set()
    for f in list(getattr(mesh,"faces",()) or ()):
        for pts in _owner_face_rings(f):
            for a,b in zip(pts,pts[1:]+pts[:1]):
                if a!=b: faced.add(tuple(sorted((a,b))))
    removed=0
    remove_fn=None
    for name in ("remove_edge","delete_edge","erase_edge"):
        fn=getattr(mesh,name,None)
        if callable(fn):
            remove_fn=fn; break
    if remove_fn is not None:
        for e in list(getattr(mesh,"edges",()) or ()):
            k=_edge_key(e)
            if k and k not in keep and (k in operand or k not in faced):
                try:
                    remove_fn(e); removed+=1
                except Exception:
                    pass
    # purge_debris already removes orphan vertices, dangling edges and
    # registry ghosts in one pass; avoid calling every alias in sequence
    # (that ran two or more whole-mesh sweeps after every Execute).
    for name in ("purge_debris","prune_orphan_vertices","prune_orphan_edges",
                 "drop_orphan_edges","drop_orphan_vertices"):
        fn=getattr(mesh,name,None)
        if callable(fn):
            try:
                fn(); break
            except Exception:
                pass
    return removed

def _replace_geometry(mesh,solids,pieces):
    # remove operand faces
    for s in solids:
        for f in s["owners"]:
            for name in ("remove_face","delete_face"):
                fn=getattr(mesh,name,None)
                if callable(fn):
                    try: fn(f); break
                    except Exception: pass
    polys=[poly for piece in pieces for poly in piece if len(poly)>=3]
    added=0
    bulk_done=False
    if polys:
        # Mesh.add_faces_bulk(pos, ring_sizes, face_ring_counts, attrs)
        # is the host's fast bulk insertion: it welds every corner in one
        # vectorised pass and creates all faces/edges in one go.
        # add_faces_welded is an internal helper with a different
        # signature (vobjs, inverse, ...), so calling it with polygons
        # always raised and silently fell back to per-face add_face,
        # which is what made Execute slow on finished joints.
        bulk=getattr(mesh,"add_faces_bulk",None)
        if callable(bulk):
            pos=[]; ring_sizes=[]; face_ring_counts=[]
            for poly in polys:
                rings=[list(poly)]+_face_holes(poly)
                for ring in rings:
                    for p in ring:
                        pos.append([float(p[0]),float(p[1]),float(p[2])])
                    ring_sizes.append(len(ring))
                face_ring_counts.append(len(rings))
            faces_coll=getattr(mesh,"faces",None)
            before_count=len(faces_coll) if faces_coll is not None else None
            returned=None
            try:
                try:
                    returned=bulk(pos,ring_sizes,face_ring_counts,None)
                except TypeError:
                    returned=bulk(pos,ring_sizes,face_ring_counts)
            except Exception:
                returned=None
            if isinstance(returned,(list,tuple,set)):
                new_faces=list(returned)
            elif returned is not None:
                new_faces=[returned]
            else:
                new_faces=[]
            if not new_faces and faces_coll is not None and before_count is not None:
                if len(faces_coll)>before_count:
                    new_faces=list(faces_coll[before_count:])
            if new_faces:
                if len(new_faces)==len(polys):
                    for face,poly in zip(new_faces,polys):
                        style=_style_of(poly)
                        if style: _apply_style(face,style)
                else:
                    styles={}
                    for poly in polys:
                        styles.setdefault(_face_signature(poly),[]).append(
                            _style_of(poly))
                    for i,face in enumerate(new_faces):
                        style=None
                        try:
                            queue=styles.get(_face_signature(face))
                            if queue: style=queue.pop(0)
                        except Exception:
                            style=None
                        if style is None and i<len(polys):
                            style=_style_of(polys[i])
                        if style:
                            _apply_style(face,style)
                added=len(new_faces)
                bulk_done=True
    if not bulk_done:
        # Legacy fallback for hosts without add_faces_bulk: add one face
        # at a time, slicing only the newly appended face instead of
        # scanning the whole mesh on every insertion.
        add_face=getattr(mesh,"add_face",None)
        faces_coll=getattr(mesh,"faces",None)
        if callable(add_face):
            for poly in polys:
                pts=[_qvector(p) for p in poly]
                holes=[[_qvector(p) for p in h] for h in _face_holes(poly)]
                before_count=len(faces_coll) if faces_coll is not None else None
                returned=None; done=False
                try:
                    if holes: returned=add_face(pts,holes)
                    else: returned=add_face(pts)
                    done=True
                except Exception:
                    done=False
                if not done:
                    continue
                new_faces=[]
                if returned is not None:
                    if isinstance(returned,(list,tuple,set)):
                        new_faces=list(returned)
                    else:
                        new_faces=[returned]
                if not new_faces and faces_coll is not None and before_count is not None:
                    if len(faces_coll)>before_count:
                        new_faces=list(faces_coll[before_count:])
                for face in new_faces:
                    style=_style_of(poly)
                    if style: _apply_style(face,style)
                added+=1
        for name in ("weld_coincident","dedupe_faces","prune_orphan_vertices"):
            fn=getattr(mesh,name,None)
            if callable(fn):
                try: fn()
                except Exception: pass
    _prune_residual(mesh,solids,pieces)
    try: mesh._chunk_dirty=True
    except Exception: pass
    return added

def _refresh(viewport,scene):
    # history.execute/undo/redo already bump version, geometry_version and
    # content_version. Calling scene.bump_* (or bumping the versions here)
    # again invalidated every panel listening to the scene on each scheduled
    # refresh, so panels such as Multiclass's 400 ms auto-refresh rebuilt
    # several times after one Execute (stacking their heavy rescans into a
    # multi-second UI freeze). Just repaint the viewport.
    if viewport is not None:
        for a in ("notify_scene_changed","update"):
            fn=getattr(viewport,a,None)
            if callable(fn):
                try: fn()
                except Exception: pass

def _schedule_refresh(viewport,scene):
    """Refresh after the current call stack unwinds.

    Painting synchronously inside history.execute and pumping
    the event loop from the panel re-enter
    Qt while the loose-mesh chunk is still dirty, which can leave
    the viewport frozen after the operation. Deferring the refresh
    to the next event-loop turns lets the transaction finish and
    Qt paint the rebuilt chunk once.
    """
    try:
        from PySide6.QtCore import QTimer
        QTimer.singleShot(0,lambda: _refresh(viewport,scene))
        QTimer.singleShot(60,lambda: _refresh(viewport,scene))
    except Exception:
        _refresh(viewport,scene)

_UNDO_HOOKED=set()

def _face_ids(mesh):
    return {id(f) for f in (getattr(mesh,"faces",()) or ())}

def _stack_len(history,name):
    stack=getattr(history,name,None)
    try: return len(stack)
    except Exception: return None

def _hook_undo_redo_refresh(history,viewport,scene):
    if history is None or id(history) in _UNDO_HOOKED:
        return
    hooked=False
    for name in ("undo","redo"):
        original=getattr(history,name,None)
        if not callable(original):
            continue
        def make_wrapper(original=original):
            def wrapper(*args,**kwargs):
                result=original(*args,**kwargs)
                live_scene=getattr(history,"scene",None) or scene
                _schedule_refresh(viewport,live_scene)
                return result
            return wrapper
        try:
            setattr(history,name,make_wrapper()); hooked=True
        except Exception:
            pass
    if hooked:
        _UNDO_HOOKED.add(id(history))

def _commit_with_history(scene,viewport,mesh,solids,pieces,summary_prefix):
    face_total=sum(len(p) for p in pieces)
    vol=pieces_volume(pieces)
    if len(pieces)==1 and _is_manifold(pieces[0]):
        vol=abs(signed_volume(pieces[0]))
    history=getattr(viewport,"history",None) if viewport else None
    if history is None or SnapshotImport is None:
        return ("Execute operation failed; nothing was replaced. "
                "Native history route unavailable (history=%s, "
                "SnapshotImport=%s)."%(history,SnapshotImport))
    applied={"done":False,"error":None,"added":0}
    def mutate(*_host_args,**_host_kwargs):
        if applied["done"]:
            return
        applied["done"]=True
        try:
            applied["added"]=_replace_geometry(mesh,solids,pieces)
        except Exception as exc:
            applied["error"]="%s: %s"%(type(exc).__name__,exc)
    before_ids=_face_ids(mesh)
    before_undo=_stack_len(history,"undo_stack")
    before_redo=_stack_len(history,"redo_stack")
    _hook_undo_redo_refresh(history,viewport,scene)
    command=None; returned=None; execute_error=None
    try:
        command=SnapshotImport(mutate,history=history)
        returned=history.execute(command)
    except Exception as exc:
        execute_error="%s: %s"%(type(exc).__name__,exc)
    after_undo=_stack_len(history,"undo_stack")
    after_redo=_stack_len(history,"redo_stack")
    changed=getattr(command,"changed",None) if command is not None else None
    geometry_changed=_face_ids(mesh)!=before_ids
    recorded=(before_undo is not None and after_undo is not None
              and after_undo>before_undo)
    _schedule_refresh(viewport,scene)
    if not (returned and changed and recorded and geometry_changed
            and applied["done"] and not applied["error"]
            and applied["added"]==face_total):
        detail=("history.execute returned %r, command.changed=%r, "
                "undo stack %s->%s, redo stack %s->%s, "
                "mutation ran=%s, faces added=%s/%s, "
                "geometry changed=%s"
                %(returned,changed,before_undo,after_undo,
                  before_redo,after_redo,applied["done"],
                  applied["added"],face_total,geometry_changed))
        if execute_error:
            detail+="; execute raised "+execute_error
        if applied["error"]:
            detail+="; mutation error "+applied["error"]
        for attr in ("last_error","last_rejected"):
            value=getattr(history,attr,None)
            if value: detail+="; %s=%s"%(attr,value)
        return ("Execute operation failed; no fallback ran "
                "outside the history (%s)."%detail)
    route=("SnapshotImport via history.execute, one undo step "
           "(execute returned %r, changed=%r, undo stack %s->%s, "
           "redo stack %s)"%(returned,changed,before_undo,
                             after_undo,after_redo))
    return ("%s -> %d face(s), vol %.3f (Ctrl+Z undo).")%(
                summary_prefix,face_total,vol)

def _finish_error_message(finish_type,status,label):
    if status=="invalid-size":
        return ("%s size must be non-zero. Nothing changed."%finish_type)
    if status=="too-large":
        return ("%s size is too large for %s and would collapse it. "
                "Reduce the size and try again. Nothing changed."%(finish_type,label))
    if status=="non-convex":
        return ("%s on %s requires a convex solid. "
                "Choose 'Auto (Engastes + Result)' or "
                "'Engastes (concave seams only)' to finish concave joints. "
                "Nothing changed."%(finish_type,label))
    return "%s failed on %s (%s). Nothing changed."%(finish_type,label,status)

def _describe_finish(finish_type,finish_size,finish_segments,where):
    if finish_type=="Chamfer":
        return "Chamfer(%.3f on %s)"%(finish_size,where)
    if finish_type=="Fillet":
        return "Fillet(r=%.3f, seg=%d on %s)"%(finish_size,int(finish_segments),where)
    return ""

def compute_operation_pieces(a,b,operation,
                             finish_type="None",finish_size=0.0,
                             finish_segments=4,finish_angle_deg=15.0,
                             finish_target=FINISH_TARGETS[0]):
    """Pure geometry solver for boolean + chamfer/fillet (used by preview & execute).

    Returns (pieces, finish_note, error_message).
    """
    if a is b:
        return None,"","Choose two different solids."
    if not is_convex(a) or not is_convex(b):
        return None,"",("A solid is not convex; this solver refuses it "
                        "instead of approximating. Nothing changed.")
    do_finish=(finish_type in ("Chamfer","Fillet"))
    a_faces=a["faces"]
    b_faces=b["faces"]
    finish_note=""

    def _run_bool(fa,fb):
        pcs=operation_pieces(fa,fb,operation)
        cln=clean_pieces(pcs)
        if cln and _is_manifold(cln):
            return [cln],cln
        return pcs,None

    if do_finish and finish_target in (
            "Solid A & B (pre-boolean)","Solid A only","Solid B only"):
        where_parts=[]
        if finish_target in ("Solid A & B (pre-boolean)","Solid A only"):
            fa,st=apply_finish(a_faces,finish_type,finish_size,
                               segments=finish_segments,min_angle_deg=finish_angle_deg)
            if st!="ok" or not fa:
                return None,"",_finish_error_message(finish_type,st,a["name"])
            a_faces=fa; where_parts.append("A")
        if finish_target in ("Solid A & B (pre-boolean)","Solid B only"):
            fb,st=apply_finish(b_faces,finish_type,finish_size,
                               segments=finish_segments,min_angle_deg=finish_angle_deg)
            if st!="ok" or not fb:
                return None,"",_finish_error_message(finish_type,st,b["name"])
            b_faces=fb; where_parts.append("B")
        finish_note=" + "+_describe_finish(
            finish_type,finish_size,finish_segments," & ".join(where_parts))
        pieces,_clean=_run_bool(a_faces,b_faces)
    else:
        pieces,clean=_run_bool(a_faces,b_faces)
        if not pieces:
            return None,"",("%s produced an empty solid. Nothing changed."%operation)
        if do_finish:
            if finish_target=="Engastes (concave seams only)":
                base=clean if clean is not None else [f for p in pieces for f in p]
                beads,seam_count=apply_concave_seam_finish(
                    base,finish_type,finish_size,
                    segments=finish_segments,min_angle_deg=finish_angle_deg)
                if beads:
                    pieces=list(pieces)+beads
                    finish_note=" + "+_describe_finish(
                        finish_type,finish_size,finish_segments,
                        "%d engaste(s)"%seam_count)
                else:
                    finish_note=" (no concave engastes detected)"
            elif clean is not None and _faces_is_convex(clean):
                finished,st=apply_finish(
                    clean,finish_type,finish_size,
                    segments=finish_segments,min_angle_deg=finish_angle_deg)
                if st!="ok" or not finished:
                    return None,"",_finish_error_message(finish_type,st,"the boolean result")
                pieces=[finished]
                finish_note=" + "+_describe_finish(
                    finish_type,finish_size,finish_segments,"result")
            elif finish_size<0.0 and clean is not None and finish_target in (
                    FINISH_TARGETS[0],"Result (post-boolean)"):
                excavated,est=_subtract_spool_excavation(
                    clean,finish_type,-finish_size,
                    segments=finish_segments,min_angle_deg=finish_angle_deg)
                if est=="ok" and excavated:
                    pieces=[excavated]
                    finish_note=" + "+_describe_finish(
                        finish_type,finish_size,finish_segments,"spool excavation")
                elif finish_target=="Result (post-boolean)":
                    return None,"",_finish_error_message(
                        finish_type,"non-convex","the boolean result")
                else:
                    fa,st_a=apply_finish(a["faces"],finish_type,finish_size,
                                         segments=finish_segments,min_angle_deg=finish_angle_deg)
                    if st_a!="ok" or not fa:
                        return None,"",_finish_error_message(finish_type,st_a,a["name"])
                    fb,st_b=apply_finish(b["faces"],finish_type,finish_size,
                                         segments=finish_segments,min_angle_deg=finish_angle_deg)
                    if st_b!="ok" or not fb:
                        return None,"",_finish_error_message(finish_type,st_b,b["name"])
                    pieces,_clean=_run_bool(fa,fb)
                    finish_note=" + "+_describe_finish(
                        finish_type,finish_size,finish_segments,"A & B (auto pre-boolean)")
            elif finish_target=="Result (post-boolean)":
                return None,"",_finish_error_message(
                    finish_type,"non-convex","the boolean result")
            else:
                # Auto (Engastes + Result): build real concave fillet/chamfer beads
                # right along the intersection seams of the non-convex result.
                base=clean if clean is not None else [f for p in pieces for f in p]
                beads,seam_count=apply_concave_seam_finish(
                    base,finish_type,finish_size,
                    segments=finish_segments,min_angle_deg=finish_angle_deg)
                if beads:
                    pieces=list(pieces)+beads
                    finish_note=" + "+_describe_finish(
                        finish_type,finish_size,finish_segments,
                        "%d engaste(s)"%seam_count)
                else:
                    # Fallback when no concave seams are present: finish convex A & B.
                    fa,st_a=apply_finish(a["faces"],finish_type,finish_size,
                                         segments=finish_segments,min_angle_deg=finish_angle_deg)
                    if st_a!="ok" or not fa:
                        return None,"",_finish_error_message(finish_type,st_a,a["name"])
                    fb,st_b=apply_finish(b["faces"],finish_type,finish_size,
                                         segments=finish_segments,min_angle_deg=finish_angle_deg)
                    if st_b!="ok" or not fb:
                        return None,"",_finish_error_message(finish_type,st_b,b["name"])
                    pieces,_clean=_run_bool(fa,fb)
                    finish_note=" + "+_describe_finish(
                        finish_type,finish_size,finish_segments,"A & B (auto pre-boolean)")

    if not pieces:
        return None,"",("%s produced an empty solid. Nothing changed."%operation)
    return pieces,finish_note,None

def execute_finish_only(scene,viewport,mesh,solid,
                        finish_type="Chamfer",finish_size=0.1,
                        finish_segments=4,finish_angle_deg=15.0):
    if finish_type in (None,"","None"):
        return "Choose Chamfer or Fillet to apply a finish."
    if not is_convex(solid):
        return ("A solid is not convex; this solver refuses it "
                "instead of approximating. Nothing changed.")
    finished,status=apply_finish(
        solid["faces"],finish_type,finish_size,
        segments=finish_segments,min_angle_deg=finish_angle_deg)
    if status!="ok" or not finished:
        return _finish_error_message(finish_type,status,solid["name"])
    label="%s done on %s (%.3f) with %s"%(
        finish_type,solid["name"],solid["volume"],
        _describe_finish(finish_type,finish_size,finish_segments,solid["name"]))
    return _commit_with_history(scene,viewport,mesh,[solid],[finished],label)

def execute_operation(scene,viewport,mesh,a,b,operation,
                      finish_type="None",finish_size=0.0,
                      finish_segments=4,finish_angle_deg=15.0,
                      finish_target=FINISH_TARGETS[0],
                      precomputed=None):
    import time as _t
    _t0=_t.perf_counter()
    if precomputed is not None:
        pieces,finish_note,err=precomputed
    else:
        pieces,finish_note,err=compute_operation_pieces(
            a,b,operation,
            finish_type=finish_type,finish_size=finish_size,
            finish_segments=finish_segments,finish_angle_deg=finish_angle_deg,
            finish_target=finish_target)
    if err:
        return err
    _dt=(_t.perf_counter()-_t0)*1000.0
    print("[Joint operation] solved %s%s in %.1f ms (%d pieces, %d faces)"%(
        operation,finish_note,_dt,len(pieces),sum(len(p) for p in pieces)),flush=True)
    prefix="%s%s done: %s (%.3f) and %s (%.3f)"%(
        operation,finish_note,a["name"],a["volume"],b["name"],b["volume"])
    return _commit_with_history(scene,viewport,mesh,[a,b],pieces,prefix)

# ---------- panel ----------
try:
    from tools.base import Tool
except Exception:
    Tool=object
_APP=None; _PANEL=None

class JointOperationTool(Tool):
    name=PLUGIN_NAME
    description="Solid boolean operations with chamfer and fillet finishes on loose geometry and concave engastes."
    uses_snap=False
    def __init__(self): pass
    def on_activate(self,viewport):
        if _APP is not None and _PANEL is not None:
            try: _APP.show_panel(_PANEL)
            except Exception: pass

JointTool = JointOperationTool
ConectionAndOperationTool = JointOperationTool
AutoOperationTool = JointOperationTool

def _resolved(v):
    if callable(v):
        try: return v()
        except Exception: return None
    return v

def _build_panel(app):
    from PySide6.QtWidgets import (QComboBox,QDoubleSpinBox,QFormLayout,
        QHBoxLayout,QLabel,QListWidget,QPushButton,QSpinBox,QVBoxLayout,QWidget)
    from PySide6.QtGui import QColor,QPainter,QPen,QPolygonF
    from PySide6.QtCore import QPointF,Qt
    class SolidPreview(QWidget):
        def __init__(self):
            super().__init__(); self.solid=None; self.setMinimumSize(120,110)
        def set_solid(self,solid):
            self.solid=solid
            try: self.update()
            except Exception: pass
        def paintEvent(self,event):
            painter=QPainter(self)
            try:
                painter.setRenderHint(QPainter.Antialiasing,True)
                painter.fillRect(self.rect(),QColor(245,245,245))
                solid=self.solid
                if not solid or not solid.get("faces"):
                    painter.setPen(QColor(120,120,120)); painter.drawText(self.rect(),Qt.AlignCenter,"No solid"); return
                projected=[]
                for face in solid["faces"]:
                    pts=[]
                    for x,y,z in face:
                        pts.append((x-0.45*y,z+0.28*y,y))
                    if len(pts)>=3: projected.append((sum(q[2] for q in pts)/len(pts),pts,face))
                xs=[q[0] for _,pts,_ in projected for q in pts]; ys=[q[1] for _,pts,_ in projected for q in pts]
                if not xs: return
                span=max(max(xs)-min(xs),max(ys)-min(ys),1e-9)
                scale=min(self.width(),self.height())*0.82/span
                cx=(min(xs)+max(xs))/2; cy=(min(ys)+max(ys))/2
                for depth,pts,face in sorted(projected,key=lambda item:-item[0]):
                    style=_style_of(face)
                    raw=style.get("color",style.get("_color",(0.65,0.75,0.82)))
                    try:
                        vals=[float(v) for v in raw[:3]]
                        if max(vals)<=1.0: vals=[v*255 for v in vals]
                        color=QColor(int(vals[0]),int(vals[1]),int(vals[2]),190)
                    except Exception: color=QColor(165,190,210,190)
                    poly=QPolygonF([QPointF(self.width()/2+(x-cx)*scale,self.height()/2-(y-cy)*scale) for x,y,_ in pts])
                    painter.setBrush(color); painter.setPen(QPen(QColor(45,55,65),1)); painter.drawPolygon(poly)
            finally:
                try: painter.end()
                except Exception: pass
    panel=QWidget(); panel.setWindowTitle(PLUGIN_NAME)
    root=QVBoxLayout(panel); root.setContentsMargins(8,8,8,8); root.setSpacing(6)
    status=QLabel("Joint operation ready. Select faces or edges of two loose solids, then click Detect solids.")
    status.setWordWrap(True); status.setStyleSheet("font-weight: bold;")
    root.addWidget(status)
    form=QFormLayout()
    operation=QComboBox(); operation.addItems(list(OPERATIONS))
    form.addRow("Operation",operation)
    combo_a=QComboBox(); form.addRow("Solid A",combo_a)
    combo_b=QComboBox(); form.addRow("Solid B",combo_b)
    finish_combo=QComboBox(); finish_combo.addItems(list(FINISH_TYPES))
    form.addRow("Finish",finish_combo)
    finish_size=QDoubleSpinBox()
    finish_size.setRange(-1000.0,1000.0); finish_size.setDecimals(3)
    finish_size.setSingleStep(0.05); finish_size.setValue(0.100)
    form.addRow("Finish size (-=expand)",finish_size)
    finish_segments=QSpinBox()
    finish_segments.setRange(2,16); finish_segments.setValue(3)
    form.addRow("Fillet segs",finish_segments)
    finish_angle=QDoubleSpinBox()
    finish_angle.setRange(1.0,170.0); finish_angle.setDecimals(1)
    finish_angle.setSingleStep(5.0); finish_angle.setValue(15.0)
    form.addRow("Min angle (deg)",finish_angle)
    finish_target=QComboBox(); finish_target.addItems(list(FINISH_TARGETS))
    form.addRow("Apply to",finish_target)
    root.addLayout(form)
    def sync_finish_controls():
        kind=finish_combo.currentText()
        active=kind in ("Chamfer","Fillet")
        finish_size.setEnabled(active)
        finish_angle.setEnabled(active)
        finish_target.setEnabled(active)
        finish_segments.setEnabled(kind=="Fillet")
    swap=QPushButton("Swap A/B"); root.addWidget(swap)
    preview_titles=QHBoxLayout(); title_a=QLabel("A: none"); title_b=QLabel("B: none")
    for title in (title_a,title_b):
        title.setWordWrap(True); title.setStyleSheet("font-weight: bold;"); preview_titles.addWidget(title)
    root.addLayout(preview_titles)
    previews=QHBoxLayout(); preview_a=SolidPreview(); preview_b=SolidPreview()
    previews.addWidget(preview_a); previews.addWidget(preview_b); root.addLayout(previews)
    detect=QPushButton("Detect solids"); root.addWidget(detect)
    add_remove=QHBoxLayout()
    add_solid=QPushButton("Add selected solids")
    remove_solid=QPushButton("Remove selected solids")
    add_remove.addWidget(add_solid); add_remove.addWidget(remove_solid)
    root.addLayout(add_remove)
    listing=QListWidget(); root.addWidget(listing)
    execute=QPushButton("Execute operation")
    execute.setMinimumHeight(34)
    execute.setStyleSheet("font-size: 15px; font-weight: bold; padding: 6px;")
    root.addWidget(execute)
    state={"solids":[]}
    def update_previews():
        solids=state["solids"]
        for combo,preview,title,letter in ((combo_a,preview_a,title_a,"A"),(combo_b,preview_b,title_b,"B")):
            index=combo.currentIndex(); solid=solids[index] if 0<=index<len(solids) else None
            preview.set_solid(solid)
            title.setText("%s: %s, volume %.3f"%(letter,solid["name"],solid["volume"]) if solid else letter+": none")
    def viewport():
        doc=_resolved(getattr(app,"active_document",None))
        vp=_resolved(getattr(doc,"viewport",None)) if doc else None
        return vp or _resolved(getattr(app,"viewport",None))
    def scene_mesh():
        vp=viewport(); scene=_resolved(getattr(vp,"scene",None)) if vp else None
        mesh=getattr(scene,"loose_mesh",None) if scene else None
        return vp,scene,mesh
    def current_selection(vp,scene):
        doc=_resolved(getattr(app,"active_document",None))
        for owner in (vp,scene,doc,app):
            if owner is None: continue
            for name in ("selection","selected","selection_items",
                         "selected_items","selected_entities"):
                value=_resolved(getattr(owner,name,None))
                if value is None: continue
                try: items=list(value)
                except Exception: continue
                if items: return items
        return []
    def say(text):
        # No synchronous paint or event pumping here: pumping
        # from inside a click handler re-enters Qt mid-operation
        # and can freeze the viewport after Execute.
        status.setText(text)
        try: status.update()
        except Exception: pass
    def refresh_listing(keep_a=None,keep_b=None):
        solids=state["solids"]
        for i,solid in enumerate(solids,1): solid["name"]="Solid %d"%i
        listing.clear(); combo_a.clear(); combo_b.clear()
        for solid in solids:
            label="%s: %d faces, volume %.3f, centre (%.2f, %.2f, %.2f)"%(
                solid["name"],solid["face_count"],solid["volume"],*solid["centre"])
            listing.addItem(label); combo_a.addItem(solid["name"]); combo_b.addItem(solid["name"])
        keys=[solid.get("key") for solid in solids]
        if solids:
            combo_a.setCurrentIndex(keys.index(keep_a) if keep_a in keys else 0)
            b_index=keys.index(keep_b) if keep_b in keys else (1 if len(solids)>1 else 0)
            if len(solids)>1 and b_index==combo_a.currentIndex():
                b_index=1 if combo_a.currentIndex()==0 else 0
            combo_b.setCurrentIndex(b_index)
            listing.setCurrentRow(combo_a.currentIndex())
        update_previews()
    def selected_solids():
        vp,scene,mesh=scene_mesh()
        if mesh is None: return None,[]
        selection=current_selection(vp,scene)
        if not selection: return mesh,[]
        return mesh,detect_solids(mesh,selection)
    def do_detect():
        say("Detect solids clicked; reading the selection...")
        mesh,solids=selected_solids()
        if mesh is None:
            say("No loose mesh in the active document."); return
        state["solids"]=solids; refresh_listing()
        say("Detected %d selected closed solid(s)."%len(solids)
            if solids else
            "Nothing selected, or the selection touches no closed loose "
            "solid. Select faces or edges of the loose solids first; "
            "only selected solids are detected.")
    def do_add_solid():
        say("Add selected solids clicked; reading the selection...")
        mesh,found=selected_solids()
        if mesh is None:
            say("No loose mesh in the active document."); return
        if not found:
            say("Nothing added. Select faces or edges of another closed "
                "loose solid, then click Add selected solids."); return
        solids=state["solids"]; keys={solid.get("key") for solid in solids}
        added=[solid for solid in found if solid.get("key") not in keys]
        keep_a=solids[combo_a.currentIndex()].get("key") if 0<=combo_a.currentIndex()<len(solids) else None
        keep_b=solids[combo_b.currentIndex()].get("key") if 0<=combo_b.currentIndex()<len(solids) else None
        state["solids"]=solids+added; refresh_listing(keep_a,keep_b)
        say("Added %d solid(s); %d solid(s) in the list."%(len(added),len(state["solids"]))
            if added else
            "Already in the list; %d solid(s) in the list."%len(state["solids"]))
    def do_remove_solid():
        say("Remove selected solids clicked; reading the selection...")
        mesh,found=selected_solids()
        if mesh is None:
            say("No loose mesh in the active document."); return
        solids=state["solids"]
        remove_keys={solid.get("key") for solid in found}
        removed=[solid for solid in solids if solid.get("key") in remove_keys]
        if not removed:
            row=listing.currentRow()
            if 0<=row<len(solids): removed=[solids[row]]
        if not removed:
            say("Nothing removed. Select a listed solid in the window or "
                "highlight its row, then click Remove selected solids."); return
        keep_a=solids[combo_a.currentIndex()].get("key") if 0<=combo_a.currentIndex()<len(solids) else None
        keep_b=solids[combo_b.currentIndex()].get("key") if 0<=combo_b.currentIndex()<len(solids) else None
        removed_keys={solid.get("key") for solid in removed}
        state["solids"]=[solid for solid in solids if solid.get("key") not in removed_keys]
        refresh_listing(keep_a,keep_b)
        say("Removed %d solid(s); %d solid(s) remain in the list."%(len(removed),len(state["solids"])))
    def do_execute():
        if state.get("busy"):
            return
        state["busy"]=True
        execute.setEnabled(False)
        try:
            _do_execute()
        finally:
            state["busy"]=False
            execute.setEnabled(True)
    def _do_execute():
        ftype=finish_combo.currentText()
        say("Running %s%s..."%(operation.currentText()," + "+ftype if ftype!="None" else ""))
        solids=state["solids"]
        if len(solids)<2:
            do_detect(); solids=state["solids"]
        if len(solids)<2:
            say("Need two selected closed loose solids; detected %d."%len(solids)); return
        vp,scene,mesh=scene_mesh()
        a=solids[combo_a.currentIndex()]; b=solids[combo_b.currentIndex()]
        try:
            result=execute_operation(
                scene,vp,mesh,a,b,operation.currentText(),
                finish_type=ftype,
                finish_size=finish_size.value(),
                finish_segments=finish_segments.value(),
                finish_angle_deg=finish_angle.value(),
                finish_target=finish_target.currentText())
        except Exception as exc:
            say("Execute operation failed; nothing was replaced: %s"%exc)
            return
        if " done:" in result:
            state["solids"]=[]; refresh_listing()
            say(result)
        else:
            say(result)
    def do_swap():
        a=combo_a.currentIndex(); b=combo_b.currentIndex()
        combo_a.setCurrentIndex(b); combo_b.setCurrentIndex(a); update_previews()
        solids=state["solids"]
        if 0<=a<len(solids) and 0<=b<len(solids):
            say("Swapped: A is %s, B is %s. Subtract is A - B."%(solids[b]["name"],solids[a]["name"]))
    def list_selected(row):
        if 0<=row<len(state["solids"]):
            combo_a.setCurrentIndex(row); update_previews()
    finish_combo.currentIndexChanged.connect(lambda _i: sync_finish_controls())
    sync_finish_controls()
    detect.clicked.connect(do_detect)
    add_solid.clicked.connect(do_add_solid)
    remove_solid.clicked.connect(do_remove_solid)
    execute.clicked.connect(do_execute)
    swap.clicked.connect(do_swap)
    combo_a.currentIndexChanged.connect(lambda _i: update_previews())
    combo_b.currentIndexChanged.connect(lambda _i: update_previews())
    listing.currentRowChanged.connect(list_selected)
    panel.refresh=update_previews; panel.status_label=status
    panel.detect_button=detect; panel.execute_button=execute
    panel.add_solid_button=add_solid; panel.remove_solid_button=remove_solid
    panel.add_selected_solid=do_add_solid; panel.remove_selected_solid=do_remove_solid
    panel.detect_selected_solids=do_detect
    panel.operation_combo=operation; panel.solid_list=listing
    panel.finish_combo=finish_combo; panel.finish_size_spin=finish_size
    panel.finish_segments_spin=finish_segments; panel.finish_angle_spin=finish_angle
    panel.finish_target_combo=finish_target
    panel.swap_button=swap; panel.combo_a=combo_a; panel.combo_b=combo_b
    panel.preview_a=preview_a; panel.preview_b=preview_b
    panel.preview_title_a=title_a; panel.preview_title_b=title_b
    return panel

def setup(app):
    global _APP,_PANEL
    _APP=app; panel=_build_panel(app); _PANEL=panel; dock=None
    for attempt in (lambda: app.add_panel(PLUGIN_NAME,panel),
                    lambda: app.add_panel(PLUGIN_NAME,panel,name=PLUGIN_ID)):
        try: dock=attempt(); break
        except Exception: continue
    if dock is None: raise RuntimeError("Could not create the %s panel."%PLUGIN_NAME)
    _PANEL=dock
    for n in ("refresh","status_label","detect_button","execute_button",
              "add_solid_button","remove_solid_button","add_selected_solid",
              "remove_selected_solid","detect_selected_solids",
              "operation_combo","solid_list","finish_combo","finish_size_spin",
              "finish_segments_spin","finish_angle_spin","finish_target_combo",
              "swap_button","combo_a","combo_b","preview_a","preview_b",
              "preview_title_a","preview_title_b"):
        try: setattr(dock,n,getattr(panel,n))
        except Exception: pass
    try:
        app.add_menu_action(PLUGIN_NAME+"...",
            lambda _c=False,d=dock: app.show_panel(d),
            tip="Solid boolean operations with chamfer and fillet finishes.")
    except Exception: pass
    return dock