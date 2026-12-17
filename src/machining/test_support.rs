//! Shared source-topology fixtures. No mesh or OCCT dependency in these tests.
use std::collections::BTreeMap;
use cad_ir::topology::{BRepTopology,BRepFace,BRepEdge,BRepVertex,BRepWire,BRepShell,BRepSolid,CurveGeometry,TopologyId,WireRole,SurfaceGeometry,Point3,Direction3,ParameterRange,Orientation};
use super::planar_recess::{sub,norm,unit};
pub(super) type P=[i32;3];
// Shared-edge closed polygonal B-Rep fixtures, deliberately no mesh.
pub(super) struct Builder{
    pub(super) b:BRepTopology,vertices:BTreeMap<P,TopologyId>,edges:BTreeMap<(TopologyId,TopologyId),TopologyId>,
}
impl Builder{
    pub(super) fn new()->Self{Self{b:BRepTopology{vertices:Vec::new(),edges:Vec::new(),wires:Vec::new(),faces:Vec::new(),
        loops:Vec::new(),coedges:Vec::new(),shells:Vec::new(),solids:Vec::new(),regions:Vec::new(),bodies:Vec::new(),compounds:Vec::new()},
        vertices:BTreeMap::new(),edges:BTreeMap::new()}}
    fn vertex(&mut self,p:P)->TopologyId{
        if let Some(&id)=self.vertices.get(&p){return id;}
        let id=TopologyId(1000+self.b.vertices.len() as u64);
        self.b.vertices.push(BRepVertex{id,point:Point3(p.map(f64::from)),tolerance:1e-7});
        self.vertices.insert(p,id);id
    }
    pub(super) fn edge(&mut self,a:P,b:P)->TopologyId{
        let x=self.vertex(a);let y=self.vertex(b);let pair=(x.min(y),x.max(y));
        if let Some(&id)=self.edges.get(&pair){return id;}
        let id=TopologyId(2000+self.b.edges.len() as u64);
        let p=a.map(f64::from);let q=b.map(f64::from);let d=sub(q,p);
        self.b.edges.push(BRepEdge{id,vertices:vec![x,y],curve:CurveGeometry::Line{origin:Point3(p),direction:Direction3(unit(d).unwrap())},
            range:ParameterRange{start:0.,end:norm(d)},orientation:Orientation::Forward,tolerance:1e-7,is_closed:false});
        self.edges.insert(pair,id);id
    }
    pub(super) fn face(&mut self,id:u64,n:[f64;3],loops:&[Vec<P>]){
        let mut ws=Vec::new();
        for points in loops{
            let ids=(0..points.len()).map(|i|self.edge(points[i],points[(i+1)%points.len()])).collect();
            let w=TopologyId(3000+self.b.wires.len() as u64);
            self.b.wires.push(BRepWire{id:w,edges:ids,edge_uses:Vec::new(),is_closed:true});ws.push(w);
        }
        let roles=(0..ws.len()).map(|i|if i==0{WireRole::Outer}else{WireRole::Inner}).collect();
        self.b.faces.push(BRepFace{id:TopologyId(id),wires:ws,wire_roles:roles,edge_curves:Vec::new(),uv_bounds:None,u_periodic:false,v_periodic:false,
            surface:SurfaceGeometry::Plane{origin:Point3(loops[0][0].map(f64::from)),normal:Direction3(n)},
            orientation:Orientation::Forward,tolerance:1e-7,material_index:None});
    }
    pub(super) fn finish(mut self)->BRepTopology{
        self.b.shells.push(BRepShell{id:TopologyId(90),faces:self.b.faces.iter().map(|f|f.id).collect(),is_closed:true});
        self.b.solids.push(BRepSolid{id:TopologyId(91),shells:vec![TopologyId(90)]});self.b
    }
}
pub(super) fn xy(x0:i32,x1:i32,y0:i32,y1:i32,z:i32)->Vec<P>{vec![[x0,y0,z],[x1,y0,z],[x1,y1,z],[x0,y1,z]]}
pub(super) fn yz(x:i32,y0:i32,y1:i32,z0:i32,z1:i32)->Vec<P>{vec![[x,y0,z0],[x,y1,z0],[x,y1,z1],[x,y0,z1]]}
pub(super) fn xz(y:i32,x0:i32,x1:i32,z0:i32,z1:i32)->Vec<P>{vec![[x0,y,z0],[x1,y,z0],[x1,y,z1],[x0,y,z1]]}
